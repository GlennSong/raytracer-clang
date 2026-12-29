#include "plan_scene.h"
#include "../../../../curve.h"
#include "../../../level_params.h"   // readTerrainParams: the world's rivers

#include "../roads/lanes/interchange.h"   // ONE ramp generator, shared with the level importer
#include "../roads/lanes/polyline_ops.h"   // stations/pointAt: sampling along the route
#include "../roads/lanes/road_graph_spec.h"
#include "../roads/lanes/road_layout.h"   // the scene's junctions and streets, with ids (ADR-0417)
#include "../roads/lanes/terrain_recipe.h"
#include "../terrain_route.h"   // mountain roads: grade-limited routes over the ground
#include "../roads/lanes/vertical_profile.h"   // profileAlong, kDesignGrade: the deck the diamonds are sized against   // makeTerrain: the same ground the builder will make

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <set>

namespace engine {
namespace plan {
namespace {

using json = nlohmann::json;

const char* className(RoadClass k) {
    switch (k) {
        case RoadClass::Freeway: return "freeway";
        case RoadClass::Arterial: return "arterial";
        case RoadClass::Collector: return "collector";
        default: return "local";
    }
}

Vec2 leftOf(const Vec2& d) { return Vec2(-d.y, d.x); }

using Chain = PlanChain;   // chainsOf(graph) is the plan's own: one road, not forty edges

// A polyline pushed `d` to its left, mitred at the joints: the two carriageways of
// a divided road, which is what makes the freeway a wall traffic must use a ramp to
// cross rather than a painted line drivers turn across.
std::vector<Vec2> offsetPolyline(const std::vector<Vec2>& p, Real d) {
    std::vector<Vec2> out;
    out.reserve(p.size());
    for (std::size_t i = 0; i < p.size(); ++i) {
        Vec2 nPrev, nNext;
        bool hasPrev = false, hasNext = false;
        if (i > 0) { nPrev = leftOf(normalize(p[i] - p[i - 1])); hasPrev = true; }
        if (i + 1 < p.size()) { nNext = leftOf(normalize(p[i + 1] - p[i])); hasNext = true; }
        Vec2 n = hasPrev && hasNext ? normalize(nPrev + nNext) : (hasPrev ? nPrev : nNext);
        Real scale = 1;
        if (hasPrev && hasNext) {
            const Real c = dot(n, nNext);
            scale = c > 0.3 ? 1 / c : 1 / Real(0.3);   // clamp the mitre on a hairpin
        }
        out.push_back(p[i] + n * (d * scale));
    }
    return out;
}

// The same, for a CLOSED polyline (the ring): every vertex mitred against its wrap-around
// neighbour, so chains cut from it share their end points exactly.
std::vector<Vec2> offsetClosed(const std::vector<Vec2>& p, Real d) {
    if (p.size() < 3) return offsetPolyline(p, d);
    std::vector<Vec2> ext;
    ext.reserve(p.size() + 2);
    ext.push_back(p.back());
    ext.insert(ext.end(), p.begin(), p.end());
    ext.push_back(p.front());
    std::vector<Vec2> o = offsetPolyline(ext, d);
    return std::vector<Vec2>(o.begin() + 1, o.end() - 1);
}

// The crossing of an open polyline with the ring: the station along the open one, and the ring's
// segment index. False if they do not cross. A C against the coast (`closed` false) has no
// segment back from its last vertex to its first.
bool crossingWithRing(const std::vector<Vec2>& open, const std::vector<Vec2>& ring, double& sOpen, std::size_t& ringSeg,
                      bool closed = true) {
    const std::vector<double> st = stations(open);
    const std::size_t n = ring.size();
    const std::size_t segs = closed ? n : (n > 0 ? n - 1 : 0);
    for (std::size_t i = 0; i + 1 < open.size(); ++i)
        for (std::size_t k = 0; k < segs; ++k) {
            const Vec2 a = open[i], b = open[i + 1], c = ring[k], d = ring[(k + 1) % n];
            const Real den = cross(b - a, d - c);
            if (std::fabs(den) < 1e-12) continue;
            const Real u = cross(c - a, d - c) / den, v = cross(c - a, b - a) / den;
            if (u < 0 || u > 1 || v < 0 || v > 1) continue;
            sOpen = st[i] + (st[i + 1] - st[i]) * u;
            ringSeg = k;
            return true;
        }
    return false;
}

std::vector<Vec2> cubic(const Vec2& p0, const Vec2& p1, const Vec2& p2, const Vec2& p3, int n) {
    std::vector<Vec2> out;
    for (int i = 0; i <= n; ++i) out.push_back(engine::bezier(p0, p1, p2, p3, Real(i) / n));
    return out;
}

json pointsJson(const std::vector<Vec2>& pts) {
    json a = json::array();
    for (const Vec2& p : pts) a.push_back({std::round(p.x * 100) / 100, std::round(p.y * 100) / 100});
    return a;
}

}  // namespace

FreewaySection freewaySection(const Brief& b, Real medianGap) {
    FreewaySection f;
    f.laneW = b.freewayWidth / 8;
    f.lanes = 4;
    f.carriageHalf = f.lanes * f.laneW / 2 + Real(2.5);
    f.carriage = f.carriageHalf + medianGap / 2;
    f.edgeReach = f.carriage + f.carriageHalf;
    f.frontage = b.freewayWidth * Real(0.5) + Real(35);
    return f;
}

roads::lanes::SystemOptions systemOptions() {
    roads::lanes::SystemOptions so;
    so.rampHalf = 4.5 / 2 + 2.5;   // the ramp class: one 4.5 m lane, 2.5 m shoulders
    return so;
}

// The ring as built: the closed loop, or the C it opens into against a coast (plan.ringArc).
const std::vector<Vec2>& ringLine(const CityPlan& plan) { return plan.ring.empty() ? plan.ringArc : plan.ring; }
bool ringClosed(const CityPlan& plan) { return !plan.ring.empty(); }

// A C's chains: cut only where an expressway crosses it, just past the system interchange's
// ramps as on the closed ring, and never wrapping round -- its two ends are the route's ends.
std::vector<std::vector<Vec2>> arcChains(const CityPlan& plan) {
    const std::vector<Vec2>& arc = plan.ringArc;
    const std::size_t n = arc.size();
    if (n < 8) return {};
    const std::vector<double> st = stations(arc);
    const double per = st.back() / static_cast<double>(n - 1);
    const std::size_t step = static_cast<std::size_t>(std::ceil((roads::lanes::systemReach(systemOptions()) + per) / per));
    std::vector<std::size_t> seams;
    for (const std::vector<Vec2>& sp : plan.spurs) {
        double s = 0; std::size_t k = 0;
        if (crossingWithRing(sp, arc, s, k, false) && k + step + 2 < n) seams.push_back(k + step);
    }
    std::sort(seams.begin(), seams.end());
    seams.erase(std::unique(seams.begin(), seams.end()), seams.end());
    std::vector<std::vector<Vec2>> chains;
    std::size_t a = 0;
    seams.push_back(n - 1);
    for (std::size_t b : seams) {
        if (b <= a) continue;
        chains.emplace_back(arc.begin() + static_cast<std::ptrdiff_t>(a), arc.begin() + static_cast<std::ptrdiff_t>(b) + 1);
        a = b;
    }
    return chains;
}

std::vector<std::vector<Vec2>> ringChains(const CityPlan& plan) {
    if (!ringClosed(plan)) return arcChains(plan);
    const std::vector<Vec2>& ring = plan.ring;
    const std::size_t n = ring.size();
    if (n < 8) return {};
    std::vector<std::size_t> at;   // ring vertices where an expressway crosses
    for (const std::vector<Vec2>& sp : plan.spurs) {
        double s = 0; std::size_t k = 0;
        if (crossingWithRing(sp, ring, s, k)) at.push_back(k);
    }
    std::sort(at.begin(), at.end());
    const std::size_t real = at.size();
    if (at.empty()) at = {0, n / 2};
    if (at.size() == 1) at.push_back((at[0] + n / 2) % n);
    std::sort(at.begin(), at.end());
    // Without two expressways, a SEAM goes midway, on a street crossing there. A diamond cannot span a
    // seam (its ramps anchor to one chain), so a seam midway between two arterials cost both their
    // diamonds; on an arterial it costs that one, and the builder carries a deck joint over a street.
    std::vector<char> crossed(n, 0);
    for (const RoadEdge& e : plan.streets.edges) {
        const Vec2 p0 = plan.streets.nodes[static_cast<std::size_t>(e.a)].pos, p1 = plan.streets.nodes[static_cast<std::size_t>(e.b)].pos;
        for (std::size_t k = 0; k < n; ++k) {
            const Vec2 c = ring[k], d = ring[(k + 1) % n];
            const Real den = cross(p1 - p0, d - c);
            if (std::fabs(den) < 1e-12) continue;
            const Real u = cross(c - p0, d - c) / den, v = cross(c - p0, p1 - p0) / den;
            if (u >= 0 && u <= 1 && v >= 0 && v <= 1) crossed[k] = 1;
        }
    }
    std::vector<std::size_t> seams;
    if (real >= 2) {
        // INSIDE the system interchanges' own stretch: just past the end of its ramps' lanes on from
        // each expressway's crossing, where no diamond could stand anyway. Midway between them the
        // seams took four of the ring's ten arterial crossings, and every diamond left was on one side.
        const std::vector<double> st = stations(ring);
        const double per = st.back() / static_cast<double>(n - 1);   // ~20 m a vertex
        const std::size_t step = static_cast<std::size_t>(std::ceil((roads::lanes::systemReach(systemOptions()) + per) / per));
        for (std::size_t a : at) seams.push_back((a + step) % n);
    } else for (std::size_t i = 0; i < at.size(); ++i) {
        const std::size_t a = at[i], b = i + 1 < at.size() ? at[i + 1] : at[0] + n;
        const std::size_t mid = (a + b) / 2, reach = std::min<std::size_t>((b - a) / 4, 15);   // vertices are ~20 m apart
        std::size_t seam = mid % n;
        for (std::size_t d = 0; d <= reach; ++d) {
            if (crossed[(mid + d) % n]) { seam = (mid + d) % n; break; }
            if (crossed[(mid + n - d) % n]) { seam = (mid + n - d) % n; break; }
        }
        seams.push_back(seam);
    }
    std::sort(seams.begin(), seams.end());
    std::vector<std::vector<Vec2>> chains;
    for (std::size_t i = 0; i < seams.size(); ++i) {
        const std::size_t a = seams[i], b = i + 1 < seams.size() ? seams[i + 1] : seams[0] + n;
        std::vector<Vec2> c;
        for (std::size_t k = a; k <= b; ++k) c.push_back(ring[k % n]);
        chains.push_back(std::move(c));
    }
    return chains;
}

constexpr double kTownPair = 150.0;   // the boulevard pair's run from a town's main street to where the freeway starts

std::vector<Vec2> spurFreeway(const CityPlan& plan, std::size_t j) {
    const std::vector<Vec2>& sp = plan.spurs[j];
    double sx = 0; std::size_t k = 0;
    if (!crossingWithRing(sp, ringLine(plan), sx, k, ringClosed(plan))) return sp;
    // past the loops' lanes on the stem, and short of midtown's boulevard by room for the
    // one-way pair to splay out to its two Ts
    const FreewaySection f = freewaySection(plan.brief);
    const roads::lanes::SystemOptions so = systemOptions();
    const double loopGore = f.edgeReach + so.rampHalf + so.bandGap + so.loopR - so.diverge;
    const std::vector<double> st = stations(sp);
    const double sEnd = std::min(sx + loopGore + 40.0, st.back() - 80.0);
    // and, at a town, short of its main street by the same room for the pair at that end
    const double sStart = j < plan.towns.size() && plan.towns[j].built ? kTownPair : 0.0;
    std::vector<Vec2> out{roads::lanes::pointAt(sp, st, sStart)};
    for (std::size_t i = 0; i < sp.size() && st[i] < sEnd; ++i) if (st[i] > sStart + 0.5) out.push_back(sp[i]);
    out.push_back(roads::lanes::pointAt(sp, st, sEnd));
    return out;
}

std::vector<SystemAt> systemInterchanges(const CityPlan& plan, const std::vector<std::vector<Vec2>>& chains) {
    std::vector<SystemAt> out;
    const FreewaySection f = freewaySection(plan.brief);
    auto road = [&](const std::vector<Vec2>& route, std::size_t id) {
        roads::lanes::SystemRoad r;
        r.route = route;
        r.aId = "fw" + std::to_string(id) + "_a";
        r.bId = "fw" + std::to_string(id) + "_b";
        r.carriage = f.carriage;
        r.edgeReach = f.edgeReach;
        r.lanes = f.lanes;
        r.laneW = f.laneW;
        return r;
    };
    for (std::size_t j = 0; j < plan.spurs.size(); ++j) {
        const std::vector<Vec2> stem = spurFreeway(plan, j);
        for (std::size_t k = 0; k < chains.size(); ++k) {
            if (roads::lanes::crossings(chains[k], stem).empty()) continue;
            roads::lanes::SystemOptions so = systemOptions();
            so.idPrefix = "x" + std::to_string(j);
            // an expressway is drawn from the map edge inward, so its outer leg runs back up its stations
            SystemAt at{k, j, roads::lanes::systemInterchange(road(chains[k], k), road(stem, chains.size() + j), -1.0, so)};
            out.push_back(std::move(at));
            break;
        }
    }
    return out;
}

nlohmann::json sceneTerrain(const Brief& b) {
    // The map, with room for the sidewalks outside the outermost road — or, in a world, out to
    // where the city's hills have faded into it.
    const json& world = b.world;
    const Real half = world.is_null() ? b.size * Real(0.5) + 60 : world.value("grid", b.size * 0.5 + 60);
    // THE GROUND THE CITY IS BUILT ON. Never "flat": a scene whose terrain is `flat` makes no
    // ground grid at all (lanes.cpp: hasTerrain = type != "flat"), and the loader's lane-city
    // path publishes its blocks only when there IS one — so the first planned level loaded
    // with 0 blocks, 0 lots and not one building in 3 km of streets. The brief's relief is
    // rolling hills the roads conform to and the lots grade their pads off.
    const Real relief = std::max(Real(2), b.relief);
    nlohmann::json octaves = json::array();
    octaves.push_back({relief * 0.34, 900.0});
    octaves.push_back({relief * 0.12, 360.0});
    octaves.push_back({relief * 0.04, 140.0});
    json terrain = {{"type", "procedural"},
                   {"bounds", {b.center.x - half, b.center.x + half, b.center.y - half, b.center.y + half}},
                   {"res", 10.0},
                   {"seed", static_cast<int>(b.seed)},
                   {"octaves", octaves}};
    if (!world.is_null()) {
        // the world underneath, the same block the level renders beyond this grid, and the hills
        // laid over it inside the city only — faded out before the grid's edge, calmed toward the coast
        terrain["base"] = world.at("base");
        if (world.contains("seaLevel") && !terrain["base"].contains("seaLevel")) terrain["base"]["seaLevel"] = world["seaLevel"];   // the level's own (ADR-0803)
        const json fade = world.value("reliefFade", json::array({b.size * 0.5, half - 100}));
        terrain["relief_fade"] = {{"centre", {b.center.x, b.center.y}}, {"r0", fade[0]}, {"r1", fade[1]}};
        if (world.contains("calm")) terrain["relief_calm"] = world["calm"];
    }
    return terrain;
}

std::shared_ptr<const Hydrology> worldHydrology(const Brief& b) {
    if (b.world.is_null() || !b.world.contains("base") || !b.world["base"].contains("rivers")) return nullptr;
    json base = b.world["base"];
    if (b.world.contains("seaLevel") && !base.contains("seaLevel")) base["seaLevel"] = b.world["seaLevel"];
    return readTerrainParams(base).hydro;
}

HeightField sceneGround(const Brief& b) {
    const json t = sceneTerrain(b);
    roads::lanes::TerrainSpec tspec;
    tspec.type = "procedural";
    tspec.res = t["res"].get<double>();
    tspec.seed = t["seed"].get<int>();
    for (const json& o2 : t["octaves"]) tspec.octaves.emplace_back(o2[0].get<double>(), o2[1].get<double>());
    if (t.contains("base")) {
        tspec.base = t["base"];
        tspec.hasFade = true;
        tspec.fadeX = t["relief_fade"]["centre"][0].get<double>(); tspec.fadeY = t["relief_fade"]["centre"][1].get<double>();
        tspec.fadeR0 = t["relief_fade"]["r0"].get<double>(); tspec.fadeR1 = t["relief_fade"]["r1"].get<double>();
        if (t.contains("relief_calm")) {
            tspec.hasCalm = true;
            tspec.calmDx = t["relief_calm"]["dir"][0].get<double>(); tspec.calmDy = t["relief_calm"]["dir"][1].get<double>();
            tspec.calmFrom = t["relief_calm"]["from"].get<double>(); tspec.calmTo = t["relief_calm"]["to"].get<double>();
        }
    }
    const json& bd = t["bounds"];
    return roads::lanes::makeTerrain(tspec, {bd[0].get<double>(), bd[1].get<double>(), bd[2].get<double>(), bd[3].get<double>()});
}

nlohmann::json planToLanesScene(const CityPlan& plan, const SceneOptions& opt) {
    const Brief& b = plan.brief;
    json scene;
    scene["name"] = b.name;
    const json& world = b.world;
    scene["terrain"] = sceneTerrain(b);
    // THE ROAD CLASS TABLE's rows (roads/lanes road_graph_spec: one table, ADR-0276), with lane widths that add up to
    // the brief's carriageway widths and its sidewalk on every street
    auto row = [&](const char* name, double carriageway, bool street) {
        roads::lanes::RoadClassSpec c = roads::lanes::roadClass(name);
        if (carriageway > 0) c.lanes.w = carriageway / (c.lanes.fwd + c.lanes.back);
        if (street) c.sidewalk = b.sidewalk;
        return roads::lanes::classJson(c);
    };
    scene["classes"] = {
        {"local", row("local", b.localWidth, true)},
        {"collector", row("collector", b.collectorWidth, true)},
        {"arterial", row("arterial", b.arterialWidth, true)},
        {"boulevard", row("boulevard", b.arterialWidth / 2, true)},   // (one way: half an arterial's six lanes)
        {"freeway", row("freeway", b.freewayWidth / 2, false)},       // (one carriageway: half the freeway's eight)
        {"rural", row("rural", 0, false)},
        {"ramp", row("ramp", 0, false)},
    };
    scene["rules"] = {{"closing", 3.0}};
    // THE LANE RULE THE SCENE IS PLANNED FOR (ADR-0435): how far before a stop line the lines between lanes are solid.
    // Stated in the road file here, from the one number the ramps below are laid by (an off-ramp's merge lane has ended
    // before that stretch), so the file the lane level and the paint read and the plan cannot say two things.
    scene["lane_rules"] = {{"solid_before_stop_line", opt.solidBeforeStopLine}};

    // The ground this scene declares, evaluated here so the freeway's floors can ride over it.
    const HeightField ground = sceneGround(b);

    const FreewaySection fs = freewaySection(b, opt.medianGap);
    const std::vector<std::vector<Vec2>> chains = ringChains(plan);
    const std::vector<SystemAt> systems = systemInterchanges(plan, chains);
    json edges = json::array();
    // THE DIVIDED ROADS this plan builds (ADR-0419): each boulevard pair's two carriageways, stated, so where both meet the
    // same street the layout makes them one junction by construction
    std::vector<std::array<std::string, 2>> divided;

    // THE STREETS, one edge per chain between junctions — except where an expressway's boulevard
    // pair meets midtown's boulevard, whose chain is cut in three at the pair's two Ts.
    const std::vector<PlanChain> streetChains = chainsOf(plan.streets);
    // A pair's Ts on a street chain, in station order: at an expressway's inner end on midtown's
    // boulevard (end 1), and at a town's main street (end 0).
    // (spur == kRingEnd: an end of the ring's C, `end` 0 its first vertex, 1 its last)
    struct Tee { std::size_t chain; double s0, s1; std::size_t spur; int end; };
    constexpr std::size_t kRingEnd = static_cast<std::size_t>(-1);
    std::vector<Tee> tees;
    constexpr double kTee = 20.0;   // each T this far along the street from the expressway's end
    constexpr double kTeeReach = 120.0;
    // The nearest stretch of street with room for both Ts, 15 m clear of its junctions, slid along
    // to within kTeeReach of a freeway's end: where it lands on a junction, the pair splays a little
    // further to one side of it. False (and how far the nearest was) when there is none. 60 m left
    // a coast city's expressway 67 m short of midtown and the ring's C 70-90 m short of any street:
    // a freeway no car could get on. The pair's curves carry it across a gap that size.
    auto teeAt = [&](const Vec2& at, std::size_t spur, int end, double& best) {
        best = 1e30;
        std::size_t bc = 0; double bs = 0;
        for (std::size_t i = 0; i < streetChains.size(); ++i) {
            // a C's end never takes a street an expressway's pair already cut (a chain is cut once)
            if (spur == kRingEnd && std::any_of(tees.begin(), tees.end(), [&](const Tee& t) { return t.chain == i; })) continue;
            const std::vector<double> st = stations(streetChains[i].pts);
            if (st.back() < 2 * kTee + 30.0) continue;
            const roads::lanes::Projection pr = roads::lanes::project(streetChains[i].pts, st, at);
            const double c = std::clamp(pr.station, kTee + 15.0, st.back() - kTee - 15.0);
            const double d = (roads::lanes::pointAt(streetChains[i].pts, st, c) - at).length();
            if (d < best) { best = d; bc = i; bs = c; }
        }
        if (best >= kTeeReach) return false;
        tees.push_back({bc, bs - kTee, bs + kTee, spur, end});
        return true;
    };
    for (std::size_t j = 0; j < plan.spurs.size(); ++j) {
        for (int end = 0; end < 2; ++end) {
            if (end == 0 && !(j < plan.towns.size() && plan.towns[j].built)) continue;
            double best = 0;
            if (!teeAt(end == 0 ? plan.spurs[j].front() : plan.spurs[j].back(), j, end, best) && std::getenv("RT_PLAN_WHY"))
                std::printf("[plan] expressway %zu: no Ts for its %s boulevard pair (no street with room within %.0f m of its end)\n", j,
                            end == 0 ? "town" : "midtown", best);
        }
    }
    // THE C'S ENDS: where the coast opened the ring, each end comes down to a street as an
    // expressway's does -- or, with none in reach, turns back on itself (below)
    if (!ringClosed(plan) && !chains.empty())
        for (int end = 0; end < 2; ++end) {
            double best = 0;
            if (!teeAt(end == 0 ? plan.ringArc.front() : plan.ringArc.back(), kRingEnd, end, best) && std::getenv("RT_PLAN_WHY"))
                std::printf("[plan] the ring's C, its %s end: no street with room within %.0f m; a turnaround\n", end == 0 ? "first" : "last", best);
        }
    std::vector<roads::lanes::RampStreet> rampStreets;
    // A short collector or local passing under the ring — frontage road to frontage road, nothing
    // but a crossing — is one a ring diamond may close when its ramp would pass over it too low.
    auto closable = [&](RoadClass k, const std::vector<Vec2>& pts) {
        if (k != RoadClass::Collector && k != RoadClass::Local) return false;
        if (stations(pts).back() > 2 * (fs.edgeReach + 60.0)) return false;
        for (const auto& c : chains) if (!roads::lanes::crossings(c, pts).empty()) return true;
        return false;
    };
    // THE FRONTAGE ROADS ARE ONE-WAY (ADR-0413). The plan draws a road along each side of the ring at the corridor's
    // half-width (FreewaySection::frontage); a street lying there the whole of its length, running along the ring, is one
    // of them -- the frontage road of the carriageway on its side. It is planned one-way, the way that carriageway runs
    // (a, on the route's right in plan coordinates, runs with the route; b against it), with its class's lanes one way,
    // and says whose frontage road it is ("frontage_of") for the builder to check. So a ramp beside the freeway meets the
    // lanes going its way on the road's near half, and joins or leaves them at grade, crossing nothing.
    std::vector<std::vector<double>> chainSt;
    for (const std::vector<Vec2>& c : chains) chainSt.push_back(stations(c));
    struct FrontageAt { int chain = -1; bool aSide = true, reverse = false; };
    auto frontageAt = [&](const std::vector<Vec2>& pts) {
        constexpr double kOff = 5.0;   // metres either way of the frontage line: the plan's ring and its roads are sampled curves
        FrontageAt out;
        if (pts.size() < 2 || chains.empty()) return out;
        int sides = 0, chainAtMiddle = -1;
        double along = 0;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            double bd = 1e30;
            std::size_t bk = 0;
            roads::lanes::Projection bp;
            for (std::size_t k = 0; k < chains.size(); ++k) {
                const roads::lanes::Projection pr = roads::lanes::project(chains[k], chainSt[k], pts[i]);
                if (pr.distance < bd) { bd = pr.distance; bk = k; bp = pr; }
            }
            if (std::fabs(bd - fs.frontage) > kOff) return FrontageAt{};
            const Vec2 t = roads::lanes::tangentAtStation(chains[bk], chainSt[bk], bp.station);
            const Vec2 foot = roads::lanes::pointAt(chains[bk], chainSt[bk], bp.station);
            const Vec2 d = i + 1 < pts.size() ? pts[i + 1] - pts[i] : pts[i] - pts[i - 1];
            if (d.length() < 1e-9 || std::fabs(dot(normalize(d), t)) < 0.85) return FrontageAt{};   // across the ring, not along it
            sides += dot(pts[i] - foot, leftOf(t)) < 0 ? -1 : 1;
            along += dot(normalize(d), t);
            if (i == pts.size() / 2) chainAtMiddle = static_cast<int>(bk);
        }
        if (std::abs(sides) != static_cast<int>(pts.size())) return FrontageAt{};   // on both sides: not one road beside it
        out.chain = chainAtMiddle;
        out.aSide = sides < 0;                         // on the route's right: a's side
        out.reverse = (along > 0) != out.aSide;        // a's frontage road runs with the route, b's against it
        return out;
    };
    auto street = [&](const std::string& sid, RoadClass k, std::vector<Vec2> pts) {
        json e = {{"id", sid}, {"class", className(k)}};
        roads::lanes::RampStreet rs{sid, {}, closable(k, pts), className(k)};
        const FrontageAt fa = frontageAt(pts);
        if (fa.chain >= 0) {
            if (fa.reverse) std::reverse(pts.begin(), pts.end());
            const int lanes = roads::lanes::roadClass(className(k)).lanes.fwd;   // its class's lanes, one way
            e["lanes"] = {{"fwd", lanes}, {"back", 0}};
            e["frontage_of"] = "fw" + std::to_string(fa.chain) + (fa.aSide ? "_a" : "_b");
            rs.oneWayLanes = lanes;
            rs.closable = false;
        }
        e["path"] = {{"points", pointsJson(pts)}};
        rs.xy = pts;
        edges.push_back(e);
        rampStreets.push_back(rs);
    };
    auto piece = [](const std::vector<Vec2>& pts, double s0, double s1) {
        const std::vector<double> st = stations(pts);
        std::vector<Vec2> out{roads::lanes::pointAt(pts, st, s0)};
        for (std::size_t i = 0; i < pts.size(); ++i) if (st[i] > s0 + 0.5 && st[i] < s1 - 0.5) out.push_back(pts[i]);
        out.push_back(roads::lanes::pointAt(pts, st, s1));
        return out;
    };
    // THE FOOTWAYS (a hill town's lanes down between its shelves, ADR-0326): paths on foot, stepped where steep
    for (std::size_t i = 0; i < plan.footways.size(); ++i)
        edges.push_back({{"id", "f" + std::to_string(i)}, {"class", "footway"}, {"path", {{"points", pointsJson(plan.footways[i])}}}});
    if (!plan.footways.empty()) scene["classes"]["footway"] = roads::lanes::classJson(roads::lanes::roadClass("footway"));
    std::vector<std::array<std::array<Vec2, 2>, 2>> teePoints(plan.spurs.size());   // for each expressway, each end, its two Ts
    std::array<std::array<Vec2, 2>, 2> ringTeePoints{};                                  // the C's two ends, the same
    for (std::size_t i = 0; i < streetChains.size(); ++i) {
        const PlanChain& c = streetChains[i];
        const std::string sid = "s" + std::to_string(i);
        const Tee* t = nullptr;
        for (std::size_t j = 0; j < tees.size(); ++j) if (tees[j].chain == i) t = &tees[j];
        if (!t) { street(sid, c.klass, c.pts); continue; }
        const double len = stations(c.pts).back();
        street(sid + "_0", c.klass, piece(c.pts, 0, t->s0));
        street(sid + "_1", c.klass, piece(c.pts, t->s0, t->s1));
        street(sid + "_2", c.klass, piece(c.pts, t->s1, len));
        const std::vector<double> st = stations(c.pts);
        (t->spur == kRingEnd ? ringTeePoints : teePoints[t->spur])[static_cast<std::size_t>(t->end)] =
            {roads::lanes::pointAt(c.pts, st, t->s0), roads::lanes::pointAt(c.pts, st, t->s1)};
    }
    // STREETS A DIAMOND MAY CLOSE FOR ITS RAMPS' ROOM along a one-way frontage road (ADR-0413; RampStreet::spare): ones
    // whose closing strands nothing -- a dead end, or a local street meeting a frontage road whose other end is a
    // junction still joined to it some other way. A dead end inside the freeway's corridor (a stub run in under the deck)
    // may also be closed where a ramp passes over it too low, like a street passing under the ring.
    {
        auto meeting = [&](std::size_t self, const Vec2& q) {
            std::vector<std::size_t> out;
            for (std::size_t j = 0; j < rampStreets.size(); ++j)
                if (j != self && ((rampStreets[j].xy.front() - q).length() < 1.0 || (rampStreets[j].xy.back() - q).length() < 1.0)) out.push_back(j);
            return out;
        };
        // still joined without street `skip`: from one end of it to the other through the rest of the streets
        auto joinedWithout = [&](std::size_t skip) {
            std::vector<char> seen(rampStreets.size(), 0);
            std::vector<Vec2> todo{rampStreets[skip].xy.front()};
            const Vec2 goal = rampStreets[skip].xy.back();
            while (!todo.empty()) {
                const Vec2 q = todo.back();
                todo.pop_back();
                if ((q - goal).length() < 1.0) return true;
                for (std::size_t j : meeting(skip, q)) {
                    if (seen[j]) continue;
                    seen[j] = 1;
                    todo.push_back(rampStreets[j].xy.front());
                    todo.push_back(rampStreets[j].xy.back());
                }
            }
            return false;
        };
        for (std::size_t i = 0; i < rampStreets.size(); ++i) {
            roads::lanes::RampStreet& rs = rampStreets[i];
            if (rs.oneWayLanes > 0 || rs.xy.size() < 2) continue;
            const std::vector<std::size_t> m0 = meeting(i, rs.xy.front()), m1 = meeting(i, rs.xy.back());
            if (m0.empty() != m1.empty()) {   // a dead end
                rs.spare = true;
                const Vec2 free = m0.empty() ? rs.xy.front() : rs.xy.back();
                for (std::size_t k = 0; k < chains.size(); ++k)
                    if (roads::lanes::project(chains[k], chainSt[k], free).distance < fs.frontage) rs.closable = true;
                continue;
            }
            if (rs.cls != className(RoadClass::Local) || m0.empty()) continue;
            bool onFrontage = false;
            for (std::size_t j : m0) onFrontage = onFrontage || rampStreets[j].oneWayLanes > 0;
            for (std::size_t j : m1) onFrontage = onFrontage || rampStreets[j].oneWayLanes > 0;
            if (onFrontage && m0.size() >= 2 && m1.size() >= 2 && joinedWithout(i)) rs.spare = true;
        }
    }

    if (std::getenv("RT_PLAN_WHY") && ground) {
        // how high the city stands: every street point's ground, and against the sea
        double lo = 1e30, hi = -1e30;
        for (const PlanChain& c : streetChains) for (const Vec2& p : c.pts) { const double z = ground(p.x, p.y); lo = std::min(lo, z); hi = std::max(hi, z); }
        const double sea = world.is_null() ? -1e30 : world.value("seaLevel", -1e30);
        std::printf("[plan] streets stand %.1f to %.1f m (%.0f m of relief)%s\n", lo, hi, hi - lo,
                    sea > -1e29 ? (", the lowest " + std::to_string(static_cast<int>(std::round(lo - sea))) + " m above the sea").c_str() : "");
    }

    // THE FREEWAY: two one-way carriageways either side of its centreline — right-hand traffic
    // in plan coordinates (keep-left on screen: roads/lanes/interchange.h), a with the route on
    // its RIGHT, b against it on its left (offsetPolyline's +d is left) — standing medianGap
    // apart so each is its own deck. Placed the other way, every ramp anchored to a
    // carriageway's right-hand lane left from beside the median and crossed the deck.
    //
    // AN ELEVATED RING. Two designs failed before this one: holding the freeway's deck clear
    // only where it crosses a street put 1.4 km of a 2.1 km ring on piers anyway (at 6% it
    // cannot come back down between crossings 350 m apart), and making the STREET climb
    // instead asked a 25 m chain — cut short by the frontage roads either side — to gain 8 m,
    // a 24% ramp. So the motorway runs above the streets its whole length, every street passes
    // under it, and the ramps come down beside it to the streets that pass under it.
    auto floorsOver = [&](const std::vector<Vec2>& c, double from, double to) {
        // OVER THE GROUND, not at an absolute height: on rolling ground a flat 8 m floor is
        // under the hills and pointless over the hollows. Sampled from the same terrain the
        // builder will make from this scene's own spec.
        json floors = json::array();
        const std::vector<double> st = stations(c);
        // Every 30 m, held flat 15 m either side: at 60 m and 60 m the deck stayed at a high
        // sample's height right across the dips between, and a diamond's ramp down into one had
        // half as much again to climb as the ground said.
        for (double s0 = std::max(0.0, from); s0 < std::min(st.back(), to); s0 += 30.0) {
            const Vec2 q = roads::lanes::pointAt(c, st, s0);
            const double z = (ground ? ground(q.x, q.y) : 0.0) + opt.clearance;
            floors.push_back(json::array({std::round(q.x * 100) / 100, std::round(q.y * 100) / 100, std::round(z * 100) / 100, 15.0}));
        }
        return floors;
    };
    // The deck as the builder will make it from a centreline's floors: the smoothed ground, raised
    // to each floor's tent — flat over its half-span, falling at the freeway's design grade beyond.
    std::map<std::size_t, json> floorsOf;   // by route id, for the diamonds' sizing
    auto deckOf = [&](const std::vector<Vec2>& c, const json& floors) {
        const std::vector<double> st = stations(c);
        std::vector<double> z = roads::lanes::profileAlong(c, ground, 200.0, 0.06);
        const double gd = roads::lanes::kDesignGrade * 0.06;
        for (const json& f : floors) {
            const double sf = roads::lanes::project(c, st, Vec2(f[0].get<double>(), f[1].get<double>())).station;
            for (std::size_t i = 0; i < z.size(); ++i) z[i] = std::max(z[i], f[2].get<double>() - gd * std::max(0.0, std::fabs(st[i] - sf) - f[3].get<double>()));
        }
        return std::function<double(double)>([st, z](double s) { return roads::lanes::interp(st, z, s); });
    };
    auto carriageways = [&](std::size_t id, const std::vector<Vec2>& ca, std::vector<Vec2> cb, const json& floors) {
        floorsOf[id] = floors;
        std::reverse(cb.begin(), cb.end());
        edges.push_back({{"id", "fw" + std::to_string(id) + "_a"}, {"class", "freeway"}, {"floor", floors}, {"path", {{"points", pointsJson(ca)}}}});
        edges.push_back({{"id", "fw" + std::to_string(id) + "_b"}, {"class", "freeway"}, {"floor", floors}, {"path", {{"points", pointsJson(cb)}}}});
    };
    // the ring, offset once as the closed loop it is (or the open C it is against a coast), then
    // cut into its chains
    const std::vector<Vec2>& ring = ringLine(plan);
    const std::vector<Vec2> ra = ringClosed(plan) ? offsetClosed(ring, -fs.carriage) : offsetPolyline(ring, -fs.carriage);
    const std::vector<Vec2> rb = ringClosed(plan) ? offsetClosed(ring, fs.carriage) : offsetPolyline(ring, fs.carriage);
    constexpr double kCEnd = 250.0;   // a C's deck comes down to its end's street over this, as an expressway's to a town
    {
        const std::size_t n = ring.size();
        std::size_t start = 0;
        for (std::size_t k = 0; k < chains.size(); ++k) {
            for (std::size_t i = 0; i < n; ++i) if ((ring[i] - chains[k].front()).lengthSquared() < 1e-6) start = i;
            std::vector<Vec2> ca, cb;
            for (std::size_t i = 0; i < chains[k].size(); ++i) { ca.push_back(ra[(start + i) % n]); cb.push_back(rb[(start + i) % n]); }
            const bool firstEnd = !ringClosed(plan) && k == 0, lastEnd = !ringClosed(plan) && k + 1 == chains.size();
            json floors = floorsOver(chains[k], firstEnd ? kCEnd : 0.0, lastEnd ? stations(chains[k]).back() - kCEnd : 1e30);
            // Over an expressway the ring holds 2.5 m higher. The expressway must be at the ring's
            // height again 200 m out, to bridge the suburbs' first street, and at design grade on
            // rolling ground it cannot also get down to the ground under the ring: it passes under
            // at about 1.3 m, and the ring's girders need their clearance above that.
            for (const SystemAt& at : systems) {
                if (at.chain != k || !at.r.built) continue;
                const Vec2 q = roads::lanes::pointAt(chains[k], stations(chains[k]), at.r.sThrough);
                // ...or over the expressway's own deck there, which on a hillside comes down from higher
                // ground and passes under well above it (3.2 m at the SW crossing). 3.5 m over the
                // clearance: this estimate of its floors put it 0.7 m up there — it is still climbing
                // across the ring's width (~1.2 m more at the far kerb), and the builder's lifts add
                // the rest.
                const std::vector<Vec2> stem = spurFreeway(plan, at.spur);
                const double stemDeck = deckOf(stem, floorsOver(stem, 0.0, at.r.sStem - 170.0))(at.r.sStem);
                const double z = std::max((ground ? ground(q.x, q.y) : 0.0) + opt.clearance + 2.5, stemDeck + 8.1 + 3.5);
                if (std::getenv("RT_PLAN_WHY"))
                    std::printf("[plan] ring over expressway %zu: ground %.2f, expressway deck ~%.2f, ring held at %.2f\n", at.spur,
                                ground ? ground(q.x, q.y) : 0.0, stemDeck, z);
                floors.push_back(json::array({std::round(q.x * 100) / 100, std::round(q.y * 100) / 100, std::round(z * 100) / 100, 40.0}));
            }
            carriageways(k, ca, cb, floors);
        }
    }
    // THE EXPRESSWAYS: at ground level where they pass under the ring — its deck leaves 5 m
    // beneath — and at the ring's height from 200 m out, to bridge the suburbs' streets.
    // Inside the ring, past the interchange's loops, the carriageways carry on as a one-way
    // boulevard pair that splays to meet midtown's boulevard at two Ts 40 m apart. (Closed
    // into one two-way road, two edges' lanes share one centreline at the node and overlap.)
    // THE OUTER LOOP makes the two expressways and itself one route — the first spur outward, the
    // loop, the second spur inward — offset once, as the ring is, then cut into its three edges so
    // their carriageways meet end to end. A spur's own a still runs with the spur, inward.
    const bool looped = !plan.loop.empty() && plan.loopFrom >= 0 && plan.loopTo >= 0;
    std::vector<Vec2> routeA, routeB;
    std::size_t nFrom = 0, nLoop = 0;
    if (looped) {
        std::vector<Vec2> from = spurFreeway(plan, static_cast<std::size_t>(plan.loopFrom)), to = spurFreeway(plan, static_cast<std::size_t>(plan.loopTo));
        std::reverse(from.begin(), from.end());
        std::vector<Vec2> route = from;
        route.insert(route.end(), plan.loop.begin() + 1, plan.loop.end());
        route.insert(route.end(), to.begin() + 1, to.end());
        routeA = offsetPolyline(route, -fs.carriage);
        routeB = offsetPolyline(route, fs.carriage);
        nFrom = from.size();
        nLoop = plan.loop.size();
    }
    auto slice = [](const std::vector<Vec2>& v, std::size_t a, std::size_t b) { return std::vector<Vec2>(v.begin() + static_cast<long>(a), v.begin() + static_cast<long>(b)); };
    // A pair of one-way boulevards between a freeway end and its two Ts, `dir` pointing along
    // the freeway away from the Ts; a (the carriageway with the route) takes the T on its right.
    auto pair = [&](const std::string& idp, const std::array<Vec2, 2>& tp, const Vec2& freewayEnd, const Vec2& dir,
                    const Vec2& aEnd, const Vec2& bEnd, bool aLeavesTee) {
        const Vec2 route = aLeavesTee ? dir : dir * Real(-1);   // the way a runs, whose right is a's side
        const bool firstRight = cross(route, tp[0] - freewayEnd) < 0;
        const Vec2 tA = firstRight ? tp[0] : tp[1], tB = firstRight ? tp[1] : tp[0];
        const Real reach = (tA - aEnd).length() * Real(0.45);
        if (aLeavesTee) {   // a runs from its T onto the freeway, b off it to its T
            edges.push_back({{"id", idp + "_in"}, {"class", "boulevard"}, {"path", {{"points", pointsJson(cubic(tA, tA + dir * reach, aEnd - dir * reach, aEnd, 16))}}}});
            edges.push_back({{"id", idp + "_out"}, {"class", "boulevard"}, {"path", {{"points", pointsJson(cubic(bEnd, bEnd - dir * reach, tB + dir * reach, tB, 16))}}}});
        } else {            // a runs off the freeway to its T, b from its T onto it
            edges.push_back({{"id", idp + "_in"}, {"class", "boulevard"}, {"path", {{"points", pointsJson(cubic(aEnd, aEnd - dir * reach, tA + dir * reach, tA, 16))}}}});
            edges.push_back({{"id", idp + "_out"}, {"class", "boulevard"}, {"path", {{"points", pointsJson(cubic(tB, tB + dir * reach, bEnd - dir * reach, bEnd, 16))}}}});
        }
        divided.push_back({idp + "_in", idp + "_out"});
    };
    auto found = [](const std::array<Vec2, 2>& t) { return t[0].lengthSquared() != 0 || t[1].lengthSquared() != 0; };
    // A TEARDROP turns a freeway's outbound carriageway back into its inbound one where it ends with
    // no street to come down to. Without it the outbound carriageway ended at the map edge with no
    // way off, and every car that took it -- and every home whose only road led there -- was stranded
    // (the census found 40 street links so). Looking `out`ward, the outbound carriageway (ending at
    // `outEnd`) is on the right and the inbound (starting at `inStart`) on the left: the loop runs on
    // past the outbound's end, round the far side of a 40 m circle and back into the inbound's start.
    auto turnaround = [&](const std::string& id, const Vec2& outEnd, const Vec2& inStart, const Vec2& out) {
        const Vec2 left = Vec2(-out.y, out.x);
        const Real R = 40;
        const Vec2 c = (outEnd + inStart) * Real(0.5) + out * Real(60);
        std::vector<Vec2> loop = cubic(outEnd, outEnd + out * Real(30), c - left * R - out * Real(20), c - left * R, 12);
        for (int i = 1; i <= 24; ++i) {
            const Real th = M_PI * i / 24;   // from the right of the circle, round its far side, to its left
            loop.push_back(c - left * (R * std::cos(th)) + out * (R * std::sin(th)));
        }
        const std::vector<Vec2> back = cubic(c + left * R, c + left * R - out * Real(20), inStart + out * Real(30), inStart, 12);
        loop.insert(loop.end(), back.begin() + 1, back.end());
        edges.push_back({{"id", id}, {"class", "boulevard"}, {"path", {{"points", pointsJson(loop)}}}});
    };
    // THE C'S ENDS (a ring opened by the coast): the route runs first vertex to last, a with it
    if (!ringClosed(plan) && !chains.empty()) {
        const std::size_t n = ring.size();
        if (found(ringTeePoints[0])) pair("bc0", ringTeePoints[0], ring.front(), normalize(ring[1] - ring.front()), ra.front(), rb.front(), true);
        else turnaround("tc0", rb.front(), ra.front(), normalize(ring.front() - ring[1]));
        if (found(ringTeePoints[1])) pair("bc1", ringTeePoints[1], ring.back(), normalize(ring[n - 2] - ring.back()), ra.back(), rb.back(), false);
        else turnaround("tc1", ra.back(), rb.back(), normalize(ring.back() - ring[n - 2]));
    }
    for (std::size_t j = 0; j < plan.spurs.size(); ++j) {
        const std::vector<Vec2> fwy = spurFreeway(plan, j);
        double sx = 0; std::size_t seg = 0;
        const bool crosses = crossingWithRing(fwy, ringLine(plan), sx, seg, ringClosed(plan));
        std::vector<Vec2> ca = offsetPolyline(fwy, -fs.carriage), cb = offsetPolyline(fwy, fs.carriage);
        const bool onLoop = looped && (static_cast<int>(j) == plan.loopFrom || static_cast<int>(j) == plan.loopTo);
        if (onLoop && static_cast<int>(j) == plan.loopFrom) {
            // run outward in the route: its left carriageway is the spur's a, reversed back inward
            ca = slice(routeB, 0, nFrom); std::reverse(ca.begin(), ca.end());
            cb = slice(routeA, 0, nFrom); std::reverse(cb.begin(), cb.end());
        } else if (onLoop) {
            ca = slice(routeA, nFrom + nLoop - 2, routeA.size());
            cb = slice(routeB, nFrom + nLoop - 2, routeB.size());
        }
        const std::size_t id = chains.size() + j;
        // floors to 170 m out: at 8 m to 155 m (past the suburbs' first street, 200 m out on
        // rolling ground), then down at design grade to pass under the ring, held higher there —
        // and, approaching a town, from 250 m out, down to meet its main street at ground level
        const bool town = j < plan.towns.size() && plan.towns[j].built;
        // on the loop, the spur comes down to meet it at ground level 300 m in from the joint
        carriageways(id, ca, cb, floorsOver(fwy, onLoop ? 300.0 : town ? 250.0 : 0.0, crosses ? sx - 170.0 : 1e30));
        const auto& tp = teePoints[j];
        if (onLoop) {
            // the far end runs on into the loop: nothing to end
        } else if (town && found(tp[0])) {
            // THE TOWN END: the expressway comes down to its main street as the same pair
            pair("bt" + std::to_string(j), tp[0], fwy.front(), normalize(fwy[1] - fwy.front()), ca.front(), cb.front(), true);
        } else {
            // NO TOWN: out in the country, a teardrop turns it back (the expressway is drawn from its far end inward)
            turnaround("tn" + std::to_string(j), cb.front(), ca.front(), normalize(fwy.front() - fwy[1]));
        }
        // THE MIDTOWN END
        if (found(tp[1])) pair("bv" + std::to_string(j), tp[1], fwy.back(), normalize(fwy[fwy.size() - 2] - fwy.back()), ca.back(), cb.back(), false);
    }
    // the loop itself: at ground level across open country, 8 m up through each place and 150 m
    // either side of it, so the places' cross streets pass under
    const std::size_t loopId = chains.size() + plan.spurs.size();
    if (looped) {
        json floors = json::array();
        for (const CityPlan::Place& pl : plan.places)
            for (const json& f : floorsOver(plan.loop, pl.s0 - 150.0, pl.s1 + 150.0)) floors.push_back(f);
        carriageways(loopId, slice(routeA, nFrom - 1, nFrom - 1 + nLoop), slice(routeB, nFrom - 1, nFrom - 1 + nLoop), floors);
    }

    // ONE ROAD WHERE A RAMP'S LANE RUNS ON (ADR-0413): the pieces of a one-way frontage road a built ramp's lane of its
    // own runs along, the streets between them closed, become one edge under the first piece's id (in its traffic's
    // order, each piece's end meeting the next one's start). `renamed`: a piece's id -> the edge it is part of now.
    std::map<std::string, std::string> renamed;
    auto currentId = [&](std::string id) { while (renamed.count(id)) id = renamed[id]; return id; };
    auto edgeAt = [&](const std::string& id) {
        for (std::size_t i = 0; i < edges.size(); ++i) if (edges[i].value("id", std::string()) == id) return i;
        return edges.size();
    };
    auto join = [&](const std::vector<std::vector<std::string>>& runs) {
        for (const std::vector<std::string>& run : runs) {
            std::vector<std::string> ids;
            for (const std::string& id : run) {
                const std::string cur = currentId(id);
                if (std::find(ids.begin(), ids.end(), cur) == ids.end()) ids.push_back(cur);
            }
            const std::size_t keep = ids.empty() ? edges.size() : edgeAt(ids.front());
            if (ids.size() < 2 || keep == edges.size()) continue;
            json pts = edges[keep]["path"]["points"];
            for (std::size_t i = 1; i < ids.size(); ++i) {
                const std::size_t ei = edgeAt(ids[i]);
                if (ei == edges.size()) continue;
                const json& more = edges[ei]["path"]["points"];
                for (std::size_t q = 1; q < more.size(); ++q) pts.push_back(more[q]);
                edges.erase(edges.begin() + static_cast<std::ptrdiff_t>(ei));
                renamed[ids[i]] = ids.front();
                for (roads::lanes::RampStreet& rs : rampStreets) if (rs.id == ids[i]) rs.xy.clear();
            }
            edges[edgeAt(ids.front())]["path"]["points"] = pts;
            std::vector<Vec2> xy;
            for (const json& q : pts) xy.emplace_back(q[0].get<double>(), q[1].get<double>());
            for (roads::lanes::RampStreet& rs : rampStreets) if (rs.id == ids.front()) rs.xy = xy;
            if (std::getenv("RT_PLAN_WHY")) std::printf("[plan] frontage road %s: %zu pieces joined for a ramp's lane of its own\n", ids.front().c_str(), ids.size());
        }
    };
    // THE RAMPS, after every edge they anchor to. Each ring chain gets diamonds onto the streets
    // beside it, clear of the system interchange; each expressway gets its interchange.
    if (opt.ramps) {
        for (std::size_t k = 0; k < chains.size(); ++k) {
            roads::lanes::DiamondOptions dop;
            dop.aId = "fw" + std::to_string(k) + "_a";
            dop.bId = "fw" + std::to_string(k) + "_b";
            dop.idPrefix = "d" + std::to_string(k);
            dop.solidBeforeStopLine = opt.solidBeforeStopLine;   // (the number the scene states as its lane rule, above)
            dop.carriage = fs.carriage;
            dop.edgeReach = fs.edgeReach;
            dop.freewayLanes = fs.lanes;
            dop.freewayLaneW = fs.laneW;
            dop.maxDiamonds = opt.diamondsPerRoute;
            dop.spacing = opt.interchangeSpacing;
            dop.clearance = opt.clearance;
            dop.rampHalf = 4.5 / 2 + 2.5;   // the ramp class below: one 4.5 m lane, 2.5 m shoulders
            dop.gRamp = roads::lanes::roadClass("ramp").gMax;   // and its g_max
            // a city ring's lanes on and off: 70 m + 50 m taper to leave, 90 m + 60 m to join
            dop.decel = 70; dop.taperOff = 50; dop.aux = 90; dop.taperOn = 60;
            dop.ground = ground;            // the climb is to the ground the ramp lands on
            dop.deck = deckOf(chains[k], floorsOf[k]);   // and from the deck as built
            for (const SystemAt& at : systems)
                if (at.chain == k && at.r.built) dop.keepOut.push_back({at.r.sThrough - at.r.reach - 60.0, at.r.sThrough + at.r.reach + 60.0});
            const roads::lanes::DiamondResult dr = roads::lanes::diamondRamps(chains[k], rampStreets, dop);
            for (const json& r : dr.ramps) edges.push_back(r);
            for (const std::string& id : dr.closed) {
                edges.erase(std::remove_if(edges.begin(), edges.end(), [&](const json& e) { return e["id"] == id; }), edges.end());
                for (roads::lanes::RampStreet& rs : rampStreets) if (rs.id == id) rs.xy.clear();
            }
            join(dr.joined);
            if (std::getenv("RT_PLAN_WHY") && !dr.closed.empty()) std::printf("[plan] %s: %zu streets closed for ramps\n", dop.aId.c_str(), dr.closed.size());
            if (std::getenv("RT_PLAN_WHY"))
                std::printf("[plan] %s: %d diamonds of %d crossings (oblique %d, spacing %d, no terminal %d, no landing %d, no room %d, over a street %d)\n",
                            dop.aId.c_str(), dr.built, dr.candidates, dr.rejectedOblique, dr.rejectedSpacing, dr.rejectedTerminal,
                            dr.rejectedLanding, dr.rejectedRoom, dr.rejectedConflict);
            // said every time (ADR-0411): a ring that loses its diamonds for want of room to land them is a road-layout question
            if (dr.rejectedLanding > 0 && dr.built == 0)
                std::fprintf(stderr, "city_plan: %s: no diamond: at %d of its %d crossings the road beside the freeway has no room to land a ramp "
                             "on the carriageway going its way (#282, ADR-0411; RT_DIAMOND_WHY=1 says why)\n",
                             dop.aId.c_str(), dr.rejectedLanding, dr.candidates);
        }
        if (looped) {
            // the loop's diamonds, onto its places' main streets and back roads
            roads::lanes::DiamondOptions dop;
            dop.aId = "fw" + std::to_string(loopId) + "_a";
            dop.bId = "fw" + std::to_string(loopId) + "_b";
            dop.idPrefix = "dl";
            dop.solidBeforeStopLine = opt.solidBeforeStopLine;   // (the number the scene states as its lane rule, above)
            dop.carriage = fs.carriage;
            dop.edgeReach = fs.edgeReach;
            dop.freewayLanes = fs.lanes;
            dop.freewayLaneW = fs.laneW;
            dop.maxDiamonds = 3 * opt.diamondsPerRoute;
            dop.spacing = opt.interchangeSpacing;
            dop.clearance = opt.clearance;
            dop.rampHalf = 4.5 / 2 + 2.5;
            dop.gRamp = roads::lanes::roadClass("ramp").gMax;
            dop.decel = 70; dop.taperOff = 50; dop.aux = 90; dop.taperOn = 60;
            dop.ground = ground;
            dop.deck = deckOf(plan.loop, floorsOf[loopId]);
            const roads::lanes::DiamondResult dr = roads::lanes::diamondRamps(plan.loop, rampStreets, dop);
            for (const json& r : dr.ramps) edges.push_back(r);
            join(dr.joined);
            if (std::getenv("RT_PLAN_WHY"))
                std::printf("[plan] the loop: %d diamonds of %d crossings (oblique %d, spacing %d, no terminal %d, no room %d, over a street %d)\n",
                            dr.built, dr.candidates, dr.rejectedOblique, dr.rejectedSpacing, dr.rejectedTerminal, dr.rejectedRoom, dr.rejectedConflict);
        }
        for (const SystemAt& at : systems) {
            for (const json& r : at.r.ramps) edges.push_back(r);
            if (std::getenv("RT_PLAN_WHY"))
                std::printf("[plan] expressway %zu x ring chain %zu: %s\n", at.spur, at.chain,
                            at.r.built ? "system interchange, four ramps" : ("no interchange: " + at.r.why).c_str());
        }
        // every ramp names the road its pieces were joined into (ADR-0413)
        if (!renamed.empty())
            for (json& e : edges) {
                if (e.value("class", std::string()) != "ramp") continue;
                for (const char* end : {"from", "to"}) {
                    if (!e.contains(end)) continue;
                    json& v = e[end];
                    if (v.is_string()) v = currentId(v.get<std::string>());
                    else if (v.is_object() && v.contains("edge")) v["edge"] = currentId(v["edge"].get<std::string>());
                }
                if (e.contains("landing")) {
                    json& L = e["landing"];
                    if (L.contains("street")) L["street"] = currentId(L["street"].get<std::string>());
                    if (L.contains("crossing") && L["crossing"].is_object() && L["crossing"].contains("street"))
                        L["crossing"]["street"] = currentId(L["crossing"]["street"].get<std::string>());
                }
            }
    }
    // MOUNTAIN ROADS (brief.world.mountainRoads): a road that climbs out of the city -- to a pass, a
    // hilltop, a lookout -- routed over the scene's own ground within its class's grade
    // (terrain_route.h): contours where it can, switchbacks where the slope is too steep. It starts
    // at the street end nearest `from`, so it joins the network there.
    //   {"from": [x, y], "to": [x, y], "class": "rural", "maxGrade": 0.08, "hardGrade": 0.45}
    // (hardGrade is the ground's steepest a move may cross -- above maxGrade the builder cuts and
    // fills, and the router prices that as earthwork; a hairpin on a steep face needs it)
    if (!world.is_null() && world.contains("mountainRoads")) {
        std::vector<Vec2> ends;   // every street endpoint a road could start from
        for (const json& e : edges) {
            const std::string k = e.value("class", std::string());
            if (k == "freeway" || k == "ramp") continue;
            const json& pts = e["path"]["points"];
            if (pts.empty()) continue;
            ends.emplace_back(pts.front()[0].get<double>(), pts.front()[1].get<double>());
            ends.emplace_back(pts.back()[0].get<double>(), pts.back()[1].get<double>());
        }
        int n = 0;
        for (const json& mr : world["mountainRoads"]) {
            Vec2 from(mr["from"][0].get<double>(), mr["from"][1].get<double>());
            const Vec2 to(mr["to"][0].get<double>(), mr["to"][1].get<double>());
            double best = 1e30;
            Vec2 snap = from;
            for (const Vec2& q : ends)
                if ((q - from).length() < best) { best = (q - from).length(); snap = q; }
            if (best < 400.0) from = snap;
            TerrainRouteParams rp;
            rp.maxGrade = mr.value("maxGrade", 0.08);
            rp.hardGrade = mr.value("hardGrade", 0.12);
            rp.cell = mr.value("cell", 8.0);
            rp.margin = mr.value("margin", 500.0);
            rp.bendWeight = mr.value("bendWeight", rp.bendWeight);
            rp.gradeWeight = mr.value("gradeWeight", rp.gradeWeight);
            // inside the city's ground grid (the scene's terrain ends there), with room for a verge
            const double gridHalf = world.value("grid", b.size * 0.5 + 60) - 80.0;
            const double cx = b.center.x, cy = b.center.y;
            rp.blocked = [gridHalf, cx, cy](double x, double y) { return std::fabs(x - cx) > gridHalf || std::fabs(y - cy) > gridHalf; };
            const TerrainRoute route = routeOnTerrain(ground, from, to, rp);
            const std::string id = "mr" + std::to_string(n++);
            std::printf("[plan] mountain road %s: %s -- %.0f m long, climbs %.0f m, steepest %.1f %% (%zu points, %ld states)\n",
                        id.c_str(), route.points.empty() ? "NO WAY UP" : "routed", route.length, route.climb,
                        route.worstGrade * 100.0, route.points.size(), route.expanded);
            if (route.points.size() < 2) continue;
            edges.push_back({{"id", id}, {"class", mr.value("class", std::string("rural"))},
                             {"path", {{"points", pointsJson(route.points)}}}});
        }
    }
    // RIVERS AND BRIDGES (the world's hydrology, ADR-0104): every street that meets a river is
    // judged where it is wet -- within its half-width of the water. A short crossing, open at both
    // ends, becomes a BRIDGE: a floor at the water level plus clearance, held flat across the water
    // and a little beyond, so the builder raises a deck on piers over it. A street that runs along
    // the river, or ends in it, is cut back to the banks instead. Freeways and ramps stand clear
    // already (the ring is elevated its whole length).
    if (const std::shared_ptr<const Hydrology> hy = worldHydrology(b)) {
        const json& classes = scene["classes"];
        auto halfWidth = [&](const std::string& k) {
            if (!classes.contains(k)) return 8.0;
            const json& c = classes[k];
            const double lanes = c.value("fwd", 1.0) + c.value("back", 1.0);
            // the CARRIAGEWAY: a bridge is where the road itself is over water (the plan's riverside
            // streets stand their junctions just clear of that; counting sidewalks put them in the river)
            return 0.5 * lanes * c.value("w", 3.5) + c.value("shoulder", 0.0);
        };
        constexpr double kClear = 6.0;        // water to the deck's underside, plus its structure
        constexpr double kMaxBridge = 180.0;  // wetter than this is a street along the river, not across it
        constexpr double kStep = 2.0;
        int bridges = 0, cuts = 0;
        // 1. every street's wet runs: [s0, s1] along it, and the water level there
        struct Run { double s0, s1, level; bool atStart, atEnd; int decision = 0; };   // decision: 1 bridge, -1 cut
        struct Street { std::vector<Vec2> pts; std::vector<double> st; std::vector<Run> runs; bool river = false; };
        std::vector<Street> streets(edges.size());
        for (std::size_t ei = 0; ei < edges.size(); ++ei) {
            json& e = edges[ei];
            const std::string k = e.value("class", std::string());
            if (k == "freeway" || k == "ramp" || !e.contains("path")) continue;
            Street& S = streets[ei];
            for (const json& q : e["path"]["points"]) S.pts.emplace_back(q[0].get<double>(), q[1].get<double>());
            if (S.pts.size() < 2) continue;
            S.river = true;
            S.st = stations(S.pts);
            const double L = S.st.back(), hw = halfWidth(k);
            bool in = false;
            double s0 = 0.0, lvlSum = 0.0;
            int lvlN = 0;
            for (double sv = 0.0; sv <= L + 1e-6; sv += kStep) {
                const Vec2 q = roads::lanes::pointAt(S.pts, S.st, std::min(sv, L));
                double lvl = 0.0;
                const bool wet = hy->distanceToRiver(q.x, q.y, 60.0, &lvl) < hw + 2.0;
                if (wet && !in) { in = true; s0 = sv; lvlSum = 0; lvlN = 0; }
                if (wet && std::isfinite(lvl)) { lvlSum += lvl; ++lvlN; }
                if (!wet && in) { in = false; S.runs.push_back({s0, sv, lvlN ? lvlSum / lvlN : 0.0, s0 < kStep * 0.5, false}); }
            }
            if (in) S.runs.push_back({s0, L, lvlN ? lvlSum / lvlN : 0.0, s0 < kStep * 0.5, true});
        }
        // 2. runs inside a street: short ones are bridges, long ones (along the river) are cut
        for (Street& S : streets)
            for (Run& r : S.runs)
                if (!r.atStart && !r.atEnd) r.decision = (r.s1 - r.s0 <= kMaxBridge) ? 1 : -1;
        // 3. runs that reach a street's end meet other streets at a junction in the water: the
        //    straightest pair through it, if both go on to dry land and the water between is short,
        //    is ONE bridge; every other street wet at that junction is cut back
        std::map<std::pair<long long, long long>, std::vector<std::pair<std::size_t, bool>>> atNode;   // node -> (street, its end?)
        auto key = [](const Vec2& p) { return std::make_pair(std::llround(p.x * 10.0), std::llround(p.y * 10.0)); };
        for (std::size_t ei = 0; ei < streets.size(); ++ei) {
            const Street& S = streets[ei];
            if (!S.river || S.runs.empty()) continue;
            if (S.runs.front().atStart) atNode[key(S.pts.front())].push_back({ei, false});
            if (S.runs.back().atEnd) atNode[key(S.pts.back())].push_back({ei, true});
        }
        auto endRun = [&](std::size_t ei, bool atEnd) -> Run& { Street& S = streets[ei]; return atEnd ? S.runs.back() : S.runs.front(); };
        auto outDir = [&](std::size_t ei, bool atEnd) {   // leaving the node along the street
            const Street& S = streets[ei];
            const Vec2 a = atEnd ? S.pts.back() : S.pts.front();
            const Vec2 b = roads::lanes::pointAt(S.pts, S.st, atEnd ? std::max(0.0, S.st.back() - 15.0) : std::min(S.st.back(), 15.0));
            const Vec2 d = b - a;
            return d.length() > 1e-9 ? d / d.length() : Vec2(1, 0);
        };
        for (auto& [node, list] : atNode) {
            double best = -0.64;   // straighter than ~130 degrees apart
            int ia = -1, ib = -1;
            for (std::size_t a = 0; a < list.size(); ++a)
                for (std::size_t c = a + 1; c < list.size(); ++c) {
                    const Run& ra = endRun(list[a].first, list[a].second);
                    const Run& rc = endRun(list[c].first, list[c].second);
                    if ((ra.atStart && ra.atEnd) || (rc.atStart && rc.atEnd)) continue;   // wet end to end: no dry far side
                    if ((ra.s1 - ra.s0) + (rc.s1 - rc.s0) > kMaxBridge) continue;
                    const double cosang = dot(outDir(list[a].first, list[a].second), outDir(list[c].first, list[c].second));
                    if (cosang < best) { best = cosang; ia = static_cast<int>(a); ib = static_cast<int>(c); }
                }
            for (std::size_t a = 0; a < list.size(); ++a) {
                Run& r = endRun(list[a].first, list[a].second);
                const bool paired = static_cast<int>(a) == ia || static_cast<int>(a) == ib;
                if (paired && r.decision != -1) r.decision = 1;
                else r.decision = -1;
            }
        }
        for (Street& S : streets) for (Run& r : S.runs) if (r.decision == 0) r.decision = -1;
        // A street a RAMP anchors to (by id, from or to) must keep its id and its length: the ramp
        // is built off it. Its wet runs are bridged, never cut.
        std::set<std::string> anchored;
        for (const json& e : edges)
            for (const char* end : {"from", "to"}) {
                if (!e.contains(end)) continue;
                const json& v = e[end];
                if (v.is_string()) anchored.insert(v.get<std::string>());
                else if (v.is_object() && v.contains("edge")) anchored.insert(v["edge"].get<std::string>());
            }
        for (std::size_t ei = 0; ei < edges.size(); ++ei)
            if (anchored.count(edges[ei].value("id", std::string())))
                for (Run& r : streets[ei].runs) r.decision = 1;
        // 4. write them: bridges as floors (held flat across the wet run, at the water plus
        //    clearance), cuts as the dry pieces that remain
        json kept = json::array();
        for (std::size_t ei = 0; ei < edges.size(); ++ei) {
            json& e = edges[ei];
            const Street& S = streets[ei];
            if (!S.river || S.runs.empty()) { kept.push_back(std::move(e)); continue; }
            const double L = S.st.back();
            json floors = e.value("floor", json::array());
            std::vector<std::pair<double, double>> cut;
            for (const Run& r : S.runs) {
                if (r.decision == 1) {
                    const Vec2 m = roads::lanes::pointAt(S.pts, S.st, 0.5 * (r.s0 + r.s1));
                    floors.push_back(json::array({std::round(m.x * 100) / 100, std::round(m.y * 100) / 100,
                                                  std::round((r.level + kClear) * 100) / 100, 0.5 * (r.s1 - r.s0) + 14.0}));
                    if (!r.atEnd) ++bridges;   // a paired bridge counts once (at its start side)
                } else {
                    cut.emplace_back(std::max(0.0, r.s0 - 4.0), std::min(L, r.s1 + 4.0));
                    ++cuts;
                }
            }
            if (cut.empty()) { e["floor"] = floors; kept.push_back(std::move(e)); continue; }
            std::vector<std::pair<double, double>> dry;
            double from = 0.0;
            for (const auto& c : cut) { if (c.first > from) dry.emplace_back(from, c.first); from = c.second; }
            if (from < L) dry.emplace_back(from, L);
            int piece = 0;
            for (const auto& dp : dry) {
                if (dp.second - dp.first < 25.0) continue;   // a stub on the bank: not a street
                std::vector<Vec2> sub{roads::lanes::pointAt(S.pts, S.st, dp.first)};
                for (std::size_t i = 0; i < S.pts.size(); ++i) if (S.st[i] > dp.first + 0.5 && S.st[i] < dp.second - 0.5) sub.push_back(S.pts[i]);
                sub.push_back(roads::lanes::pointAt(S.pts, S.st, dp.second));
                json ne = e;
                ne["id"] = e.value("id", std::string("e")) + "_r" + std::to_string(piece++);
                ne["path"]["points"] = pointsJson(sub);
                json f2 = json::array();
                for (const json& f : floors) {
                    const double sf = roads::lanes::project(S.pts, S.st, Vec2(f[0].get<double>(), f[1].get<double>())).station;
                    if (sf > dp.first && sf < dp.second) f2.push_back(f);
                }
                if (f2.empty()) ne.erase("floor"); else ne["floor"] = f2;
                kept.push_back(std::move(ne));
            }
        }
        edges = std::move(kept);
        std::printf("[plan] rivers: %zu in the world; %d bridges, %d streets cut back from the water\n",
                    hy->rivers().size(), bridges, cuts);
    }
    // the divided roads whose two carriageways both survived (a river can cut a road back)
    {
        std::set<std::string> ids;
        for (const json& e : edges) ids.insert(e.at("id").get<std::string>());
        json list = json::array();
        for (const std::array<std::string, 2>& p : divided)
            if (ids.count(p[0]) && ids.count(p[1])) list.push_back({p[0], p[1]});
        if (!list.empty()) scene["divided"] = list;
    }
    scene["edges"] = std::move(edges);
    // THE LAYOUT, from birth (road_layout.h, ADR-0417): the junctions where the roads this plan laid meet -- the ends it
    // made from one point, the ramps' ends where their anchors say -- and the streets between them, with ids. Nothing
    // above changes: the edges, classes and ramps are as they were, and the bake's key does not see the layout.
    // And THE STREETS' NAMES (ADR-0420): each run of streets that is one street carrying on gets one name from the street
    // name book, written into its streets; a level reads them from there.
    {
        const roads::lanes::RoadLabGraph g = roads::lanes::RoadLabGraph::fromJson(scene);
        roads::lanes::RoadLayout layout = roads::lanes::deriveLayout(g, roads::lanes::LayoutSource::Planner);
        roads::lanes::nameLayout(layout, g);
        roads::lanes::writeLayout(scene, layout);
    }
    // And, last, EVERY JUNCTION'S CONTROL (ADR-0422): the shared placement policy over the junctions just written.
    if (opt.controls) stateControls(scene, *opt.controls);
    return scene;
}

roads::lanes::ControlPlan stateControls(nlohmann::json& scene, const roads::lanes::ControlPolicy& policy) {
    const roads::lanes::ControlPlan plan =
        roads::lanes::planLayoutControls(roads::lanes::RoadLabGraph::fromJson(scene), roads::lanes::LayoutSource::Planner, policy);
    roads::lanes::writeControlPlan(scene, plan);
    return plan;
}

}  // namespace plan
}  // namespace engine
