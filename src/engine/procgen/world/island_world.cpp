#include "island_world.h"
#include "../city/polyline.h"   // lineCross
#include "../../../hash.h"   // hashPair
#include "../city/roads/lanes/road_graph_spec.h"   // the road class table (the ramp grade)
#include "../../../log.h"

#include "../noise.h"
#include "../terrain.h"
#include "../texture_field.h"   // chamferSweepGrid: depth into flat ground, distance from the sea
#include "../regrade.h"         // a place's ground levelled (ADR-0323)
#include "../city/terrain_route.h"
#include "../city/roads/lanes/interchange.h"
#include "../city/roads/lanes/vertical_profile.h"   // profileAlong: the deck as the builder will make it   // diamondRamps: the one way on and off a freeway
#include "../city/plan/land_shape.h"             // isoLines: contours, the coastline
#include "../city/plan/plan_scene.h"             // SceneOptions::solidBeforeStopLine: the lane rule ramps are laid by
#include "place_names.h"
#include "island_rail.h"    // the island loop's offset: where its line will run beside the freeway
#include "island_scene.h"   // the carriageways' offset off the freeway's line
#include "../../level_params.h"   // readTerrainParams: the island's terrain block, as a level reads it

#include <tinygltf/stb_image_write.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <set>
#include <fstream>
#include <sstream>
#include "../../../job_system.h"   // parallelRows: the shared pool (ADR-0288)
#include <tuple>

namespace engine {

using json = nlohmann::json;

namespace {
constexpr double kPi = 3.14159265358979;

double rnd(uint32_t seed, int k) {   // a deterministic [0, 1) per (seed, k)
    return (hashPair(seed, static_cast<uint32_t>(k)) >> 8) / 16777216.0;   // (hash.h)
}
Vec2 fromAxis(double u, double v, double a) { return Vec2(u * std::cos(a) - v * std::sin(a), u * std::sin(a) + v * std::cos(a)); }
double wrap360(double d) { d = std::fmod(d, 360.0); return d < 0 ? d + 360.0 : d; }
// the island's roads, by kind: a freeway's grade and curvature; a mountain road's switchbacks
TerrainRouteParams freewayRouteParams() {
    TerrainRouteParams fw;
    fw.cell = 30.0; fw.maxGrade = 0.05; fw.hardGrade = 0.30; fw.gradeWeight = 800.0; fw.turnWeight = 30.0; fw.maxTurnDeg = 25.0; fw.margin = 1400.0;
    return fw;
}
// A road that CROSSES ITSELF (Glenn: "a place where it crosses over itself and becomes a hot mess"): the
// router can wander out and come back through the same spot. Both ends of such a loop are one place (one
// height), so the loop is cut out at the crossing and the road runs straight on.
int cutLoops(std::vector<Vec2>& P) {
    int cut = 0;
    auto hit = [](const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& e, Vec2& x) {
        const Vec2 d1 = b - a, d2 = e - c;
        const double den = d1.x * d2.y - d1.y * d2.x;
        if (std::fabs(den) < 1e-12) return false;
        const double t = ((c.x - a.x) * d2.y - (c.y - a.y) * d2.x) / den, u = ((c.x - a.x) * d1.y - (c.y - a.y) * d1.x) / den;
        if (t < 0.0 || t > 1.0 || u < 0.0 || u > 1.0) return false;
        x = a + d1 * t;
        return true;
    };
    for (bool again = true; again && P.size() >= 4;) {
        again = false;
        for (std::size_t i = 0; i + 1 < P.size() && !again; ++i)
            for (std::size_t j = i + 2; j + 1 < P.size(); ++j) {
                Vec2 x;
                if (!hit(P[i], P[i + 1], P[j], P[j + 1], x)) continue;
                std::vector<Vec2> Q(P.begin(), P.begin() + static_cast<std::ptrdiff_t>(i + 1));
                Q.push_back(x);
                Q.insert(Q.end(), P.begin() + static_cast<std::ptrdiff_t>(j + 1), P.end());
                P.swap(Q);
                ++cut;
                again = true;
                break;
            }
    }
    return cut;
}

// A routed road FINISHED for its kind (terrain_route.h): tightened -- no spike, no detour a straight
// line could drive -- then its corners rounded to what its traffic takes, and measured again.
void finishRoad(IslandRoad& rd, const HeightField& ground, const std::function<bool(double, double)>& blocked) {
    if (rd.points.size() < 3) return;
    TightenParams tp;
    double radius = 15.0;
    if (rd.kind == "freeway") { tp.maxGrade = 0.05; tp.maxCutFill = 12.0; tp.maxStraight = 1500.0; radius = 150.0; }
    else if (rd.kind == "pass") { tp.maxGrade = 0.07; tp.maxCutFill = 8.0; tp.maxStraight = 600.0; radius = 30.0; }
    else { tp.maxGrade = 0.08; tp.maxCutFill = 6.0; tp.maxStraight = 400.0; radius = 15.0; }
    tp.blocked = blocked;
    std::vector<Vec2> fin = roundRoute(tightenRoute(ground, rd.points, tp), radius);
    cutLoops(fin);
    const TerrainRoute m = measureRoute(ground, fin);
    rd.points = m.points;
    rd.length = m.length;
    rd.climb = m.climb;
    rd.worstGrade = m.worstGrade;
}
TerrainRouteParams mountainRouteParams() {
    TerrainRouteParams mr;
    mr.cell = 12.0; mr.maxGrade = 0.08; mr.hardGrade = 0.12; mr.margin = 1500.0;   // switchbacks, not 45% ramps
    return mr;
}
}  // namespace

bool IslandWorld::water(double x, double z) const {
    return heightAt(x, z) < 0.8 || (hydro && hydro->inLake(x, z, 12.0));
}

double IslandWorld::heightAt(double x, double z) const {
    return bilinearGrid(n, n, (x + half) / cell, (z + half) / cell,
                        [&](int a, int b) { return static_cast<double>(height[static_cast<std::size_t>(b) * n + a]); });
}

double IslandWorld::smoothAt(double x, double z) const {
    if (heightSmooth.size() != height.size()) return heightAt(x, z);
    return bilinearGrid(n, n, (x + half) / cell, (z + half) / cell,
                        [&](int a, int b) { return static_cast<double>(heightSmooth[static_cast<std::size_t>(b) * n + a]); });
}

json islandTerrainBlock(uint32_t seed, double half) {
    auto r = [&](int k) { return rnd(seed, k); };
    const double angle = r(1) * 180.0, aspect = 1.35 + 0.3 * r(2);
    const double radius = std::min(5500.0 + 700.0 * r(3), half * 0.9 / (aspect * 1.15));
    const double a = angle * kPi / 180.0;
    // the peninsula: off one end of the island (sometimes) or off a side, a little askew
    const bool offEnd = r(4) < 0.5;
    const double penBearing = wrap360(angle + (offEnd ? (r(5) < 0.5 ? 0.0 : 180.0) : (r(5) < 0.5 ? 90.0 : -90.0)) + (r(6) - 0.5) * 50.0);
    // the cliff coast: a stretch well away from the peninsula
    const double cliffMid = wrap360(penBearing + 110.0 + r(7) * 140.0), cliffSpan = 40.0 + 30.0 * r(8);
    // the range: along the long axis, gently bent, reaching most of the way to either end
    const double L = radius * aspect * 1.25;
    json spine = json::array();
    for (int k = 0; k < 5; ++k) {
        const double t = -0.5 + k / 4.0;
        const double bend = (r(20 + k) - 0.5) * radius * 0.35;
        const Vec2 p = fromAxis(t * L, bend, a);
        spine.push_back({std::round(p.x), std::round(p.y)});
    }
    json block = {
        {"seed", 100 + seed % 1000},
        {"size", 2.0 * half}, {"resolution", 1000},
        {"heightScale", 6}, {"noiseScale", 0.0006}, {"octaves", 5}, {"warp", 0.35},
        {"mountainHeight", 240 + 120 * r(9)}, {"mountainScale", 0.0009}, {"mountainAlongRange", true}, {"mountainMaskScale", 0},
        {"rangeSpine", spine}, {"rangeWidth", radius * 0.55}, {"rangeHeight", 760 + 260 * r(10)}, {"rangeVariation", 0.65},
        {"snowLine", 1300}, {"rockLine", 520},
        {"seaLevel", 0.0},
        {"island", {{"radius", std::round(radius)}, {"aspect", aspect}, {"angle", angle},
                    {"coastNoise", 0.2 + 0.08 * r(11)}, {"coastScale", 0.0003 + 0.0001 * r(12)},
                    {"peninsula", {{"bearing", penBearing}, {"length", 3000 + 1500 * r(13)}, {"width", 800 + 400 * r(14)}}},
                    {"cliffs", {{"from", wrap360(cliffMid - cliffSpan * 0.5)}, {"to", wrap360(cliffMid + cliffSpan * 0.5)}, {"height", 70 + 60 * r(15)}}},
                    {"plainHeight", 12}, {"shelfDepth", 45},
                    // THE SEABED (ADR-0631): a real one past the coast -- a re-plan writes it, so the level keeps it
                    {"seabed", {{"barHeight", 2.0}, {"barWidth", 25.0}, {"reefCover", 0.12}, {"reefScale", 0.003}}}}},
        // THE WEATHERED GROUND (ADR-0126; island_8_nature's terrain block): Hawaii's look is its valleys -- deep,
        // branching, down from the ridge -- and a road over the range wants them (it climbs a valley to the
        // saddle, not across every ridge)
        {"erode", true},
        {"weather", {{"res", 8192}, {"grow", {{"res", 1024}, {"iterations", 250}, {"blur", 600}}},
                     {"water", {{"steps", 0}, {"breach", 0}, {"thermal", 0}}},
                     {"roughness", 0.6}, {"shapeKeep", 1.0}, {"shapeScale", 1500}, {"massifs", 0.6}, {"massifScale", 2500},
                     {"peaks", {{"height", 450}, {"spacing", 2200}, {"uplift", 1.0}}},
                     {"refine", {{"detail", 40}, {"roughness", 0.8}, {"wavelength", 8}, {"slopeDamp", 0.3}, {"incise", 0.012},
                                 {"iterations", 20}, {"stochasticFrom", 8192}}}}},
        {"rivers", {{"region", 2.0 * half}, {"cell", 20}, {"riverArea", 2.0e6}, {"widthMin", 8}, {"widthMax", 70}, {"widthK", 0.02},
                    // (widthVariation, ADR-0121, is not on yet: at 0.6 with gentler banks it re-cut Saltwood's
                    // interchange d0_0 and 94 more lanes lost cover -- the city has to follow the rivers first)
                    {"lakeMinArea", 80000}, {"bankSteep", 2.5}, {"incisionMin", 1.5}}},
    };
    return block;
}

void nameSites(IslandWorld& w) {
    std::set<std::string> used;
    const uint32_t worldSeed = static_cast<uint32_t>(w.terrain.value("seed", 0u));
    for (const IslandSite& s : w.sites) if (!s.name.empty()) used.insert(s.name);
    for (std::size_t k = 0; k < w.sites.size(); ++k) {
        IslandSite& s = w.sites[k];
        if (!s.name.empty()) continue;   // (a kept place keeps its name)
        PlaceTraits t;
        t.city = w.kinds.of(s.kind).naming == "city";
        t.coastal = s.coastal;
        t.mountain = w.kinds.of(s.kind).naming == "mountain";
        t.river = w.hydro && w.hydro->distanceToRiver(s.at.x, s.at.y, 2000.0) < std::max(200.0, s.radius * 0.8);
        s.name = placeName(placeNameBook(), t, worldSeed, static_cast<uint32_t>(k), used);
    }
}

namespace {
// THE MOUNTAIN ROADS' GROUND (w.heightSmooth): the height under a separable box blur, 3 cells (60 m) each way
void smoothIslandGround(IslandWorld& w) {
    const int N = w.n, r = 3;
    std::vector<float> t(w.height.size());
    w.heightSmooth.assign(w.height.size(), 0.0f);
    for (int j = 0; j < N; ++j)
        for (int i = 0; i < N; ++i) {
            double sum = 0; int c = 0;
            for (int k = std::max(0, i - r); k <= std::min(N - 1, i + r); ++k) { sum += w.height[static_cast<std::size_t>(j) * N + k]; ++c; }
            t[static_cast<std::size_t>(j) * N + i] = static_cast<float>(sum / c);
        }
    for (int j = 0; j < N; ++j)
        for (int i = 0; i < N; ++i) {
            double sum = 0; int c = 0;
            for (int k = std::max(0, j - r); k <= std::min(N - 1, j + r); ++k) { sum += t[static_cast<std::size_t>(k) * N + i]; ++c; }
            w.heightSmooth[static_cast<std::size_t>(j) * N + i] = static_cast<float>(sum / c);
        }
}
}  // namespace

IslandWorld planIsland(const json& blockIn, double half, double cell, const std::vector<IslandSite>& keep, const SettlementCatalog* kinds) {
    const auto t0 = std::chrono::steady_clock::now();
    IslandWorld w;
    if (kinds) w.kinds = *kinds;
    // a site's radius from how deep its flat ground runs, by its kind
    auto radiusOf = [&](const std::string& kind, double depth) {
        const SettlementKind& k = w.kinds.of(kind);
        return std::clamp(depth * k.radiusScale, k.radiusMin, k.radiusMax);
    };
    w.terrain = blockIn;
    w.half = half;
    w.cell = cell;
    json block = blockIn;
    if (!block.contains("seaLevel")) block["seaLevel"] = 0.0;
    TerrainParams tp = readTerrainParams(block);
    if (block.value("erode", false)) tp.erodedBase = erodedForTerrain(block);   // as the level loader does
    const Noise nz(block.value("seed", 0u));
    w.hydro = tp.hydro;
    const double axisA = tp.island.angleDeg * kPi / 180.0;
    w.axis = Vec2(std::cos(axisA), std::sin(axisA));
    const Vec2 C(tp.island.cx, tp.island.cz);

    // 1. THE GROUND, every `cell` metres (rivers carved), across threads
    const int n = static_cast<int>(std::lround(2.0 * half / cell)) + 1;
    w.n = n;
    w.height.assign(static_cast<std::size_t>(n) * n, 0.0f);
    parallelRows(n, [&](int j) {
        for (int i = 0; i < n; ++i)
            w.height[static_cast<std::size_t>(j) * n + i] = static_cast<float>(terrainHeight(tp, nz, -half + i * cell, -half + j * cell));
    });
    auto H = [&](int i, int j) { return static_cast<double>(w.height[static_cast<std::size_t>(std::clamp(j, 0, n - 1)) * n + std::clamp(i, 0, n - 1)]); };
    auto P = [&](int i, int j) { return Vec2(-half + i * cell, -half + j * cell); };

    // 2. BUILDABLE: above the beach, gentler than 9 %, and dry
    w.buildable.assign(static_cast<std::size_t>(n) * n, 0);
    double landArea = 0.0, peak = -1e9;
    Vec2 peakAt;
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const double h = H(i, j);
            if (h > 0.0) landArea += cell * cell;
            if (h > peak) { peak = h; peakAt = P(i, j); }
            if (h < 1.5) continue;
            const double gx = (H(i + 1, j) - H(i - 1, j)) / (2 * cell), gz = (H(i, j + 1) - H(i, j - 1)) / (2 * cell);
            if (std::sqrt(gx * gx + gz * gz) > 0.09) continue;
            const Vec2 q = P(i, j);
            if (w.hydro && w.hydro->isWet(q.x, q.y, 12.0)) continue;
            w.buildable[static_cast<std::size_t>(j) * n + i] = 1;
        }
    // how deep into flat ground each cell is (m): a two-pass chamfer distance to the nearest unbuildable cell
    std::vector<float> dt(static_cast<std::size_t>(n) * n, 0.0f);
    {
        const float big = 1e9f, a1 = static_cast<float>(cell), a2 = static_cast<float>(cell * 1.41421356);
        for (std::size_t k = 0; k < dt.size(); ++k) dt[k] = w.buildable[k] ? big : 0.0f;
        chamferSweepGrid(dt, n, a1, a2);
    }
    auto D = [&](int i, int j) { return static_cast<double>(dt[static_cast<std::size_t>(j) * n + i]); };
    auto nearSea = [&](const Vec2& q, double within) {
        for (int k = 0; k < 16; ++k) {
            const double ang = 2 * kPi * k / 16;
            for (double rr = 200; rr <= within; rr += 200)
                if (w.heightAt(q.x + std::cos(ang) * rr, q.y + std::sin(ang) * rr) < 0.0) return true;
        }
        return false;
    };
    auto side = [&](const Vec2& q) { const Vec2 d = q - C; return w.axis.x * d.y - w.axis.y * d.x > 0 ? 1 : -1; };

    // 3. SITES. KEPT ones first, when asked for: each to the deepest flat ground within 900 m of where it was
    for (const IslandSite& k : keep) {
        double best = -1.0;
        int bi = -1, bj = -1;
        const int r = static_cast<int>(900.0 / cell);
        const int ci = static_cast<int>(std::lround((k.at.x + half) / cell)), cj = static_cast<int>(std::lround((k.at.y + half) / cell));
        for (int j = std::max(0, cj - r); j <= std::min(n - 1, cj + r); ++j)
            for (int i = std::max(0, ci - r); i <= std::min(n - 1, ci + r); ++i) {
                const double dd = std::hypot(static_cast<double>(i - ci), static_cast<double>(j - cj)) * cell;
                if (dd > 900.0) continue;
                const double score = D(i, j) - 0.05 * dd;   // (the deepest, a little nearer where it was)
                if (score > best) { best = score; bi = i; bj = j; }
            }
        IslandSite s;
        s.kind = k.kind;
        s.name = k.name;
        if (bi < 0) { bi = std::clamp(ci, 0, n - 1); bj = std::clamp(cj, 0, n - 1); }
        s.at = P(bi, bj);
        const double d = D(bi, bj);
        s.radius = radiusOf(s.kind, d);
        s.elevation = H(bi, bj);
        s.coastal = nearSea(s.at, w.kinds.of(s.kind).coastReach);
        w.sites.push_back(s);
    }
    // ...or found: a city on each side of the range, the deepest flat ground, preferring the lowlands
    for (int s : {1, -1}) {
        if (!keep.empty()) break;
        double best = -1.0;
        int bi = -1, bj = -1;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const double d = D(i, j);
                if (d < 150.0 || side(P(i, j)) != s) continue;
                const double score = d * (H(i, j) < 120.0 ? 1.0 : 0.5);
                if (score > best) { best = score; bi = i; bj = j; }
            }
        if (bi < 0) continue;
        IslandSite c;
        c.kind = "city";
        c.at = P(bi, bj);
        c.radius = radiusOf(c.kind, D(bi, bj));
        c.elevation = H(bi, bj);
        c.coastal = nearSea(c.at, w.kinds.of(c.kind).coastReach);
        w.sites.push_back(c);
    }
    // towns: other deep flat ground, spread out; then the highest good ground, the mountain town
    auto clearOf = [&](const Vec2& q, double gap) {
        for (const IslandSite& s : w.sites)
            if ((s.at - q).length() < gap + s.radius) return false;
        return true;
    };
    for (int round = 0; round < (keep.empty() ? 6 : 0); ++round) {
        double best = -1.0;
        int bi = -1, bj = -1;
        for (int j = 0; j < n; j += 2)
            for (int i = 0; i < n; i += 2) {
                const double d = D(i, j);
                if (d < 140.0 || H(i, j) > 250.0 || !clearOf(P(i, j), 2200.0)) continue;
                if (d > best) { best = d; bi = i; bj = j; }
            }
        if (bi < 0) break;
        IslandSite t;
        t.kind = "town";
        t.at = P(bi, bj);
        t.radius = radiusOf(t.kind, D(bi, bj));
        t.elevation = H(bi, bj);
        t.coastal = nearSea(t.at, w.kinds.of(t.kind).coastReach);
        w.sites.push_back(t);
    }
    if (keep.empty()) {
        double best = -1.0;
        int bi = -1, bj = -1;
        for (int j = 0; j < n; j += 2)
            for (int i = 0; i < n; i += 2) {
                const double d = D(i, j), h = H(i, j);
                if (d < 70.0 || h < 120.0 || !clearOf(P(i, j), 1500.0)) continue;
                const double score = h + 0.5 * d;
                if (score > best) { best = score; bi = i; bj = j; }
            }
        if (bi >= 0) {
            IslandSite m;
            m.kind = "mountain town";
            m.at = P(bi, bj);
            m.radius = radiusOf(m.kind, D(bi, bj));
            m.elevation = H(bi, bj);
            w.sites.push_back(m);
        }
    }
    // each site's flat area: its patch of buildable ground (flood fill from it, capped)
    for (IslandSite& s : w.sites) {
        const int si = std::clamp(static_cast<int>(std::lround((s.at.x + half) / cell)), 0, n - 1);
        const int sj = std::clamp(static_cast<int>(std::lround((s.at.y + half) / cell)), 0, n - 1);
        std::vector<char> seen(static_cast<std::size_t>(n) * n, 0);
        std::vector<int> stack{sj * n + si};
        seen[static_cast<std::size_t>(sj) * n + si] = 1;
        long cells = 0;
        while (!stack.empty() && cells < 400000) {
            const int c = stack.back();
            stack.pop_back();
            ++cells;
            const int i = c % n, j = c / n;
            const int di[4] = {1, -1, 0, 0}, dj[4] = {0, 0, 1, -1};
            for (int k = 0; k < 4; ++k) {
                const int a = i + di[k], b = j + dj[k];
                if (a < 0 || b < 0 || a >= n || b >= n) continue;
                const std::size_t nb = static_cast<std::size_t>(b) * n + a;
                if (seen[nb] || !w.buildable[nb]) continue;
                seen[nb] = 1;
                stack.push_back(static_cast<int>(nb));
            }
        }
        s.flatArea = cells * cell * cell;
    }

    smoothIslandGround(w);
    // 4. ROADS over the ground (terrain_route.h)
    const HeightField ground = [&w](double x, double z) { return w.heightAt(x, z); };
    const HeightField smoothGround = [&w](double x, double z) { return w.smoothAt(x, z); };
    auto route = [&](const std::string& kind, int a, int b, const Vec2& from, const Vec2& to, TerrainRouteParams rp) {
        rp.blocked = [&w](double x, double z) { return w.water(x, z); };   // never over the sea or a lake
        const HeightField& g = (kind == "pass" || kind == "mountain") ? smoothGround : ground;
        const TerrainRoute tr = routeOnTerrain(g, from, to, rp);
        IslandRoad rd;
        rd.kind = kind;
        rd.from = a;
        rd.to = b;
        rd.points = tr.points;
        rd.length = tr.length;
        rd.climb = tr.climb;
        rd.worstGrade = tr.worstGrade;
        if (kind != "pass") finishRoad(rd, g, rp.blocked);   // a pass is finished once its legs are one road
        w.roads.push_back(rd);
        return !tr.points.empty();
    };
    // the ring: every site whose kind it calls at (not the mountain town), in order round the island
    std::vector<int> ring;
    for (int k = 0; k < static_cast<int>(w.sites.size()); ++k)
        if (w.kinds.of(w.sites[static_cast<std::size_t>(k)].kind).onRing) ring.push_back(k);
    std::sort(ring.begin(), ring.end(), [&](int a, int b) {
        const Vec2 da = w.sites[static_cast<std::size_t>(a)].at - C, db = w.sites[static_cast<std::size_t>(b)].at - C;
        return std::atan2(da.y, da.x) < std::atan2(db.y, db.x);
    });
    const TerrainRouteParams fw = freewayRouteParams();
    for (std::size_t k = 0; k < ring.size() && ring.size() >= 2; ++k) {
        const int a = ring[k], b = ring[(k + 1) % ring.size()];
        if (ring.size() == 2 && k == 1) break;
        route("freeway", a, b, w.sites[static_cast<std::size_t>(a)].at, w.sites[static_cast<std::size_t>(b)].at, fw);
    }
    // the pass: the two places of a kind that ends it (the cities), over the range
    json saddleJson;
    {
        int c0 = -1, c1 = -1;
        for (int k = 0; k < static_cast<int>(w.sites.size()); ++k)
            if (w.kinds.of(w.sites[static_cast<std::size_t>(k)].kind).passEnd) (c0 < 0 ? c0 : c1) = k;
        if (c0 >= 0 && c1 >= 0) {
            // THE SADDLE: the lowest point along the middle of the range's spine -- the pass goes over it
            Vec2 saddle = (w.sites[static_cast<std::size_t>(c0)].at + w.sites[static_cast<std::size_t>(c1)].at) * 0.5;
            if (!tp.rangeSpine.empty()) {
                const std::size_t m = tp.rangeSpine.size();
                double low = 1e30;
                for (std::size_t k = m / 5; k < m - m / 5; ++k) {
                    const Vec2 q(tp.rangeSpine[k].x, tp.rangeSpine[k].z);
                    // the spine's lowest ground within 300 m across it (the saddle sits off the axis a little)
                    const Vec3 d3 = tp.rangeSpine[std::min(k + 1, m - 1)] - tp.rangeSpine[k > 0 ? k - 1 : 0];
                    Vec2 across(-d3.z, d3.x);
                    across = across.length() > 1e-9 ? across / across.length() : Vec2(1, 0);
                    for (double o = -300; o <= 300; o += 50) {
                        const Vec2 p2 = q + across * o;
                        if (w.water(p2.x, p2.y)) continue;   // a mountain lake fills the lowest saddle: go round it, not through
                        const double h = w.heightAt(p2.x, p2.y);
                        if (h < low) { low = h; saddle = p2; }
                    }
                }
            }
            TerrainRouteParams ps;
            // 12% at the very steepest, on a 12 m grid so switchbacks fit: the 60% the pass was first allowed
            // (a 24 m grid could find nothing gentler) built as 2 km of bridge 110 m up (ADR-0112)
            ps.cell = 12.0; ps.maxGrade = 0.07; ps.hardGrade = 0.15; ps.gradeWeight = 800.0; ps.turnWeight = 12.0; ps.margin = 4000.0;
            const std::size_t before = w.roads.size();
            route("pass", c0, c1, w.sites[static_cast<std::size_t>(c0)].at, saddle, ps);
            route("pass", c0, c1, saddle, w.sites[static_cast<std::size_t>(c1)].at, ps);
            // ONE road over the saddle, not two meeting at it: forced through the saddle point, the
            // legs met in a spike (up a spur and back); tightened as one, the spike is gone
            if (w.roads.size() == before + 2 && !w.roads[before].points.empty() && !w.roads[before + 1].points.empty()) {
                IslandRoad& one = w.roads[before];
                one.points.insert(one.points.end(), w.roads[before + 1].points.begin() + 1, w.roads[before + 1].points.end());
                w.roads.pop_back();
                finishRoad(one, smoothGround, [&w](double x, double z) { return w.water(x, z); });
            }
            saddleJson = {{"at", {std::round(saddle.x), std::round(saddle.y)}}, {"height", std::round(w.heightAt(saddle.x, saddle.y))}};
            (void)before;
        }
    }
    // the mountain road: from the nearest point on the freeway up to each place of a kind it climbs to
    for (int k = 0; k < static_cast<int>(w.sites.size()); ++k) {
        if (!w.kinds.of(w.sites[static_cast<std::size_t>(k)].kind).mountainRoad) continue;
        const Vec2 top = w.sites[static_cast<std::size_t>(k)].at;
        Vec2 foot = w.sites.empty() ? top : w.sites.front().at;
        double best = 1e30;
        for (const IslandRoad& rd : w.roads)
            for (const Vec2& q : rd.points)
                if (rd.kind == "freeway" && (q - top).length() < best) { best = (q - top).length(); foot = q; }
        route("mountain", -1, k, foot, top, mountainRouteParams());
    }

    nameSites(w);
    // 5. THE REPORT
    json sites = json::array(), roads = json::array();
    for (const IslandSite& s : w.sites)
        sites.push_back({{"name", s.name}, {"kind", s.kind}, {"at", {std::round(s.at.x), std::round(s.at.y)}}, {"radius", std::round(s.radius)},
                         {"elevation", std::round(s.elevation)}, {"flatKm2", std::round(s.flatArea / 1e4) / 100.0}, {"coastal", s.coastal}});
    double fwLen = 0.0;
    for (const IslandRoad& rd : w.roads) {
        if (rd.kind == "freeway") fwLen += rd.length;
        roads.push_back({{"kind", rd.kind}, {"from", rd.from}, {"to", rd.to}, {"lengthKm", std::round(rd.length / 10.0) / 100.0},
                         {"climb", std::round(rd.climb)}, {"worstGradePct", std::round(rd.worstGrade * 1000.0) / 10.0},
                         {"routed", !rd.points.empty()}});
    }
    if (w.hydro && std::getenv("RT_PLAN_WHY"))   // (where the lakes are: a camera pose, a trail's end)
        for (const Lake& lk : w.hydro->lakes())
            std::printf("[island] lake at (%.0f, %.0f), %.0f x %.0f m, level %.1f m\n", 0.5 * (lk.minX + lk.maxX), 0.5 * (lk.minZ + lk.maxZ),
                        lk.maxX - lk.minX, lk.maxZ - lk.minZ, lk.level);
    double riverKm = 0.0;
    if (w.hydro)
        for (const River& rv : w.hydro->rivers())
            for (std::size_t k = 0; k + 1 < rv.nodes.size(); ++k) riverKm += (rv.nodes[k + 1].p - rv.nodes[k].p).length() / 1000.0;
    w.report = {{"landKm2", std::round(landArea / 1e4) / 100.0},
                {"peak", {{"height", std::round(peak)}, {"at", {std::round(peakAt.x), std::round(peakAt.y)}}}},
                {"rivers", w.hydro ? w.hydro->rivers().size() : 0}, {"riverKm", std::round(riverKm * 10.0) / 10.0},
                {"lakes", w.hydro ? w.hydro->lakes().size() : 0},
                {"sites", sites}, {"roads", roads}, {"ringFreewayKm", std::round(fwLen / 100.0) / 10.0}, {"saddle", saddleJson},
                {"seconds", std::round(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() * 10.0) / 10.0}};
    return w;
}

json islandSiteBrief(const IslandWorld& w, int site) {
    const IslandSite& s = w.sites.at(static_cast<std::size_t>(site));
    const SettlementKind& k = w.kinds.of(s.kind);   // its brief's sizes (settlements.lua)
    // TOWARD THE SEA: the nearest sea sample; a site inland squares to the range's axis instead
    Vec2 toSea = w.axis;
    double best = 1e30;
    for (int j = 0; j < w.n; j += 2)
        for (int i = 0; i < w.n; i += 2) {
            if (w.height[static_cast<std::size_t>(j) * w.n + i] >= 0.0f) continue;
            const Vec2 q(-w.half + i * w.cell, -w.half + j * w.cell);
            const double d = (q - s.at).length();
            if (d < best) { best = d; toSea = q - s.at; }
        }
    if (best > 3.0 * std::max(600.0, s.radius)) toSea = w.axis;
    const double angle = std::atan2(toSea.y, toSea.x) * 180.0 / kPi;
    // what it grows to (land_shape.h): a city its flat ground's disc and a little more, a town its own;
    // the plan's square is room for that to run out along a valley or a strip of coast
    const double area = kPi * std::pow(s.radius * k.areaScale, 2.0);
    const double size = 2.0 * std::max(k.sizeMin, s.radius * 2.4);
    const double core = std::sqrt(area * 0.12 / kPi), mid = std::sqrt(area * 0.35 / kPi);
    const uint32_t seed = static_cast<uint32_t>(w.terrain.value("seed", 0u) * 7919u + static_cast<uint32_t>(site) * 104729u + 17u);
    const std::string name = k.briefPrefix + std::to_string(site);
    json world = {
        {"_comment", "An island site (island_world.h islandSiteBrief): the island's terrain block; the city grown over its land to its area and laid out by depth (land_shape.h)."},
        {"base", w.terrain},
        {"seaLevel", w.terrain.value("seaLevel", 0.0)},
        {"grid", size * 0.5 + 60.0},
        // a street may be as steep as a hill town's (15%); the growth prefers the flat ground anyway
        {"land", {{"minHeight", 3.0}, {"maxSlope", 0.15}, {"shape", true}, {"area", area}, {"spokeSpacing", k.spokeSpacing}}},
    };
    // A HILL TOWN (layout "terraces"): its streets along the shelves its regrade cut, inside its disc
    // (its banks are the regrade's, on purpose: steep is not "off the land" there, and it is not grown over its land)
    if (k.layout == "terraces") {
        world["terraces"] = {{"radius", s.radius}, {"step", k.regradeTerrace}};
        world["land"] = {{"minHeight", 3.0}, {"maxSlope", 1.0}};
    }
    // A STRIP town (a beach town): laid along its spine (city_plan.cpp world.strip), on its land's mask but not grown
    // over it; its square is room for the strip
    if (k.strip && s.spine.size() >= 2) {
        world["land"] = {{"minHeight", 0.5}, {"maxSlope", 0.15}};   // (its seafront runs low, by the sand: at 1.5 m the land cut it)
        json spine = json::array();
        for (const Vec2& q : s.spine) spine.push_back({q.x, q.y});
        world["strip"] = {{"spine", spine}, {"inland", {s.inland.x, s.inland.y}}, {"rows", s.rows > 0 ? s.rows : k.stripRows}, {"row", k.stripRow},
                          {"cross", k.stripCross}, {"sea", k.stripSea}, {"promenade", k.stripPromenade}};
        if (k.stripBoth) world["strip"]["both"] = true;   // (written only when set: a beach town's brief is as it was)
        if (k.stripMain != "arterial") world["strip"]["main"] = k.stripMain;
    }
    return {
        {"name", name},
        {"seed", seed},
        {"size", k.strip && s.spine.size() >= 2 ? 2.0 * std::max(k.sizeMin, k.stripLength * 0.5 + k.stripRow * (s.rows > 0 ? s.rows : k.stripRows) + 300.0) : size},
        {"center", {s.at.x, s.at.y}},
        {"relief", 3.0},   // the island is the relief; the brief's hills would only roughen it
        // a city's downtown blocks are big enough for towers with room round them; a town keeps its small walkable
        // grid (the kind's blocks: settlements.lua)
        {"core", {{"angle", angle}, {"arterialEvery", 3}, {"block", json::array({k.coreBlock[0], k.coreBlock[1]})}, {"radius", core}}},
        {"midtown", {{"block", json::array({k.midtownBlock[0], k.midtownBlock[1]})}, {"radius", mid}, {"warp", k.warp}}},
        {"outskirts", {{"curvature", 24.0}, {"margin", 120.0}, {"ringSpacing", k.ringSpacing}, {"spokes", k.spokes}, {"streetSpacing", 95.0}}},
        {"freeway", {{"radius", 0.0}, {"radials", 0}, {"wobble", 0.0}}},   // no ring: the island's freeway serves it
        {"roads", {{"arterial", 22.0}, {"collector", 16.0}, {"freeway", 30.0}, {"local", 12.0}, {"sidewalk", 5.0}}},
        {"world", world},
    };
}

void joinFreewayToRing(IslandWorld& w, int site, const std::vector<Vec2>& ring, bool closed) {
    if (ring.size() < 2) return;
    // the ring's nearest point to q, along its segments
    auto nearest = [&](const Vec2& q) {
        Vec2 best = ring.front();
        double bd = 1e30;
        const std::size_t n = ring.size(), segs = closed ? n : n - 1;
        for (std::size_t i = 0; i < segs; ++i) {
            const Vec2 a = ring[i], ab = ring[(i + 1) % n] - a;
            const double L2 = ab.x * ab.x + ab.y * ab.y;
            const double t = L2 > 1e-12 ? std::clamp(((q - a).x * ab.x + (q - a).y * ab.y) / L2, 0.0, 1.0) : 0.0;
            const Vec2 f = a + ab * t;
            if ((q - f).length() < bd) { bd = (q - f).length(); best = f; }
        }
        return best;
    };
    for (IslandRoad& rd : w.roads) {
        if (rd.points.size() < 2 || (rd.from != site && rd.to != site)) continue;
        const bool atStart = rd.from == site;
        std::vector<Vec2> pts = rd.points;
        if (atStart) std::reverse(pts.begin(), pts.end());   // now it runs toward the site
        // walk in until it comes within 60 m of the ring (its corridor), densified so it stops there
        std::vector<Vec2> kept{pts.front()};
        bool met = false;
        for (std::size_t i = 0; i + 1 < pts.size() && !met; ++i) {
            const int m = std::max(1, static_cast<int>(std::ceil((pts[i + 1] - pts[i]).length() / 20.0)));
            for (int k = 1; k <= m; ++k) {
                const Vec2 q = pts[i] + (pts[i + 1] - pts[i]) * (static_cast<double>(k) / m);
                if ((q - nearest(q)).length() < 60.0) { met = true; break; }
                kept.push_back(q);
            }
        }
        if (!met || kept.size() < 2) continue;
        kept.push_back(nearest(kept.back()));
        if (atStart) std::reverse(kept.begin(), kept.end());
        rd.points = kept;
    }
}

namespace {
// A PASS CUT WHERE IT FIRST MEETS THE FREEWAY each way, walked out from its point `from` gives (its saddle; asked again
// after the first end is cut): beyond, the freeway already goes there. A cut end's place is let go (-1):
// joinPassToTowns runs it on into the town's streets.
void cutAtFreeway(const IslandWorld& w, IslandRoad& rd, const std::function<std::size_t(const std::vector<Vec2>&)>& from) {
    std::vector<Vec2>& P = rd.points;
    if (P.size() < 2) return;
    for (int side = 0; side < 2; ++side) {
        const std::size_t mid = std::min(from(P), P.size() - 1);
        std::size_t cut = side ? P.size() : 0;
        Vec2 onto;
        for (std::size_t k = mid; side ? k < P.size() : k + 1 > 0; side ? ++k : --k) {
            double best = 1e30;
            for (const IslandRoad& f : w.roads)
                if (f.kind == "freeway")
                    for (std::size_t q = 0; q + 1 < f.points.size(); ++q) {
                        const Vec2 a = f.points[q], ab = f.points[q + 1] - a;
                        const double L2 = ab.x * ab.x + ab.y * ab.y;
                        const double t = L2 > 1e-12 ? std::clamp(((P[k] - a).x * ab.x + (P[k] - a).y * ab.y) / L2, 0.0, 1.0) : 0.0;
                        const Vec2 fp = a + ab * t;
                        if ((P[k] - fp).length() < best) { best = (P[k] - fp).length(); onto = fp; }
                    }
            if (best < 60.0) { cut = k; break; }
            if (!side && k == 0) break;
        }
        if (side ? cut < P.size() : cut > 0) {
            if (side) { P.resize(cut + 1); P.back() = onto; }
            else { P.erase(P.begin(), P.begin() + static_cast<std::ptrdiff_t>(cut)); P.front() = onto; }
            if (side) rd.to = -1; else rd.from = -1;   // cut at the freeway: joinPassToTowns takes it on
        }
    }
    const TerrainRoute m = measureRoute([&w](double x, double z) { return w.smoothAt(x, z); }, P);
    rd.length = m.length; rd.climb = m.climb; rd.worstGrade = m.worstGrade;
}
}  // namespace

void routeFreewayRoundCities(IslandWorld& w, const std::vector<std::pair<int, std::vector<std::vector<Vec2>>>>& cityLimits) {
    const int n = w.n;
    const std::size_t N = static_cast<std::size_t>(n) * n;
    auto cellOf = [&](const Vec2& p, int& i, int& j) {
        i = static_cast<int>(std::lround((p.x + w.half) / w.cell));
        j = static_cast<int>(std::lround((p.y + w.half) / w.cell));
        return i >= 0 && j >= 0 && i < n && j < n;
    };
    // each city's inside, rasterized (even-odd, row by row), and the no-go mask: every inside grown 40 m
    std::vector<int> owner(N, -1);
    for (const auto& [site, loops] : cityLimits) w.sites[static_cast<std::size_t>(site)].limits = loops;
    for (const auto& [site, loops] : cityLimits)
        for (int j = 0; j < n; ++j) {
            const double z = -w.half + j * w.cell;
            std::vector<double> xs;
            for (const std::vector<Vec2>& L : loops)
                for (std::size_t k = 0; k < L.size(); ++k) {
                    const Vec2 a = L[k], b = L[(k + 1) % L.size()];
                    if ((a.y > z) != (b.y > z)) xs.push_back(a.x + (z - a.y) / (b.y - a.y) * (b.x - a.x));
                }
            std::sort(xs.begin(), xs.end());
            for (std::size_t k = 0; k + 1 < xs.size(); k += 2)
                for (int i = std::max(0, static_cast<int>(std::ceil((xs[k] + w.half) / w.cell)));
                     i < n && -w.half + i * w.cell <= xs[k + 1]; ++i)
                    owner[static_cast<std::size_t>(j) * n + i] = site;
        }
    std::vector<char> nogo(N, 0);
    const int grow = static_cast<int>(std::ceil(40.0 / w.cell));
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            if (owner[static_cast<std::size_t>(j) * n + i] < 0) continue;
            for (int dj = -grow; dj <= grow; ++dj)
                for (int di = -grow; di <= grow; ++di) {
                    const int u = i + di, v = j + dj;
                    if (u >= 0 && v >= 0 && u < n && v < n) nogo[static_cast<std::size_t>(v) * n + u] = 1;
                }
        }
    auto blocked = [&](double x, double z) {
        int i, j;
        if (!cellOf(Vec2(x, z), i, j)) return true;
        return nogo[static_cast<std::size_t>(j) * n + i] || w.water(x, z);
    };
    // each city's WAYPOINT: the point of its limits nearest the range's axis, stepped out toward it
    const json& il = w.terrain.value("island", json::object());
    const Vec2 C(il.value("cx", 0.0), il.value("cz", 0.0));
    const Vec2 ax = w.axis;
    std::vector<Vec2> via(w.sites.size());
    for (std::size_t k = 0; k < w.sites.size(); ++k) via[k] = w.sites[k].at;
    for (const auto& [site, loops] : cityLimits) {
        double best = 1e30;
        Vec2 pick = w.sites[static_cast<std::size_t>(site)].at;
        for (const std::vector<Vec2>& L : loops)
            for (const Vec2& q : L) {
                const Vec2 d = q - C;
                const double off = std::fabs(d.x * ax.y - d.y * ax.x);   // distance from the axis line
                if (off < best) { best = off; pick = q; }
            }
        const Vec2 d = pick - C;
        const Vec2 foot = C + ax * (d.x * ax.x + d.y * ax.y);
        Vec2 in = foot - pick;
        in = in.length() > 1e-9 ? in * (1.0 / in.length()) : Vec2(0, 0);
        Vec2 q = pick;
        for (double t = 80.0; t <= 600.0 && blocked(q.x, q.y); t += 40.0) q = pick + in * t;
        // still in the water or the city's margin (a town on a point, a lake behind it): the nearest open
        // ground in rings round the pick -- an end in the water left the whole leg unrouted
        for (double r = 60.0; r <= 1500.0 && blocked(q.x, q.y); r += 40.0)
            for (int a = 0; a < 32; ++a) {
                const double ang = a * 3.14159265358979 / 16.0;
                const Vec2 c = pick + Vec2(std::cos(ang), std::sin(ang)) * r;
                if (!blocked(c.x, c.y)) { q = c; break; }
            }
        via[static_cast<std::size_t>(site)] = q;
    }
    // the freeway routes on the SMOOTHED ground (as the mountain roads do): it bridges and cuts the small
    // gullies the weathered foothills are full of, which at 30 m cells read as 30 %+ grades and walled
    // the north coast's leg in (ADR-0132)
    const HeightField ground = [&w](double x, double z) { return w.smoothAt(x, z); };
    auto reroute = [&](IslandRoad& rd, const Vec2& from, const Vec2& to, TerrainRouteParams rp) {
        rp.blocked = blocked;
        const TerrainRoute tr = routeOnTerrain(ground, from, to, rp);
        if (tr.points.empty()) return false;
        rd.points = tr.points;
        finishRoad(rd, ground, blocked);
        return true;
    };
    double fwLen = 0.0;
    int unrouted = 0;
    for (IslandRoad& rd : w.roads) {
        if (rd.kind != "freeway" || rd.from < 0 || rd.to < 0) continue;
        // the search box widened step by step: the way round a town on a point can run well outside the
        // two ends' bounds (the north coast's leg needed ~4 km)
        bool ok = false;
        for (double margin : {1400.0, 2800.0, 4500.0}) {
            TerrainRouteParams rp = freewayRouteParams();
            rp.margin = margin;
            if ((ok = reroute(rd, via[static_cast<std::size_t>(rd.from)], via[static_cast<std::size_t>(rd.to)], rp))) break;
        }
        if (!ok) {
            ++unrouted;
            const Vec2 a = via[static_cast<std::size_t>(rd.from)], b = via[static_cast<std::size_t>(rd.to)];
            LOG_WARN << "[island] freeway " << w.sites[static_cast<std::size_t>(rd.from)].name << " -> " << w.sites[static_cast<std::size_t>(rd.to)].name
                     << " unrouted (" << a.x << ", " << a.y << " -> " << b.x << ", " << b.y << ")";
        }
        fwLen += rd.length;
    }
    // the other roads stop at the limits they reach (their own end's city)
    auto trimAt = [&](IslandRoad& rd, int site, bool atEnd) {
        // walked from the road's other end toward this one; it ends where it first enters the city
        std::vector<Vec2>& P = rd.points;
        if (!atEnd) std::reverse(P.begin(), P.end());
        std::size_t keep = 0;
        while (keep < P.size()) {
            int i, j;
            if (cellOf(P[keep], i, j) && owner[static_cast<std::size_t>(j) * n + i] == site) break;
            ++keep;
        }
        if (keep >= 2 && keep < P.size()) P.resize(keep);
        if (!atEnd) std::reverse(P.begin(), P.end());
    };
    for (IslandRoad& rd : w.roads) {
        if (rd.kind == "freeway" || rd.points.size() < 2) continue;
        if (rd.kind == "mountain" && rd.to >= 0) {
            // from the freeway where it now runs
            const Vec2 top = w.sites[static_cast<std::size_t>(rd.to)].at;
            Vec2 foot = rd.points.front();
            double best = 1e30;
            for (const IslandRoad& f : w.roads)
                if (f.kind == "freeway") for (const Vec2& q : f.points) if ((q - top).length() < best) { best = (q - top).length(); foot = q; }
            TerrainRouteParams mr = mountainRouteParams();
            const HeightField smooth = [&w](double x, double z) { return w.smoothAt(x, z); };
            const TerrainRoute tr = routeOnTerrain(smooth, foot, top, [&] { mr.blocked = [&w](double x, double z) { return w.water(x, z); }; return mr; }());
            if (!tr.points.empty()) { rd.points = tr.points; finishRoad(rd, smooth, blocked); }
        }
        // a PASS is cut where it first meets the freeway on each side (beyond, the freeway already goes
        // there). It used to END on the freeway: where the freeway ran on a viaduct no interchange fit, the
        // grade separation lifted the pass clear and it stopped in the air (Glenn: "the mountain road in the
        // air and doesn't connect to anything"). Its cut ends now run on into the nearest town's streets
        // (joinPassToTowns), crossing the freeway on a bridge where they must.
        if (rd.kind == "pass") cutLoops(rd.points);
        if (rd.kind == "pass") cutAtFreeway(w, rd, [](const std::vector<Vec2>& P) { return P.size() / 2; });   // walked from the saddle (the middle)
        if (rd.from >= 0) trimAt(rd, rd.from, false);
        if (rd.to >= 0) trimAt(rd, rd.to, true);
    }
    w.report["ringFreewayKm"] = std::round(fwLen / 100.0) / 10.0;
    w.report["freewayRoundCities"] = {{"cities", cityLimits.size()}, {"unrouted", unrouted}};
}

void linkCityToFreeway(IslandWorld& w, int site, const std::vector<Vec2>& arterialNodes, int maxLinks, double spacing, double maxLength,
                       const std::vector<std::string>& streets, double maxGrade, const std::vector<std::pair<Vec2, Vec2>>& cityStreets) {
    // every candidate's nearest freeway point
    struct C { Vec2 at, onto; double d; std::string street; };
    // A link is a straight road up to the freeway, and the builder grades it at its class's limit: ground that
    // climbs steeper than that for longer than the profile can smooth (150 m) it can only cut, and the cut
    // carries on under the freeway to where the diamond's ramps land -- Weyby's link on the rocky island climbed
    // 11.7 % over its last 330 m, came out 16 m into the hill, and its ramps 16.7 % (ADR-0214).
    auto tooSteep = [&](const C& c) {
        if (maxGrade <= 0.0) return false;
        std::vector<Vec2> line;
        const int n = std::max(2, static_cast<int>(c.d / 10.0) + 1);
        for (int i = 0; i <= n; ++i) line.push_back(c.at + (c.onto - c.at) * (static_cast<double>(i) / n));
        const double g = measureRoute([&w](double x, double z) { return w.heightAt(x, z); }, line, std::min(150.0, 0.9 * c.d)).worstGrade;   // (a short link: over most of its length)
        if (std::getenv("RT_PLAN_WHY"))
            std::fprintf(stderr, "[link] %s from (%.0f, %.0f) %.0f m: sustained grade %.1f%%%s\n", w.sites[static_cast<std::size_t>(site)].name.c_str(),
                         c.at.x, c.at.y, c.d, 100.0 * g, g > maxGrade ? " -- too steep" : "");
        return g > maxGrade;
    };
    // and it keeps clear of the city's streets it runs near-parallel to: Saltwood's link on the rocky island left
    // its arterial 14 deg off it, and started from the next node over it still ran 5 m beside it -- the two lay on
    // top of each other for 100 m and the builder read that as an overpass 2.7 m clear (ADR-0214). Past its first
    // 20 m (the junction mouth) the link stays 15 m from any street within 30 deg of it.
    auto alongStreet = [&](const C& c) {
        const Vec2 d = c.onto - c.at;
        const double L = d.length();
        if (L < 20.0) return false;
        const Vec2 u = d * (1.0 / L);
        for (const auto& sg : cityStreets) {
            const Vec2 e = sg.second - sg.first;
            const double el = e.length();
            if (el < 1e-6 || std::fabs(u.x * e.x + u.y * e.y) / el < std::cos(30.0 * kPi / 180.0)) continue;
            for (double t = 20.0; t <= L; t += 5.0) {
                const Vec2 q = c.at + u * t;
                const double k = std::clamp(((q - sg.first).x * e.x + (q - sg.first).y * e.y) / (el * el), 0.0, 1.0);
                if ((q - (sg.first + e * k)).length() >= 15.0) continue;
                if (std::getenv("RT_PLAN_WHY"))
                    std::fprintf(stderr, "[link] %s from (%.0f, %.0f): runs along a street at %.0f m\n", w.sites[static_cast<std::size_t>(site)].name.c_str(), c.at.x, c.at.y, t);
                return true;
            }
        }
        return false;
    };
    std::vector<C> cs;
    for (std::size_t i = 0; i < arterialNodes.size(); ++i) {
        const Vec2 p = arterialNodes[i];
        C c{p, p, 1e30, i < streets.size() ? streets[i] : std::string()};
        for (const IslandRoad& f : w.roads)
            if (f.kind == "freeway")
                for (std::size_t q = 0; q + 1 < f.points.size(); ++q) {
                    const Vec2 a = f.points[q], ab = f.points[q + 1] - a;
                    const double L2 = ab.x * ab.x + ab.y * ab.y;
                    const double t = L2 > 1e-12 ? std::clamp(((p - a).x * ab.x + (p - a).y * ab.y) / L2, 0.0, 1.0) : 0.0;
                    const Vec2 fp = a + ab * t;
                    if ((p - fp).length() < c.d) { c.d = (p - fp).length(); c.onto = fp; }
                }
        if (c.d <= maxLength) cs.push_back(c);
    }
    std::sort(cs.begin(), cs.end(), [](const C& a, const C& b) { return a.d < b.d; });
    std::vector<Vec2> chosen;
    for (const C& c : cs) {
        if (static_cast<int>(chosen.size()) >= maxLinks) break;
        bool near = false;
        for (const Vec2& q : chosen) if ((q - c.onto).length() < spacing) near = true;
        if (near || alongStreet(c) || tooSteep(c)) continue;
        chosen.push_back(c.onto);
        IslandRoad rd;
        rd.kind = "link";
        rd.from = site;
        rd.points = {c.at, c.onto};
        rd.length = c.d;
        rd.street = c.street;
        w.roads.push_back(rd);
    }
}

void islandInterchanges(IslandWorld& w, const std::vector<std::pair<Vec2, Vec2>>& cityStreets) {
    // the freeway's nearest point to p (and which leg, and the direction along it there)
    auto nearestFreeway = [&](const Vec2& p, Vec2& onto, Vec2& along) {
        double best = 1e30;
        for (const IslandRoad& f : w.roads)
            if (f.kind == "freeway")
                for (std::size_t q = 0; q + 1 < f.points.size(); ++q) {
                    const Vec2 a = f.points[q], ab = f.points[q + 1] - a;
                    const double L2 = ab.x * ab.x + ab.y * ab.y;
                    const double t = L2 > 1e-12 ? std::clamp(((p - a).x * ab.x + (p - a).y * ab.y) / L2, 0.0, 1.0) : 0.0;
                    const Vec2 fp = a + ab * t;
                    if ((p - fp).length() < best) { best = (p - fp).length(); onto = fp; along = ab * (1.0 / std::sqrt(std::max(L2, 1e-12))); }
                }
        return best;
    };
    // 1. EVERY ROAD THAT MEETS THE FREEWAY CROSSES IT: its end on the freeway carried on square across
    for (IslandRoad& rd : w.roads) {
        if (rd.kind == "freeway" || rd.points.size() < 2) continue;
        for (int end = 0; end < 2; ++end) {
            std::vector<Vec2>& P = rd.points;
            const Vec2 e = end ? P.back() : P.front(), prev = end ? P[P.size() - 2] : P[1];
            Vec2 onto, along;
            if (nearestFreeway(e, onto, along) > 5.0) continue;   // this end is not on the freeway
            Vec2 across(-along.y, along.x);
            if ((e - prev).x * across.x + (e - prev).y * across.y < 0) across = across * -1.0;   // on, the way it came
            // square across the freeway for the last 60 m before it, then on past it: into the city's
            // nearest arterial when one is there (a pass arriving at a town), else as far as the far
            // ramps need to land (90 m)
            std::vector<Vec2> tail;
            for (double t = 30.0; t <= 90.0; t += 30.0) {
                const Vec2 q = onto + across * t;
                if (w.heightAt(q.x, q.y) < 0.8) break;
                tail.push_back(q);
            }
            if (tail.empty()) continue;
            {
                // on into the place: to the FIRST street it meets beyond the far ramps (a T there), not on to
                // a junction further in -- that line crossed the streets between, which the builder read as
                // over- and underpasses (a 12 m mismatch in Saltwood, streets at 31%)
                double bestT = 500.0;
                Vec2 hit;
                const Vec2 from = tail.back();
                for (const auto& sg : cityStreets) {
                    const Vec2 a = sg.first, ab = sg.second - sg.first;
                    const Vec2 d = across * 500.0;
                    const double den = d.x * ab.y - d.y * ab.x;
                    if (std::fabs(den) < 1e-9) continue;
                    const Vec2 fa = a - from;
                    const double t = (fa.x * ab.y - fa.y * ab.x) / den, u = (fa.x * d.y - fa.y * d.x) / den;
                    if (t < 0 || t > 1 || u < 0 || u > 1) continue;
                    if (t * 500.0 < bestT) { bestT = t * 500.0; hit = from + d * t; }
                }
                if (bestT < 500.0) tail.push_back(hit);
            }
            const Vec2 lead = onto - across * 60.0;
            if (end) {
                while (P.size() > 1 && ((P.back() - onto).length() < 60.0)) P.pop_back();
                P.push_back(lead); P.push_back(onto);
                P.insert(P.end(), tail.begin(), tail.end());
            } else {
                while (P.size() > 1 && ((P.front() - onto).length() < 60.0)) P.erase(P.begin());
                std::vector<Vec2> head(tail.rbegin(), tail.rend());
                head.push_back(onto); head.push_back(lead);
                P.insert(P.begin(), head.begin(), head.end());
            }
        }
    }
    // ...and rounded again, so the turn onto the square crossing is a curve, not a kink; the crossing
    // itself stays square (the rounding is short against its 150 m straight)
    for (IslandRoad& rd : w.roads)
        if (rd.kind != "freeway" && rd.points.size() >= 3) rd.points = roundRoute(rd.points, rd.kind == "pass" ? 30.0 : 15.0);
    // 2. THE DIAMONDS
    std::vector<roads::lanes::RampStreet> streets;
    for (std::size_t k = 0; k < w.roads.size(); ++k)
        if (w.roads[k].kind != "freeway" && w.roads[k].points.size() >= 2) streets.push_back({w.roads[k].kind + std::to_string(k), w.roads[k].points, false, islandRoadClass(w.roads[k])});
    const HeightField ground = [&w](double x, double z) { return w.heightAt(x, z); };
    w.ramps.clear();
    w.rampEdges.clear();
    w.interchanges.clear();
    int built = 0, candidates = 0, oblique = 0, spacing = 0, terminal = 0, room = 0, conflict = 0;
    // the freeway as ONE route: its legs end to end round the island (each leg's end is the next one's
    // start, a city's waypoint -- right where that city's links reach it, so a seam there cost every
    // diamond), opened at the point farthest from any crossing
    std::vector<Vec2> ring;
    for (const IslandRoad& f : w.roads) {
        if (f.kind != "freeway" || f.points.size() < 2) continue;
        std::vector<Vec2> leg = f.points;
        if (!ring.empty() && (leg.back() - ring.back()).length() < (leg.front() - ring.back()).length()) std::reverse(leg.begin(), leg.end());
        for (const Vec2& q : leg) if (ring.empty() || (q - ring.back()).length() > 1.0) ring.push_back(q);
    }
    std::vector<Vec2> dense;
    for (std::size_t q = 0; q + 1 < ring.size(); ++q) {
        const Vec2 a2 = ring[q], b2 = ring[q + 1];
        const int m = std::max(1, static_cast<int>(std::ceil((b2 - a2).length() / 20.0)));
        for (int j = 0; j < m; ++j) dense.push_back(a2 + (b2 - a2) * (static_cast<double>(j) / m));
    }
    // NO HAIRPINS (#89, Glenn: "the freeway has a hairpin turn near one of the towns"): each leg is routed
    // on its own and they meet at a city's waypoint with no turn limit there -- one arrived heading south-east
    // and left heading north, a 26 m radius. Wherever the ring turns tighter than a freeway can, cut across
    // the V with a chord, the shortest that stays off the water and out of every city's limits, then round
    // the whole ring.
    {
        auto inLimits = [&w](const Vec2& p) {
            for (const IslandSite& site : w.sites)
                for (const std::vector<Vec2>& L : site.limits) {
                    bool in = false;
                    for (std::size_t i = 0, j = L.size() - 1; i < L.size(); j = i++)
                        if (((L[i].y > p.y) != (L[j].y > p.y)) && p.x < (L[j].x - L[i].x) * (p.y - L[i].y) / (L[j].y - L[i].y) + L[i].x) in = !in;
                    if (in) return true;
                }
            return false;
        };
        auto chordClear = [&](const Vec2& a0, const Vec2& b0) {
            const int m = std::max(1, static_cast<int>(std::ceil((b0 - a0).length() / 15.0)));
            for (int j = 0; j <= m; ++j) {
                const Vec2 p = a0 + (b0 - a0) * (static_cast<double>(j) / m);
                if (w.water(p.x, p.y) || inLimits(p)) return false;
            }
            return true;
        };
        auto radiusAt = [&](const std::vector<Vec2>& R, std::size_t q) {
            const std::size_t h = 5;
            if (q < h || q + h >= R.size()) return 1e9;
            const Vec2 a0 = R[q] - R[q - h], a1 = R[q + h] - R[q];
            const double la = a0.length(), lb = a1.length();
            if (la < 1e-6 || lb < 1e-6) return 1e9;
            const double turn = std::acos(std::clamp((a0.x * a1.x + a0.y * a1.y) / (la * lb), -1.0, 1.0));
            return turn > 1e-6 ? (la + lb) / turn : 1e9;
        };
        constexpr double kMinRadius = 300.0;
        std::vector<char> hopeless(dense.size(), 0);
        int cuts = 0;
        for (int iter = 0; iter < 60; ++iter) {
            std::size_t worst = 0;
            double wr = kMinRadius;
            for (std::size_t q = 0; q < dense.size(); ++q)
                if (!hopeless[q] && radiusAt(dense, q) < wr) { wr = radiusAt(dense, q); worst = q; }
            if (wr >= kMinRadius) break;
            bool done = false;
            for (std::size_t half = 8; half <= 75 && !done; half += 3) {   // 160 m .. 1.5 km each side
                if (worst < half || worst + half >= dense.size()) break;
                const Vec2 a0 = dense[worst - half], b0 = dense[worst + half];
                if (!chordClear(a0, b0)) continue;
                std::vector<Vec2> out(dense.begin(), dense.begin() + static_cast<std::ptrdiff_t>(worst - half + 1));
                const int m = std::max(1, static_cast<int>(std::ceil((b0 - a0).length() / 20.0)));
                for (int j = 1; j < m; ++j) out.push_back(a0 + (b0 - a0) * (static_cast<double>(j) / m));
                out.insert(out.end(), dense.begin() + static_cast<std::ptrdiff_t>(worst + half), dense.end());
                // round the chord's ends into the road: a local moving average over the stretch around the cut
                // only (the rest of the ring is left exactly as routed), kept if it stays off water and cities
                const std::size_t lo = worst > half + 30 ? worst - half - 30 : 1;
                const std::size_t hi = std::min(out.size() - 1, worst + 30 + static_cast<std::size_t>(m));
                std::vector<Vec2> rounded = out;
                for (int pass = 0; pass < 4; ++pass) {
                    std::vector<Vec2> prev = rounded;
                    for (std::size_t q = lo; q < hi; ++q) {
                        Vec2 acc(0, 0);
                        int cnt = 0;
                        for (int d = -6; d <= 6; ++d) {
                            const long long i2 = static_cast<long long>(q) + d;
                            if (i2 < 0 || i2 >= static_cast<long long>(prev.size())) continue;
                            acc = acc + prev[static_cast<std::size_t>(i2)];
                            ++cnt;
                        }
                        rounded[q] = acc * (1.0 / cnt);
                    }
                }
                bool ok = true;
                for (std::size_t q = lo; q < hi; ++q)
                    if (w.water(rounded[q].x, rounded[q].y) || inLimits(rounded[q])) { ok = false; break; }
                dense = ok ? rounded : out;
                hopeless.assign(dense.size(), 0);
                ++cuts;
                done = true;
            }
            if (!done) hopeless[worst] = 1;
        }
        // KINKS: a chord whose rounding had to be refused (it would have run into water or a city) meets the road
        // with a corner -- 35 degrees in one 20 m step, which a 200 m radius census averages away (and the ramp
        // that merged along it inherited a 34 cm step). Relax every vertex turning more than 6 degrees toward its
        // neighbours' midpoint, a little at a time, wherever that stays off the water and out of the cities.
        auto vertexTurn = [&](std::size_t q) {
            const Vec2 a0 = dense[q] - dense[q - 1], a1 = dense[q + 1] - dense[q];
            const double la = a0.length(), lb = a1.length();
            if (la < 1e-6 || lb < 1e-6) return 0.0;
            return std::acos(std::clamp((a0.x * a1.x + a0.y * a1.y) / (la * lb), -1.0, 1.0));
        };
        const double kKink = 3.0 * 3.14159265358979 / 180.0;   // per 20 m step: a ~380 m radius, the freeway minimum
        int relaxed = 0;
        for (int it = 0; it < 400; ++it) {
            bool moved = false;
            for (std::size_t q = 1; q + 1 < dense.size(); ++q) {
                if (vertexTurn(q) <= kKink) continue;
                const Vec2 to = (dense[q - 1] + dense[q + 1]) * 0.5;
                const Vec2 nq = dense[q] + (to - dense[q]) * 0.5;
                if (w.water(nq.x, nq.y) || inLimits(nq)) continue;
                dense[q] = nq;
                moved = true;
                ++relaxed;
            }
            if (!moved) break;
        }
        double tightest = 1e9, sharpest = 0.0;
        for (std::size_t q = 0; q < dense.size(); ++q) tightest = std::min(tightest, radiusAt(dense, q));
        for (std::size_t q = 1; q + 1 < dense.size(); ++q) sharpest = std::max(sharpest, vertexTurn(q));
        std::fprintf(stderr, "[freeway] hairpins cut: %d, kinks relaxed %d times; tightest turn now radius %.0f m, sharpest corner %.1f deg\n",
                     cuts, relaxed, tightest, sharpest * 180.0 / 3.14159265358979);
    }
    std::vector<std::vector<Vec2>> routes;
    if (dense.size() > 10 && (ring.front() - ring.back()).length() < 60.0) {
        // closed: open it where it is farthest from every crossing street
        std::size_t seam = 0;
        double far = -1;
        for (std::size_t q = 0; q < dense.size(); ++q) {
            double d = 1e30;
            for (const roads::lanes::RampStreet& st : streets) for (const Vec2& p : st.xy) d = std::min(d, (p - dense[q]).length());
            if (d > far) { far = d; seam = q; }
        }
        std::vector<Vec2> r(dense.begin() + static_cast<std::ptrdiff_t>(seam), dense.end());
        r.insert(r.end(), dense.begin(), dense.begin() + static_cast<std::ptrdiff_t>(seam) + 1);
        routes.push_back(r);
    } else if (dense.size() > 1) {
        dense.push_back(ring.back());
        routes.push_back(dense);
    }
    // THE TIGHTEST TURNS (#89, Glenn: "the freeway has a hairpin turn near one of the towns"): the heading
    // change over every 200 m of the ring, as the radius it implies, the worst few named by the nearest place
    for (const std::vector<Vec2>& route : routes) {
        struct Bend { double radius; Vec2 at; };
        std::vector<Bend> bends;
        const int h = 5;   // 5 x 20 m either side
        for (std::size_t q = h; q + h < route.size(); ++q) {
            const Vec2 a0 = route[q] - route[q - h], a1 = route[q + h] - route[q];
            const double la = a0.length(), lb = a1.length();
            if (la < 1e-6 || lb < 1e-6) continue;
            const double c = std::clamp((a0.x * a1.x + a0.y * a1.y) / (la * lb), -1.0, 1.0);
            const double turn = std::acos(c);
            bends.push_back({turn > 1e-6 ? (la + lb) / turn : 1e9, route[q]});
        }
        std::sort(bends.begin(), bends.end(), [](const Bend& x, const Bend& y) { return x.radius < y.radius; });
        std::vector<Bend> worst;
        for (const Bend& b : bends) {
            bool near = false;
            for (const Bend& o2 : worst) if ((o2.at - b.at).length() < 400.0) near = true;
            if (!near) worst.push_back(b);
            if (worst.size() >= 6) break;
        }
        for (const Bend& b : worst) {
            std::string place = "?";
            double pd = 1e30;
            for (std::size_t k = 0; k < w.sites.size(); ++k) {
                const double d = (w.sites[k].at - b.at).length();
                if (d < pd) { pd = d; place = w.sites[k].name; }
            }
            std::fprintf(stderr, "[freeway] tight turn: radius %.0f m at (%.0f, %.0f), %.0f m from %s\n", b.radius, b.at.x, b.at.y, pd, place.c_str());
        }
    }
    // along a route, where a point is (its station)
    auto stationOn = [](const std::vector<Vec2>& route, const Vec2& p) {
        double best = 1e30, bestS = 0.0, acc = 0.0;
        for (std::size_t q = 0; q + 1 < route.size(); ++q) {
            const Vec2 a2 = route[q], ab = route[q + 1] - a2;
            const double L2 = ab.x * ab.x + ab.y * ab.y, L = std::sqrt(L2);
            const double t = L2 > 1e-12 ? std::clamp(((p - a2).x * ab.x + (p - a2).y * ab.y) / L2, 0.0, 1.0) : 0.0;
            const double d = (p - (a2 + ab * t)).length();
            if (d < best) { best = d; bestS = acc + L * t; }
            acc += L;
        }
        return bestS;
    };
    std::set<std::string> served;   // the streets a diamond serves
    for (std::size_t k = 0; k < routes.size(); ++k) {
        const std::vector<Vec2>& route = routes[k];
        roads::lanes::DiamondOptions dop;
        // (the island lays its freeway's ramps by the planner's lane rule: plan_scene.h; it writes no `lane_rules` of its
        // own into its road file yet, so its file is still told `lanes_tool layout --lane-rules`)
        dop.solidBeforeStopLine = plan::SceneOptions().solidBeforeStopLine;
        dop.aId = "fw" + std::to_string(k) + "_a";
        dop.bId = "fw" + std::to_string(k) + "_b";
        // the planner's freeway section (plan_scene.h FreewaySection): four 3.75 m lanes a side
        dop.carriage = 12.0; dop.edgeReach = 22.0; dop.freewayLanes = 4; dop.freewayLaneW = 3.75;
        dop.maxDiamonds = 40;
        dop.spacing = 900.0;
        dop.clearance = 7.0;              // the crossing road passes under, the freeway on its embankment
        dop.rampHalf = 4.5 / 2 + 2.5;     // one 4.5 m lane, 2.5 m shoulders
        dop.gRamp = roads::lanes::roadClass("ramp").gMax;   // the road class table's ramp grade
        dop.rampPeak = 0.06;   // #40: a ramp's steepest stretch 6%, not ~7.8% ("Short on-ramps are steep")
        dop.ground = ground;
        // THE DECK AS IT WILL BE BUILT: the lanes builder's own profile for this route (its freeway class:
        // a 200 m window at 6%), lifted to the underpass clearance over each road that crosses it and
        // falling away at design grade. Without it the generator assumed ground + clearance everywhere,
        // and on the foothills -- where the smoothed profile bridges the gullies -- ramps sized for 7 m had
        // 20 m to climb (island_scene.h floors the scene's freeway the same way)
        {
            const std::vector<double> zProf = roads::lanes::profileAlong(route, ground, 200.0, 0.06);
            std::vector<double> sProf{0.0};
            for (std::size_t q = 1; q < route.size(); ++q) sProf.push_back(sProf.back() + (route[q] - route[q - 1]).length());
            std::vector<std::pair<double, double>> tents;   // station, deck height
            for (const IslandRoad& rd : w.roads) {
                if (rd.kind == "freeway" || rd.points.size() < 2) continue;
                for (std::size_t i = 0; i + 1 < rd.points.size(); ++i)
                    for (std::size_t j = 0; j + 1 < route.size(); ++j) {
                        const Vec2 a = rd.points[i], b = rd.points[i + 1], c = route[j], d = route[j + 1];
                        const Vec2 r = b - a;
                        Real t = 0, u = 0;   // (polyline.h)
                        if (!lineCross(a, b, c, d, t, u) || t < 0 || t > 1 || u < 0 || u > 1) continue;
                        const Vec2 x = a + r * t;
                        // over the crossing road's HIGHEST ground under both carriageways (the builder clears it
                        // there, not at the centreline: a road climbing 12% rises a metre across one of them)
                        const Vec2 rh = r * (1.0 / std::max(1e-9, r.length()));
                        double zx = -1e30;
                        for (int q = -5; q <= 5; ++q) { const Vec2 y = x + rh * (5.0 * q); zx = std::max(zx, w.heightAt(y.x, y.y)); }
                        // 8.4: the scene floors an underpass at 8.2 over the ground and the builder's clearance lift
                        // measures from the street's smoothed profile, a little higher again (7.6 left ramps short)
                        tents.push_back({sProf[j] + (sProf[j + 1] - sProf[j]) * u, zx + 8.4});
                    }
            }
            // ...and over WATER, as the scene floors it (island_scene.cpp riverFloors: a carriageway within 10 m of a
            // river, 12 m either side of this centreline, or near a lake, is held at the water + 6 m). Missing here,
            // a ramp by a river viaduct was sized for the ground and had 14.6 m to climb in 50 m -- a 30% ramp.
            if (w.hydro) {
                for (std::size_t q = 0; q + 1 < route.size(); ++q) {
                    const double segLen = (route[q + 1] - route[q]).length();
                    const int m = std::max(1, static_cast<int>(std::ceil(segLen / 8.0)));
                    for (int j = 0; j < m; ++j) {
                        const double u = static_cast<double>(j) / m;
                        const Vec2 p = route[q] + (route[q + 1] - route[q]) * u;
                        double level = 0;
                        double water = -1e30;
                        if (w.hydro->distanceToRiver(p.x, p.y, 60.0, &level) < 22.0 && std::isfinite(level)) water = level;
                        const double lake = w.hydro->lakeLevelAt(p.x, p.y, 18.0);
                        if (std::isfinite(lake)) water = std::max(water, lake);
                        if (water > -1e29) tents.push_back({sProf[q] + segLen * u, water + 6.0});
                    }
                }
            }
            const double gd = roads::lanes::kDesignGrade * 0.06;
            dop.deck = [sProf, zProf, tents, gd](double st) {
                const std::size_t k = std::min<std::size_t>(sProf.size() - 1, std::max<std::size_t>(1, static_cast<std::size_t>(std::upper_bound(sProf.begin(), sProf.end(), st) - sProf.begin())));
                const double f = (st - sProf[k - 1]) / std::max(1e-9, sProf[k] - sProf[k - 1]);
                double z = zProf[k - 1] + (zProf[k] - zProf[k - 1]) * std::clamp(f, 0.0, 1.0);
                for (const auto& [sc, zc] : tents) z = std::max(z, zc - gd * std::max(0.0, std::fabs(st - sc) - 30.0));
                return z;
            };
        }
        // ONE ATTEMPT: the diamond generator over `these` streets (the candidate, and the roads already
        // served, which a ramp must not pass over), keeping only the ramps that land on `want` (or all,
        // when it is empty). Returns whether `want` got its diamond.
        std::vector<std::pair<double, double>> laid;   // each diamond's crossing station, and its reach
        int attemptNo = 0;
        auto attempt = [&](const std::vector<roads::lanes::RampStreet>& these, const std::string& want, bool relaxed) {
            roads::lanes::DiamondOptions o = dop;
            o.idPrefix = "d" + std::to_string(k) + "_" + std::to_string(attemptNo++);
            if (relaxed) {
                o.spacing = 400.0;
                o.keepOut.clear();
                for (const auto& [c, r] : laid) o.keepOut.push_back({c - r, c + r});
            }
            const roads::lanes::DiamondResult dr = roads::lanes::diamondRamps(route, these, o);
            std::map<std::string, IslandInterchange> byDiamond;    // "<prefix>_<n>" -> its ramps
            bool got = false;
            for (const json& r : dr.ramps) {
                const bool off = r["to"].is_string();
                const std::string sid = off ? r["to"].get<std::string>() : r["from"].is_string() ? r["from"].get<std::string>() : "";
                if (!want.empty() && sid != want) continue;
                got = true;
                std::vector<Vec2> pts;
                for (const json& pt : r["path"]["points"]) pts.push_back(Vec2(pt[0].get<double>(), pt[1].get<double>()));
                w.ramps.push_back(pts);
                w.rampEdges.push_back(r);
                const json& anchor = off ? r["from"] : r["to"];
                served.insert(sid);
                // ids are <prefix>_<n>_<a|b>_<off|on>: the diamond is <prefix>_<n>
                const std::string id = r.value("id", std::string());
                const std::size_t cut = id.rfind('_', id.rfind('_') - 1);
                IslandInterchange& ic = byDiamond[id.substr(0, cut)];
                ic.road = std::atoi(sid.substr(sid.find_first_of("0123456789")).c_str());
                IslandInterchange::Ramp rp;
                rp.off = off;
                const std::string edge = anchor.value("edge", std::string());
                rp.withRoute = !edge.empty() && edge.back() == 'a';   // carriageway a runs with the route
                rp.gorePt = Vec2(anchor["at"][0].get<double>(), anchor["at"][1].get<double>());
                rp.gore = stationOn(route, rp.gorePt);
                rp.terminal = pts.empty() ? rp.gorePt : (off ? pts.back() : pts.front());
                rp.path = pts;
                ic.ramps.push_back(rp);
            }
            for (auto& [key, ic] : byDiamond) {
                double sum = 0;
                for (const IslandInterchange::Ramp& rp : ic.ramps) sum += rp.gore;
                ic.station = sum / static_cast<double>(std::max<std::size_t>(1, ic.ramps.size()));
                // where the road crosses: its point nearest the FREEWAY at that station (a point up a
                // mountain road can project onto the same station from a kilometre away)
                Vec2 onRoute = route.front();
                {
                    double acc = 0;
                    for (std::size_t q = 0; q + 1 < route.size(); ++q) {
                        const double L2 = (route[q + 1] - route[q]).length();
                        if (acc + L2 >= ic.station) { onRoute = route[q] + (route[q + 1] - route[q]) * ((ic.station - acc) / std::max(1e-9, L2)); break; }
                        acc += L2;
                    }
                }
                double best = 1e30;
                for (const Vec2& q : w.roads[static_cast<std::size_t>(ic.road)].points)
                    if ((q - onRoute).length() < best) { best = (q - onRoute).length(); ic.at = q; }
                w.interchanges.push_back(ic);
                // what it takes of the freeway, PER DIAMOND (a road crossing twice -- the pass, one at each
                // end -- is two interchanges; kept by street, their gores averaged to a "diamond" in the
                // middle of the island whose reach blocked 20 km of it)
                double lo = ic.station, hi = ic.station;
                for (const IslandInterchange::Ramp& rp : ic.ramps) { lo = std::min(lo, rp.gore); hi = std::max(hi, rp.gore); }
                dop.keepOut.push_back({ic.station - dop.spacing + 200.0, ic.station + dop.spacing - 200.0});
                laid.push_back({ic.station, std::max(ic.station - lo, hi - ic.station) + 150.0});   // its gores' reach, and the lanes beyond
                ++built;
            }
            candidates += dr.candidates; oblique += dr.rejectedOblique; spacing += dr.rejectedSpacing;
            terminal += dr.rejectedTerminal + dr.rejectedLanding; room += dr.rejectedRoom; conflict += dr.rejectedConflict;
            return got;
        };
        auto servedStreets = [&] {
            std::vector<roads::lanes::RampStreet> out;
            for (const roads::lanes::RampStreet& st : streets) if (served.count(st.id)) out.push_back(st);
            return out;
        };
        // FIRST the pass and the mountain road -- the only way on from the hills
        {
            std::vector<roads::lanes::RampStreet> country;
            for (const roads::lanes::RampStreet& st : streets) if (st.id.rfind("link", 0) != 0) country.push_back(st);
            if (!country.empty()) attempt(country, "", false);
        }
        // THEN each place's links, one candidate at a time, best (shortest) first, until it has its
        // share (a city three, a town one) -- all of them together blocked each other's ramps
        std::vector<int> order;
        for (std::size_t si = 0; si < w.sites.size(); ++si) order.push_back(static_cast<int>(si));
        std::stable_sort(order.begin(), order.end(), [&](int a2, int b2) {
            return w.kinds.of(w.sites[static_cast<std::size_t>(a2)].kind).interchanges > w.kinds.of(w.sites[static_cast<std::size_t>(b2)].kind).interchanges;
        });
        auto candidatesOf = [&](int site) {
            std::vector<std::pair<double, std::string>> c;
            for (const roads::lanes::RampStreet& st : streets) {
                if (st.id.rfind("link", 0) != 0) continue;
                const IslandRoad& rd = w.roads[static_cast<std::size_t>(std::atoi(st.id.substr(4).c_str()))];
                if (rd.from == site) c.push_back({rd.length, st.id});
            }
            std::sort(c.begin(), c.end());
            return c;
        };
        std::map<int, int> got;
        for (int relaxedPass = 0; relaxedPass < 2; ++relaxedPass)
            for (int site : order) {
                const int want = w.kinds.of(w.sites[static_cast<std::size_t>(site)].kind).interchanges;
                if (relaxedPass && got[site] > 0) continue;   // LAST: only places still cut off, spacing relaxed
                for (const auto& [len, sid] : candidatesOf(site)) {
                    if (got[site] >= (relaxedPass ? 1 : want) || served.count(sid)) continue;
                    std::vector<roads::lanes::RampStreet> these = servedStreets();
                    for (const roads::lanes::RampStreet& st : streets) if (st.id == sid) these.push_back(st);
                    if (attempt(these, sid, relaxedPass == 1)) ++got[site];
                }
            }
    }
    // THE ROUTE the interchanges are numbered along, and which way round it runs
    if (routes.size() == 1) {
        w.freewayRoute = routes.front();
        double area2 = 0.0;
        const std::vector<Vec2>& R = w.freewayRoute;
        for (std::size_t q = 0; q + 1 < R.size(); ++q) area2 += R[q].x * R[q + 1].y - R[q + 1].x * R[q].y;
        w.routeClockwise = area2 < 0.0;   // x east, y north: a negative area runs clockwise
        double L = 0.0;
        for (std::size_t q = 0; q + 1 < R.size(); ++q) L += (R[q + 1] - R[q]).length();
        std::sort(w.interchanges.begin(), w.interchanges.end(), [](const IslandInterchange& a, const IslandInterchange& b) { return a.station < b.station; });
        // EXIT NUMBERS: the km along the Inner Loop (clockwise) from the route's start; two in one km get A, B
        std::map<int, int> count;
        std::vector<int> num;
        for (const IslandInterchange& ic : w.interchanges) {
            const double d = w.routeClockwise ? ic.station : L - ic.station;
            num.push_back(static_cast<int>(std::floor(d / 1000.0)) + 1);
            ++count[num.back()];
        }
        std::map<int, int> seen;
        for (std::size_t k = 0; k < w.interchanges.size(); ++k) {
            IslandInterchange& ic = w.interchanges[k];
            ic.exit = std::to_string(num[k]);
            if (count[num[k]] > 1) ic.exit += static_cast<char>('A' + seen[num[k]]++);
            // the place it serves: the site whose limits (or centre) is nearest the crossing
            double best = 1e30;
            for (std::size_t si = 0; si < w.sites.size(); ++si) {
                double d = (w.sites[si].at - ic.at).length();
                for (const auto& loop : w.sites[si].limits) for (const Vec2& q : loop) d = std::min(d, (q - ic.at).length());
                if (d < best && d < 1500.0) { best = d; ic.site = static_cast<int>(si); }
            }
        }
    }
    // a link that got no interchange has no reason to be: it goes (a pass or mountain road without one
    // still crosses, under the freeway)
    int dropped = 0;
    for (std::size_t k = 0; k < w.roads.size(); ++k)
        if (w.roads[k].kind == "link" && !served.count("link" + std::to_string(k))) { w.roads[k].points.clear(); ++dropped; }
    w.report["linksDropped"] = dropped;
    w.report["interchanges"] = {{"built", built}, {"crossings", candidates}, {"ramps", w.ramps.size()},
                                {"refused", {{"oblique", oblique}, {"spacing", spacing}, {"noTerminal", terminal}, {"noRoom", room}, {"overAStreet", conflict}}}};
}

void planIntercityBuses(IslandWorld& w, const std::function<std::vector<Vec2>(int, const Vec2&, const Vec2&)>& streets) {
    const std::vector<Vec2>& R = w.freewayRoute;
    if (R.size() < 3 || w.centres.size() != w.sites.size()) return;
    std::vector<double> st{0.0};
    for (std::size_t k = 1; k < R.size(); ++k) st.push_back(st.back() + (R[k] - R[k - 1]).length());
    const double L = st.back();
    auto wrap = [&](double s) { return std::fmod(std::fmod(s, L) + L, L); };
    // the freeway between two stations, the shorter way round (or forward, when told)
    auto freeway = [&](double s0, double s1, int forceDir) {
        const double fwd = wrap(s1 - s0);
        const int dir = forceDir ? forceDir : (fwd <= L - fwd ? +1 : -1);
        const double len = dir > 0 ? fwd : L - fwd;
        std::vector<Vec2> out;
        for (double d = 0; d <= len; d += 40.0) {
            const double s = wrap(s0 + dir * d);
            const std::size_t k = std::min<std::size_t>(R.size() - 1, std::max<std::size_t>(1, static_cast<std::size_t>(std::upper_bound(st.begin(), st.end(), s) - st.begin())));
            const double t = (s - st[k - 1]) / std::max(1e-9, st[k] - st[k - 1]);
            out.push_back(R[k - 1] + (R[k] - R[k - 1]) * t);
        }
        return out;
    };
    auto append = [](std::vector<Vec2>& a, const std::vector<Vec2>& b) { a.insert(a.end(), b.begin(), b.end()); };
    auto reversed = [](std::vector<Vec2> v) { std::reverse(v.begin(), v.end()); return v; };
    // a road from the point on it nearest `from` to its end nearest `to`
    auto roadPart = [](const std::vector<Vec2>& P, const Vec2& from, const Vec2& toward) {
        std::size_t i = 0;
        double bd = 1e30;
        for (std::size_t k = 0; k < P.size(); ++k) if ((P[k] - from).length() < bd) { bd = (P[k] - from).length(); i = k; }
        std::vector<Vec2> out;
        if ((P.front() - toward).length() < (P.back() - toward).length()) for (std::size_t k = i + 1; k-- > 0;) out.push_back(P[k]);
        else for (std::size_t k = i; k < P.size(); ++k) out.push_back(P[k]);
        return out;
    };
    // each place's way onto the freeway: its link interchange nearest its centre -- or, a place with no link of
    // its own (every way up from Weyby to the freeway too steep for one on the rocky island), the road it has
    // that runs into it, the pass (joinPassToTowns), at its interchange
    std::vector<int> access(w.sites.size(), -1);
    for (int pass = 0; pass < 2; ++pass)
        for (std::size_t k = 0; k < w.interchanges.size(); ++k) {
            const IslandInterchange& ic = w.interchanges[k];
            if (ic.site < 0) continue;
            const std::string& kind = w.roads[static_cast<std::size_t>(ic.road)].kind;
            if (pass == 0 ? kind != "link" : kind != "pass") continue;
            const std::size_t si = static_cast<std::size_t>(ic.site);
            if (pass == 1 && access[si] >= 0 && w.roads[static_cast<std::size_t>(w.interchanges[static_cast<std::size_t>(access[si])].road)].kind == "link") continue;
            if (access[si] < 0 || (ic.at - w.centres[si]).length() < (w.interchanges[static_cast<std::size_t>(access[si])].at - w.centres[si]).length())
                access[si] = static_cast<int>(k);
        }
    // centre -> the freeway, and back: its streets, then its link road
    auto toFreeway = [&](int site) {
        const IslandInterchange& ic = w.interchanges[static_cast<std::size_t>(access[static_cast<std::size_t>(site)])];
        const std::vector<Vec2> link = roadPart(w.roads[static_cast<std::size_t>(ic.road)].points, ic.at, w.centres[static_cast<std::size_t>(site)]);   // freeway -> town
        std::vector<Vec2> p = streets(site, w.centres[static_cast<std::size_t>(site)], link.empty() ? ic.at : link.back());
        append(p, reversed(link));
        return p;
    };
    auto label = [&](int site) { return w.sites[static_cast<std::size_t>(site)].name; };
    w.busLines.erase(std::remove_if(w.busLines.begin(), w.busLines.end(), [](const IslandBusLine& b) { return b.kind == "intercity"; }), w.busLines.end());
    // X1 THE ISLAND RING: every place with a way onto the freeway, in order round it
    {
        std::vector<int> order;
        for (std::size_t si = 0; si < w.sites.size(); ++si) if (access[si] >= 0) order.push_back(static_cast<int>(si));
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            return w.interchanges[static_cast<std::size_t>(access[static_cast<std::size_t>(a)])].station < w.interchanges[static_cast<std::size_t>(access[static_cast<std::size_t>(b)])].station;
        });
        if (order.size() >= 2) {
            IslandBusLine line;
            line.name = "X1 Island Ring";
            line.kind = "intercity";
            for (std::size_t k = 0; k < order.size(); ++k) {
                const int a = order[k], b = order[(k + 1) % order.size()];
                const std::vector<Vec2> out = toFreeway(a);
                append(line.path, reversed(out));   // in from the freeway to the centre...
                line.stops.push_back(w.centres[static_cast<std::size_t>(a)]);
                line.stopNames.push_back(label(a));
                append(line.path, out);             // ...and back out
                append(line.path, freeway(w.interchanges[static_cast<std::size_t>(access[static_cast<std::size_t>(a)])].station,
                                          w.interchanges[static_cast<std::size_t>(access[static_cast<std::size_t>(b)])].station, +1));
            }
            w.busLines.push_back(line);
        }
    }
    // the place at a road's end: the site whose limits (or centre) is nearest, within 1.5 km
    auto placeAt = [&](const Vec2& p) {
        int best = -1;
        double bd = 1500.0;
        for (std::size_t si = 0; si < w.sites.size(); ++si) {
            double d = (w.sites[si].at - p).length();
            for (const auto& loop : w.sites[si].limits) for (const Vec2& q : loop) d = std::min(d, (q - p).length());
            if (d < bd) { bd = d; best = static_cast<int>(si); }
        }
        return best;
    };
    for (const IslandRoad& rd : w.roads) {
        if (rd.points.size() < 2) continue;
        // X2 OVER THE PASS: a centre each end, Route 2 between, a stop at the summit. A pass with places ON it (a high
        // road's hamlets) is its LEGS, place to place: one line along all of them, from the first leg (the one that
        // starts at no place on the road), a stop at each place on it
        if (rd.kind == "pass") {
            auto onRoad = [&](int site) { return site >= 0 && w.kinds.of(w.sites[static_cast<std::size_t>(site)].kind).stripAlong == "high"; };
            const int a = placeAt(rd.points.front());
            if (a < 0 || onRoad(a)) continue;
            std::vector<const IslandRoad*> chain{&rd};
            std::vector<int> through;
            int b = placeAt(rd.points.back());
            while (onRoad(b) && chain.size() < 16) {
                const IslandRoad* next = nullptr;
                for (const IslandRoad& o : w.roads)
                    if (&o != chain.back() && o.kind == "pass" && o.points.size() >= 2 && placeAt(o.points.front()) == b) next = &o;
                if (!next) break;
                through.push_back(b);
                chain.push_back(next);
                b = placeAt(next->points.back());
            }
            if (b < 0 || a == b) continue;
            IslandBusLine line;
            const bool cities = w.kinds.of(w.sites[static_cast<std::size_t>(a)].kind).passEnd && w.kinds.of(w.sites[static_cast<std::size_t>(b)].kind).passEnd;
            line.name = (cities ? "X2 Over the Pass: " : "X4 The High Road: ") + label(a) + " \u2013 " + label(b);
            line.kind = "intercity";
            line.path = streets(a, w.centres[static_cast<std::size_t>(a)], chain.front()->points.front());
            Vec2 top = chain.front()->points.front();
            line.stops = {w.centres[static_cast<std::size_t>(a)]};
            line.stopNames = {label(a)};
            for (std::size_t c = 0; c < chain.size(); ++c) {
                append(line.path, chain[c]->points);
                for (const Vec2& q : chain[c]->points) if (w.heightAt(q.x, q.y) > w.heightAt(top.x, top.y)) top = q;
                if (c < through.size()) { line.stops.push_back(w.sites[static_cast<std::size_t>(through[c])].at); line.stopNames.push_back(label(through[c])); }
            }
            append(line.path, streets(b, chain.back()->points.back(), w.centres[static_cast<std::size_t>(b)]));
            // the summit: the road's highest point (between the places on it, in order of the road)
            if (through.empty()) { line.stops.push_back(top); line.stopNames.push_back("Pass Summit"); }
            line.stops.push_back(w.centres[static_cast<std::size_t>(b)]);
            line.stopNames.push_back(label(b));
            w.busLines.push_back(line);
        }
        // X3 THE MOUNTAIN SHUTTLE: from the place whose way onto the freeway is nearest the road's foot,
        // along the freeway, up Route 3
        if (rd.kind == "mountain" && rd.to >= 0) {
            const Vec2 top = w.centres[static_cast<std::size_t>(rd.to)];
            const std::vector<Vec2> up = (rd.points.front() - top).length() > (rd.points.back() - top).length() ? rd.points : reversed(rd.points);
            // its interchange: the one on this road
            int icM = -1;
            for (std::size_t k = 0; k < w.interchanges.size(); ++k)
                if (&w.roads[static_cast<std::size_t>(w.interchanges[k].road)] == &rd) icM = static_cast<int>(k);
            if (icM < 0) continue;
            int from = -1;
            double bd = 1e30;
            for (std::size_t si = 0; si < w.sites.size(); ++si) {
                if (access[si] < 0) continue;
                const double s0 = w.interchanges[static_cast<std::size_t>(access[si])].station, s1 = w.interchanges[static_cast<std::size_t>(icM)].station;
                const double d = std::min(wrap(s1 - s0), L - wrap(s1 - s0));
                if (d < bd) { bd = d; from = static_cast<int>(si); }
            }
            if (from < 0) continue;
            IslandBusLine line;
            line.name = "X3 Mountain Shuttle: " + label(from) + " \u2013 " + label(rd.to);
            line.kind = "intercity";
            line.path = toFreeway(from);
            append(line.path, freeway(w.interchanges[static_cast<std::size_t>(access[static_cast<std::size_t>(from)])].station, w.interchanges[static_cast<std::size_t>(icM)].station, 0));
            append(line.path, roadPart(up, w.interchanges[static_cast<std::size_t>(icM)].at, top));
            if (std::getenv("RT_BUS_WHY")) std::printf("[bus] shuttle: road %zu pts, from ic (%.0f, %.0f), up front (%.0f,%.0f) back (%.0f,%.0f), top (%.0f,%.0f)\n", up.size(),
                w.interchanges[static_cast<std::size_t>(icM)].at.x, w.interchanges[static_cast<std::size_t>(icM)].at.y, up.front().x, up.front().y, up.back().x, up.back().y, top.x, top.y);
            line.stops = {w.centres[static_cast<std::size_t>(from)], top};
            line.stopNames = {label(from), label(rd.to)};
            w.busLines.push_back(line);
        }
    }
}

bool writeIslandMap(const IslandWorld& w, const std::string& pngPath, int px, const IslandMapView& view) {
    const double vhalf = view.half > 0.0 ? view.half : w.half;
    const Vec2 vc = view.half > 0.0 ? view.centre : Vec2(0, 0);
    const double mpp = 2.0 * vhalf / px;   // metres a pixel
    std::vector<float> img(static_cast<std::size_t>(px) * px * 3, 0.0f);
    auto put = [&](int x, int y, float r, float g, float b, float a = 1.0f) {
        if (x < 0 || y < 0 || x >= px || y >= px) return;
        float* p = &img[(static_cast<std::size_t>(y) * px + x) * 3];
        p[0] += (r - p[0]) * a; p[1] += (g - p[1]) * a; p[2] += (b - p[2]) * a;
    };
    auto toPx = [&](const Vec2& q, double& x, double& y) { x = (q.x - vc.x + vhalf) / mpp; y = (vc.y + vhalf - q.y) / mpp; };   // north (+z) up
    auto mix3 = [](const float* a, const float* b, float t, float* o) { for (int k = 0; k < 3; ++k) o[k] = a[k] + (b[k] - a[k]) * t; };
    // relief and water
    const float sand[3] = {0.86f, 0.80f, 0.60f}, low[3] = {0.40f, 0.58f, 0.28f}, mid[3] = {0.46f, 0.52f, 0.30f},
                high[3] = {0.55f, 0.48f, 0.36f}, rock[3] = {0.60f, 0.58f, 0.55f}, snow[3] = {0.93f, 0.94f, 0.96f},
                shallow[3] = {0.55f, 0.80f, 0.85f}, deep[3] = {0.10f, 0.28f, 0.48f};
    const double lx = -0.6, ly = 0.75, lz = 0.9, ll = std::sqrt(lx * lx + ly * ly + lz * lz);
    for (int y = 0; y < px; ++y)
        for (int x = 0; x < px; ++x) {
            const double wx = vc.x - vhalf + (x + 0.5) * mpp, wz = vc.y + vhalf - (y + 0.5) * mpp;
            const double h = w.heightAt(wx, wz);
            float c[3];
            if (h < 0.0) {
                mix3(shallow, deep, static_cast<float>(std::clamp(-h / 40.0, 0.0, 1.0)), c);
            } else {
                const double t = h;
                if (t < 3) mix3(sand, low, static_cast<float>(t / 3.0), c);
                else if (t < 120) mix3(low, mid, static_cast<float>((t - 3) / 117.0), c);
                else if (t < 450) mix3(mid, high, static_cast<float>((t - 120) / 330.0), c);
                else if (t < 900) mix3(high, rock, static_cast<float>((t - 450) / 450.0), c);
                else mix3(rock, snow, static_cast<float>(std::clamp((t - 900) / 300.0, 0.0, 1.0)), c);
                // hillshade from the northwest
                const double gx = (w.heightAt(wx + mpp, wz) - w.heightAt(wx - mpp, wz)) / (2 * mpp);
                const double gz = (w.heightAt(wx, wz + mpp) - w.heightAt(wx, wz - mpp)) / (2 * mpp);
                const double nx = -gx, ny = 1.0, nzz = -gz, nl = std::sqrt(nx * nx + ny * ny + nzz * nzz);
                const double shade = std::clamp(0.45 + 0.75 * (nx * lx + ny * lz + nzz * ly) / (nl * ll), 0.25, 1.25);
                for (float& k : c) k = static_cast<float>(std::min(1.0, k * shade));
                // buildable: warmed toward straw
                const int gi = std::clamp(static_cast<int>(std::lround((wx + w.half) / w.cell)), 0, w.n - 1);
                const int gj = std::clamp(static_cast<int>(std::lround((wz + w.half) / w.cell)), 0, w.n - 1);
                if (w.buildable[static_cast<std::size_t>(gj) * w.n + gi]) { c[0] = c[0] * 0.7f + 0.95f * 0.3f; c[1] = c[1] * 0.7f + 0.88f * 0.3f; c[2] = c[2] * 0.7f + 0.50f * 0.3f; }
                // contours every 100 m
                if (std::floor(h / 100.0) != std::floor(w.heightAt(wx + mpp, wz) / 100.0) ||
                    std::floor(h / 100.0) != std::floor(w.heightAt(wx, wz - mpp) / 100.0))
                    for (float& k : c) k *= 0.8f;
            }
            float* p = &img[(static_cast<std::size_t>(y) * px + x) * 3];
            p[0] = c[0]; p[1] = c[1]; p[2] = c[2];
        }
    // a thick polyline: a stamped disc every half pixel
    auto stroke = [&](const std::vector<Vec2>& pts, double widthPx, float r, float g, float b) {
        for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
            double ax, ay, bx, by;
            toPx(pts[k], ax, ay);
            toPx(pts[k + 1], bx, by);
            const int m = std::max(1, static_cast<int>(std::ceil(std::hypot(bx - ax, by - ay) * 2)));
            for (int s = 0; s <= m; ++s) {
                const double cx = ax + (bx - ax) * s / m, cy = ay + (by - ay) * s / m, rr = widthPx * 0.5;
                for (int yy = static_cast<int>(cy - rr - 1); yy <= static_cast<int>(cy + rr + 1); ++yy)
                    for (int xx = static_cast<int>(cx - rr - 1); xx <= static_cast<int>(cx + rr + 1); ++xx) {
                        const double d = std::hypot(xx + 0.5 - cx, yy + 0.5 - cy);
                        if (d <= rr) put(xx, yy, r, g, b, static_cast<float>(std::clamp(rr + 0.5 - d, 0.0, 1.0)));
                    }
            }
        }
    };
    if (w.hydro)
        for (const River& rv : w.hydro->rivers()) {
            std::vector<Vec2> pts;
            double wsum = 0;
            for (const RiverNode& nd : rv.nodes) { pts.push_back(nd.p); wsum += nd.width; }
            stroke(pts, std::max(1.4, wsum / std::max<std::size_t>(1, rv.nodes.size()) / mpp), 0.20f, 0.45f, 0.80f);
        }
    for (const IslandMapLayer& L : view.layers) {
        const double wpx = std::max(L.minPx, L.widthM / mpp);
        if (L.casing) for (const auto& ln : L.lines) stroke(ln, wpx + 2.0, 0.12f, 0.10f, 0.08f);   // every casing, then every fill
        for (const auto& ln : L.lines) stroke(ln, wpx, L.rgb[0], L.rgb[1], L.rgb[2]);
    }
    for (const IslandRoad& rd : w.roads) {
        if (rd.points.empty()) continue;
        // to scale when zoomed in (the freeway's pavement is 44 m kerb to kerb), never thinner than a
        // line that reads on the whole island
        auto wide = [&](double metres, double px) { return std::max(px, metres / mpp); };
        if (rd.kind == "freeway") { const double W = wide(44.0, 4.0); stroke(rd.points, W + 2.0, 0.15f, 0.10f, 0.05f); stroke(rd.points, W, 0.98f, 0.60f, 0.10f); }
        else if (rd.kind == "pass") { const double W = wide(11.0, 3.0); stroke(rd.points, W + 1.5, 0.15f, 0.10f, 0.05f); stroke(rd.points, W, 0.99f, 0.90f, 0.25f); }
        else if (rd.kind == "link") { const double W = wide(16.0, 2.6); stroke(rd.points, W + 1.5, 0.15f, 0.10f, 0.05f); stroke(rd.points, W, 0.99f, 0.80f, 0.20f); }
        else if (rd.kind == "coast") { const double W = wide(10.0, 2.2); stroke(rd.points, W + 1.4, 0.15f, 0.10f, 0.05f); stroke(rd.points, W, 0.12f, 0.65f, 0.69f); }
        else { const double W = wide(9.0, 1.8); stroke(rd.points, W + 1.4, 0.15f, 0.10f, 0.05f); stroke(rd.points, W, 1.0f, 1.0f, 1.0f); }
    }
    for (const std::vector<Vec2>& r : w.ramps) {   // the ramps, over the roads they join
        stroke(r, std::max(1.2, 9.5 / mpp) + 1.5, 0.15f, 0.10f, 0.05f);
        stroke(r, std::max(1.0, 9.5 / mpp), 0.98f, 0.72f, 0.30f);
    }
    for (const IslandSite& s : w.sites) {
        if (!view.sites) break;
        double cx, cy;
        toPx(s.at, cx, cy);
        const SettlementKind& sk = w.kinds.of(s.kind);
        const float r = sk.rgb[0], g = sk.rgb[1], b = sk.rgb[2];
        const double R = s.radius / mpp;
        for (int k = 0; k < 720; ++k) {   // the footprint's outline
            const double a = 2 * kPi * k / 720;
            for (double t = -1.2; t <= 1.2; t += 0.4) put(static_cast<int>(cx + std::cos(a) * (R + t)), static_cast<int>(cy + std::sin(a) * (R + t)), r, g, b);
        }
        const double dot = sk.dot;
        for (int yy = static_cast<int>(cy - dot - 2); yy <= static_cast<int>(cy + dot + 2); ++yy)
            for (int xx = static_cast<int>(cx - dot - 2); xx <= static_cast<int>(cx + dot + 2); ++xx) {
                const double d = std::hypot(xx + 0.5 - cx, yy + 0.5 - cy);
                if (d <= dot + 1.5) put(xx, yy, 0.05f, 0.05f, 0.05f);
                if (d <= dot) put(xx, yy, r, g, b);
            }
    }
    // a 5 km scale bar, bottom left
    {
        const double barM = vhalf > 4000.0 ? 5000.0 : vhalf > 1000.0 ? 1000.0 : 200.0;   // five ticks
        const int x0 = 30, y0 = px - 34, len = static_cast<int>(barM / mpp);
        for (int yy = y0 - 3; yy <= y0 + 3; ++yy)
            for (int xx = x0 - 3; xx <= x0 + len + 3; ++xx) put(xx, yy, 0.05f, 0.05f, 0.05f);
        for (int yy = y0 - 1; yy <= y0 + 1; ++yy)
            for (int xx = x0; xx <= x0 + len; ++xx) put(xx, yy, ((xx - x0) / std::max(1, len / 5)) % 2 ? 0.95f : 0.1f, ((xx - x0) / std::max(1, len / 5)) % 2 ? 0.95f : 0.1f, ((xx - x0) / std::max(1, len / 5)) % 2 ? 0.95f : 0.1f);
    }
    std::vector<unsigned char> out(img.size());
    for (std::size_t k = 0; k < img.size(); ++k) out[k] = static_cast<unsigned char>(std::clamp(img[k], 0.0f, 1.0f) * 255.0f + 0.5f);
    return stbi_write_png(pngPath.c_str(), px, px, 3, out.data(), px * 3) != 0;
}

namespace {
// hypsometric tint and northwest hillshade, `px` a side over the square (c, half): the relief alone
std::vector<unsigned char> reliefPixels(const IslandWorld& w, int px, const Vec2& c, double half) {
    const double mpp = 2.0 * half / px;
    std::vector<unsigned char> out(static_cast<std::size_t>(px) * px * 3);
    auto mix3 = [](const float* a, const float* b, float t, float* o) { for (int k = 0; k < 3; ++k) o[k] = a[k] + (b[k] - a[k]) * t; };
    const float sand[3] = {0.86f, 0.80f, 0.60f}, low[3] = {0.40f, 0.58f, 0.28f}, mid[3] = {0.46f, 0.52f, 0.30f},
                high[3] = {0.55f, 0.48f, 0.36f}, rock[3] = {0.60f, 0.58f, 0.55f}, snow[3] = {0.93f, 0.94f, 0.96f},
                shallow[3] = {0.55f, 0.80f, 0.85f}, deep[3] = {0.10f, 0.28f, 0.48f};
    const double lx = -0.6, ly = 0.75, lz = 0.9, ll = std::sqrt(lx * lx + ly * ly + lz * lz);
    for (int y = 0; y < px; ++y)
        for (int x = 0; x < px; ++x) {
            const double wx = c.x - half + (x + 0.5) * mpp, wz = c.y + half - (y + 0.5) * mpp;
            const double h = w.heightAt(wx, wz);
            float col[3];
            if (h < 0.0) mix3(shallow, deep, static_cast<float>(std::clamp(-h / 40.0, 0.0, 1.0)), col);
            else {
                if (h < 3) mix3(sand, low, static_cast<float>(h / 3.0), col);
                else if (h < 120) mix3(low, mid, static_cast<float>((h - 3) / 117.0), col);
                else if (h < 450) mix3(mid, high, static_cast<float>((h - 120) / 330.0), col);
                else if (h < 900) mix3(high, rock, static_cast<float>((h - 450) / 450.0), col);
                else mix3(rock, snow, static_cast<float>(std::clamp((h - 900) / 300.0, 0.0, 1.0)), col);
                const double e = std::max(mpp, w.cell * 0.5);
                const double gx = (w.heightAt(wx + e, wz) - w.heightAt(wx - e, wz)) / (2 * e);
                const double gz = (w.heightAt(wx, wz + e) - w.heightAt(wx, wz - e)) / (2 * e);
                const double nx = -gx, nzz = -gz, nl = std::sqrt(nx * nx + 1.0 + nzz * nzz);
                const double shade = std::clamp(0.45 + 0.75 * (nx * lx + lz + nzz * ly) / (nl * ll), 0.25, 1.25);
                for (float& k : col) k = static_cast<float>(std::min(1.0, k * shade));
            }
            unsigned char* o = &out[(static_cast<std::size_t>(y) * px + x) * 3];
            for (int k = 0; k < 3; ++k) o[k] = static_cast<unsigned char>(std::clamp(col[k], 0.0f, 1.0f) * 255.0f + 0.5f);
        }
    return out;
}
std::string base64(const std::vector<unsigned char>& in) {
    static const char* T = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve((in.size() + 2) / 3 * 4);
    for (std::size_t i = 0; i < in.size(); i += 3) {
        const unsigned v = (in[i] << 16) | ((i + 1 < in.size() ? in[i + 1] : 0) << 8) | (i + 2 < in.size() ? in[i + 2] : 0);
        out += T[(v >> 18) & 63];
        out += T[(v >> 12) & 63];
        out += i + 1 < in.size() ? T[(v >> 6) & 63] : '=';
        out += i + 2 < in.size() ? T[v & 63] : '=';
    }
    return out;
}
}  // namespace

bool writeIslandSvg(const IslandWorld& w, const std::string& svgPath, const IslandMapView& view, int reliefPx) {
    const double half = view.half > 0.0 ? view.half : w.half;
    const Vec2 c = view.half > 0.0 ? view.centre : Vec2(0, 0);
    std::ostringstream o;
    o.setf(std::ios::fixed);
    o.precision(1);
    // user units are metres; y is -z (north up)
    auto path = [&](const std::vector<Vec2>& pts, bool closed = false) {
        for (std::size_t k = 0; k < pts.size(); ++k) o << (k ? 'L' : 'M') << pts[k].x << ' ' << -pts[k].y << ' ';
        if (closed) o << 'Z';
    };
    auto lines = [&](const std::vector<std::vector<Vec2>>& ls, const std::string& attrs) {
        if (ls.empty()) return;
        o << "<path " << attrs << " d=\"";
        for (const auto& l : ls) if (l.size() >= 2) path(l, l.size() > 2 && (l.front() - l.back()).length() < 25.0);
        o << "\"/>\n";
    };
    const double x0 = c.x - half, y0 = -(c.y + half), W = 2 * half;
    const double panel = W * 0.34;   // the legend's panel, beside the map (over it, it hid the towns on the coast)
    o << "<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" viewBox=\"" << x0 << ' ' << y0 << ' ' << W + panel << ' ' << W
      << "\" width=\"" << static_cast<int>(2000 * (W + panel) / W) << "\" height=\"2000\">\n";
    o << "<rect x=\"" << x0 + W << "\" y=\"" << y0 << "\" width=\"" << panel << "\" height=\"" << W << "\" fill=\"#f4f2ec\"/>\n";
    o << "<style>path{fill:none;stroke-linecap:round;stroke-linejoin:round}"
         ".hair{vector-effect:non-scaling-stroke}"
         "text{font-family:sans-serif;paint-order:stroke;stroke:#fff;stroke-width:0.25em;stroke-linejoin:round}</style>\n";
    // THE RELIEF: one image at the terrain's resolution
    {
        std::vector<unsigned char> px = reliefPixels(w, reliefPx, c, half), png;
        stbi_write_png_to_func([](void* ctx, void* data, int size) {
            auto* v = static_cast<std::vector<unsigned char>*>(ctx);
            v->insert(v->end(), static_cast<unsigned char*>(data), static_cast<unsigned char*>(data) + size);
        }, &png, reliefPx, reliefPx, 3, px.data(), reliefPx * 3);
        o << "<g id=\"relief\"><image x=\"" << x0 << "\" y=\"" << y0 << "\" width=\"" << W << "\" height=\"" << W
          << "\" preserveAspectRatio=\"none\" xlink:href=\"data:image/png;base64," << base64(png) << "\"/></g>\n";
    }
    // CONTOURS every 20 m, 100 m heavier; the COASTLINE
    {
        const Vec2 origin(-w.half, -w.half);
        o << "<g id=\"contours\" opacity=\"0.55\">\n";
        for (int lv = 20; lv <= 1400; lv += 20) {
            const auto ls = plan::isoLines(w.height, w.n, origin, w.cell, lv, 20.0, 120.0, 0.0);
            lines(ls, lv % 100 ? "class=\"hair\" stroke=\"#4a3c2c\" stroke-width=\"0.35\""
                               : "class=\"hair\" stroke=\"#3a2c1c\" stroke-width=\"0.9\"");
        }
        o << "</g>\n<g id=\"coast\">\n";
        lines(plan::isoLines(w.height, w.n, origin, w.cell, 0.0, 20.0, 150.0, 0.0), "class=\"hair\" stroke=\"#1d4f7a\" stroke-width=\"1.2\"");
        o << "</g>\n";
    }
    // RIVERS at their widths (in runs of a few nodes, each at its mean width)
    o << "<g id=\"rivers\" stroke=\"#3372c4\">\n";
    if (w.hydro)
        for (const River& rv : w.hydro->rivers())
            for (std::size_t a = 0; a + 1 < rv.nodes.size(); a += 6) {
                const std::size_t b = std::min(rv.nodes.size() - 1, a + 7);
                std::vector<Vec2> pts;
                double ws = 0;
                for (std::size_t k = a; k <= b; ++k) { pts.push_back(rv.nodes[k].p); ws += rv.nodes[k].width; }
                o << "<path stroke-width=\"" << ws / static_cast<double>(b - a + 1) << "\" d=\"";
                path(pts);
                o << "\"/>\n";
            }
    o << "</g>\n";
    // the view's layers (a city's limits and streets), to scale
    for (const IslandMapLayer& L : view.layers) {
        char rgb[8];
        std::snprintf(rgb, sizeof rgb, "#%02x%02x%02x", static_cast<int>(L.rgb[0] * 255), static_cast<int>(L.rgb[1] * 255), static_cast<int>(L.rgb[2] * 255));
        o << "<g id=\"" << (L.name.empty() ? std::string("layer") : L.name) << "\">\n";
        std::ostringstream a;
        a.setf(std::ios::fixed);
        a.precision(1);
        if (L.casing) { a << "stroke=\"#1f1a14\" stroke-width=\"" << L.widthM + 3.0 << "\""; lines(L.lines, a.str()); a.str(""); }
        a << "stroke=\"" << rgb << "\" stroke-width=\"" << L.widthM << "\"" << (L.widthM < 6.0 ? " class=\"hair\"" : "");
        lines(L.lines, a.str());
        if (!L.dash.empty()) lines(L.lines, "stroke=\"#ffffff\" stroke-width=\"" + std::to_string(L.widthM * 0.55) + "\" stroke-dasharray=\"" + L.dash + "\"");
        for (const auto& [at, word] : L.tags)   // its words (a candidate's letter), in its colour, haloed
            o << "<text x=\"" << at.x << "\" y=\"" << -at.y << "\" font-size=\"" << W * 0.012 << "\" font-weight=\"bold\" text-anchor=\"middle\" "
              << "stroke=\"#ffffff\" stroke-width=\"" << W * 0.003 << "\" paint-order=\"stroke\" fill=\"rgb(" << static_cast<int>(L.rgb[0] * 255) << ','
              << static_cast<int>(L.rgb[1] * 255) << ',' << static_cast<int>(L.rgb[2] * 255) << ")\">" << word << "</text>\n";
        o << "</g>\n";
    }
    // THE ISLAND'S ROADS: freeway (44 m kerb to kerb), its ramps, the pass, the links, the mountain road
    auto roadsOf = [&](const std::string& kind) {
        std::vector<std::vector<Vec2>> ls;
        for (const IslandRoad& rd : w.roads) if (rd.kind == kind && rd.points.size() >= 2) ls.push_back(rd.points);
        return ls;
    };
    o << "<g id=\"roads-country\">\n";
    for (const auto& [kind, wd, col] : std::vector<std::tuple<std::string, double, std::string>>{
             {"mountain", 9.0, "#ffffff"}, {"coast", 10.0, "#1fa5b0"}, {"pass", 11.0, "#fbe43f"}, {"link", 16.0, "#fbcc33"}}) {
        lines(roadsOf(kind), "stroke=\"#1f1a14\" stroke-width=\"" + std::to_string(wd + 3.0) + "\"");
        lines(roadsOf(kind), "stroke=\"" + col + "\" stroke-width=\"" + std::to_string(wd) + "\"");
    }
    o << "</g>\n<g id=\"freeway\">\n";
    // as BUILT: the one route the diamonds and the graph were laid on (hairpins cut, rounded), not the legs as first
    // routed -- those drew corners and a spike to the coast that the road doesn't have
    const std::vector<std::vector<Vec2>> freeway = w.freewayRoute.size() >= 2 ? std::vector<std::vector<Vec2>>{w.freewayRoute} : roadsOf("freeway");
    lines(freeway, "stroke=\"#1f1a14\" stroke-width=\"47\"");
    lines(freeway, "stroke=\"#f8961a\" stroke-width=\"44\"");
    lines(freeway, "stroke=\"#ffffff\" stroke-width=\"0.6\" stroke-dasharray=\"12 18\"");   // the median line
    o << "</g>\n<g id=\"ramps\">\n";
    lines(w.ramps, "stroke=\"#1f1a14\" stroke-width=\"12\"");
    lines(w.ramps, "stroke=\"#fbb54d\" stroke-width=\"9.5\"");
    o << "</g>\n";
    // BUS LINES: local loops thin, intercity lines bold and dashed; stops as white dots
    o << "<g id=\"buses\">\n";
    {
        const char* localCols[] = {"#e6194b", "#3cb44b", "#4363d8", "#911eb4", "#f58231", "#42d4f4", "#f032e6", "#9a6324"};
        const char* interCols[] = {"#d4004f", "#1a1aff", "#7a00b3"};
        int nl = 0, ni = 0;
        for (const IslandBusLine& b : w.busLines) {
            const bool inter = b.kind == "intercity";
            const std::string col = inter ? interCols[ni++ % 3] : localCols[nl++ % 8];
            o << "<g><title>" << b.name << "</title>";
            lines({b.path}, inter ? "class=\"hair\" stroke=\"" + col + "\" stroke-width=\"3.2\" stroke-dasharray=\"14 6\" opacity=\"0.9\""
                                  : "stroke=\"" + col + "\" stroke-width=\"6\" opacity=\"0.85\"");
            for (std::size_t k = 0; k < b.stops.size(); ++k)
                o << "<circle cx=\"" << b.stops[k].x << "\" cy=\"" << -b.stops[k].y << "\" r=\"" << (inter ? 28 : 12) << "\" fill=\"#fff\" stroke=\"" << col
                  << "\" stroke-width=\"" << (inter ? 8 : 5) << "\"><title>" << b.name << ": " << (k < b.stopNames.size() ? b.stopNames[k] : std::string()) << "</title></circle>";
            o << "</g>\n";
        }
    }
    o << "</g>\n";
    // SIGNS: a marker where each stands, pointing the way its traffic reads it; its legend on hover
    o << "<g id=\"signs\">\n";
    for (const IslandSign& sg : w.signs) {
        const std::string col = sg.kind == "do-not-enter" || sg.kind == "wrong-way" ? "#c1272d" : sg.kind == "route" ? "#ffffff" : "#00693f";
        const Vec2 f = sg.facing, r(f.y, -f.x);
        const Vec2 a = sg.at + f * 9.0, b = sg.at - f * 5.0 + r * 5.0, c = sg.at - f * 5.0 - r * 5.0;
        o << "<path fill=\"" << col << "\" stroke=\"#111\" stroke-width=\"1\" d=\"M" << a.x << ' ' << -a.y << "L" << b.x << ' ' << -b.y << "L" << c.x << ' ' << -c.y
          << "Z\"><title>" << sg.kind << " (" << sg.mount << "): " << sg.legend.dump() << "</title></path>\n";
    }
    o << "</g>\n";
    // LABELS
    o << "<g id=\"labels\">\n";
    for (std::size_t k = 0; k < w.sites.size(); ++k) {
        const IslandSite& st = w.sites[k];
        const double fs = w.kinds.of(st.kind).label;
        o << "<text x=\"" << st.at.x << "\" y=\"" << -st.at.y << "\" font-size=\"" << fs << "\" text-anchor=\"middle\" fill=\"#3a1026\">"
          << st.name << "</text>\n";
    }
    // a scale bar, 5 km (or 1 km close in), bottom left
    const double bar = half > 4000.0 ? 5000.0 : half > 1000.0 ? 1000.0 : 200.0;
    const double bx = x0 + W * 0.03, by = y0 + W * 0.97;
    o << "<path stroke=\"#111\" stroke-width=\"" << W * 0.004 << "\" d=\"M" << bx << ' ' << by << 'L' << bx + bar << ' ' << by << "\"/>\n";
    o << "<text x=\"" << bx << "\" y=\"" << by - W * 0.008 << "\" font-size=\"" << W * 0.014 << "\" fill=\"#111\">"
      << (bar >= 1000 ? std::to_string(static_cast<int>(bar / 1000)) + " km" : std::to_string(static_cast<int>(bar)) + " m") << "</text>\n";
    o << "</g>\n";
    // THE LEGEND (Glenn: "so we can see trails, rails, freeways etc."), top right: a row for everything drawn, its swatch
    // drawn the way the map draws it (widths held to a readable minimum)
    {
        struct Row { std::string label; std::vector<std::string> strokes; bool stop = false, sign = false; };
        std::vector<Row> rows;
        auto sw = [&](const std::string& col, double wM, const std::string& extra = std::string()) {
            std::ostringstream a;
            a << "stroke=\"" << col << "\" stroke-width=\"" << std::max(wM, W * 0.0012) << "\"" << extra;
            return a.str();
        };
        auto has = [&](const std::string& kind) { return !roadsOf(kind).empty(); };
        if (!freeway.empty())
            rows.push_back({"Freeway (bus X1 rides it)", {sw("#1f1a14", W * 0.0050), sw("#f8961a", W * 0.0042), sw("#ffffff", W * 0.0003, " stroke-dasharray=\"" + std::to_string(W * 0.002) + " " + std::to_string(W * 0.002) + "\"")}});
        if (!w.ramps.empty()) rows.push_back({"Freeway ramps", {sw("#1f1a14", W * 0.0026), sw("#fbb54d", W * 0.0020)}});
        if (has("link")) rows.push_back({"Link roads (town to freeway)", {sw("#1f1a14", W * 0.0024), sw("#fbcc33", W * 0.0018)}});
        if (has("pass")) rows.push_back({"The pass", {sw("#1f1a14", W * 0.0022), sw("#fbe43f", W * 0.0016)}});
        if (has("mountain")) rows.push_back({"Mountain road", {sw("#1f1a14", W * 0.0020), sw("#ffffff", W * 0.0014)}});
        if (has("coast")) rows.push_back({"Coast road (scenic)", {sw("#1f1a14", W * 0.0021), sw("#1fa5b0", W * 0.0015)}});
        for (const IslandMapLayer& L : view.layers) {
            if (L.label.empty() || L.lines.empty()) continue;
            char rgb[8];
            std::snprintf(rgb, sizeof rgb, "#%02x%02x%02x", static_cast<int>(L.rgb[0] * 255), static_cast<int>(L.rgb[1] * 255), static_cast<int>(L.rgb[2] * 255));
            const double wd = std::clamp(L.widthM, W * 0.0016, W * 0.0024);
            Row r{L.label, {}};
            if (L.casing) r.strokes.push_back(sw("#1f1a14", wd + W * 0.0005));
            r.strokes.push_back(sw(rgb, wd));
            if (!L.dash.empty()) r.strokes.push_back(sw("#ffffff", wd * 0.55, " stroke-dasharray=\"" + std::to_string(W * 0.0015) + " " + std::to_string(W * 0.0015) + "\""));
            rows.push_back(r);
        }
        if (w.hydro && !w.hydro->rivers().empty()) rows.push_back({"Rivers", {sw("#3372c4", W * 0.0020)}});
        // each intercity line in its own colour, as the bus lines above draw them (X1 round the island, X2 over the pass...)
        bool local = false;
        {
            const char* interCols[] = {"#d4004f", "#1a1aff", "#7a00b3"};
            int ni = 0;
            for (const IslandBusLine& b : w.busLines) {
                if (b.kind != "intercity") { local = true; continue; }
                rows.push_back({b.name + ", stop", {sw(interCols[ni++ % 3], W * 0.0008, " stroke-dasharray=\"" + std::to_string(W * 0.0028) + " " + std::to_string(W * 0.0012) + "\"")}, true});
            }
        }
        if (local) rows.push_back({"Town bus lines (a colour each), stop", {sw("#4363d8", W * 0.0009)}, true});
        if (!w.signs.empty()) rows.push_back({"Road sign (hover for its legend)", {}, false, true});
        rows.push_back({"Contours: 20 m, 100 m heavier", {sw("#3a2c1c", W * 0.0003)}});
        const double rh = W * 0.024, fs = W * 0.012, pad = W * 0.012, swL = W * 0.045;
        const double bw = W * 0.30, bh = pad * 2 + rh * static_cast<double>(rows.size() + 1);
        const double lx = x0 + W + (panel - bw) * 0.5, ly = y0 + W * 0.03;
        o << "<g id=\"legend\">\n<rect x=\"" << lx << "\" y=\"" << ly << "\" width=\"" << bw << "\" height=\"" << bh
          << "\" fill=\"#ffffff\" fill-opacity=\"0.88\" stroke=\"#333\" stroke-width=\"" << W * 0.0006 << "\" rx=\"" << W * 0.004 << "\"/>\n";
        o << "<text x=\"" << lx + pad << "\" y=\"" << ly + pad + rh * 0.65 << "\" font-size=\"" << fs * 1.25 << "\" font-weight=\"bold\" fill=\"#111\">Legend</text>\n";
        for (std::size_t i = 0; i < rows.size(); ++i) {
            const double cy = ly + pad + rh * (static_cast<double>(i) + 1.5), sx = lx + pad;
            // each swatch on a patch of the land's green, as the map shows it (local streets are near white)
            o << "<rect x=\"" << sx - W * 0.003 << "\" y=\"" << cy - rh * 0.4 << "\" width=\"" << swL + W * 0.006 << "\" height=\"" << rh * 0.8
              << "\" fill=\"#5f8a48\" rx=\"" << W * 0.002 << "\"/>\n";
            for (const std::string& st : rows[i].strokes)
                o << "<path " << st << " d=\"M" << sx << ' ' << cy << "L" << sx + swL << ' ' << cy << "\"/>\n";
            if (rows[i].stop)
                o << "<circle cx=\"" << sx + swL * 0.5 << "\" cy=\"" << cy << "\" r=\"" << W * 0.0022 << "\" fill=\"#fff\" stroke=\"#d4004f\" stroke-width=\"" << W * 0.0006 << "\"/>\n";
            if (rows[i].sign) {
                const double h = W * 0.004;
                o << "<path fill=\"#00693f\" stroke=\"#111\" stroke-width=\"" << W * 0.0002 << "\" d=\"M" << sx + swL * 0.5 + h << ' ' << cy << "L" << sx + swL * 0.5 - h * 0.6
                  << ' ' << cy - h * 0.6 << "L" << sx + swL * 0.5 - h * 0.6 << ' ' << cy + h * 0.6 << "Z\"/>\n";
            }
            o << "<text x=\"" << sx + swL + pad * 0.8 << "\" y=\"" << cy + fs * 0.35 << "\" font-size=\"" << fs << "\" fill=\"#111\">" << rows[i].label << "</text>\n";
        }
        o << "</g>\n";
    }
    o << "</svg>\n";
    std::ofstream f(svgPath);
    if (!f) return false;
    f << o.str();
    return static_cast<bool>(f);
}

namespace {
// Every place's limits rasterized on the world grid, grown `growM` (1: in or near a town). The trails and the
// coast road keep out of it.
std::vector<char> limitsRaster(const IslandWorld& w, double growM) {
    const int n = w.n;
    std::vector<char> town(static_cast<std::size_t>(n) * n, 0);
    {
        const int grow = static_cast<int>(std::ceil(growM / w.cell));
        std::vector<char> inside(town.size(), 0);
        for (const IslandSite& st : w.sites)
            for (int j = 0; j < n; ++j) {
                const double z = -w.half + j * w.cell;
                std::vector<double> xs;
                for (const auto& L : st.limits)
                    for (std::size_t k = 0; k < L.size(); ++k) {
                        const Vec2 a = L[k], b = L[(k + 1) % L.size()];
                        if ((a.y > z) != (b.y > z)) xs.push_back(a.x + (z - a.y) / (b.y - a.y) * (b.x - a.x));
                    }
                std::sort(xs.begin(), xs.end());
                for (std::size_t k = 0; k + 1 < xs.size(); k += 2)
                    for (int i = std::max(0, static_cast<int>(std::ceil((xs[k] + w.half) / w.cell))); i < n && -w.half + i * w.cell <= xs[k + 1]; ++i)
                        inside[static_cast<std::size_t>(j) * n + i] = 1;
            }
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                if (inside[static_cast<std::size_t>(j) * n + i])
                    for (int dj = -grow; dj <= grow; ++dj)
                        for (int di = -grow; di <= grow; ++di) {
                            const int u = i + di, v = j + dj;
                            if (u >= 0 && v >= 0 && u < n && v < n) town[static_cast<std::size_t>(v) * n + u] = 1;
                        }
    }
    return town;
}
}  // namespace

void planTrails(IslandWorld& w) {
    w.trails.clear();
    w.trailNames.clear();
    const int n = w.n;
    auto H = [&](int i, int j) { return static_cast<double>(w.height[static_cast<std::size_t>(std::clamp(j, 0, n - 1)) * n + std::clamp(i, 0, n - 1)]); };
    auto P = [&](int i, int j) { return Vec2(-w.half + i * w.cell, -w.half + j * w.cell); };
    const json& il = w.terrain.value("island", json::object());
    const Vec2 C(il.value("cx", 0.0), il.value("cz", 0.0));
    auto openNear = [&](Vec2 p, double reach) {   // the nearest dry point in rings round p
        if (!w.water(p.x, p.y)) return p;
        for (double r = 20.0; r <= reach; r += 20.0)
            for (int a = 0; a < 24; ++a) {
                const Vec2 c = p + Vec2(std::cos(a * 0.2618), std::sin(a * 0.2618)) * r;
                if (!w.water(c.x, c.y)) return c;
            }
        return p;
    };
    // DESTINATIONS: summits (the highest point in each 1.6 km, above 350 m, 1.5 km apart) and lakes
    struct Dest { Vec2 at; std::string name; };
    std::vector<Dest> dests;
    {
        const int step = std::max(1, static_cast<int>(100.0 / w.cell)), win = static_cast<int>(800.0 / w.cell);
        std::vector<std::pair<double, Vec2>> peaks;
        for (int j = win; j < n - win; j += step)
            for (int i = win; i < n - win; i += step) {
                const double h = H(i, j);
                if (h < 350.0) continue;
                bool top = true;
                for (int dj = -win; dj <= win && top; dj += step)
                    for (int di = -win; di <= win; di += step)
                        if (H(i + di, j + dj) > h) { top = false; break; }
                if (top) peaks.push_back({h, P(i, j)});
            }
        std::sort(peaks.begin(), peaks.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        int kept = 0;
        for (const auto& [h, p] : peaks) {
            bool far = true;
            for (const Dest& d : dests) if ((d.at - p).length() < 1500.0) far = false;
            if (!far) continue;
            dests.push_back({p, "summit " + std::to_string(static_cast<int>(std::lround(h))) + " m"});
            if (++kept >= 10) break;
        }
        if (w.hydro)
            for (const Lake& L : w.hydro->lakes()) {
                const Vec2 c((L.minX + L.maxX) * 0.5, (L.minZ + L.maxZ) * 0.5);
                dests.push_back({openNear(c, 600.0), "lake"});
            }
    }
    // THE TOWNS are out of bounds (a trail through a town stood under its buildings): every place's
    // limits rasterized on the world grid, grown 30 m
    const std::vector<char> town = limitsRaster(w, 30.0);
    auto inTown = [&](double x, double z) {
        const int i = static_cast<int>(std::lround((x + w.half) / w.cell)), j = static_cast<int>(std::lround((z + w.half) / w.cell));
        return i >= 0 && j >= 0 && i < n && j < n && town[static_cast<std::size_t>(j) * n + i];
    };
    // TRAILHEADS: each place's limits, the point facing the island's middle, stepped 60 m out
    std::vector<Vec2> heads(w.sites.size());
    std::vector<bool> has(w.sites.size(), false);
    for (std::size_t k = 0; k < w.sites.size(); ++k) {
        const IslandSite& st = w.sites[k];
        Vec2 pick = st.at;
        double best = 1e30;
        for (const auto& L : st.limits)
            for (const Vec2& q : L) { const double d = (q - C).length(); if (d < best) { best = d; pick = q; } }
        if (best >= 1e29) continue;
        Vec2 in = C - pick;
        in = in.length() > 1e-9 ? in * (1.0 / in.length()) : Vec2(0, 0);
        Vec2 hd = pick + in * 60.0;
        for (double t = 60.0; t <= 400.0 && (inTown(hd.x, hd.y) || w.water(hd.x, hd.y)); t += 20.0) hd = pick + in * t;
        heads[k] = openNear(hd, 400.0);
        has[k] = true;
    }
    TerrainRouteParams fp;
    fp.cell = 12.0; fp.maxGrade = 0.10; fp.hardGrade = 0.65; fp.gradeWeight = 260.0; fp.flatWeight = 1.0;
    fp.turnWeight = 1.5; fp.maxTurnDeg = 95.0; fp.margin = 1200.0;
    fp.blocked = [&w, &inTown](double x, double z) { return w.water(x, z) || inTown(x, z); };
    const HeightField ground = [&w](double x, double z) { return w.heightAt(x, z); };
    auto walk = [&](const Vec2& a, const Vec2& b, const std::string& name) {
        const TerrainRoute tr = routeOnTerrain(ground, a, b, fp);
        if (tr.points.size() < 2) return;
        // Chaikin once: a footpath curves, it does not zigzag cell to cell
        std::vector<Vec2> s{tr.points.front()};
        for (std::size_t k = 0; k + 1 < tr.points.size(); ++k) {
            const Vec2 p = tr.points[k], q = tr.points[k + 1];
            s.push_back(p * 0.75 + q * 0.25);
            s.push_back(p * 0.25 + q * 0.75);
        }
        s.push_back(tr.points.back());
        w.trails.push_back(std::move(s));
        w.trailNames.push_back(name);
    };
    // each trailhead to its two nearest destinations within 7 km
    for (std::size_t k = 0; k < w.sites.size(); ++k) {
        if (!has[k]) continue;
        std::vector<std::pair<double, int>> near;
        for (std::size_t d = 0; d < dests.size(); ++d) {
            const double L = (dests[d].at - heads[k]).length();
            if (L < 7000.0) near.push_back({L, static_cast<int>(d)});
        }
        std::sort(near.begin(), near.end());
        for (std::size_t m = 0; m < near.size() && m < 2; ++m)
            walk(heads[k], dests[static_cast<std::size_t>(near[m].second)].at, w.sites[k].name + " to the " + dests[static_cast<std::size_t>(near[m].second)].name);
    }
    // the long-distance path: place to place round the coast (by bearing from the middle), legs under 9 km
    std::vector<std::pair<double, int>> ring;
    for (std::size_t k = 0; k < w.sites.size(); ++k)
        if (has[k]) ring.push_back({std::atan2(heads[k].y - C.y, heads[k].x - C.x), static_cast<int>(k)});
    std::sort(ring.begin(), ring.end());
    for (std::size_t m = 0; m < ring.size(); ++m) {
        const int a = ring[m].second, b = ring[(m + 1) % ring.size()].second;
        if (a == b || (heads[static_cast<std::size_t>(a)] - heads[static_cast<std::size_t>(b)]).length() > 9000.0) continue;
        walk(heads[static_cast<std::size_t>(a)], heads[static_cast<std::size_t>(b)], "coast path " + w.sites[static_cast<std::size_t>(a)].name + " - " + w.sites[static_cast<std::size_t>(b)].name);
    }
}

// the freeway's lines: its route once there is one, else its roads as planned
static std::vector<const std::vector<Vec2>*> freewayLines(const IslandWorld& w) {
    std::vector<const std::vector<Vec2>*> out;
    if (w.freewayRoute.size() >= 2) out.push_back(&w.freewayRoute);
    else
        for (const IslandRoad& rd : w.roads) if (rd.kind == "freeway") out.push_back(&rd.points);
    return out;
}

double freewayDistance(const IslandWorld& w, const Vec2& q) {
    double best = 1e30;
    for (const std::vector<Vec2>* L : freewayLines(w))
        for (std::size_t k = 0; k + 1 < L->size(); ++k) {
            const Vec2 a = (*L)[k], ab = (*L)[k + 1] - a;
            const double t = std::clamp(dot(q - a, ab) / std::max(1e-9, dot(ab, ab)), 0.0, 1.0);
            best = std::min(best, (a + ab * t - q).length());
        }
    return best;
}

namespace {
// THE LAND'S MIDDLE: the mean of the land samples (every fourth). With the range's axis it says which side of the range
// a point is on (rangeSide).
Vec2 landMiddle(const IslandWorld& w) {
    Vec2 mid(0, 0);
    double land = 0;
    for (int j = 0; j < w.n; j += 4)
        for (int i = 0; i < w.n; i += 4)
            if (w.height[static_cast<std::size_t>(j) * w.n + i] > 0.0f) { mid += Vec2(-w.half + i * w.cell, -w.half + j * w.cell); land += 1; }
    return land > 0 ? mid * (1.0 / land) : mid;
}
int rangeSide(const IslandWorld& w, const Vec2& mid, const Vec2& q) {
    const Vec2 d = q - mid;
    return w.axis.x * d.y - w.axis.y * d.x > 0 ? 1 : -1;
}
}  // namespace

std::vector<ShoreSite> findBeachSites(const IslandWorld& w, const ShoreRule& r) {
    const int n = w.n;
    const double cell = w.cell;
    auto H = [&](int i, int j) { return static_cast<double>(w.height[static_cast<std::size_t>(std::clamp(j, 0, n - 1)) * n + std::clamp(i, 0, n - 1)]); };
    auto P = [&](int i, int j) { return Vec2(-w.half + i * cell, -w.half + j * cell); };
    auto buildableAt = [&](const Vec2& q) {
        const int i = static_cast<int>(std::lround((q.x + w.half) / cell)), j = static_cast<int>(std::lround((q.y + w.half) / cell));
        return i >= 0 && j >= 0 && i < n && j < n && w.buildable[static_cast<std::size_t>(j) * n + i] != 0;
    };
    const Vec2 mid = landMiddle(w);   // which side a shore is on

    // 1. THE SHORE: land beside the sea, and whether it is gentle; the buildable share behind each
    struct Shore { Vec2 p, inland; bool gentle; double back; };
    std::vector<Shore> shore;
    for (int j = 1; j + 1 < n; ++j)
        for (int i = 1; i + 1 < n; ++i) {
            if (H(i, j) < 0.0) continue;
            if (H(i + 1, j) >= 0.0 && H(i - 1, j) >= 0.0 && H(i, j + 1) >= 0.0 && H(i, j - 1) >= 0.0) continue;
            const Vec2 g(H(i + 3, j) - H(i - 3, j), H(i, j + 3) - H(i, j - 3));   // uphill, over six cells
            if (g.length() < 1e-6) continue;
            Shore c;
            c.p = P(i, j);
            c.inland = normalize(g);
            c.gentle = w.heightAt(c.p.x + c.inland.x * r.riseAt, c.p.y + c.inland.y * r.riseAt) <= r.maxRise &&
                       w.heightAt(c.p.x + c.inland.x * r.riseAt * 0.5, c.p.y + c.inland.y * r.riseAt * 0.5) <= r.maxRise * 0.75 &&
                       w.heightAt(c.p.x - c.inland.x * r.offshoreAt, c.p.y - c.inland.y * r.offshoreAt) >= r.minOffshore &&
                       !(w.hydro && w.hydro->isWet(c.p.x, c.p.y, 30.0));
            int in = 0, of = 0;
            for (double d = 60.0; d <= r.backDepth; d += 40.0, ++of) in += buildableAt(c.p + c.inland * d) ? 1 : 0;
            c.back = of ? static_cast<double>(in) / of : 0.0;
            shore.push_back(c);
        }
    // 2. EACH GENTLE CELL'S STRETCH: the gentle coast within shoreReach, and the mean ground behind it (bucketed)
    const double bucket = r.shoreReach;
    std::map<std::pair<int, int>, std::vector<int>> buckets;
    auto key = [&](const Vec2& q) { return std::make_pair(static_cast<int>(std::floor(q.x / bucket)), static_cast<int>(std::floor(q.y / bucket))); };
    for (int k = 0; k < static_cast<int>(shore.size()); ++k)
        if (shore[static_cast<std::size_t>(k)].gentle) buckets[key(shore[static_cast<std::size_t>(k)].p)].push_back(k);
    std::vector<ShoreSite> all;
    for (const Shore& c : shore) {
        if (!c.gentle) continue;
        bool clear = true;
        for (const IslandSite& s : w.sites) clear = clear && (s.at - c.p).length() >= s.radius + r.clearOfPlaces;
        if (!clear) continue;
        const auto [bx, bz] = key(c.p);
        int cnt = 0;
        double back = 0;
        Vec2 sum(0, 0);
        for (int dx = -1; dx <= 1; ++dx)
            for (int dz = -1; dz <= 1; ++dz) {
                auto it = buckets.find({bx + dx, bz + dz});
                if (it == buckets.end()) continue;
                for (int k : it->second) {
                    const Shore& o = shore[static_cast<std::size_t>(k)];
                    if ((o.p - c.p).length() > r.shoreReach) continue;
                    ++cnt;
                    back += o.back;
                    sum += o.p;
                }
            }
        const double len = cnt * cell;
        if (len < r.minShore || cnt == 0) continue;
        ShoreSite s;
        s.at = sum * (1.0 / cnt);   // the stretch's middle (a candidate on a bend sits on its sand, not off it)
        s.inland = c.inland;
        s.shore = len;
        s.back = back / cnt;
        if (s.back < r.minBack) continue;
        s.toFreeway = freewayDistance(w, s.at);
        s.side = rangeSide(w, mid, s.at);
        s.score = std::min(1.0, len / (2.0 * r.shoreReach)) * s.back *
                  (s.toFreeway <= r.freewayReach ? 1.0 : std::max(0.4, r.freewayReach / s.toFreeway));
        all.push_back(s);
    }
    // 3. THE CANDIDATES: the best, spaced; ties to the earlier (the grid's order)
    std::stable_sort(all.begin(), all.end(), [](const ShoreSite& a, const ShoreSite& b) { return a.score > b.score; });
    std::vector<ShoreSite> out;
    for (const ShoreSite& s : all) {
        if (static_cast<int>(out.size()) >= r.candidates) break;
        bool spaced = true;
        for (const ShoreSite& o : out) spaced = spaced && (o.at - s.at).length() >= r.spacing;
        if (spaced) out.push_back(s);
    }
    // 4. THE PICKS: the best each side of the range, when they are far enough apart; else the best two that are
    int a = -1, b = -1;
    for (int k = 0; k < static_cast<int>(out.size()); ++k) {
        if (out[static_cast<std::size_t>(k)].side > 0 && a < 0) a = k;
        if (out[static_cast<std::size_t>(k)].side < 0 && b < 0) b = k;
    }
    if (a < 0 || b < 0 || (out[static_cast<std::size_t>(a)].at - out[static_cast<std::size_t>(b)].at).length() < r.apart) {
        a = out.empty() ? -1 : 0;
        b = -1;
        for (int k = 1; k < static_cast<int>(out.size()) && b < 0; ++k)
            if ((out[static_cast<std::size_t>(k)].at - out[0].at).length() >= r.apart) b = k;
    }
    if (a >= 0) out[static_cast<std::size_t>(a)].pick = true;
    if (b >= 0) out[static_cast<std::size_t>(b)].pick = true;
    return out;
}

std::vector<FoothillSite> findFoothillSites(const IslandWorld& w, const FoothillRule& r) {
    const int n = w.n;
    const double cell = w.cell;
    const Vec2 mid = landMiddle(w);
    // THE BROAD SURFACE (the ground over the town's disc, blurred) and the ROUGHNESS off it (mean, over the disc): the
    // regrade keeps the first and cuts and fills the second
    const int rd = std::max(1, static_cast<int>(std::lround(0.5 * r.radius / cell)));
    const std::vector<float> broad = boxBlurGrid(w.height, n, rd, 3);
    std::vector<float> off(w.height.size());
    for (std::size_t k = 0; k < off.size(); ++k) off[k] = std::abs(w.height[k] - broad[k]);
    const std::vector<float> rough = boxBlurGrid(off, n, rd, 3);
    // HOW FAR FROM THE SEA (m)
    std::vector<float> sea(static_cast<std::size_t>(n) * n);
    for (std::size_t k = 0; k < sea.size(); ++k) sea[k] = w.height[k] < 0.0f ? 0.0f : 1e9f;
    chamferSweepGrid(sea, n, static_cast<float>(cell), static_cast<float>(cell * 1.41421356));
    auto at = [&](const std::vector<float>& g, int i, int j) { return static_cast<double>(g[static_cast<std::size_t>(std::clamp(j, 0, n - 1)) * n + std::clamp(i, 0, n - 1)]); };
    // the cities, by side
    std::vector<int> cities;
    for (int k = 0; k < static_cast<int>(w.sites.size()); ++k)
        if (w.kinds.of(w.sites[static_cast<std::size_t>(k)].kind).naming == "city") cities.push_back(k);
    std::vector<FoothillSite> all;
    const int dg = std::max(1, static_cast<int>(std::lround(r.radius / cell)));
    for (int j = 2; j + 2 < n; j += 2)
        for (int i = 2; i + 2 < n; i += 2) {
            const double h = at(broad, i, j);
            if (h < r.minHeight || h > r.maxHeight || at(sea, i, j) < r.minFromSea) continue;
            const Vec2 p(-w.half + i * cell, -w.half + j * cell);
            const Vec2 g((at(broad, i + dg, j) - at(broad, i - dg, j)) / (2.0 * dg * cell), (at(broad, i, j + dg) - at(broad, i, j - dg)) / (2.0 * dg * cell));
            const double grade = g.length();
            if (grade > r.maxGrade || grade < 1e-6) continue;
            FoothillSite c;
            c.at = p;
            c.uphill = g * (1.0 / grade);
            c.rise = w.smoothAt(p.x + c.uphill.x * r.riseAt, p.y + c.uphill.y * r.riseAt) - h;
            if (c.rise < r.minRise) continue;
            bool clear = true;
            for (const IslandSite& s : w.sites) clear = clear && (s.at - p).length() >= s.radius + r.clearOfPlaces;
            for (int q = 0; q < 12 && clear; ++q) {   // no water on its disc
                const double ang = 2.0 * 3.14159265358979 * q / 12.0;
                clear = !w.water(p.x + std::cos(ang) * r.radius, p.y + std::sin(ang) * r.radius);
            }
            if (!clear || w.water(p.x, p.y) || (w.hydro && w.hydro->isWet(p.x, p.y, r.radius * 0.5))) continue;
            c.toFreeway = freewayDistance(w, p);
            if (c.toFreeway < r.freewayClear) continue;
            for (const IslandRoad& rd : w.roads)   // off the pass: its high road is a way over of its own
                for (std::size_t k = 0; rd.kind == "pass" && clear && k + 1 < rd.points.size(); ++k)
                    clear = distToSegment(p, rd.points[k], rd.points[k + 1]) >= r.passClear;
            if (!clear) continue;
            c.height = h;
            c.grade = grade;
            c.roughness = at(rough, i, j);
            c.side = rangeSide(w, mid, p);
            double fd = 1e30;
            for (int k : cities) {
                const IslandSite& s = w.sites[static_cast<std::size_t>(k)];
                if (rangeSide(w, mid, s.at) == c.side) continue;
                if ((s.at - p).length() < fd) { fd = (s.at - p).length(); c.farCity = k; }
            }
            if (c.farCity < 0) continue;
            c.score = std::clamp(1.0 - grade / r.maxGrade, 0.0, 1.0) * (1.0 / (1.0 + c.roughness / 6.0)) *
                      (c.toFreeway <= r.freewayReach ? 1.0 : std::max(0.4, r.freewayReach / c.toFreeway));
            all.push_back(c);
        }
    std::stable_sort(all.begin(), all.end(), [](const FoothillSite& a, const FoothillSite& b) { return a.score > b.score; });
    std::vector<FoothillSite> out;
    for (const FoothillSite& c : all) {
        if (static_cast<int>(out.size()) >= r.candidates) break;
        bool spaced = true;
        for (const FoothillSite& o : out) spaced = spaced && (o.at - c.at).length() >= r.spacing;
        if (spaced) out.push_back(c);
    }
    for (int side : {1, -1})
        for (FoothillSite& c : out)
            if (c.side == side) { c.pick = true; break; }
    return out;
}

namespace {
int planCoastRoadOnce(IslandWorld& w, int fromSite, const Vec2& via, int toSite, const CoastRoadRule& r, std::string* why);
}

int planCoastRoad(IslandWorld& w, int fromSite, const Vec2& via, int toSite, const CoastRoadRule& r, std::string* why) {
    const int ri = planCoastRoadOnce(w, fromSite, via, toSite, r, why);
    if (ri >= 0 || !r.clearEnds) return ri;
    CoastRoadRule asIs = r;   // its ends clear of the freeway found no way (they were on its inland side): as they are
    asIs.clearEnds = false;
    return planCoastRoadOnce(w, fromSite, via, toSite, asIs, why);
}

namespace {
int planCoastRoadOnce(IslandWorld& w, int fromSite, const Vec2& via, int toSite, const CoastRoadRule& r, std::string* why) {
    const int n = w.n;
    const double cell = w.cell;
    // HOW FAR FROM THE SEA each cell is (m): a two-pass chamfer from the sea's cells
    std::vector<float> sea(static_cast<std::size_t>(n) * n, 0.0f);
    {
        const float big = 1e9f, a1 = static_cast<float>(cell), a2 = static_cast<float>(cell * 1.41421356);
        for (std::size_t k = 0; k < sea.size(); ++k) sea[k] = w.height[k] < 0.0f ? 0.0f : big;
        chamferSweepGrid(sea, n, a1, a2);
    }
    auto idx = [&](double x, double z) {
        const int i = static_cast<int>(std::lround((x + w.half) / cell)), j = static_cast<int>(std::lround((z + w.half) / cell));
        return i >= 0 && j >= 0 && i < n && j < n ? static_cast<long>(j) * n + i : -1L;
    };
    auto seaDist = [&](double x, double z) { const long k = idx(x, z); return k < 0 ? 0.0 : static_cast<double>(sea[static_cast<std::size_t>(k)]); };
    const std::vector<char> town = limitsRaster(w, 30.0);
    auto inTown = [&](double x, double z) { const long k = idx(x, z); return k >= 0 && town[static_cast<std::size_t>(k)]; };
    // THE FREEWAY'S CORRIDOR, `freewayClear` either side of its line (or, where the shore pinches it, `freewayHold`), on
    // the router's grid: out of the band -- a coast road that wove across it was a pair of bridges and a freeway heaved
    // over them -- unless no way round it exists
    const double fc = r.cell;
    // THE ISLAND LOOP's line, as islandRailLoop will lay it: the carriageway on the towns' side, offset outward (the
    // rail is laid after the roads, on the graph; the freeway's line and its offsets are all there is of it yet)
    const double railLine = IslandSceneOptions{}.carriage + IslandRailOptions{}.offset;
    const double freewayHold = railLine + r.railClear;
    const int fn = static_cast<int>(std::ceil(2.0 * w.half / fc)) + 1;
    std::vector<float> freeway(static_cast<std::size_t>(fn) * fn, 1e9f);   // m to the freeway's line, near it
    for (const std::vector<Vec2>* L : freewayLines(w))
        for (std::size_t k = 0; k + 1 < L->size(); ++k) {
            const Vec2 p0 = (*L)[k], ab = (*L)[k + 1] - p0;
            const int steps = std::max(1, static_cast<int>(ab.length() / (fc * 0.5)));
            const int rr = static_cast<int>(std::ceil(std::max(r.freewayClear, freewayHold) / fc));
            for (int t = 0; t <= steps; ++t) {
                const Vec2 c = p0 + ab * (static_cast<double>(t) / steps);
                const int ci = static_cast<int>(std::lround((c.x + w.half) / fc)), cj = static_cast<int>(std::lround((c.y + w.half) / fc));
                for (int dj = -rr; dj <= rr; ++dj)
                    for (int di = -rr; di <= rr; ++di) {
                        const int i = ci + di, j = cj + dj;
                        if (i < 0 || j < 0 || i >= fn || j >= fn) continue;
                        float& d = freeway[static_cast<std::size_t>(j) * fn + i];
                        d = std::min(d, static_cast<float>((Vec2(i * fc - w.half, j * fc - w.half) - c).length()));
                    }
            }
        }
    double keepOff = r.freewayClear, back = r.back;
    auto freewayAt = [&](double x, double z) {
        const int i = static_cast<int>(std::lround((x + w.half) / fc)), j = static_cast<int>(std::lround((z + w.half) / fc));
        return i >= 0 && j >= 0 && i < fn && j < fn ? static_cast<double>(freeway[static_cast<std::size_t>(j) * fn + i]) : 1e9;
    };
    auto onFreeway = [&](double x, double z) { return freewayAt(x, z) < keepOff; };
    // on the loop's line (either side of the freeway: the towns' is the one that counts), while the freeway holds
    auto onRail = [&](double x, double z) { return keepOff > 0.0 && std::fabs(freewayAt(x, z) - railLine) < r.railClear; };
    // EACH END: the place's limits nearest the beach CLEAR OF THE FREEWAY'S CORRIDOR (a town's limits run to the freeway: an end there was
    // reached from the town's streets over the rail loop and left over it again, outside Ivycombe), stepped out of the
    // town toward it; any of its limits when none are (or `clearEnds` is off: a caller's retry when the clear end found
    // no way, on the freeway's inland side)
    auto endOf = [&](int site) {
        const IslandSite& s = w.sites.at(static_cast<std::size_t>(site));
        Vec2 best = s.at;
        double bd = 1e30;
        for (const bool clear : {r.clearEnds, false}) {
            for (const auto& L : s.limits)
                for (const Vec2& q : L)
                    if ((!clear || freewayAt(q.x, q.y) >= freewayHold) && (q - via).length() < bd) { bd = (q - via).length(); best = q; }
            if (bd < 1e30) break;
        }
        const Vec2 out = normalize(via - best);
        Vec2 e = best;
        for (double t = 0.0; t <= 400.0 && (inTown(e.x, e.y) || w.water(e.x, e.y)); t += 20.0) e = best + out * t;
        return e;
    };
    const Vec2 a = endOf(fromSite), b = endOf(toSite);
    // THE BAND: behind the sand, within reach of the sea; near an end the road may leave it to meet the town
    TerrainRouteParams rp;
    rp.cell = r.cell; rp.maxGrade = r.maxGrade; rp.hardGrade = r.hardGrade; rp.gradeWeight = 600.0; rp.turnWeight = 8.0;
    rp.maxTurnDeg = 60.0; rp.margin = 900.0;
    auto bandBlocked = [&](double x, double z) {
        if (w.water(x, z)) return true;
        const Vec2 q(x, z);
        if ((q - a).length() < r.endFree || (q - b).length() < r.endFree)
            return (inTown(x, z) || onRail(x, z)) && (q - a).length() > 60.0 && (q - b).length() > 60.0;
        const double d = seaDist(x, z);
        return inTown(x, z) || d < back || d > r.reach || onFreeway(x, z);
    };
    rp.blocked = bandBlocked;
    // A RIVER IS CROSSED, NOT FOLLOWED: a run along its water (or a straight line tightened along it) took a road
    // under it, with no bridge -- a long wet run reads as a road beside the river (island_scene's riverFloors)
    auto wet = [&](double x, double z) { return w.hydro && w.hydro->distanceToRiver(x, z, r.riverMargin + 1.0) < r.riverMargin; };
    rp.penalty = [&](double x, double z) { return wet(x, z) ? r.riverWeight : 0.0; };
    const HeightField ground = [&w](double x, double z) { return w.heightAt(x, z); };
    // the beach's own point: the nearest to it on the guide line, in rings round it (a bay's middle is out on
    // its water, where no gradient leads inland)
    Vec2 v = via;
    {
        double best = 1e30;
        for (double rr = 0.0; rr <= 800.0; rr += cell)
            for (int k = 0; k < std::max(1, static_cast<int>(rr / cell * 6.0)); ++k) {
                const double ang = 2.0 * kPi * k / std::max(1, static_cast<int>(rr / cell * 6.0));
                const Vec2 q = via + Vec2(std::cos(ang), std::sin(ang)) * rr;
                if (w.water(q.x, q.y) || inTown(q.x, q.y)) continue;
                const double off = std::fabs(seaDist(q.x, q.y) - r.guide) + 0.25 * rr;
                if (off < best) { best = off; v = q; }
            }
    }
    // THE GUIDE: from each end, walk along the line `guide` metres behind the shore toward the beach -- a step
    // along the contour of the sea's distance (across its gradient, the way that heads for the beach), then back
    // onto the line -- dropping a waypoint every `step`
    auto grad = [&](const Vec2& q) {
        const Vec2 g(seaDist(q.x + cell, q.y) - seaDist(q.x - cell, q.y), seaDist(q.x, q.y + cell) - seaDist(q.x, q.y - cell));
        return g.length() < 1e-9 ? Vec2(0, 0) : normalize(g);
    };
    auto onGuide = [&](Vec2 q) {
        for (int k = 0; k < 12; ++k) {
            const Vec2 g = grad(q);
            const double off = r.guide - seaDist(q.x, q.y);
            if (std::fabs(off) < cell || g.length() < 0.5) break;
            q = q + g * std::clamp(off, -120.0, 120.0);
        }
        return q;
    };
    auto walkTo = [&](const Vec2& from, const Vec2& to) {
        std::vector<Vec2> pts{from};
        Vec2 q = onGuide(from);
        int away = 0;
        double nearest = (q - to).length();
        std::size_t kept = pts.size();   // the points up to the last step that got on
        for (int k = 0; k < 80 && (q - to).length() > r.step * 1.5; ++k) {
            const Vec2 g = grad(q);
            Vec2 t(-g.y, g.x);
            if (dot(t, to - q) < 0) t = t * -1.0;
            if (g.length() < 0.5) t = normalize(to - q);
            const Vec2 nq = onGuide(q + t * r.step);
            // round a bend the line may head away for a step or two; three in a row that get no nearer than its
            // nearest yet (by a quarter step), it has turned for good (a headland's far side) or is pacing back and
            // forth across a bay's contour: straight on from the last step that got on
            const bool on = (nq - to).length() < nearest - 0.25 * r.step;
            away = on ? 0 : away + 1;
            if (away >= 3) { pts.resize(kept); break; }
            nearest = std::min(nearest, (nq - to).length());
            q = nq;
            if (!inTown(q.x, q.y) && !w.water(q.x, q.y)) pts.push_back(q);
            if (on) kept = pts.size();
        }
        pts.push_back(to);
        return pts;
    };
    std::vector<Vec2> way = walkTo(a, v);
    {
        std::vector<Vec2> back = walkTo(b, v);   // from the far end toward the beach, then reversed
        std::reverse(back.begin(), back.end());
        way.insert(way.end(), back.begin() + 1, back.end());
    }
    IslandRoad rd;
    rd.kind = "coast";
    rd.from = fromSite;
    rd.to = toSite;
    // a waypoint in the freeway's corridor is stepped off it along the shore's gradient (seaward first, the band's side)
    for (std::size_t k = 1; k + 1 < way.size(); ++k) {
        Vec2 q = way[k];
        for (double t = 0.0; t <= 2.0 * r.freewayClear && onFreeway(q.x, q.y); t += fc) q = q - grad(q) * fc;
        if (!onFreeway(q.x, q.y) && !w.water(q.x, q.y)) way[k] = q;
    }
    for (std::size_t k = 0; k + 1 < way.size(); ++k) {
        TerrainRoute leg = routeOnTerrain(ground, way[k], way[k + 1], rp);
        // pinched between the freeway and the sand: nearer it (just past the rail loop beside it), then down by the
        // sand too (a road on the shore's edge), and only then across both
        for (const auto& [off, bk] : {std::pair<double, double>{freewayHold, r.back}, {freewayHold, r.pinchedBack}, {0.0, r.back}}) {
            if (leg.points.size() >= 2) break;
            keepOff = off;
            back = bk;
            leg = routeOnTerrain(ground, way[k], way[k + 1], rp);
        }
        keepOff = r.freewayClear;
        back = r.back;
        if (leg.points.size() < 2) {
            if (why) {
                char b[160];
                std::snprintf(b, sizeof b, "no way from (%.0f, %.0f) to (%.0f, %.0f), waypoint %zu of %zu", way[k].x, way[k].y, way[k + 1].x,
                              way[k + 1].y, k + 1, way.size() - 1);
                *why = b;
            }
            return -1;
        }
        rd.points.insert(rd.points.end(), leg.points.begin() + (rd.points.empty() ? 0 : 1), leg.points.end());
    }
    finishRoad(rd, ground, [&](double x, double z) { return bandBlocked(x, z) || wet(x, z); });
    w.roads.push_back(rd);
    return static_cast<int>(w.roads.size()) - 1;
}
}  // namespace

std::vector<Vec2> stripGround(const IslandWorld& w, const IslandSite& s) {
    const SettlementKind& sk = w.kinds.of(s.kind);
    if (!sk.strip || s.spine.size() < 2) return {};
    const double land = sk.stripRow * (s.rows > 0 ? s.rows : sk.stripRows) + 25.0;     // (the depth addBeachTown fits)
    // (a sidewalk's width past its street; a strip with rows both sides of its street, as far out that side too)
    const double sea = sk.stripBoth ? land : (sk.stripPromenade > 0.0 ? sk.stripPromenade : 0.0) + 8.0;
    std::vector<Vec2> seaSide, landSide;
    for (std::size_t i = 0; i < s.spine.size(); ++i) {
        const Vec2 tv = s.spine[std::min(i + 1, s.spine.size() - 1)] - s.spine[i > 0 ? i - 1 : 0];
        Vec2 m = tv.length() > 1e-9 ? Vec2(-tv.y, tv.x) * (1.0 / tv.length()) : s.inland;
        if (dot(m, s.inland) < 0) m = m * -1.0;
        seaSide.push_back(s.spine[i] - m * sea);
        landSide.push_back(s.spine[i] + m * land);
    }
    seaSide.insert(seaSide.end(), landSide.rbegin(), landSide.rend());
    return seaSide;
}

int addBeachTown(IslandWorld& w, const Vec2& beach, const std::string& kind, const std::string& name, std::string* why) {
    auto fail = [&](const std::string& m) { if (why) *why = m; return -1; };
    const SettlementKind& sk = w.kinds.of(kind);
    // THE WAY INLAND at the beach: uphill, over 120 m
    auto uphill = [&](const Vec2& p) {
        const double d = 60.0;
        const Vec2 g(w.heightAt(p.x + d, p.y) - w.heightAt(p.x - d, p.y), w.heightAt(p.x, p.y + d) - w.heightAt(p.x, p.y - d));
        return g.length() > 1e-9 ? normalize(g) : Vec2(1, 0);
    };
    const Vec2 in0 = uphill(beach), along(-in0.y, in0.x);
    // ITS NEIGHBOURS: the nearest coastal place each way along the shore
    int left = -1, right = -1;
    double dl = 1e30, dr = 1e30;
    for (int si = 0; si < static_cast<int>(w.sites.size()); ++si) {
        const IslandSite& st = w.sites[static_cast<std::size_t>(si)];
        if (!st.coastal || st.limits.empty()) continue;
        const Vec2 d = st.at - beach;
        const double dd = d.length();
        if (dot(d, along) > 0) { if (dd < dl) { dl = dd; left = si; } }
        else if (dd < dr) { dr = dd; right = si; }
    }
    if (left < 0 || right < 0) return fail("no coastal place one way along the shore");
    std::string rwhy;
    const CoastRoadRule cr;
    const int ri = planCoastRoad(w, left, beach, right, cr, &rwhy);
    if (ri < 0) return fail("no coast road: " + rwhy);
    const std::vector<Vec2> P = w.roads[static_cast<std::size_t>(ri)].points;
    // THE SPINE: the road's `stripLength` round its point nearest the beach, kept 150 m off either end
    std::vector<double> st{0.0};
    for (std::size_t i = 1; i < P.size(); ++i) st.push_back(st.back() + (P[i] - P[i - 1]).length());
    std::size_t mid = 0;
    double bd = 1e30;
    for (std::size_t i = 0; i < P.size(); ++i)
        if ((P[i] - beach).length() < bd) { bd = (P[i] - beach).length(); mid = i; }
    const double half = sk.stripLength * 0.5;
    const double s0 = std::max(150.0, st[mid] - half), s1 = std::min(st.back() - 150.0, st[mid] + half);
    if (s1 - s0 < 200.0) { w.roads.erase(w.roads.begin() + ri); return fail("the coast road is too short for a town between its places"); }
    auto at = [&](double sv) {
        const std::size_t i = std::min<std::size_t>(P.size() - 2, static_cast<std::size_t>(std::upper_bound(st.begin(), st.end(), sv) - st.begin()) - 1);
        const double t = std::clamp((sv - st[i]) / std::max(1e-9, st[i + 1] - st[i]), 0.0, 1.0);
        return P[i] + (P[i + 1] - P[i]) * t;
    };
    std::vector<Vec2> spine{at(s0)}, legA, legB;
    for (std::size_t i = 0; i < P.size(); ++i) {
        if (st[i] <= s0) legA.push_back(P[i]);
        else if (st[i] < s1) spine.push_back(P[i]);
        else legB.push_back(P[i]);
    }
    spine.push_back(at(s1));
    legA.push_back(at(s0));
    legB.insert(legB.begin(), at(s1));
    // the way inland along the spine: the side its sea is not
    const Vec2 sm = at(0.5 * (s0 + s1)), t = at(std::min(s1, 0.5 * (s0 + s1) + 20.0)) - at(std::max(s0, 0.5 * (s0 + s1) - 20.0));
    Vec2 n = t.length() > 1e-9 ? Vec2(-t.y, t.x) * (1.0 / t.length()) : in0;
    if (w.heightAt(sm.x + n.x * 120.0, sm.y + n.y * 120.0) < w.heightAt(sm.x - n.x * 120.0, sm.y - n.y * 120.0)) n = n * -1.0;
    // ITS DEPTH: as many of its kind's rows as keep the strip's back (the last row's blocks, 25 m on) the coast road's
    // clearance off the freeway -- a strip that ran on inland bridged its streets over the freeway and heaved it up
    int rows = sk.stripRows;
    for (bool clear = false; rows > 1 && !clear; ) {
        clear = true;
        const double depth = sk.stripRow * rows + 25.0;
        for (std::size_t i = 0; i < spine.size() && clear; ++i) {
            const Vec2 tv = spine[std::min(i + 1, spine.size() - 1)] - spine[i > 0 ? i - 1 : 0];
            Vec2 m = tv.length() > 1e-9 ? Vec2(-tv.y, tv.x) * (1.0 / tv.length()) : n;
            if (dot(m, n) < 0) m = m * -1.0;
            for (double off = 0.0; off <= depth && clear; off += 20.0) clear = freewayDistance(w, spine[i] + m * off) >= cr.freewayClear;
        }
        if (!clear) --rows;
    }
    // THE SITE, at the end of the list (every other place keeps its index, and so its seed)
    IslandSite s;
    s.kind = sk.name;
    s.name = name;
    s.spine = spine;
    s.inland = n;
    s.beach = beach;
    s.rows = rows;
    s.at = sm + n * (sk.stripRow * rows * 0.5);
    s.radius = std::clamp(0.5 * (s1 - s0), sk.radiusMin, sk.radiusMax);
    s.elevation = w.heightAt(s.at.x, s.at.y);
    s.coastal = true;
    w.sites.push_back(s);
    const int site = static_cast<int>(w.sites.size()) - 1;
    nameSites(w);
    // THE ROAD becomes its two legs: each place to the town (the spine is the town's own street now)
    IslandRoad a = w.roads[static_cast<std::size_t>(ri)], b = a;
    a.points = legA; a.to = site;
    b.points = legB; b.from = site;
    const HeightField ground = [&w](double x, double z) { return w.heightAt(x, z); };
    for (IslandRoad* r : {&a, &b}) {
        const TerrainRoute m = measureRoute(ground, r->points);
        r->length = m.length; r->climb = m.climb; r->worstGrade = m.worstGrade;
    }
    w.roads[static_cast<std::size_t>(ri)] = a;
    w.roads.push_back(b);
    return site;
}

void regradePlace(IslandWorld& w, const std::vector<Vec2>& outline, const SettlementKind& k) {
    if (!k.regrade || outline.size() < 3) return;
    Regrade g;
    g.outline = outline;
    g.blur = k.regradeBlur; g.maxSlope = k.regradeMaxSlope; g.terrace = k.regradeTerrace; g.bank = k.regradeBank; g.feather = k.regradeFeather;
    if (!w.terrain.contains("regrade") || !w.terrain["regrade"].is_array()) w.terrain["regrade"] = json::array();
    w.terrain["regrade"].push_back(regradeToJson(g));
    // the plan's ground again where it changed: the outline's box and the feather (as planIsland sampled it)
    json block = w.terrain;
    if (!block.contains("seaLevel")) block["seaLevel"] = 0.0;
    TerrainParams tp = readTerrainParams(block);
    if (block.value("erode", false)) tp.erodedBase = erodedForTerrain(block);
    const Noise nz(block.value("seed", 0u));
    double lx = 1e30, lz = 1e30, hx = -1e30, hz = -1e30;
    for (const Vec2& q : outline) { lx = std::min(lx, q.x); lz = std::min(lz, q.y); hx = std::max(hx, q.x); hz = std::max(hz, q.y); }
    const double pad = g.feather + w.cell;
    const int i0 = std::clamp(static_cast<int>(std::floor((lx - pad + w.half) / w.cell)), 0, w.n - 1), i1 = std::clamp(static_cast<int>(std::ceil((hx + pad + w.half) / w.cell)), 0, w.n - 1);
    const int j0 = std::clamp(static_cast<int>(std::floor((lz - pad + w.half) / w.cell)), 0, w.n - 1), j1 = std::clamp(static_cast<int>(std::ceil((hz + pad + w.half) / w.cell)), 0, w.n - 1);
    parallelRows(j1 - j0 + 1, [&](int r) {
        const int j = j0 + r;
        for (int i = i0; i <= i1; ++i)
            w.height[static_cast<std::size_t>(j) * w.n + i] = static_cast<float>(terrainHeight(tp, nz, -w.half + i * w.cell, -w.half + j * w.cell));
    });
    smoothIslandGround(w);
}

int addFoothillTown(IslandWorld& w, const FoothillSite& c, const std::string& kind, const std::string& name) {
    const SettlementKind& sk = w.kinds.of(kind);
    IslandSite s;
    s.kind = sk.name;
    s.name = name;
    s.at = c.at;
    s.radius = std::clamp(FoothillRule{}.radius * sk.radiusScale, sk.radiusMin, sk.radiusMax);
    s.elevation = c.height;
    s.flatArea = kPi * s.radius * s.radius;
    w.sites.push_back(s);
    const int site = static_cast<int>(w.sites.size()) - 1;
    nameSites(w);
    // its disc of ground levelled, and the margin round it its outer streets reach
    std::vector<Vec2> disc;
    for (int q = 0; q < 32; ++q) {
        const double ang = 2.0 * kPi * q / 32.0;
        disc.push_back(c.at + Vec2(std::cos(ang), std::sin(ang)) * (s.radius + sk.regradeMargin));
    }
    regradePlace(w, disc, sk);
    w.sites[static_cast<std::size_t>(site)].elevation = w.heightAt(c.at.x, c.at.y);
    return site;
}

int planHighRoad(IslandWorld& w, int fromSite, int toSite, double passClear, std::string* why) {
    auto fail = [&](const std::string& m) { if (why) *why = m; return -1; };
    if (fromSite < 0 || toSite < 0) return fail("no town or no city");
    const IslandSite& A = w.sites[static_cast<std::size_t>(fromSite)];
    const IslandSite& B = w.sites[static_cast<std::size_t>(toSite)];
    const int n = w.n;
    const double cell = w.cell;
    // HOW FAR FROM THE PASS (m), on the plan's grid: a chamfer from the pass's (and any high road's) cells
    std::vector<float> fromPass(static_cast<std::size_t>(n) * n, 1e9f);
    for (const IslandRoad& rd : w.roads) {
        if (rd.kind != "pass") continue;
        for (std::size_t k = 0; k + 1 < rd.points.size(); ++k) {
            const Vec2 a = rd.points[k], b = rd.points[k + 1];
            const int m = std::max(1, static_cast<int>(std::ceil((b - a).length() / (0.5 * cell))));
            for (int t = 0; t <= m; ++t) {
                const Vec2 q = a + (b - a) * (static_cast<double>(t) / m);
                const int i = static_cast<int>(std::lround((q.x + w.half) / cell)), j = static_cast<int>(std::lround((q.y + w.half) / cell));
                if (i >= 0 && j >= 0 && i < n && j < n) fromPass[static_cast<std::size_t>(j) * n + i] = 0.0f;
            }
        }
    }
    chamferSweepGrid(fromPass, n, static_cast<float>(cell), static_cast<float>(cell * 1.41421356));
    auto passDist = [&](double x, double z) {
        const int i = std::clamp(static_cast<int>(std::lround((x + w.half) / cell)), 0, n - 1), j = std::clamp(static_cast<int>(std::lround((z + w.half) / cell)), 0, n - 1);
        return static_cast<double>(fromPass[static_cast<std::size_t>(j) * n + i]);
    };
    // THE SADDLE: along the range's spine near the line from the town to the city, the lowest dry ground within 300 m
    // across it that is `passClear` off the pass
    const TerrainParams tp = readTerrainParams(w.terrain);
    Vec2 saddle;
    double low = 1e30;
    const std::size_t m = tp.rangeSpine.size();
    for (std::size_t k = 0; k < m; ++k) {
        const Vec2 q(tp.rangeSpine[k].x, tp.rangeSpine[k].z);
        if (distToSegment(q, A.at, B.at) > 3000.0) continue;
        const Vec3 d3 = tp.rangeSpine[std::min(k + 1, m - 1)] - tp.rangeSpine[k > 0 ? k - 1 : 0];
        Vec2 across(-d3.z, d3.x);
        across = across.length() > 1e-9 ? across / across.length() : Vec2(1, 0);
        for (double o = -300; o <= 300; o += 50) {
            const Vec2 p2 = q + across * o;
            if (w.water(p2.x, p2.y) || passDist(p2.x, p2.y) < passClear) continue;
            const double h = w.heightAt(p2.x, p2.y);
            if (h < low) { low = h; saddle = p2; }
        }
    }
    if (low > 1e29) return fail("no saddle on the range near the line to " + B.name + " clear of the pass");
    // its ends: each place's limits where they face the saddle
    auto faceOf = [&](const IslandSite& s) {
        Vec2 best = s.at;
        double bd = (s.at - saddle).length();
        for (const std::vector<Vec2>& ring : s.limits)
            for (const Vec2& q : ring) if ((q - saddle).length() < bd) { bd = (q - saddle).length(); best = q; }
        return best;
    };
    const Vec2 start = faceOf(A), end = faceOf(B);
    // graded as the pass is; ALONG the pass priced up (a light toll within 150 m of it: crossing it costs little, running
    // beside it a lot), so it is a second way over and not the pass again -- the pass runs along the range's foot between
    // a foothill town and its saddle, and a corridor priced out wholly sent the road 20 km round its end
    TerrainRouteParams ps;
    ps.cell = 12.0; ps.maxGrade = 0.07; ps.hardGrade = 0.15; ps.gradeWeight = 800.0; ps.turnWeight = 12.0; ps.margin = 4000.0;
    ps.blocked = [&w](double x, double z) { return w.water(x, z); };
    ps.penalty = [&](double x, double z) { return passDist(x, z) < 150.0 ? 3.0 : 0.0; };
    const HeightField smooth = [&w](double x, double z) { return w.smoothAt(x, z); };
    const TerrainRoute up = routeOnTerrain(smooth, start, saddle, ps), down = routeOnTerrain(smooth, saddle, end, ps);
    if (up.points.size() < 2 || down.points.size() < 2)
        return fail(std::string("no way ") + (up.points.size() < 2 ? "up from " + A.name : "down to " + B.name) + " over the saddle at (" +
                    std::to_string(static_cast<int>(saddle.x)) + ", " + std::to_string(static_cast<int>(saddle.y)) + ")");
    IslandRoad rd;
    rd.kind = "pass";
    rd.from = fromSite;
    rd.to = toSite;
    rd.points = up.points;
    rd.points.insert(rd.points.end(), down.points.begin() + 1, down.points.end());
    finishRoad(rd, smooth, ps.blocked);
    cutLoops(rd.points);
    if (std::getenv("RT_PLAN_WHY"))
        std::printf("[high road] %s (%.0f, %.0f) -> saddle (%.0f, %.0f) %.0f m up -> %s (%.0f, %.0f): up %.0f m, down %.0f m; %zu points (%.0f, %.0f) .. (%.0f, %.0f) before the freeway cut\n",
                    A.name.c_str(), start.x, start.y, saddle.x, saddle.y, low, B.name.c_str(), end.x, end.y, up.length, down.length, rd.points.size(),
                    rd.points.front().x, rd.points.front().y, rd.points.back().x, rd.points.back().y);
    cutAtFreeway(w, rd, [saddle](const std::vector<Vec2>& P) {
        std::size_t best = 0;
        for (std::size_t k = 1; k < P.size(); ++k) if ((P[k] - saddle).length() < (P[best] - saddle).length()) best = k;
        return best;
    });
    w.roads.push_back(rd);
    return static_cast<int>(w.roads.size()) - 1;
}

std::vector<int> addHamlets(IslandWorld& w, int road, const std::string& kind, const HamletRule& r) {
    std::vector<int> out;
    if (road < 0 || road >= static_cast<int>(w.roads.size())) return out;
    const SettlementKind& sk = w.kinds.of(kind);
    const std::vector<Vec2> P = w.roads[static_cast<std::size_t>(road)].points;
    if (P.size() < 2) return out;
    std::vector<double> st{0.0};
    for (std::size_t i = 1; i < P.size(); ++i) st.push_back(st.back() + (P[i] - P[i - 1]).length());
    auto at = [&](double sv) {
        const std::size_t i = std::min<std::size_t>(P.size() - 2, static_cast<std::size_t>(std::upper_bound(st.begin(), st.end(), sv) - st.begin()) - 1);
        const double t = std::clamp((sv - st[i]) / std::max(1e-9, st[i + 1] - st[i]), 0.0, 1.0);
        return P[i] + (P[i + 1] - P[i]) * t;
    };
    // EACH STRETCH: its length of road, scored by its grade end to end and how much it bends
    const double L = sk.stripLength, step = 20.0;
    struct Stretch { double s0, score; };
    std::vector<Stretch> all;
    for (double s0 = r.endClear; s0 + L <= st.back() - r.endClear; s0 += step) {
        double lowest = 1e30, turn = 0.0;
        Vec2 prev = at(s0 + step) - at(s0);
        for (double sv = s0; sv <= s0 + L; sv += step) {
            const Vec2 q = at(sv);
            lowest = std::min(lowest, w.smoothAt(q.x, q.y));
            if (sv > s0) {
                const Vec2 d = at(std::min(s0 + L, sv + step)) - q;
                if (d.length() > 1e-9 && prev.length() > 1e-9) turn += std::abs(std::atan2(prev.x * d.y - prev.y * d.x, dot(prev, d)));
                if (d.length() > 1e-9) prev = d;
            }
        }
        if (lowest < r.minHeight || turn * 180.0 / kPi > r.maxTurnDeg) continue;
        const Vec2 a = at(s0), b = at(s0 + L);
        const double grade = std::abs(w.smoothAt(b.x, b.y) - w.smoothAt(a.x, a.y)) / L;
        all.push_back({s0, grade + turn / 5.0});
    }
    std::stable_sort(all.begin(), all.end(), [](const Stretch& a, const Stretch& b) { return a.score < b.score; });
    std::vector<double> picks;
    for (const Stretch& c : all) {
        if (static_cast<int>(picks.size()) >= r.count) break;
        bool spaced = true;
        for (double p : picks) spaced = spaced && std::abs(p - c.s0) >= r.spacing + L;
        if (spaced) picks.push_back(c.s0);
    }
    // the latest first: the road is cut there, and the earlier stretches stay on what is left at its index
    std::sort(picks.begin(), picks.end(), std::greater<double>());
    double endS = st.back();   // where the road at `road` ends now (a later cut shortened it: past there is another leg)
    for (double s0 : picks) {
        IslandRoad& rd = w.roads[static_cast<std::size_t>(road)];
        const double s1 = s0 + L;
        std::vector<Vec2> legA, spine{at(s0)}, legB{at(s1)};
        for (std::size_t i = 0; i < P.size(); ++i) {
            if (st[i] <= s0) legA.push_back(P[i]);
            else if (st[i] < s1) spine.push_back(P[i]);
            else if (st[i] < endS) legB.push_back(P[i]);
        }
        spine.push_back(at(s1));
        legA.push_back(at(s0));
        legB.push_back(endS < st.back() ? at(endS) : P.back());
        endS = s0;
        // its uphill side: the strip's rows run both ways, the hint only names a side
        const Vec2 mid = at(0.5 * (s0 + s1)), tv = at(std::min(s1, 0.5 * (s0 + s1) + 20.0)) - at(std::max(s0, 0.5 * (s0 + s1) - 20.0));
        Vec2 nrm = tv.length() > 1e-9 ? Vec2(-tv.y, tv.x) * (1.0 / tv.length()) : Vec2(1, 0);
        if (w.smoothAt(mid.x + nrm.x * 60.0, mid.y + nrm.y * 60.0) < w.smoothAt(mid.x - nrm.x * 60.0, mid.y - nrm.y * 60.0)) nrm = nrm * -1.0;
        IslandSite s;
        s.kind = sk.name;
        s.spine = spine;
        s.inland = nrm;
        s.rows = sk.stripRows;
        s.at = mid;
        s.radius = std::clamp(0.5 * L, sk.radiusMin, sk.radiusMax);
        s.elevation = w.smoothAt(mid.x, mid.y);
        w.sites.push_back(s);
        const int site = static_cast<int>(w.sites.size()) - 1;
        nameSites(w);
        // THE ROAD becomes its legs: up to the hamlet, and on from it
        IslandRoad a = rd, b = rd;
        a.points = legA; a.to = site;
        b.points = legB; b.from = site;
        const HeightField smooth = [&w](double x, double z) { return w.smoothAt(x, z); };
        for (IslandRoad* leg : {&a, &b}) {
            const TerrainRoute mr = measureRoute(smooth, leg->points);
            leg->length = mr.length; leg->climb = mr.climb; leg->worstGrade = mr.worstGrade;
        }
        w.roads[static_cast<std::size_t>(road)] = a;
        w.roads.push_back(b);
        // ITS BAND OF GROUND: the street, its rows either side, and the margin
        const double half = sk.stripRow * sk.stripRows + 25.0 + sk.regradeMargin;
        std::vector<Vec2> left, right;
        for (std::size_t i = 0; i < spine.size(); ++i) {
            const Vec2 d = spine[std::min(i + 1, spine.size() - 1)] - spine[i > 0 ? i - 1 : 0];
            const Vec2 nn = d.length() > 1e-9 ? Vec2(-d.y, d.x) * (1.0 / d.length()) : nrm;
            left.push_back(spine[i] + nn * half);
            right.push_back(spine[i] - nn * half);
        }
        std::vector<Vec2> band = left;
        band.insert(band.end(), right.rbegin(), right.rend());
        regradePlace(w, band, sk);
        out.push_back(site);
    }
    return out;
}

void joinPassToTowns(IslandWorld& w, const std::vector<std::pair<int, std::vector<Vec2>>>& arterialNodes) {
    for (IslandRoad& rd : w.roads) {
        if ((rd.kind != "pass" && rd.kind != "mountain" && rd.kind != "coast") || rd.points.size() < 2) continue;
        for (int side = 0; side < 2; ++side) {
            const int site = side ? rd.to : rd.from;   // -1: cut at the freeway -- the nearest town's streets
            const Vec2 end = side ? rd.points.back() : rd.points.front();
            Vec2 best = end;
            double bd = 1e30;
            for (const auto& [k, nodes] : arterialNodes)
                if (k == site || site < 0)
                    for (const Vec2& q : nodes) if ((q - end).length() < bd) { bd = (q - end).length(); best = q; }
            if (bd > 1200.0 || bd < 1.0) continue;
            // a straight approach, in steps (the lanes builder drapes it on the ground)
            const int steps = std::max(1, static_cast<int>(bd / 20.0));
            std::vector<Vec2> add;
            for (int k = 1; k <= steps; ++k) add.push_back(end + (best - end) * (static_cast<double>(k) / steps));
            if (side) rd.points.insert(rd.points.end(), add.begin(), add.end());
            else rd.points.insert(rd.points.begin(), add.rbegin(), add.rend());
        }
        cutLoops(rd.points);
    }
}


}  // namespace engine
