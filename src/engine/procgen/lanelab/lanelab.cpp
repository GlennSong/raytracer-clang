#include "engine/procgen/lanelab/lanelab.h"
#include "engine/procgen/lanelab/polyline_ops.h"
#include "engine/procgen/lanelab/vertical_profile.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <sstream>

namespace engine {
namespace lanelab {

namespace {
double secondsSince(const std::chrono::steady_clock::time_point& t) { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count(); }
}

std::unique_ptr<Result> build(RoadLabGraph graph) {
    auto t0 = std::chrono::steady_clock::now(); auto t1 = t0;
    auto rp = std::make_unique<Result>(); Result& r = *rp; r.graph = std::move(graph); RoadLabGraph& g = r.graph; const Rules& R = g.rules;
    std::array<double, 4> bounds = g.bounds(); HeightField terrain = makeTerrain(g.terrain, bounds); r.hasTerrain = g.terrain.type != "flat";
    // 1. lanes (ramps compose from anchors)
    r.lanes = expand(g); r.timings["lanes"] = secondsSince(t1); t1 = std::chrono::steady_clock::now();
    // 2. profiles: through roads, agree at nodes and crossings (iterated), then ramps, then connector ends
    for (EdgeSpec& e : g.edges) if (!e.isRamp()) throughProfile(e, terrain, g.cls(e));
    for (int it = 0; it < 4; ++it) {
        double mm = nodeConsistency(g, R.endpointTol, R.bridgeH), xm = crossingConsistency(g, R.bridgeH);
        if (it == 0) r.nodeMismatchBefore = std::max(mm, xm);
        if (std::max(mm, xm) < 0.005) break;
    }
    r.nodeMismatchAfter = std::max(nodeMismatch(g, R.endpointTol, R.bridgeH), crossingConsistency(g, R.bridgeH));
    for (EdgeSpec& e : g.edges) if (e.isRamp()) rampProfile(g, e, terrain);
    for (Lane& l : r.lanes.lanes) if (l.isConnector()) {
        l.z0 = laneHeightAt(r.lanes.lanes[static_cast<size_t>(l.srcLane)], g, l.xy.front()); l.z1 = laneHeightAt(r.lanes.lanes[static_cast<size_t>(l.dstLane)], g, l.xy.back());
    }
    r.timings["profiles"] = secondsSince(t1); t1 = std::chrono::steady_clock::now();
    // 3. footprints, closing, layers; 4. arrangement and surfaces
    r.heights = std::make_unique<DeckHeight>(g, r.lanes);
    buildFootprints(g, r.lanes, *r.heights, r.pavement); r.timings["footprints"] = secondsSince(t1); t1 = std::chrono::steady_clock::now();
    { std::vector<std::vector<Ring>> outers(r.lanes.lanes.size()), holes(r.lanes.lanes.size());
      for (size_t li = 0; li < r.lanes.lanes.size(); ++li) for (const Polygon2& p : r.pavement.footprints[li]) { outers[li].push_back(p.outer); for (const Ring& h : p.holes) holes[li].push_back(h); }
      r.heights->setFootprints(outers, holes); }
    buildSurfaces(g, r.lanes, *r.heights, r.pavement); r.timings["surfaces"] = secondsSince(t1); t1 = std::chrono::steady_clock::now();
    // 5. structure: bridge segments and piers
    for (const EdgeSpec* e : g.paved()) {
        double onStruct = 0, next = 0; const RoadClassSpec& c = g.cls(*e);
        for (size_t i = 0; i < e->s.size(); ++i) {
            bool bridge = e->z[i] - e->t[i] > R.bridgeH; if (i > 0 && bridge) onStruct += e->s[i] - e->s[i-1];
            if (bridge && e->s[i] >= next) { r.piers.push_back({g.index.at(e->id), e->xy[i], e->t[i] - 1.0, e->z[i] - c.thick}); next = e->s[i] + R.pierSpacing; }
        }
        r.bridgeLen[e->id] = onStruct;
    }
    r.adjacent = adjacency(r.lanes);
    // 6. terrain
    if (r.hasTerrain) {
        r.terrain = bakeGrid(terrain, g.terrain, bounds); conformGrid(g, r.lanes, *r.heights, r.terrain, r.conform); terrainVsDeck(r.pavement.decks, r.terrain, r.conform);
    }
    r.timings["terrain"] = secondsSince(t1); r.seconds = secondsSince(t0);
    return rp;
}

std::vector<Check> invariants(const Result& r) {
    const RoadLabGraph& g = r.graph; std::vector<Check> out; std::ostringstream d;
    auto add = [&](const std::string& name, bool ok, const std::string& detail) { out.push_back({name, detail, ok}); };
    bool welded = true; d.str("");
    for (size_t i = 0; i < r.pavement.decks.size(); ++i) { const Surface& s = r.pavement.decks[i]; if (s.nonManifold || s.cracks || s.boundaryOdd) { welded = false; d << " deck " << i << " nm=" << s.nonManifold << " cracks=" << s.cracks << " odd=" << s.boundaryOdd; } }
    add("decks welded (no cracks, no non-manifold edges, closed boundary loops)", welded, std::to_string(r.pavement.decks.size()) + " deck meshes" + d.str());
    d.str(""); bool grades = true;
    for (const EdgeSpec* e : g.paved()) { double mg = maxGrade(*e), lim = g.cls(*e).gMax; if (mg > lim + 0.002) { grades = false; d << " " << e->id << " " << 100 * mg << "% > " << 100 * lim << "%"; } }
    add("grades within class limits", grades, grades ? "all edges within g_max" : d.str());
    d.str(""); bool ramps = true;
    for (const EdgeSpec& e : g.edges) if (e.ramp.valid && !e.ramp.ok) { ramps = false; d << " " << e.id << ": free " << e.ramp.freeLen << " m, needs " << e.ramp.requiredLen << " m"; }
    add("ramps have the free length their climb needs", ramps, ramps ? "every ramp can make its climb" : d.str());
    d.str(""); bool meet = true;
    for (const EdgeSpec& e : g.edges) {
        if (!e.ramp.valid) continue;
        for (int k = 0; k < 2; ++k) { const std::string& host = k == 0 ? e.from.edge : e.to.edge; if (host.empty()) continue; const EdgeSpec* h = g.find(host);
            double dz = std::fabs(projectZ(*h, k == 0 ? e.xy.front() : e.xy.back()) - (k == 0 ? e.z.front() : e.z.back())); if (dz > 0.02) { meet = false; d << " " << e.id << "->" << host << " " << 100 * dz << " cm"; } }
    }
    add("ramps meet their hosts' heights at both ends", meet, meet ? "all ramp ends within 2 cm of host" : d.str());
    d.str(""); bool dove = true;
    for (const EdgeSpec& e : g.edges) for (const auto& kv : e.anchorLanes) {
        int li = r.lanes.find(kv.second); if (li < 0) { dove = false; d << " " << e.id << " missing lane " << kv.second; continue; }
        const Lane& l = r.lanes.lanes[static_cast<size_t>(li)]; double dist = project(l.xy, l.s, kv.first == "to" ? e.xy.back() : e.xy.front()).distance;
        if (dist > 0.05) { dove = false; d << " " << e.id << " " << kv.first << " " << kv.second << ": " << dist << " m off"; }
    }
    add("ramps dovetail into their hosts' outer lanes", dove, dove ? "every anchored ramp end sits on the host lane's centreline" : d.str());
    d.str(""); d << "largest node mismatch " << 100 * r.nodeMismatchAfter << " cm (was " << 100 * r.nodeMismatchBefore << " cm before correction)";
    add("junction heights consistent", r.nodeMismatchAfter < 0.02, d.str());
    d.str(""); bool adj = true; std::set<std::string> touched; for (const auto& p : r.adjacent) { touched.insert(r.lanes.roadOf(p.first, g)); touched.insert(r.lanes.roadOf(p.second, g)); }
    for (const EdgeSpec* e : g.paved()) if (std::max(e->lanes.fwd, e->lanes.back) >= 2 && !touched.count(e->id)) { adj = false; d << " " << e->id; }
    add("multilane roads have derived lane adjacency", adj, std::to_string(r.adjacent.size()) + " adjacent pairs" + (adj ? "" : ", none found for" + d.str()));
    if (r.hasTerrain) { d.str(""); d << r.conform.above << " of " << r.conform.samples << " samples above by > 1 cm, max excess " << r.conform.maxExcess << " m"; add("no terrain above any deck (> 1 cm)", r.conform.above == 0, d.str()); }
    return out;
}

std::string summary(const Result& r) {
    const RoadLabGraph& g = r.graph; std::ostringstream o; o.setf(std::ios::fixed); o.precision(1);
    int connectors = 0; for (const Lane& l : r.lanes.lanes) if (l.isConnector()) ++connectors;
    o << g.name << ": " << g.edges.size() << " edges -> " << r.lanes.lanes.size() << " lanes (" << connectors << " connectors), " << r.pavement.triangles << " triangles, " << r.pavement.decks.size() << " deck meshes, " << r.seconds << " s {";
    for (const auto& kv : r.timings) o << kv.first << " " << kv.second << " "; o << "}\n";
    for (const EdgeSpec& e : g.edges) {
        if (e.laneCount() == 0) continue; int piers = 0; for (const Pier& p : r.piers) if (p.edge == g.index.at(e.id)) ++piers;
        o << "  " << e.id << " (" << e.cls << ", " << e.laneCount() << " lanes) " << e.length() << " m, grade " << 100 * maxGrade(e) << "% / " << 100 * g.cls(e).gMax << "%, bridge " << r.bridgeLen.at(e.id) << " m, piers " << piers;
        if (e.ramp.valid) o << " | ramp departs " << e.ramp.departS << " gore " << e.ramp.touchS << " of " << e.ramp.length << " m, climbs " << e.ramp.climb << " m, free " << e.ramp.freeLen << " / needs " << e.ramp.requiredLen << (e.ramp.ok ? " OK" : " TOO SHORT");
        for (const auto& kv : e.anchorLanes) o << " " << kv.first << "=" << kv.second;
        o << "\n";
    }
    int same = 0, sep = 0; std::set<std::string> sepRoads;
    for (const auto& kv : r.pavement.pairs) { if (kv.second.sameLevelArea > 0) ++same; if (kv.second.separatedArea > 0) { ++sep; sepRoads.insert(r.lanes.roadOf(kv.first.first, g) + "|" + r.lanes.roadOf(kv.first.second, g)); } }
    o << "  lane pairs: " << same << " same-level, " << sep << " grade-separated"; if (!sepRoads.empty()) { o << " ("; for (const auto& s : sepRoads) o << s << " "; o << ")"; } o << "; closing added " << r.pavement.closingAdded << " m²\n";
    for (size_t i = 0; i < r.pavement.decks.size(); ++i) {
        const Surface& s = r.pavement.decks[i]; o << "  deck " << i << ": " << s.area << " m², " << s.verts.size() << " verts, " << s.tris.size() << " tris, boundary " << s.boundary.size() << ", non-manifold " << s.nonManifold << ", cracks " << s.cracks << ", odd-boundary " << s.boundaryOdd << "\n";
        for (const auto& cs : s.crackSamples) { o << "    crack " << cs.dz << " m at (" << cs.xy.x << ", " << cs.xy.y << ") between"; for (int ow : cs.owners) o << " " << (ow >= 0 ? r.lanes.lanes[static_cast<size_t>(ow)].id : std::string("?")); o << "\n"; }
    }
    o << "  layers: surface " << setArea(r.pavement.surface) << " m², shoulder " << setArea(r.pavement.shoulder) << ", sidewalk " << setArea(r.pavement.sidewalk) << ", median " << setArea(r.pavement.median) << "; islands " << r.pavement.islands.size() << ", enclosed blocks " << r.pavement.enclosedBlocks << "\n";
    o << "  nodes/crossings: mismatch " << 100 * r.nodeMismatchBefore << " cm before, " << 100 * r.nodeMismatchAfter << " cm after; adjacent lane pairs " << r.adjacent.size() << "\n";
    if (r.hasTerrain) {
        o << "  terrain: cut " << r.conform.cutM3 << " m³, fill " << r.conform.fillM3 << " m³; above deck " << r.conform.above << " of " << r.conform.samples << " (max " << r.conform.maxExcess << " m)\n";
        for (const ExcessSample& w : r.conform.worst) o << "    excess " << w.excess << " m at (" << w.xy.x << ", " << w.xy.y << ") deck of " << (w.owner >= 0 ? r.lanes.lanes[static_cast<size_t>(w.owner)].id : std::string("?")) << ", nearest node graded by " << w.nodeOwner << " at d=" << w.nodeDist << "\n";
    }
    return o.str();
}

}  // namespace lanelab
}  // namespace engine
