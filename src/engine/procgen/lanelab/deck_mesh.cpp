#include "engine/procgen/lanelab/deck_mesh.h"
#include "engine/mesh_builder.h"
#include "engine/procgen/lanelab/polyline_ops.h"
#include "engine/procgen/lanelab/geom2d.h"

#include <algorithm>
#include <unordered_map>
#include <cmath>
#include <functional>
#include <cstdio>

namespace engine {
namespace lanelab {

namespace {

Vec3 world(const Vec2& p, double h) { return Vec3(static_cast<Real>(p.x), static_cast<Real>(h), static_cast<Real>(p.y)); }

const Vec3 kAsphalt(0.045f, 0.045f, 0.05f), kConcrete(0.55f, 0.55f, 0.52f), kSidewalk(0.62f, 0.60f, 0.55f), kShoulder(0.10f, 0.10f, 0.10f),
           kMedian(0.22f, 0.34f, 0.14f), kPaintWhite(0.9f, 0.9f, 0.85f), kPaintYellow(0.95f, 0.75f, 0.15f), kGrass(0.20f, 0.30f, 0.13f);

void slab(RenderMesh& top, RenderMesh& side, const std::vector<DeckVertex>& verts, const std::vector<std::array<int, 3>>& tris,
          const std::vector<std::pair<int, int>>& boundary, double thick, double lift, const Vec3& color, const Vec3& sideColor,
          const std::vector<std::array<float, 6>>* uv, const std::function<bool(const Vec2&, const Vec2&, double)>* seam = nullptr) {
    for (size_t ti = 0; ti < tris.size(); ++ti) {
        const auto& t = tris[ti]; const DeckVertex& a = verts[static_cast<size_t>(t[0])]; const DeckVertex& b = verts[static_cast<size_t>(t[1])]; const DeckVertex& c = verts[static_cast<size_t>(t[2])];
        Vec3 A = world(a.xy, a.z + lift), B = world(b.xy, b.z + lift), C = world(c.xy, c.z + lift);
        if (uv) { const auto& u = (*uv)[ti]; MeshBuilder::emitTriUV(top, A, B, C, Vec3(0, 1, 0), color, u[0], u[1], u[2], u[3], u[4], u[5]); }
        else MeshBuilder::emitTri(top, A, B, C, Vec3(0, 1, 0), color);
        MeshBuilder::emitTri(top, world(a.xy, a.z + lift - thick), world(b.xy, b.z + lift - thick), world(c.xy, c.z + lift - thick), Vec3(0, -1, 0), color);
    }
    for (const auto& e : boundary) {
        const DeckVertex& a = verts[static_cast<size_t>(e.first)]; const DeckVertex& b = verts[static_cast<size_t>(e.second)];
        Vec2 d = b.xy - a.xy; if (d.length() < 1e-9) continue; Vec2 out = Vec2(d.y, -d.x) / d.length();   // interior on the left => outward is the right normal
        if (seam && (*seam)(a.xy, b.xy, 0.5 * (a.z + b.z) + lift)) continue;                          // an internal seam: the asphalt continues at this level, no side face
        MeshBuilder::emitQuad(side, world(a.xy, a.z + lift), world(b.xy, b.z + lift), world(b.xy, b.z + lift - thick), world(a.xy, a.z + lift - thick),
                              Vec3(static_cast<Real>(out.x), 0, static_cast<Real>(out.y)), sideColor);
    }
}

// A WALL swept along a chain of points: mitred corners (clamped at 2x for sharp ones), closed end caps,
// per-point lateral offsets (positive = the chain's right normal = outward on a CCW deck boundary) so a
// run can pass from a freeway edge (2.5 m shoulder) onto a ramp edge (1 m) without a step. Outer face,
// inner face, top and caps; the bottom sits on the slab. Every wall in the lab should come through here
// (Glenn: "missing end caps and there are cracks between the walls").
void sweepWall(RenderMesh& mesh, const std::vector<Vec2>& pts, const std::vector<double>& z, const std::vector<double>& offOuter,
               const std::vector<double>& offInner, double height, const Vec3& color, bool closed) {
    const size_t n = pts.size(); if (n < 2) return;
    auto unit = [](Vec2 v) { const double l = v.length(); return l > 1e-9 ? v / l : Vec2(1, 0); };
    std::vector<Vec2> nrm(n);
    for (size_t i = 0; i < n; ++i) {
        const Vec2 dPrev = unit(i > 0 ? pts[i] - pts[i - 1] : (closed ? pts[0] - pts[n - 1] : pts[1] - pts[0]));
        const Vec2 dNext = unit(i + 1 < n ? pts[i + 1] - pts[i] : (closed ? pts[0] - pts[n - 1] : pts[n - 1] - pts[n - 2]));
        const Vec2 nPrev(dPrev.y, -dPrev.x), nNext(dNext.y, -dNext.x); Vec2 m = nPrev + nNext; const double ml = m.length();
        if (ml < 1e-6) nrm[i] = nNext; else { m = m / ml; const double c = dot(m, nNext); nrm[i] = m * (c > 0.5 ? 1.0 / c : 2.0); }
    }
    auto P = [&](size_t i, double off, double dz) { return world(pts[i] + nrm[i] * off, z[i] + dz); };
    const size_t segs = closed ? n : n - 1;
    for (size_t i = 0; i < segs; ++i) {
        const size_t j = (i + 1) % n; const Vec2 out = unit(Vec2((pts[j] - pts[i]).y, -(pts[j] - pts[i]).x));
        const Vec3 nOut(static_cast<Real>(out.x), 0, static_cast<Real>(out.y));
        MeshBuilder::emitQuad(mesh, P(i, offOuter[i], 0), P(j, offOuter[j], 0), P(j, offOuter[j], height), P(i, offOuter[i], height), nOut, color);
        MeshBuilder::emitQuad(mesh, P(j, offInner[j], 0), P(i, offInner[i], 0), P(i, offInner[i], height), P(j, offInner[j], height), nOut * -1.0f, color);
        MeshBuilder::emitQuad(mesh, P(i, offOuter[i], height), P(i, offInner[i], height), P(j, offInner[j], height), P(j, offOuter[j], height), Vec3(0, 1, 0), color);
    }
    if (!closed) {
        const Vec2 t0 = unit(pts[1] - pts[0]), t1 = unit(pts[n - 1] - pts[n - 2]);
        MeshBuilder::emitQuad(mesh, P(0, offInner[0], 0), P(0, offOuter[0], 0), P(0, offOuter[0], height), P(0, offInner[0], height), Vec3(static_cast<Real>(-t0.x), 0, static_cast<Real>(-t0.y)), color);
        MeshBuilder::emitQuad(mesh, P(n - 1, offOuter[n - 1], 0), P(n - 1, offInner[n - 1], 0), P(n - 1, offInner[n - 1], height), P(n - 1, offOuter[n - 1], height), Vec3(static_cast<Real>(t1.x), 0, static_cast<Real>(t1.y)), color);
    }
}

void strip(RenderMesh& mesh, const std::vector<Vec2>& pts, const std::vector<double>& z, double halfWidth, double dash, double gap, const Vec3& color) {
    double acc = 0;
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        Vec2 d = pts[i+1] - pts[i]; double L = d.length(); if (L < 1e-9) continue; Vec2 n = perp(d / L) * halfWidth;
        if (dash <= 0 || std::fmod(acc, dash + gap) < dash)
            MeshBuilder::emitQuad(mesh, world(pts[i] - n, z[i]), world(pts[i+1] - n, z[i+1]), world(pts[i+1] + n, z[i+1]), world(pts[i] + n, z[i]), Vec3(0, 1, 0), color);
        acc += L;
    }
}

}  // namespace

std::vector<NamedMesh> buildMeshes(const Result& r) {
    const RoadLabGraph& g = r.graph; const LaneSet& L = r.lanes; const DeckHeight& H = *r.heights;
    RenderMesh asphalt, concrete, sidewalk, shoulder, median, paintW, paintY, terrain;
    // decks with lane-local UVs
    // A boundary edge is only a deck EDGE if the pavement ends there. A weld crack is also "used by one
    // triangle" and so also a boundary edge — but the asphalt continues on its far side, and a parapet
    // or a slab side face on it is a thin vertical wall in the middle of a lane (Glenn, driving: "a very
    // thin vertical edge in the middle of a freeway lane"). Test a point just beyond the edge.
    // Level-aware: the pavement beyond the edge must be at the SAME height — a street passing under
    // the viaduct is pavement in plan but not a continuation of this deck.
    // Every point query below asks "which lanes' footprints contain q": the boxes once, a grid of them, never
    // a bounds() over a footprint's vertices per call (that was a 100 s stall on metro).
    const std::vector<Box2> laneBox = laneBoxes(r.pavement.footprints); const LaneGrid laneGrid(laneBox, r.pavement.footprints);
    auto sameLevelPavedAt = [&](const Vec2& q, double z) {
        for (int ojI : laneGrid.at(q)) {
            const size_t oj = static_cast<size_t>(ojI); const Box2& bb = laneBox[oj];
            if (q.x < bb.minX || q.x > bb.maxX || q.y < bb.minY || q.y > bb.maxY || !contains(r.pavement.footprints[oj], q)) continue;
            if (std::fabs(H.deck(ojI, q) - z) < 1.0) return true;
        }
        return false;
    };
    auto internalSeam = [&](const Vec2& a, const Vec2& b, double z) {
        Vec2 d = b - a; const double len = d.length(); if (len < 1e-9) return false; d = d / len; const Vec2 out(d.y, -d.x);
        return sameLevelPavedAt((a + b) * 0.5 + out * 0.35, z);
    };
    const std::function<bool(const Vec2&, const Vec2&, double)> seamFn = internalSeam;
    for (const Surface& s : r.pavement.decks) {
        std::vector<std::array<float, 6>> uv(s.tris.size());
        for (size_t ti = 0; ti < s.tris.size(); ++ti) {
            const Lane& owner = L.lanes[static_cast<size_t>(s.triOwner[ti])];
            for (int k = 0; k < 3; ++k) {
                const DeckVertex& v = s.verts[static_cast<size_t>(s.tris[ti][static_cast<size_t>(k)])]; Projection pr = project(owner.xy, owner.s, v.xy);
                Vec2 q = pointAt(owner.xy, owner.s, pr.station); Vec2 t = tangentAtStation(owner.xy, owner.s, pr.station);
                double lateral = cross(t, v.xy - q);
                uv[ti][static_cast<size_t>(2 * k)] = static_cast<float>(lateral); uv[ti][static_cast<size_t>(2 * k + 1)] = static_cast<float>(pr.station);
            }
        }
        slab(asphalt, concrete, s.verts, s.tris, s.boundary, s.thick, 0.0, kAsphalt, kConcrete, &uv, &seamFn);
    }
    // layers
    auto layer = [&](const PolySet& poly, RenderMesh& top, const Vec3& color, double lift, double thick, bool anyRoad) {
        const std::vector<int> roads = layerRoads(g, anyRoad);
        for (const FlatMesh& m : layerMeshes(g, H, poly, roads)) slab(top, concrete, m.verts, m.tris, m.boundary, thick, lift, color, kConcrete, nullptr);
    };
    layer(r.pavement.sidewalk, sidewalk, kSidewalk, 0.12, 0.42, false); layer(r.pavement.shoulder, shoulder, kShoulder, 0.0, 0.3, false); layer(r.pavement.median, median, kMedian, 0.10, 0.40, true);
    // Parapets and girders on elevated decks (Glenn: "the elevated ones need walls so you don't drive
    // off", "an undercarriage"). A deck boundary edge owned by a freeway or ramp lane, running along
    // the lane (not a deck end), more than 1.5 m above the ground gets a 0.9 m parapet set 0.25 m in
    // from the edge; every elevated freeway/ramp lane gets a box girder hung from the slab. Both are
    // concrete, so both collide.
    auto groundAt = [&](const Vec2& p) { return r.hasTerrain ? r.terrain.sample(p.x, p.y) : 0.0; };
    auto isDeckLane = [&](int li) {
        if (li < 0 || li >= static_cast<int>(L.lanes.size())) return false; const Lane& l = L.lanes[static_cast<size_t>(li)];
        if (l.isConnector() || l.parent < 0) return false; const EdgeSpec& e = r.graph.edges[static_cast<size_t>(l.parent)]; return e.isRamp() || e.cls == "freeway";
    };
    auto keyOf = [](int a, int b) { return (static_cast<long long>(a) << 32) ^ static_cast<long long>(static_cast<unsigned>(b)); };
    int parapets = 0, seamsSkipped = 0; std::vector<Vec2> seamAt;
    for (const Surface& s : r.pavement.decks) {
        std::unordered_map<long long, int> edgeTri;
        for (size_t ti = 0; ti < s.tris.size(); ++ti) { const auto& t = s.tris[ti]; edgeTri[keyOf(t[0], t[1])] = static_cast<int>(ti); edgeTri[keyOf(t[1], t[2])] = static_cast<int>(ti); edgeTri[keyOf(t[2], t[0])] = static_cast<int>(ti); }
        // eligible edges: deck lane, along the lane, elevated, not a seam — then chained into runs and swept
        struct Eligible { int a, b; double offOuter, offInner; };
        std::vector<Eligible> el; std::unordered_map<int, int> nextOf; std::unordered_map<int, int> incoming;
        for (const auto& e : s.boundary) {
            auto it = edgeTri.find(keyOf(e.first, e.second)); if (it == edgeTri.end()) continue;
            const int li = s.triOwner[static_cast<size_t>(it->second)]; if (!isDeckLane(li)) continue;
            const DeckVertex& a = s.verts[static_cast<size_t>(e.first)]; const DeckVertex& b = s.verts[static_cast<size_t>(e.second)];
            Vec2 d = b.xy - a.xy; const double len = d.length(); if (len < 1e-6) continue; d = d / len;
            const Lane& l = L.lanes[static_cast<size_t>(li)]; Vec2 t = tangentAtStation(l.xy, l.s, project(l.xy, l.s, a.xy).station);
            if (std::fabs(dot(d, t)) < 0.5) continue;                                                  // a deck end, not an edge
            if (a.z - groundAt(a.xy) < 1.5 && b.z - groundAt(b.xy) < 1.5) continue;                   // at grade: no parapet
            if (internalSeam(a.xy, b.xy, 0.5 * (a.z + b.z))) { ++seamsSkipped; if (seamAt.size() < 8) seamAt.push_back((a.xy + b.xy) * 0.5); continue; }   // a crack, not the deck's edge
            const double sh = r.graph.cls(r.graph.edges[static_cast<size_t>(l.parent)]).shoulder, w = 0.4;
            const double outerOff = sh >= w + 0.2 ? sh - 0.05 : w + 0.1;
            nextOf[e.first] = static_cast<int>(el.size()); ++incoming[e.second];
            el.push_back({e.first, e.second, outerOff, outerOff - w}); ++parapets;
        }
        std::vector<char> used(el.size(), 0);
        auto sweepFrom = [&](int startEdge, bool closed) {
            std::vector<Vec2> pts; std::vector<double> z, oo, oi; int ei = startEdge;
            while (ei >= 0 && !used[static_cast<size_t>(ei)]) {
                used[static_cast<size_t>(ei)] = 1; const Eligible& g = el[static_cast<size_t>(ei)]; const DeckVertex& a = s.verts[static_cast<size_t>(g.a)];
                pts.push_back(a.xy); z.push_back(a.z); oo.push_back(g.offOuter); oi.push_back(g.offInner);
                auto nx = nextOf.find(g.b); const int last = ei; ei = nx == nextOf.end() ? -1 : nx->second;
                if (ei < 0 || used[static_cast<size_t>(ei)]) { if (!closed) { const DeckVertex& b = s.verts[static_cast<size_t>(el[static_cast<size_t>(last)].b)]; pts.push_back(b.xy); z.push_back(b.z); oo.push_back(el[static_cast<size_t>(last)].offOuter); oi.push_back(el[static_cast<size_t>(last)].offInner); } }
            }
            sweepWall(concrete, pts, z, oo, oi, 0.9, kConcrete, closed);
        };
        for (size_t i = 0; i < el.size(); ++i) if (!used[i] && incoming[el[i].a] == 0) sweepFrom(static_cast<int>(i), false);   // open runs start where nothing arrives
        for (size_t i = 0; i < el.size(); ++i) if (!used[i]) sweepFrom(static_cast<int>(i), true);                            // what is left is closed loops
    }
    {
        std::string where; for (const Vec2& q : seamAt) { char buf[48]; std::snprintf(buf, sizeof buf, " (%.0f, %.0f)", q.x, q.y); where += buf; }
        std::fprintf(stderr, "lanelab: parapets on %d deck edges; %d internal seams (weld cracks) left unwalled%s%s\n", parapets, seamsSkipped, seamsSkipped ? " e.g." : "", where.c_str());
    }
    for (size_t li = 0; li < L.lanes.size(); ++li) {
        if (!isDeckLane(static_cast<int>(li))) continue; const Lane& l = L.lanes[li]; if (l.s.size() < 2 || l.s.back() < 8) continue;
        const double slabThick = r.graph.cls(r.graph.edges[static_cast<size_t>(l.parent)]).thick, gw = 0.7, gd = 1.6;
        int n = std::max(2, static_cast<int>(l.s.back() / 4.0) + 1); bool prevOn = false; Vec2 pp, pn; double pz = 0;
        for (int k = 0; k < n; ++k) {
            const double st = l.s.back() * k / (n - 1); const Vec2 p = pointAt(l.xy, l.s, st); const Vec2 nrm = perp(tangentAtStation(l.xy, l.s, st));
            const double zTop = H.deck(static_cast<int>(li), p), z = zTop - slabThick; const bool on = zTop - groundAt(p) > 1.5;
            if (on && prevOn) {
                MeshBuilder::emitQuad(concrete, world(pp + pn * gw, pz), world(p + nrm * gw, z), world(p + nrm * gw, z - gd), world(pp + pn * gw, pz - gd), Vec3(static_cast<Real>(nrm.x), 0, static_cast<Real>(nrm.y)), kConcrete);
                MeshBuilder::emitQuad(concrete, world(p - nrm * gw, z), world(pp - pn * gw, pz), world(pp - pn * gw, pz - gd), world(p - nrm * gw, z - gd), Vec3(static_cast<Real>(-nrm.x), 0, static_cast<Real>(-nrm.y)), kConcrete);
                MeshBuilder::emitQuad(concrete, world(pp - pn * gw, pz - gd), world(p - nrm * gw, z - gd), world(p + nrm * gw, z - gd), world(pp + pn * gw, pz - gd), Vec3(0, -1, 0), kConcrete);
            }
            prevOn = on; pp = p; pn = nrm; pz = z;
        }
    }
    // piers
    for (const Pier& p : r.piers) {
        double h = p.z1 - p.z0; if (h <= 0) continue; RenderMesh box = MeshBuilder::box(Vec3(2.6f, static_cast<float>(h), 2.6f));
        MeshBuilder::appendTransformed(concrete, box, Mat4::translate(static_cast<Real>(p.xy.x), static_cast<Real>(p.z0 + h / 2), static_cast<Real>(p.xy.y)));
    }
    // Junction boxes: a point on a street lane that lies inside a CROSSING road's lane at the same level
    // is inside an intersection. Lane paint stops there (lane lines running through a junction read as
    // a mess), and the spans of it along each street get a zebra crosswalk and a stop bar per approach.
    // Parallel overlaps (a gore, an aux lane beside its host) and grade-separated overlaps (a street
    // under a viaduct) are not junctions. Returns the crossing road's rank, or -1.
    auto inBox = [&](size_t li, const Vec2& p, const Vec2& t) {
        const Lane& l = L.lanes[li]; if (l.isConnector()) return -1;
        const double zl = H.deck(static_cast<int>(li), p); int best = -1;
        for (int ojI : laneGrid.at(p)) {
            const size_t oj = static_cast<size_t>(ojI); const Lane& o = L.lanes[oj];
            if (oj == li || o.isConnector() || o.parent == l.parent || o.parent < 0 || r.pavement.footprints[oj].empty()) continue;
            const Box2& b = laneBox[oj];
            if (p.x < b.minX || p.x > b.maxX || p.y < b.minY || p.y > b.maxY || !contains(r.pavement.footprints[oj], p)) continue;
            if (std::fabs(H.deck(static_cast<int>(oj), p) - zl) > 1.0) continue;
            Projection pr = project(o.xy, o.s, p);
            if (std::fabs(dot(t, tangentAtStation(o.xy, o.s, pr.station))) > 0.7) continue;
            best = std::max(best, r.graph.cls(r.graph.edges[static_cast<size_t>(o.parent)]).rank);
        }
        return best;
    };
    // Crosswalks and stop bars: per street, the parent-station spans where its lanes run through a box.
    struct Span { double s0, s1; int crossRank; };
    std::map<int, std::vector<Span>> spans;
    for (size_t li = 0; li < L.lanes.size(); ++li) {
        const Lane& l = L.lanes[li]; if (l.isConnector() || l.parent < 0 || l.s.size() < 2) continue;
        const EdgeSpec& e = r.graph.edges[static_cast<size_t>(l.parent)]; if (e.isRamp() || e.cls == "freeway" || r.graph.cls(e).rank < 1) continue;
        int n = std::max(2, static_cast<int>(l.s.back() / 2.0) + 1); double in0 = -1, inLast = 0; int rankMax = -1;
        for (int k = 0; k <= n; ++k) {
            int cr = -1; double st = 0;
            if (k < n) { double ls = l.s.back() * k / (n - 1); Vec2 p = pointAt(l.xy, l.s, ls); Vec2 t = tangentAtStation(l.xy, l.s, ls); cr = inBox(li, p, t); st = project(e.xy, e.s, p).station; }
            if (cr >= 0) { if (in0 < 0) { in0 = st; rankMax = cr; } inLast = st; rankMax = std::max(rankMax, cr); }
            else if (in0 >= 0) { spans[l.parent].push_back({std::min(in0, inLast), std::max(in0, inLast), rankMax}); in0 = -1; }
        }
    }
    std::map<int, std::vector<Span>> boxes;   // parent edge -> merged junction spans
    for (auto& [pe, raw] : spans) {
        std::sort(raw.begin(), raw.end(), [](const Span& a, const Span& b) { return a.s0 < b.s0; });
        std::vector<Span>& merged = boxes[pe];
        for (const Span& sp : raw) { if (!merged.empty() && sp.s0 <= merged.back().s1 + 12.0 /* a divided road is ONE junction: its carriageways sit a median apart */) { merged.back().s1 = std::max(merged.back().s1, sp.s1); merged.back().crossRank = std::max(merged.back().crossRank, sp.crossRank); } else merged.push_back(sp); }
    }
    // a point on a street lane inside one of its road's merged boxes (the median gap of a divided cross road included)
    auto inSpan = [&](const Lane& l, const Vec2& p) {
        auto it = boxes.find(l.parent); if (it == boxes.end()) return false;
        const EdgeSpec& e = r.graph.edges[static_cast<size_t>(l.parent)]; const double st = project(e.xy, e.s, p).station;
        for (const Span& sp : it->second) if (st >= sp.s0 - 0.5 && st <= sp.s1 + 0.5) return true;
        return false;
    };
    // markings: each lane edge classified by what lies just outside it
    for (size_t li = 0; li < L.lanes.size(); ++li) {
        const Lane& l = L.lanes[li];
        for (int side = 0; side < 2; ++side) {
            const std::vector<Vec2>& E = side == 0 ? l.left : l.right; std::vector<Vec2> pts; std::vector<double> z; std::vector<int> style;   // 0 edge, 1 lane, 2 centre
            std::vector<double> Es = stations(E); int n = std::max(2, static_cast<int>(Es.back() / 4.0) + 1);
            for (int k = 0; k < n; ++k) {
                double st = Es.back() * k / (n - 1); Vec2 p = pointAt(E, Es, st); Vec2 t = tangentAtStation(E, Es, st); Vec2 nrm = perp(t) * (side == 0 ? 1.0 : -1.0); Vec2 q = p + nrm * 0.3;
                int sty = (inBox(li, p, t) >= 0 || inSpan(l, p)) ? 3 : 0;   // 3: inside a junction box, no paint
                for (int ojI : laneGrid.at(q)) {
                    if (sty != 0) break; const size_t oj = static_cast<size_t>(ojI);
                    if (oj == li || r.pavement.footprints[oj].empty()) continue; const Box2& b = laneBox[oj];
                    if (q.x < b.minX || q.x > b.maxX || q.y < b.minY || q.y > b.maxY || !contains(r.pavement.footprints[oj], q)) continue;
                    const Lane& o = L.lanes[oj]; Projection pr = project(o.xy, o.s, q);
                    double same = dot(t * static_cast<double>(l.dir), tangentAtStation(o.xy, o.s, pr.station) * static_cast<double>(o.dir)); sty = same > 0 ? 1 : 2;
                }
                pts.push_back(p); z.push_back(H.deck(static_cast<int>(li), p) + 0.02); style.push_back(sty);
            }
            size_t i = 0;
            while (i < pts.size()) {
                size_t j = i; while (j + 1 < pts.size() && style[j + 1] == style[i]) ++j;
                if (j > i) {
                    std::vector<Vec2> seg(pts.begin() + static_cast<long>(i), pts.begin() + static_cast<long>(j) + 1); std::vector<double> sz(z.begin() + static_cast<long>(i), z.begin() + static_cast<long>(j) + 1);
                    if (style[i] == 3) {} else if (style[i] == 1) strip(paintW, seg, sz, 0.06, 3.0, 6.0, kPaintWhite); else if (style[i] == 2) strip(paintY, seg, sz, 0.07, 0, 0, kPaintYellow); else strip(paintW, seg, sz, 0.08, 0, 0, kPaintWhite);
                }
                i = j + 1;
            }
        }
    }
    for (auto& [pe, merged] : boxes) {
        const EdgeSpec& e = r.graph.edges[static_cast<size_t>(pe)]; const double Lr = e.s.back(); const int ownRank = r.graph.cls(e).rank;
        auto paintSide = [&](double sBox, int sign, int crossRank) {   // sign -1: the approach at stations below the box; +1: above
            const double sw0 = sBox + sign * 1.0, sw1 = sBox + sign * 4.0;
            if (std::min(sw0, sw1) < 2.0 || std::max(sw0, sw1) > Lr - 2.0) return;   // the road ends in this box: no leg here
            const double stMid = 0.5 * (sw0 + sw1); Vec2 P = pointAt(e.xy, e.s, stMid); Vec2 T = tangentAtStation(e.xy, e.s, stMid); Vec2 N = perp(T);
            struct LL { int li; double lat, w; bool approaching; }; std::vector<LL> ls;
            for (size_t li = 0; li < L.lanes.size(); ++li) {
                const Lane& l = L.lanes[li]; if (l.parent != pe || l.isConnector() || l.s.size() < 2) continue;
                Projection pr = project(l.xy, l.s, P); if (pr.station < 1.0 || pr.station > l.s.back() - 1.0 || pr.distance > 30.0) continue;
                Vec2 c = pointAt(l.xy, l.s, pr.station); double lat = dot(c - P, N);
                bool towardIncreasing = dot(tangentAtStation(l.xy, l.s, pr.station) * static_cast<double>(l.dir), T) > 0;
                ls.push_back({static_cast<int>(li), lat, l.w, sign < 0 ? towardIncreasing : !towardIncreasing});
            }
            if (ls.empty()) return;
            double latMin = 1e9, latMax = -1e9; for (const LL& x : ls) { latMin = std::min(latMin, x.lat - x.w / 2); latMax = std::max(latMax, x.lat + x.w / 2); }
            auto laneAt = [&](double lat) { int best = ls[0].li; double bd = 1e300; for (const LL& x : ls) { double d = std::fabs(x.lat - lat); if (d < bd) { bd = d; best = x.li; } } return best; };
            auto zAt = [&](int li, const Vec2& q) { return H.deck(li, q) + 0.025; };
            // zebra: stripes along the road, 0.5 m on a 1 m pitch, across the paved width
            Vec2 A = pointAt(e.xy, e.s, sw0), B = pointAt(e.xy, e.s, sw1);
            for (double lat = latMin + 0.55; lat + 0.25 <= latMax - 0.3; lat += 1.0) {
                int li = laneAt(lat); Vec2 a = A + N * lat, b = B + N * lat;
                strip(paintW, std::vector<Vec2>{a, b}, std::vector<double>{zAt(li, a), zAt(li, b)}, 0.25, 0, 0, kPaintWhite);
            }
            // stop bar across the approaching lanes, a metre before the crosswalk — the minor road stops
            // for the major one (equal ranks: every approach stops)
            if (crossRank < ownRank) return;
            double lo = 1e300, hi = -1e300; for (const LL& x : ls) if (x.approaching) { lo = std::min(lo, x.lat - x.w / 2); hi = std::max(hi, x.lat + x.w / 2); }
            if (lo < hi) { Vec2 Q = pointAt(e.xy, e.s, sBox + sign * 5.2); Vec2 a = Q + N * (lo + 0.15), b = Q + N * (hi - 0.15);
                strip(paintW, std::vector<Vec2>{a, b}, std::vector<double>{zAt(laneAt(lo), a), zAt(laneAt(hi), b)}, 0.25, 0, 0, kPaintWhite); }
        };
        for (const Span& sp : merged) { paintSide(sp.s0, -1, sp.crossRank); paintSide(sp.s1, +1, sp.crossRank); }
    }
    // terrain
    if (r.hasTerrain) {
        const HeightGrid& G = r.terrain;
        for (int j = 0; j < G.ny; ++j) for (int i = 0; i < G.nx; ++i) {
            Vertex v; v.position = world(Vec2(G.x0 + i * G.res, G.y0 + j * G.res), G.at(i, j)); v.normal = Vec3(0, 1, 0); v.color = kGrass; v.u = static_cast<float>(i); v.v = static_cast<float>(j); terrain.vertices.push_back(v);
        }
        MeshBuilder::gridIndices(terrain, G.nx, G.ny, 0); MeshBuilder::recomputeNormals(terrain);
    }
    std::vector<NamedMesh> out;
    auto add = [&](const char* n, RenderMesh& m, const Vec3& c) { if (!m.indices.empty()) out.push_back({n, std::move(m), c}); };
    add("asphalt", asphalt, kAsphalt); add("concrete", concrete, kConcrete); add("sidewalk", sidewalk, kSidewalk); add("shoulder", shoulder, kShoulder); add("median", median, kMedian);
    add("paint_white", paintW, kPaintWhite); add("paint_yellow", paintY, kPaintYellow); add("terrain", terrain, kGrass);
    return out;
}

}  // namespace lanelab
}  // namespace engine
