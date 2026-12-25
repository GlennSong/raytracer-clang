#include "engine/procgen/city/roads/lanes/pavement.h"
#include "engine/procgen/city/roads/lanes/lanes.h"
#include "engine/procgen/city/roads/lanes/polyline_ops.h"
#include "engine/procgen/city/roads/lanes/road_levels.h"   // which roads are one surface at a place
#include "engine/procgen/city/polyline.h"   // lineCross

#include <algorithm>
#include <functional>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include "../../../../../job_system.h"   // parallelRows: the shared pool (ADR-0288)
#include <cmath>
#include <numeric>
#include <set>
#include <unordered_map>

namespace engine {
namespace roads::lanes {

namespace {

constexpr double kMaxEdge = 4.0;   // faces are densified to this before triangulation
constexpr double kFootprintWeld = 0.01;   // a lane's footprint reaches 1 cm past its rails, so neighbours weld
// A layer with its bodiless parts taken off (kNoBody, ADR-0479): opened (shrunk by kNoBody, grown back), which drops the
// slivers and the spikes on real pieces whole. `keepNecks` (the sidewalk) closes it again (grown by kNoBody more, shrunk
// back): two real pieces the shrink had parted at a neck under 2 cm wide are one again, as people walk them (the opening
// alone cut sidewalks in two and corners lost their walks), and the slivers, gone at the first shrink, stay gone. Not for
// the shoulder: there the close joins shoulders of carriageways at two levels that lie within 2 cm in plan (traffic_lab's
// freeways, +388 m2). Corners move by under a centimetre.
PolySet withBody(const PolySet& s, bool keepNecks) {
    if (s.empty()) return s;
    const PolySet opened = offsetSet(offsetSet(s, -kNoBody), kNoBody);
    return keepNecks ? offsetSet(offsetSet(opened, kNoBody), -kNoBody) : opened;
}

Ring railRing(const std::vector<Vec2>& left, const std::vector<Vec2>& right) {
    Ring r(left.begin(), left.end()); for (size_t i = right.size(); i-- > 0;) r.push_back(right[i]); return r;
}

Ring spineRing(const std::vector<Vec2>& xy, double d) {
    std::vector<Vec2> tan, nrm; frames(xy, tan, nrm); Ring r; r.reserve(xy.size() * 2);
    for (size_t i = 0; i < xy.size(); ++i) r.push_back(xy[i] + nrm[i] * d);
    for (size_t i = xy.size(); i-- > 0;) r.push_back(xy[i] - nrm[i] * d);
    return r;
}

PolySet unionAll(const std::vector<PolySet>& sets) {
    std::vector<Ring> rings; PolySet holes;
    for (const PolySet& s : sets) for (const Polygon2& p : s) { rings.push_back(p.outer); }
    PolySet u = unionRings(rings);
    // footprints have no holes of their own; if a caller passes some, subtract them
    for (const PolySet& s : sets) for (const Polygon2& p : s) for (const Ring& h : p.holes) { Polygon2 hp; hp.outer = h; std::reverse(hp.outer.begin(), hp.outer.end()); holes.push_back(hp); }
    return holes.empty() ? u : differenceSets(u, holes);
}

// Every set as one, holes and all (a hole of one that another covers is covered).
PolySet joined(const std::vector<PolySet>& sets) {
    PolySet all; for (const PolySet& s : sets) all.insert(all.end(), s.begin(), s.end());
    return all.empty() ? all : unionSets(all, {});
}

Vec2 centroidOf(const Ring& r) {
    double a = 0, cx = 0, cy = 0;
    for (size_t i = 0, n = r.size(); i < n; ++i) { const Vec2& p = r[i]; const Vec2& q = r[(i + 1) % n]; double c = p.x * q.y - q.x * p.y; a += c; cx += (p.x + q.x) * c; cy += (p.y + q.y) * c; }
    if (std::fabs(a) < 1e-12) return r.empty() ? Vec2() : r[0];
    return {cx / (3 * a), cy / (3 * a)};
}

double polyArea(const Polygon2& p) { double a = std::fabs(signedArea(p.outer)); for (const Ring& h : p.holes) a -= std::fabs(signedArea(h)); return a; }

void densify(const Ring& r, std::vector<Vec2>& pts, std::vector<std::pair<int, int>>& edges) {
    int start = static_cast<int>(pts.size()); size_t n = r.size();
    for (size_t i = 0; i < n; ++i) {
        const Vec2& a = r[i]; const Vec2& b = r[(i + 1) % n]; double L = distance(a, b); int k = std::max(1, static_cast<int>(std::ceil(L / kMaxEdge)));
        for (int m = 0; m < k; ++m) pts.push_back(lerp(a, b, static_cast<double>(m) / k));
    }
    int end = static_cast<int>(pts.size());
    for (int i = start; i < end; ++i) edges.emplace_back(i, i + 1 < end ? i + 1 : start);
}

struct WeldPool {
    struct Key { long long x, y; bool operator==(const Key& o) const { return x == o.x && y == o.y; } };
    struct Hash { size_t operator()(const Key& k) const { return std::hash<long long>()(k.x * 73856093LL ^ k.y * 19349663LL); } };
    std::unordered_map<Key, std::vector<std::pair<double, int>>, Hash> map;
    std::vector<DeckVertex> verts;
    int add(const Vec2& p, double z) {
        Key k{std::llround(p.x * 10000), std::llround(p.y * 10000)}; auto& slot = map[k];
        for (const auto& e : slot) if (std::fabs(e.first - z) < 1e-3) return e.second;
        int id = static_cast<int>(verts.size()); verts.push_back({p, z}); slot.emplace_back(z, id); return id;
    }
};

struct DSU {
    std::vector<int> p; explicit DSU(size_t n) : p(n) { std::iota(p.begin(), p.end(), 0); }
    int find(int a) { while (p[static_cast<size_t>(a)] != a) { p[static_cast<size_t>(a)] = p[static_cast<size_t>(p[static_cast<size_t>(a)])]; a = p[static_cast<size_t>(a)]; } return a; }
    void unite(int a, int b) { p[static_cast<size_t>(find(a))] = find(b); }
};

FlatMesh triangulateConstrained(const Polygon2& poly) {
    std::vector<Vec2> pts; std::vector<std::pair<int, int>> edges; densify(poly.outer, pts, edges); for (const Ring& h : poly.holes) densify(h, pts, edges);
    Triangulation t = constrainedTriangulation(pts, edges); FlatMesh m; m.verts.reserve(t.verts.size());
    for (const Vec2& v : t.verts) m.verts.push_back({v, 0.0});
    // (the polygon prepared once, its edges binned by y, #317: contains() made the whole ring a Clipper path again for
    // every triangle, and a sidewalk layer is one polygon the size of a city)
    const PreparedSet inside(PolySet{poly});
    for (auto tri : t.tris) {
        const Vec2 &A = t.verts[static_cast<size_t>(tri[0])], &B = t.verts[static_cast<size_t>(tri[1])], &C = t.verts[static_cast<size_t>(tri[2])];
        if (!inside.contains((A + B + C) / 3.0)) continue;
        if (cross(B - A, C - A) < 0) std::swap(tri[1], tri[2]);   // counter-clockwise, so the interior is on each edge's left
        m.tris.push_back(tri);
    }
    // the boundary as the triangles wind it (interior on the left), so a slab's side faces outward
    std::map<std::pair<int, int>, int> count; std::map<std::pair<int, int>, std::pair<int, int>> oriented;
    for (const auto& tri : m.tris) for (int k = 0; k < 3; ++k) { int a = tri[k], b = tri[(k + 1) % 3]; const std::pair<int, int> key{std::min(a, b), std::max(a, b)}; count[key]++; oriented.emplace(key, std::make_pair(a, b)); }
    for (const auto& kv : count) if (kv.second == 1) m.boundary.push_back(oriented[kv.first]);
    return m;
}

// A road end's point, and the way its spine leaves that point (the spine's own end tangent, as spineRing frames it).
Vec2 roadEndPoint(const EdgeSpec& e, int end) { return end == 0 ? e.xy.front() : e.xy.back(); }
Vec2 roadEndLeaving(const EdgeSpec& e, int end) { return end == 0 ? tangentAt(e.xy, 0) : -tangentAt(e.xy, e.xy.size() - 1); }

}  // namespace

std::vector<BandKink> bandKinks(const RoadLabGraph& g) {
    auto edgeOf = [&](const std::string& road) { const auto it = g.index.find(road); return it == g.index.end() ? -1 : it->second; };
    auto drawn = [&](int ei) { return ei >= 0 && g.edges[static_cast<size_t>(ei)].laneCount() > 0 && g.edges[static_cast<size_t>(ei)].xy.size() >= 2; };
    // THE PLACES THE FILE SAYS ROAD ENDS MEET, each a list of (road, station): every spread junction's node, every other
    // junction's arms (they meet at its one point), and both ends of every carry-on
    std::vector<std::vector<std::pair<int, double>>> meets;
    for (const ModelJunction& J : g.junctions) {
        if (!J.nodes.empty()) {
            for (const ModelNode& n : J.nodes) {
                meets.emplace_back();
                for (const ModelNodePoint& p : n.points) meets.back().emplace_back(edgeOf(p.road), p.station);
            }
        } else {
            meets.emplace_back();
            for (const ModelArm& a : J.arms) meets.back().emplace_back(edgeOf(a.road), a.station);
        }
    }
    for (size_t i = 0; i < g.streets.size(); ++i) {
        const ModelStreet& S = g.streets[i];
        for (int k = 0; k < 2; ++k) {
            const ModelStreetId on = S.carriesOn[static_cast<size_t>(k)];
            if (!on.valid() || on.index >= g.streets.size() || on.index <= i) continue;   // each pair once, from its first street
            const ModelStreet& T = g.streets[on.index];
            for (int kt = 0; kt < 2; ++kt)
                if (T.carriesOn[static_cast<size_t>(kt)].valid() && T.carriesOn[static_cast<size_t>(kt)].index == i)
                    meets.push_back({{edgeOf(S.road), k == 0 ? S.from : S.to}, {edgeOf(T.road), kt == 0 ? T.from : T.to}});
        }
    }
    struct Way { double angle; int edge, end; Vec2 at; };   // end -1: a road passing through the place
    std::set<std::array<int, 4>> seen;
    std::vector<BandKink> out;
    for (const std::vector<std::pair<int, double>>& place : meets) {
        std::vector<Way> ways;
        for (const std::pair<int, double>& p : place) {
            if (!drawn(p.first)) continue;
            const EdgeSpec& e = g.edges[static_cast<size_t>(p.first)];
            const int end = sameWrittenStation(p.second, 0) ? 0 : sameWrittenStation(p.second, e.length()) ? 1 : -1;
            if (end < 0) continue;
            const Vec2 u = roadEndLeaving(e, end);
            ways.push_back({std::atan2(u.y, u.x), p.first, end, roadEndPoint(e, end)});
        }
        // a road the place lists part way along it runs on through the place: its band is unbroken there, so it stands
        // between the ends on either side of it (only where it really passes the place: a node lists a road where it
        // leaves the junction's area, which may be metres from the node)
        for (const std::pair<int, double>& p : place) {
            if (!drawn(p.first)) continue;
            const EdgeSpec& e = g.edges[static_cast<size_t>(p.first)];
            if (!strictlyPast(p.second, 0, kWrittenStation) || !strictlyBefore(p.second, e.length(), kWrittenStation)) continue;
            const Vec2 at = pointAt(e.xy, e.s, p.second), u = tangentAtStation(e.xy, e.s, p.second);
            bool here = false;
            for (const Way& w : ways) here = here || (w.end >= 0 && atOrBefore(distance(w.at, at), g.rules.endpointTol, kSamePoint));
            if (!here) continue;
            ways.push_back({std::atan2(u.y, u.x), p.first, -1, at});
            ways.push_back({std::atan2(-u.y, -u.x), p.first, -1, at});
        }
        if (ways.size() < 2) continue;
        std::sort(ways.begin(), ways.end(), [](const Way& a, const Way& b) { return a.angle < b.angle; });
        for (size_t i = 0; i < ways.size(); ++i) {
            const Way& a = ways[i];
            const Way& b = ways[(i + 1) % ways.size()];
            if (a.end < 0 || b.end < 0 || (a.edge == b.edge && a.end == b.end)) continue;
            const EdgeSpec& A = g.edges[static_cast<size_t>(a.edge)];
            const EdgeSpec& B = g.edges[static_cast<size_t>(b.edge)];
            const Vec2 uA = roadEndLeaving(A, a.end), uB = roadEndLeaving(B, b.end);
            if (cross(uA, uB) >= 0) continue;   // the way round from A to B is no more than half a turn: no open side
            if (!atOrBefore(distance(a.at, b.at), g.rules.endpointTol, kSamePoint)) continue;   // stated, but drawn apart
            const double zA = a.end == 0 ? A.z.front() : A.z.back(), zB = b.end == 0 ? B.z.front() : B.z.back();
            if (A.z.empty() || B.z.empty() || std::fabs(zA - zB) >= g.rules.sameLevelDz) continue;   // one passes over the other
            const std::array<int, 4> key{{std::min(a.edge * 2 + a.end, b.edge * 2 + b.end), std::max(a.edge * 2 + a.end, b.edge * 2 + b.end), 0, 0}};
            if (!seen.insert(key).second) continue;
            BandKink k;
            k.edgeA = a.edge; k.endA = a.end; k.edgeB = b.edge; k.endB = b.end;
            k.turn = PI - std::fabs(std::atan2(cross(uA, uB), dot(uA, uB)));
            out.push_back(k);
        }
    }
    return out;
}

std::array<Ring, 2> mitrePieces(const RoadLabGraph& g, const BandKink& k, double halfWidthA, double halfWidthB) {
    const EdgeSpec& A = g.edges[static_cast<size_t>(k.edgeA)];
    const EdgeSpec& B = g.edges[static_cast<size_t>(k.edgeB)];
    const Vec2 pA = roadEndPoint(A, k.endA), pB = roadEndPoint(B, k.endB);
    const Vec2 uA = roadEndLeaving(A, k.endA), uB = roadEndLeaving(B, k.endB);
    // the bands' corners on the open side: A's on the left of the way it leaves, B's on the right of its own -- the same
    // arithmetic as spineRing's, so each is the band's own corner to the bit
    const Vec2 cA = pA + perp(uA) * halfWidthA, cB = pB - perp(uB) * halfWidthB;
    if (atOrBefore(distance(cA, cB), 0, kSamePoint)) return {};
    // the bisector of the open side: half way round from A's way to B's, the long way (more than half a turn)
    const double open = 2 * PI - std::fabs(std::atan2(cross(uA, uB), dot(uA, uB)));
    const double c = std::cos(open * 0.5), s = std::sin(open * 0.5);
    const Vec2 w(uA.x * c - uA.y * s, uA.x * s + uA.y * c);
    const Vec2 at = (pA + pB) * 0.5;
    const double cap = kMitreLimit * std::max(halfWidthA, halfWidthB);
    Real t = 0, u = 0;
    const bool meet = lineCross(cA, cA - uA, cB, cB - uB, t, u) && t >= 0 && u >= 0;
    if (meet) {
        const Vec2 m = cA - uA * t;
        if (dot(m - at, w) <= cap) return {{Ring{pA, cA, m}, Ring{pB, m, cB}}};
        // too sharp: cut the point off square across the bisector, `cap` out
        const double along = dot(uA, w);   // cos(open / 2): below zero, the open side being more than half a turn
        const Vec2 qA = cA - uA * ((dot(cA - at, w) - cap) / along), qB = cB - uB * ((dot(cB - at, w) - cap) / along);
        const Vec2 tip = at + w * cap;
        return {{Ring{pA, cA, qA, tip}, Ring{pB, tip, qB, cB}}};
    }
    // bands of different widths at a slight turn: their edges' lines cross behind the ends, so join the corners straight
    const Vec2 mid = (cA + cB) * 0.5;
    return {{Ring{pA, cA, mid}, Ring{pB, mid, cB}}};
}

// WHAT TWO ROADS SHARE, pair by pair (ADR-0794): every two whose ground overlaps in plan.
struct RoadPair { int a, b; };
static bool boxesMeet(const Box2& a, const Box2& b) { return a.maxX >= b.minX && b.maxX >= a.minX && a.maxY >= b.minY && b.maxY >= a.minY; }
// WHERE A ROAD REACHES, a stretch at a time: a box round every few points of its line, as wide as its widest band goes at a
// kink. A freeway ring's one box is the whole city, and every street in it was cut against the ring.
using Reach = std::vector<Box2>;
static Reach reachOf(const RoadLabGraph& g, const EdgeSpec& e) {
    constexpr size_t kRun = 8;
    const double wide = kMitreLimit * std::max(g.carriagewayHalfWidth(e), g.sidewalkOuterHalfWidth(e)) + 1.0;
    Reach out;
    for (size_t i = 0; i + 1 < e.xy.size(); i += kRun) {
        Box2 b{e.xy[i].x, e.xy[i].y, e.xy[i].x, e.xy[i].y};
        for (size_t k = i; k <= std::min(i + kRun, e.xy.size() - 1); ++k) { b.minX = std::min(b.minX, e.xy[k].x); b.maxX = std::max(b.maxX, e.xy[k].x); b.minY = std::min(b.minY, e.xy[k].y); b.maxY = std::max(b.maxY, e.xy[k].y); }
        out.push_back({b.minX - wide, b.minY - wide, b.maxX + wide, b.maxY + wide});
    }
    return out;
}
static bool reaches(const Reach& r, const Box2& b) { return std::any_of(r.begin(), r.end(), [&](const Box2& s) { return boxesMeet(s, b); }); }
static std::vector<RoadPair> overlappingPairs(const std::vector<PolySet>& ground, const std::vector<Reach>& reach) {
    std::vector<Box2> box; for (const PolySet& s : ground) box.push_back(s.empty() ? Box2{} : bounds(s));
    std::vector<RoadPair> pairs;
    for (size_t a = 0; a < ground.size(); ++a) for (size_t b = a + 1; b < ground.size(); ++b)
        if (!ground[a].empty() && !ground[b].empty() && boxesMeet(box[a], box[b]) &&
            std::any_of(reach[a].begin(), reach[a].end(), [&](const Box2& s) { return boxesMeet(s, box[b]) && reaches(reach[b], s); })) pairs.push_back({static_cast<int>(a), static_cast<int>(b)});
    return pairs;
}

// Which storey each road is on: two whose ground overlaps somewhere at two levels are on different ones.
static std::vector<int> storeysOf(const RoadLevels& levels, const std::vector<PolySet>& ground, const std::vector<RoadPair>& pairs) {
    std::vector<char> isApart(pairs.size(), 0);
    parallelRows(static_cast<int>(pairs.size()), [&](int i) {
        const RoadPair& p = pairs[static_cast<size_t>(i)];
        isApart[static_cast<size_t>(i)] = levels.sort(p.a, p.b, intersectSets(ground[static_cast<size_t>(p.a)], ground[static_cast<size_t>(p.b)])).apart;
    }, 1);
    std::vector<std::vector<int>> apart(ground.size());
    for (size_t i = 0; i < pairs.size(); ++i) if (isApart[i]) { apart[static_cast<size_t>(pairs[i].a)].push_back(pairs[i].b); apart[static_cast<size_t>(pairs[i].b)].push_back(pairs[i].a); }
    return sortIntoStoreys(apart);
}

// ONE LAYER, STOREY BY STOREY, from each road's own part of it. Where two roads of DIFFERENT storeys are one surface (a ramp
// that crosses the freeway it joins further on), the first keeps what they share and the other's part stops at it, so
// nothing is drawn twice.
static std::vector<PolySet> layerByStorey(const RoadLevels& levels, std::vector<PolySet> partOf, const std::vector<RoadPair>& pairs, const std::vector<int>& storeyOf, size_t storeys) {
    std::vector<PolySet> shared(pairs.size());
    parallelRows(static_cast<int>(pairs.size()), [&](int i) {
        const RoadPair& p = pairs[static_cast<size_t>(i)]; const size_t a = static_cast<size_t>(p.a), b = static_cast<size_t>(p.b);
        if (storeyOf[a] != storeyOf[b] && !partOf[a].empty() && !partOf[b].empty()) shared[static_cast<size_t>(i)] = levels.sort(p.a, p.b, intersectSets(partOf[a], partOf[b])).together;
    }, 1);
    for (size_t i = 0; i < pairs.size(); ++i)
        if (!shared[i].empty()) { PolySet& later = partOf[static_cast<size_t>(pairs[i].b)]; later = differenceSets(later, shared[i]); }
    std::vector<std::vector<PolySet>> of(storeys);
    for (size_t e = 0; e < partOf.size(); ++e) of[static_cast<size_t>(storeyOf[e])].push_back(std::move(partOf[e]));
    std::vector<PolySet> out(storeys);
    parallelRows(static_cast<int>(storeys), [&](int s) { out[static_cast<size_t>(s)] = joined(of[static_cast<size_t>(s)]); }, 1);
    return out;
}

void buildFootprints(const RoadLabGraph& g, const LaneSet& L, const DeckHeight& H, Pavement& out) {
    out.footprints.clear(); out.footprints.reserve(L.lanes.size());
    for (const Lane& l : L.lanes) out.footprints.push_back(offsetSet(fromRing(railRing(l.left, l.right)), kFootprintWeld));
    // THE MITRES AT KINKS (ADR-0472): each road's asphalt runs on to the bisector on the outside of the bend, as part of
    // its lane nearest there (a lane of its own road, so the piece takes its height), before the closing below looks
    // for gaps to round off; the shoulder and sidewalk bands get theirs further down
    const std::vector<BandKink> kinks = bandKinks(g);
    std::vector<std::vector<Ring>> shoulderMitres(g.edges.size()), sidewalkMitres(g.edges.size());
    for (const BandKink& k : kinks) {
        const EdgeSpec& A = g.edges[static_cast<size_t>(k.edgeA)];
        const EdgeSpec& B = g.edges[static_cast<size_t>(k.edgeB)];
        const std::array<Ring, 2> asphalt = mitrePieces(g, k, g.hw(A) + kFootprintWeld, g.hw(B) + kFootprintWeld);
        for (int side = 0; side < 2; ++side) {
            const Ring& piece = asphalt[static_cast<size_t>(side)];
            if (piece.size() < 3) continue;
            const int road = side == 0 ? k.edgeA : k.edgeB;
            const Vec2 c = centroidOf(piece);
            int owner = -1; double bd = std::numeric_limits<double>::infinity();
            for (size_t li = 0; li < L.lanes.size(); ++li) {
                const Lane& l = L.lanes[li];
                if (l.isConnector() || l.road() != road || out.footprints[li].empty()) continue;
                const double d = H.onLane(static_cast<int>(li), c).distance;
                if (d < bd) { bd = d; owner = static_cast<int>(li); }
            }
            if (owner >= 0) out.footprints[static_cast<size_t>(owner)] = unionSets(out.footprints[static_cast<size_t>(owner)], fromRing(piece));
        }
        const RoadClassSpec& cA = g.cls(A);
        const RoadClassSpec& cB = g.cls(B);
        auto keep = [&](std::vector<std::vector<Ring>>& into, const std::array<Ring, 2>& pieces) {
            if (pieces[0].size() >= 3) into[static_cast<size_t>(k.edgeA)].push_back(pieces[0]);
            if (pieces[1].size() >= 3) into[static_cast<size_t>(k.edgeB)].push_back(pieces[1]);
        };
        if (cA.shoulder > 0 && cB.shoulder > 0) keep(shoulderMitres, mitrePieces(g, k, g.carriagewayHalfWidth(A), g.carriagewayHalfWidth(B)));
        if (cA.sidewalk > 0 && cB.sidewalk > 0) keep(sidewalkMitres, mitrePieces(g, k, g.sidewalkOuterHalfWidth(A), g.sidewalkOuterHalfWidth(B)));
    }
    // ONE LEVEL AT A STATED JUNCTION (ADR-0568): two roads the road file states as arms (or inside stretches) of one junction
    // meet there at grade -- the planner says so, and the builder does not ask their own height profiles, which on a hill
    // part by more than sameLevelDz a few metres from the junction's point (river_town j5: s42 and s5 2.1 m apart at the
    // corner, their drawn decks 0.87 m), leaving the corner without its kerb return and the return, once rounded, under the
    // other road's sidewalk. A place is the junction's when it lies along each of the two roads within the junction's area
    // there (junctionAreas: its arms' box edges and mouths, its stretches inside), or within the corner rounding's own reach
    // past it: RoadLevels::meetAtJunction (road_levels.h). Read by the corner rounding (the closing, below) and the sidewalk and
    // shoulder cut (cutAtLevel). Other pairs (a gore, a carry-on, roads with no junction between them) still compare their
    // own heights (the rest of that rule: #357).
    const RoadLevels levels(g, H);
    {
        double r = g.rules.closing; out.closingAdded = 0;
        if (r > 0) {
            PolySet U = unionAll(out.footprints); PolySet extra = differenceSets(closing(U, r), U);
            std::vector<Box2> boxes; for (const PolySet& fp : out.footprints) boxes.push_back(fp.empty() ? Box2{} : bounds(fp[0]));
            // Which lane, if any, takes a piece: read off the footprints of the lanes whose boxes reach it (`near`, the same
            // list whatever the footprints hold, since the boxes are not updated) -- -1 when it is not a fillet.
            struct Fillet { double area = 0; int owner = -1; std::vector<int> near; };
            auto decide = [&](const Polygon2& piece, Fillet& f) {
                f.owner = -1; f.near.clear();
                double A = polyArea(piece); f.area = A; if (A < 0.5 || A > 4 * r * r) return;   // a fillet is a few r²; anything bigger is a median or a block
                PolySet pieceSet{piece}; PolySet grown = offsetSet(pieceSet, 0.05); Box2 pb = bounds(piece); std::vector<int> touching;
                for (size_t li = 0; li < out.footprints.size(); ++li) {
                    const Box2& b = boxes[li]; if (b.maxX < pb.minX - 0.2 || b.minX > pb.maxX + 0.2 || b.maxY < pb.minY - 0.2 || b.minY > pb.maxY + 0.2) continue;
                    f.near.push_back(static_cast<int>(li));
                    if (setArea(intersectSets(grown, out.footprints[li])) > 1e-6) touching.push_back(static_cast<int>(li));
                }
                if (touching.size() < 2) return;
                Vec2 c = centroidOf(piece.outer); bool keep = false; PolySet nearSet = offsetSet(pieceSet, 1.0);
                for (size_t i = 0; i < touching.size() && !keep; ++i) for (size_t j = i + 1; j < touching.size() && !keep; ++j) {
                    int a = touching[i], b = touching[j];
                    const int ra = L.lanes[static_cast<size_t>(a)].road(), rb = L.lanes[static_cast<size_t>(b)].road();
                    if (!(ra >= 0 && rb >= 0 ? levels.oneSurface(ra, rb, c) : std::fabs(H.own(a, c) - H.own(b, c)) < g.rules.sameLevelDz)) continue;
                    PolySet x = intersectSets(out.footprints[static_cast<size_t>(a)], out.footprints[static_cast<size_t>(b)]);
                    if (!x.empty() && setArea(intersectSets(nearSet, x)) > 1e-6) keep = true;
                }
                if (!keep) return;
                int owner = touching[0]; double bd = 1e300;
                for (int li : touching) { double d = H.onLane(li, c).distance; if (d < bd) { bd = d; owner = li; } }
                f.owner = owner;
            };
            // EVERY PIECE DECIDED ON THE SHARED POOL AGAINST THE FOOTPRINTS AS THEY STAND (#317 step 2), then taken in order:
            // a piece whose nearby lanes an earlier piece has grown is decided again against the grown footprints, so each
            // decision is the one the piece-by-piece loop made
            std::vector<Fillet> fillets(extra.size());
            parallelRows(static_cast<int>(extra.size()), [&](int i) { decide(extra[static_cast<size_t>(i)], fillets[static_cast<size_t>(i)]); });
            std::vector<char> grownLane(out.footprints.size(), 0);
            for (size_t k = 0; k < extra.size(); ++k) {
                Fillet& f = fillets[k];
                bool stale = false; for (int li : f.near) stale = stale || grownLane[static_cast<size_t>(li)];
                if (stale) decide(extra[k], f);
                if (f.owner < 0) continue;
                out.footprints[static_cast<size_t>(f.owner)] = unionSets(out.footprints[static_cast<size_t>(f.owner)], PolySet{extra[k]}); out.closingAdded += f.area;
                grownLane[static_cast<size_t>(f.owner)] = 1;
            }
        }
        out.surface = unionAll(out.footprints);
    }
    // THE LAYERS (ADR-0794). The roads are sorted into STOREYS first, so that no two on one storey pass over each other
    // anywhere; then each road's own median, shoulder and sidewalk is cut by what stands at its level, and each storey's
    // are joined. Nothing here is joined in plan across two levels: there a freeway's edges were lost inside the street's
    // it crosses, and the gap between two bridges and two streets read as a traffic island.
    const size_t nRoads = g.edges.size();
    struct Cutter { PolySet set; Box2 box; int road; int lane; int storey; };   // whose level it stands at: a road's, a lane's through a junction, or a storey's nearest road's
    std::vector<Cutter> laneCuts, hullCuts, shoulderCuts, medianCuts;
    // a road's band of one layer: its spine ring, and its mitre pieces at kinks where it has any
    auto mitredBand = [&](size_t ei, double halfWidth, const std::vector<std::vector<Ring>>& mitres) {
        if (mitres[ei].empty()) return fromRing(spineRing(g.edges[ei].xy, halfWidth));
        std::vector<Ring> rings{spineRing(g.edges[ei].xy, halfWidth)};
        rings.insert(rings.end(), mitres[ei].begin(), mitres[ei].end());
        return unionRings(rings);
    };
    for (size_t li = 0; li < L.lanes.size(); ++li)
        if (!out.footprints[li].empty()) laneCuts.push_back({out.footprints[li], bounds(out.footprints[li]), L.lanes[li].road(), static_cast<int>(li), -1});
    std::vector<PolySet> hullOf(nRoads), shoulderBand(nRoads), sidewalkBand(nRoads);   // each road's lane envelope, and its bands before any cut
    for (size_t ei = 0; ei < nRoads; ++ei) {
        const EdgeSpec& e = g.edges[ei]; if (e.laneCount() == 0) continue;
        const RoadClassSpec& c = g.cls(e);
        hullOf[ei] = fromRing(spineRing(e.xy, g.hw(e))); hullCuts.push_back({hullOf[ei], bounds(hullOf[ei]), static_cast<int>(ei), -1, -1});
        if (c.shoulder > 0) { shoulderBand[ei] = mitredBand(ei, g.carriagewayHalfWidth(e), shoulderMitres); shoulderCuts.push_back({shoulderBand[ei], bounds(shoulderBand[ei]), static_cast<int>(ei), -1, -1}); }
        if (c.sidewalk > 0) sidewalkBand[ei] = mitredBand(ei, g.sidewalkOuterHalfWidth(e), sidewalkMitres);
    }
    std::vector<Reach> reach; for (const EdgeSpec& e : g.edges) reach.push_back(reachOf(g, e));
    std::vector<std::vector<PolySet>> groundParts(nRoads);   // all the ground a road covers: its lanes (their fillets with them) and its bands
    for (const Cutter& c : laneCuts) if (c.road >= 0) groundParts[static_cast<size_t>(c.road)].push_back(c.set);
    std::vector<PolySet> ground(nRoads);
    parallelRows(static_cast<int>(nRoads), [&](int i) {
        const size_t ei = static_cast<size_t>(i);
        for (const std::vector<PolySet>* of : {&hullOf, &shoulderBand, &sidewalkBand}) if (!(*of)[ei].empty()) groundParts[ei].push_back((*of)[ei]);
        ground[ei] = joined(groundParts[ei]);
    }, 1);
    const std::vector<RoadPair> pairs = overlappingPairs(ground, reach);
    const std::vector<int> storeyOf = storeysOf(levels, ground, pairs);
    const size_t nStoreys = storeyOf.empty() ? 0 : static_cast<size_t>(*std::max_element(storeyOf.begin(), storeyOf.end())) + 1;
    out.storeys.assign(nStoreys, Storey());
    for (size_t ei = 0; ei < nRoads; ++ei) out.storeys[static_cast<size_t>(storeyOf[ei])].roads.push_back(static_cast<int>(ei));
    // the road nearest q (of one storey, or of all: -1), among those whose lanes come within 30 m
    auto nearestRoad = [&](const Vec2& q, int storey) {
        double best = std::numeric_limits<double>::infinity(); int road = -1; const Box2 qb{q.x - 30, q.y - 30, q.x + 30, q.y + 30};
        for (const Cutter& c : hullCuts) {
            if ((storey >= 0 && storeyOf[static_cast<size_t>(c.road)] != storey) || !boxesMeet(c.box, qb)) continue;
            const double d = H.onRoad(c.road, q).distance; if (d < best) { best = d; road = c.road; }
        }
        return road;
    };
    // a point INSIDE a piece (a centroid can fall outside a bent one): its largest triangle's centre
    auto inside = [&](const Polygon2& piece) {
        const FlatMesh m = triangulateConstrained(piece); double bestA = -1; Vec2 best = piece.outer.empty() ? Vec2() : piece.outer[0];
        for (const auto& t : m.tris) {
            const Vec2 &A = m.verts[static_cast<size_t>(t[0])].xy, &B = m.verts[static_cast<size_t>(t[1])].xy, &C = m.verts[static_cast<size_t>(t[2])].xy;
            const double a = std::fabs(cross(B - A, C - A)); if (a > bestA) { bestA = a; best = (A + B + C) / 3.0; }
        }
        return best;
    };
    // CUT ONLY AT ITS OWN LEVEL (Glenn, 2026-10-15: "where the elevated train deck goes over the sidewalk it removes that
    // part of the sidewalk underneath it"): `band`, road `owner`'s, less whatever of the cutters is one surface with it.
    auto cutAtLevel = [&](const PolySet& band, int owner, std::initializer_list<const std::vector<Cutter>*> cutters) {
        const Box2 bb = bounds(band);
        std::vector<PolySet> cuts;
        for (const std::vector<Cutter>* set : cutters)
            for (const Cutter& c : *set) {
                if (!boxesMeet(c.box, bb) || !reaches(reach[static_cast<size_t>(owner)], c.box)) continue;
                for (const Polygon2& piece : intersectSets(band, c.set)) {
                    if (piece.outer.size() < 3) continue;
                    const Vec2 q = inside(piece);
                    const int road = c.storey >= 0 ? nearestRoad(q, c.storey) : c.road;
                    if (road >= 0 ? levels.oneSurface(road, owner, q) : c.lane >= 0 && std::fabs(H.own(c.lane, q) - H.ownRoad(owner, q)) < g.rules.sameLevelDz) cuts.push_back(PolySet{piece});
                }
            }
        return cuts.empty() ? band : differenceSets(band, unionAll(cuts));
    };
    // THE MEDIAN is what lies inside a road's lane envelope but is not lane, and a divider's own strip (an edge with no lanes,
    // the nearest road's level)
    std::vector<PolySet> medianOf(nRoads);
    parallelRows(static_cast<int>(nRoads), [&](int i) {
        const size_t ei = static_cast<size_t>(i); const EdgeSpec& e = g.edges[ei];
        if (e.laneCount() > 0) { medianOf[ei] = cutAtLevel(hullOf[ei], i, {&laneCuts}); return; }
        if (!(g.cls(e).median > 0)) return;
        const PolySet strip = fromRing(spineRing(e.xy, g.cls(e).median));
        const int beside = nearestRoad(pointAt(e.xy, e.s, e.s.back() / 2), -1);
        medianOf[ei] = beside >= 0 ? cutAtLevel(strip, beside, {&laneCuts}) : strip;   // (the strip lies between the lanes of the road beside it)
    }, 1);
    std::vector<PolySet> medians = layerByStorey(levels, std::move(medianOf), pairs, storeyOf, nStoreys);
    // Traffic islands (Glenn: "places where the roads create a skinny opening and closing"): a hole in the
    // asphalt that is THIN — an opening of 4 m radius removes it entirely — and under 2000 m² is a kerbed
    // grass island, not a block. It joins the median layer (kerb + grass slab) and is taken out of the
    // shoulder and sidewalk layers below. Anything an opening leaves standing is land: a block.
    {
        // A hole with a BODY is normally land — a small city block — and is left alone. Inside a freeway or ramp
        // corridor there is no land: the wedge between a ramp curving away and the road it left is a GORE, and
        // leaving it as a hole showed bare ground in the middle of the pavement ("missing segments on the
        // freeway", Glenn, 2026-09-07: 3 wedges of ~1700 m² beside the band ramps). A gore is kerbed grass at
        // deck height, like any island.
        auto inRoadCorridor = [&](const Ring& h) {
            Vec2 c; for (const Vec2& q : h) c += q; c = c / static_cast<double>(h.size());
            const EdgeSpec* best = nullptr; double bd = 1e300;
            for (size_t ei = 0; ei < g.edges.size(); ++ei) { const EdgeSpec& e = g.edges[ei]; if (e.xy.size() < 2) continue; const double d = H.onRoad(static_cast<int>(ei), c).distance; if (d < bd) { bd = d; best = &e; } }
            return best && (best->isRamp() || g.cls(*best).rank >= 3);
        };
        // AN ISLAND IS ENCLOSED BY ONE SURFACE: going round its edge, each lane meets the next at one level. A hole two
        // bridges and the two streets under them make in plan is ground with a deck passing over beside it, and was given
        // a grass slab hung between the two levels. Returns the island's road, -1 when it is not enclosed.
        const std::vector<Box2> boxes = laneBoxes(out.footprints); const LaneGrid grid(boxes, out.footprints);
        const std::vector<PreparedSet> holds = prepareAll(out.footprints);
        auto oneSurface = [&](int la, int lb, const Vec2& q) {
            const int ra = L.lanes[static_cast<size_t>(la)].road(), rb = L.lanes[static_cast<size_t>(lb)].road();
            return ra >= 0 && rb >= 0 ? levels.oneSurface(ra, rb, q) : std::fabs(H.own(la, q) - H.own(lb, q)) < g.rules.sameLevelDz;
        };
        auto enclosedBy = [&](const Ring& h) {
            constexpr double kRimStep = 2.0, kOntoIt = 0.02;   // metres between looks, and how far onto the pavement each is
            const double out1 = signedArea(h) > 0 ? 1.0 : -1.0;   // the hole lies on the left of a counter-clockwise ring
            std::vector<int> reached; bool begun = false;
            for (size_t k = 0; k < h.size(); ++k) {
                const Vec2 a = h[k], d = h[(k + 1) % h.size()] - a; const double len = d.length(); if (!(len > kOntoIt)) continue;
                const Vec2 onto = Vec2(d.y, -d.x) * (out1 * kOntoIt / len);
                const int n = std::max(1, static_cast<int>(std::ceil(len / kRimStep)));
                for (int m = 0; m < n; ++m) {
                    const Vec2 q = a + d * ((m + 0.5) / n) + onto;
                    std::vector<int> here;
                    for (const int li : grid.at(q)) if (holds[static_cast<size_t>(li)].contains(q)) here.push_back(li);
                    if (here.empty()) continue;   // (a hair's gap between two lanes)
                    std::vector<int> next;
                    for (const int li : here)
                        if (!begun || std::any_of(reached.begin(), reached.end(), [&](int was) { return was == li || oneSurface(was, li, q); })) next.push_back(li);
                    if (next.empty()) return -1;
                    reached = std::move(next); begun = true;
                }
            }
            if (reached.empty()) return -1;
            const int road = L.lanes[static_cast<size_t>(reached.front())].road();
            return road >= 0 ? road : nearestRoad(h.front(), -1);
        };
        // (each hole judged on the shared pool, #317 step 2, and the islands listed in hole order)
        std::vector<const Ring*> holes;
        for (const Polygon2& sp : out.surface) for (const Ring& h : sp.holes) holes.push_back(&h);
        std::vector<int> islandOf(holes.size(), -1);
        parallelRows(static_cast<int>(holes.size()), [&](int i) {
            const Ring& h = *holes[static_cast<size_t>(i)];
            const double a = std::fabs(signedArea(h)); if (a < 2.0 || a > 2000.0) return;
            if (setArea(offsetSet(fromRing(h), -4.0)) > 1.0 && !inRoadCorridor(h)) return;   // has a body and is not in a road corridor: a small block, not an island
            islandOf[static_cast<size_t>(i)] = enclosedBy(h);
        });
        for (size_t i = 0; i < holes.size(); ++i)
            if (islandOf[i] >= 0) { PolySet& on = medians[static_cast<size_t>(storeyOf[static_cast<size_t>(islandOf[i])])]; on = unionSets(on, fromRing(*holes[i])); }
    }
    for (size_t k = 0; k < nStoreys; ++k) {   // (before they cut the shoulders and sidewalks below)
        out.storeys[k].median = withBody(medians[k], false);
        for (const Polygon2& m : out.storeys[k].median) medianCuts.push_back({PolySet{m}, bounds(m), -1, -1, static_cast<int>(k)});
    }
    // each road's shoulder and sidewalk on the shared pool (#317 step 2): a cut reads the lanes, hulls, shoulders and
    // medians, never another road's band
    std::vector<PolySet> shoulderOf(nRoads), sidewalkOf(nRoads);
    parallelRows(static_cast<int>(nRoads), [&](int i) {
        const size_t ei = static_cast<size_t>(i);
        if (!shoulderBand[ei].empty()) shoulderOf[ei] = cutAtLevel(shoulderBand[ei], i, {&laneCuts, &hullCuts, &medianCuts});
        if (!sidewalkBand[ei].empty()) sidewalkOf[ei] = cutAtLevel(sidewalkBand[ei], i, {&laneCuts, &hullCuts, &shoulderCuts, &medianCuts});
    }, 1);   // (one road a task: a long road's bands take many times a short one's)
    const std::vector<PolySet> shoulders = layerByStorey(levels, std::move(shoulderOf), pairs, storeyOf, nStoreys);
    const std::vector<PolySet> sidewalks = layerByStorey(levels, std::move(sidewalkOf), pairs, storeyOf, nStoreys);
    parallelRows(static_cast<int>(nStoreys * 2), [&](int i) {
        const size_t k = static_cast<size_t>(i / 2);
        if (i % 2 == 0) out.storeys[k].shoulder = withBody(shoulders[k], false); else out.storeys[k].sidewalk = withBody(sidewalks[k], true);
    }, 1);
    // the city's plan of them: the storeys', laid flat
    auto flat = [&](PolySet Storey::*layer) { std::vector<PolySet> all; for (const Storey& st : out.storeys) all.push_back(st.*layer); return joined(all); };
    bothAtOnce([&] { out.shoulder = flat(&Storey::shoulder); }, [&] { out.sidewalk = flat(&Storey::sidewalk); });
    out.median = flat(&Storey::median);
    out.islands.clear(); out.enclosedBlocks = 0;
    for (const Polygon2& p : out.surface) for (const Ring& h : p.holes) { double a = std::fabs(signedArea(h)); if (a > 1.0 && a < 2000.0) out.islands.push_back(a); else if (a >= 2000.0) ++out.enclosedBlocks; }
}

namespace {
// Worker count for the mesher: every hardware thread (Glenn's Threadripper: 24), LANELAB_THREADS overrides.
unsigned lanesThreads(unsigned requested = 0) {
    if (requested > 0) return std::min(requested, 64u);
    if (const char* e = std::getenv("LANELAB_THREADS")) { const int n = std::atoi(e); if (n > 0) return static_cast<unsigned>(std::min(n, 64)); }
    const unsigned hw = std::thread::hardware_concurrency(); return hw == 0 ? 1u : std::min(hw, 64u);
}
// Static, contiguous chunks: chunk t is [t*n/T, (t+1)*n/T). Deterministic partition, so per-chunk results
// concatenated in chunk order reproduce the sequential output exactly. Run on the shared pool (ADR-0288).
template <class F> void parallelChunks(size_t n, unsigned threads, F&& fn) {
    if (n == 0) return; const unsigned T = std::max(1u, std::min<unsigned>(threads, static_cast<unsigned>(std::min<size_t>(n, 1u << 16))));
    if (T == 1) { fn(0u, size_t(0), n); return; }
    engine::sharedJobs().parallelFor(0, T, [&fn, n, T](size_t t) { fn(static_cast<unsigned>(t), n * t / T, n * (t + 1) / T); });
}
}  // namespace


LaneGrid::LaneGrid(const std::vector<Box2>& boxes, const std::vector<PolySet>& fps) {
    double x1 = -1e300, y1 = -1e300; x0 = y0 = 1e300; bool any = false;
    for (size_t i = 0; i < boxes.size(); ++i) { if (fps[i].empty()) continue; any = true; x0 = std::min(x0, boxes[i].minX); y0 = std::min(y0, boxes[i].minY); x1 = std::max(x1, boxes[i].maxX); y1 = std::max(y1, boxes[i].maxY); }
    if (!any) { x0 = y0 = 0; x1 = y1 = 1; }
    cell = std::max(16.0, std::max(x1 - x0, y1 - y0) / 400.0);
    nx = std::max(1, static_cast<int>((x1 - x0) / cell) + 1); ny = std::max(1, static_cast<int>((y1 - y0) / cell) + 1); cells.resize(static_cast<size_t>(nx) * ny);
    for (size_t i = 0; i < boxes.size(); ++i) {
        if (fps[i].empty()) continue; const Box2& b = boxes[i];
        const int i0 = std::clamp(static_cast<int>((b.minX - x0) / cell), 0, nx - 1), i1 = std::clamp(static_cast<int>((b.maxX - x0) / cell), 0, nx - 1);
        const int j0 = std::clamp(static_cast<int>((b.minY - y0) / cell), 0, ny - 1), j1 = std::clamp(static_cast<int>((b.maxY - y0) / cell), 0, ny - 1);
        for (int j = j0; j <= j1; ++j) for (int ii = i0; ii <= i1; ++ii) cells[static_cast<size_t>(j) * nx + ii].push_back(static_cast<int>(i));
    }
}
const std::vector<int>& LaneGrid::at(const Vec2& p) const {
    const int i = std::clamp(static_cast<int>((p.x - x0) / cell), 0, nx - 1), j = std::clamp(static_cast<int>((p.y - y0) / cell), 0, ny - 1);
    return cells[static_cast<size_t>(j) * nx + i];
}
std::vector<Box2> laneBoxes(const std::vector<PolySet>& footprints) {
    std::vector<Box2> boxes(footprints.size()); for (size_t li = 0; li < footprints.size(); ++li) boxes[li] = footprints[li].empty() ? Box2{} : bounds(footprints[li]); return boxes;
}

void buildSurfaces(const RoadLabGraph& g, const LaneSet& L, DeckHeight& H, Pavement& out, unsigned threads, const std::function<bool(double)>* progress) {
    size_t nl = L.lanes.size();
    // one CDT over every lane outline
    std::vector<Vec2> pts; std::vector<std::pair<int, int>> edges;
    for (const PolySet& fp : out.footprints) for (const Polygon2& p : fp) { densify(p.outer, pts, edges); for (const Ring& h : p.holes) densify(h, pts, edges); }
    const auto tCdt0 = std::chrono::steady_clock::now();
    Triangulation T = constrainedTriangulation(pts, edges); out.triangles = 0;
    const double sCdt = std::chrono::duration<double>(std::chrono::steady_clock::now() - tCdt0).count();
    std::vector<Box2> boxes(nl); for (size_t li = 0; li < nl; ++li) boxes[li] = out.footprints[li].empty() ? Box2{} : bounds(out.footprints[li]);
    // pass 1: covering lanes, levels, partners, pair stats. Parallel over triangles: the per-triangle work reads
    // only (contains(), H.own()); each worker fills its own emit list, partner sets and pair stats for a contiguous
    // chunk, and the chunks are concatenated in order, so the result is the sequential one.
    struct TriLevel { int tri; int owner; };
    std::vector<TriLevel> emit; std::vector<std::set<int>> partnerSets(nl); out.pairs.clear();
    auto rankKey = [&](int li) { const Lane& l = L.lanes[static_cast<size_t>(li)]; return std::make_pair(L.rank(li, g), -static_cast<double>(l.road() >= 0 ? l.road() : static_cast<int>(nl) + li)); };   // ROAD-level order: lanes of one road tie
    const unsigned nThreads = lanesThreads(threads); const LaneGrid grid(boxes, out.footprints);
    // each footprint converted ONCE for the millions of point tests below (geom2d.h PreparedSet): the island's
    // freeway lanes are single footprints 17 km long, and converting one per triangle made this pass 9 minutes
    const std::vector<PreparedSet> prepared = prepareAll(out.footprints);
    // progress: the cover pass is most of this function; workers count triangles, chunk 0 (the calling thread) reports
    std::atomic<size_t> covered{0}; std::atomic<bool> stop{false}; const size_t totalTris = std::max<size_t>(1, T.tris.size());
    auto tick = [&](double f) { if (progress && !(*progress)(std::clamp(f, 0.0, 1.0))) stop.store(true); };
    tick(0.03);   // the CDT is done
    struct Local { std::vector<TriLevel> emit; std::vector<std::set<int>> partners; std::map<std::pair<int, int>, PairStats> pairs; };
    std::vector<Local> locals(nThreads); for (Local& lc : locals) lc.partners.assign(nl, {});
    const auto tCover0 = std::chrono::steady_clock::now();
    parallelChunks(T.tris.size(), nThreads, [&](unsigned t, size_t begin, size_t end) {
        Local& lc = locals[t]; std::vector<std::pair<double, int>> cover; std::vector<std::vector<int>> clusters; std::vector<double> clusterZ;
        size_t sinceTick = 0;
        for (size_t ti = begin; ti < end; ++ti) {
            if (++sinceTick == 4096) { covered.fetch_add(sinceTick, std::memory_order_relaxed); sinceTick = 0; if (stop.load(std::memory_order_relaxed)) return; if (t == 0) tick(0.03 + 0.85 * static_cast<double>(covered.load(std::memory_order_relaxed)) / static_cast<double>(totalTris)); }
            const auto& tri = T.tris[ti]; Vec2 c = (T.verts[tri[0]] + T.verts[tri[1]] + T.verts[tri[2]]) / 3.0;
            double area = 0.5 * std::fabs(cross(T.verts[tri[1]] - T.verts[tri[0]], T.verts[tri[2]] - T.verts[tri[0]])); if (area < 1e-6) continue;
            cover.clear();
            for (int liI : grid.at(c)) {
                const size_t li = static_cast<size_t>(liI); const Box2& b = boxes[li];
                if (c.x < b.minX || c.x > b.maxX || c.y < b.minY || c.y > b.maxY) continue;
                if (!prepared[li].contains(c)) continue;
                cover.emplace_back(H.own(liI, c), liI);
            }
            if (cover.empty()) continue;
            std::sort(cover.begin(), cover.end()); clusters.clear(); clusterZ.clear();
            for (const auto& cz : cover) {
                if (!clusters.empty() && cz.first - clusterZ.back() < g.rules.sameLevelDz) { clusters.back().push_back(cz.second); clusterZ.back() = cz.first; }
                else { clusters.push_back({cz.second}); clusterZ.push_back(cz.first); }
            }
            for (const auto& cl : clusters) {
                int owner = cl[0]; for (int m : cl) if (rankKey(m) > rankKey(owner) || (rankKey(m) == rankKey(owner) && m < owner)) owner = m;   // ties within a road: the lowest lane index
                lc.emit.push_back({static_cast<int>(ti), owner});
                for (int m : cl) for (int q : cl) { if (q == m || L.roadOf(q, g) == L.roadOf(m, g)) continue; if (rankKey(q) > rankKey(m)) lc.partners[static_cast<size_t>(m)].insert(q); }
            }
            for (size_t i = 0; i < cover.size(); ++i) for (size_t j = i + 1; j < cover.size(); ++j) {
                int a = cover[i].second, b = cover[j].second; bool same = false;
                for (const auto& cl : clusters) if (std::find(cl.begin(), cl.end(), a) != cl.end() && std::find(cl.begin(), cl.end(), b) != cl.end()) same = true;
                PairStats& ps = lc.pairs[{std::min(a, b), std::max(a, b)}]; (same ? ps.sameLevelArea : ps.separatedArea) += area; const double gap = std::fabs(cover[i].first - cover[j].first); ps.dz = std::max(ps.dz, gap);
                if (!same && gap < ps.minDz) { ps.minDz = gap; ps.minAt = c; }
            }
        }
    });
    if (stop.load()) throw BuildCancelled();
    tick(0.90);
    for (Local& lc : locals) {
        emit.insert(emit.end(), lc.emit.begin(), lc.emit.end());
        for (size_t li = 0; li < nl; ++li) partnerSets[li].insert(lc.partners[li].begin(), lc.partners[li].end());
        for (const auto& kv : lc.pairs) { PairStats& ps = out.pairs[kv.first]; ps.sameLevelArea += kv.second.sameLevelArea; ps.separatedArea += kv.second.separatedArea; ps.dz = std::max(ps.dz, kv.second.dz); if (kv.second.minDz < ps.minDz) { ps.minDz = kv.second.minDz; ps.minAt = kv.second.minAt; } }
    }
    const double sCover = std::chrono::duration<double>(std::chrono::steady_clock::now() - tCover0).count();
    // a road's lanes must share ONE deck field: union the partner sets over each parent road (connectors keep their own)
    std::map<int, std::set<int>> byRoad;
    for (size_t li = 0; li < nl; ++li) if (L.lanes[li].road() >= 0) byRoad[L.lanes[li].road()].insert(partnerSets[li].begin(), partnerSets[li].end());
    std::vector<std::vector<int>> partners(nl);
    for (size_t li = 0; li < nl; ++li) {
        const std::set<int>& src = L.lanes[li].road() >= 0 ? byRoad[L.lanes[li].road()] : partnerSets[li];
        for (int q : src) if (rankKey(q) > rankKey(static_cast<int>(li))) partners[li].push_back(q);   // strictly higher ROAD: acyclic by construction
        std::sort(partners[li].begin(), partners[li].end(), [&](int a, int b) { return rankKey(a) > rankKey(b); });
    }
    out.partners = partners; H.setPartners(partners);
    // pass 2a: the deck height of every distinct (CDT vertex, owner) pair, in parallel — the partner blends are
    // the expensive part; keys are numbered in first-use order along `emit`, so ids below match the sequential run
    const auto tH0 = std::chrono::steady_clock::now();
    std::unordered_map<long long, int> keyIndex; std::vector<std::pair<int, int>> keys; keyIndex.reserve(emit.size() * 2);
    const long long stride = static_cast<long long>(nl) + 1;
    auto keyOf = [&](int v, int owner) -> int {
        const long long k = static_cast<long long>(v) * stride + owner; auto it = keyIndex.find(k);
        if (it != keyIndex.end()) return it->second; const int id = static_cast<int>(keys.size()); keys.emplace_back(v, owner); keyIndex.emplace(k, id); return id;
    };
    std::vector<std::array<int, 3>> emitKeys(emit.size());
    for (size_t i = 0; i < emit.size(); ++i) { const auto& tri = T.tris[static_cast<size_t>(emit[i].tri)]; for (int k = 0; k < 3; ++k) emitKeys[i][static_cast<size_t>(k)] = keyOf(tri[static_cast<size_t>(k)], emit[i].owner); }
    std::vector<double> keyZ(keys.size());
    parallelChunks(keys.size(), nThreads, [&](unsigned, size_t begin, size_t end) { for (size_t i = begin; i < end; ++i) keyZ[i] = H.deck(keys[i].second, T.verts[static_cast<size_t>(keys[i].first)]); });
    const double sHeights = std::chrono::duration<double>(std::chrono::steady_clock::now() - tH0).count();
    // pass 2b: welding and components, sequential in emit order (vertex ids are assigned in first-use order)
    const auto tW0 = std::chrono::steady_clock::now();
    WeldPool pool; std::vector<int> memoId(keys.size(), -1); std::vector<std::array<int, 3>> tris; std::vector<int> owners; std::set<std::array<int, 3>> seen;
    auto vid = [&](int ki) { if (memoId[static_cast<size_t>(ki)] < 0) memoId[static_cast<size_t>(ki)] = pool.add(T.verts[static_cast<size_t>(keys[static_cast<size_t>(ki)].first)], keyZ[static_cast<size_t>(ki)]); return memoId[static_cast<size_t>(ki)]; };
    for (size_t i = 0; i < emit.size(); ++i) {
        const TriLevel& tl = emit[i]; std::array<int, 3> w{vid(emitKeys[i][0]), vid(emitKeys[i][1]), vid(emitKeys[i][2])};
        if (w[0] == w[1] || w[1] == w[2] || w[0] == w[2]) continue;
        std::array<int, 3> key = w; std::sort(key.begin(), key.end()); if (!seen.insert(key).second) continue;
        tris.push_back(w); owners.push_back(tl.owner);
    }
    out.triangles = static_cast<int>(tris.size()); const double sWeld = std::chrono::duration<double>(std::chrono::steady_clock::now() - tW0).count(); const auto tD0 = std::chrono::steady_clock::now();
    DSU dsu(pool.verts.size()); for (const auto& t : tris) { dsu.unite(t[0], t[1]); dsu.unite(t[1], t[2]); }
    std::map<int, int> compIndex; out.decks.clear();
    for (size_t ti = 0; ti < tris.size(); ++ti) {
        int root = dsu.find(tris[ti][0]); auto it = compIndex.find(root);
        if (it == compIndex.end()) { it = compIndex.emplace(root, static_cast<int>(out.decks.size())).first; out.decks.emplace_back(); }
        Surface& s = out.decks[static_cast<size_t>(it->second)]; s.tris.push_back(tris[ti]); s.triOwner.push_back(owners[ti]);
    }
    for (Surface& s : out.decks) {
        std::map<int, int> remap; std::vector<DeckVertex> verts;
        for (auto& t : s.tris) for (int& v : t) { auto it = remap.find(v); if (it == remap.end()) { it = remap.emplace(v, static_cast<int>(verts.size())).first; verts.push_back(pool.verts[static_cast<size_t>(v)]); } v = it->second; }
        s.verts = std::move(verts);
        std::map<std::pair<int, int>, int> count; std::map<std::pair<int, int>, std::pair<int, int>> oriented; std::vector<int> bdeg(s.verts.size(), 0);
        for (const auto& t : s.tris) { for (int k = 0; k < 3; ++k) { int a = t[k], b = t[(k + 1) % 3]; auto key = std::make_pair(std::min(a, b), std::max(a, b)); count[key]++; oriented.emplace(key, std::make_pair(a, b)); }
            s.area += 0.5 * std::fabs(cross(s.verts[static_cast<size_t>(t[1])].xy - s.verts[static_cast<size_t>(t[0])].xy, s.verts[static_cast<size_t>(t[2])].xy - s.verts[static_cast<size_t>(t[0])].xy)); }
        for (const auto& kv : count) { if (kv.second == 1) { s.boundary.push_back(oriented[kv.first]); bdeg[static_cast<size_t>(kv.first.first)]++; bdeg[static_cast<size_t>(kv.first.second)]++; } if (kv.second > 2) ++s.nonManifold; }
        for (int d : bdeg) if (d % 2 == 1) ++s.boundaryOdd;
        std::unordered_map<WeldPool::Key, std::vector<std::pair<double, int>>, WeldPool::Hash> xy;   // z and vertex id
        std::vector<int> vertOwner(s.verts.size(), -1); for (size_t ti = 0; ti < s.tris.size(); ++ti) for (int k : s.tris[ti]) vertOwner[static_cast<size_t>(k)] = s.triOwner[ti];
        for (size_t vi = 0; vi < s.verts.size(); ++vi) xy[{std::llround(s.verts[vi].xy.x * 10000), std::llround(s.verts[vi].xy.y * 10000)}].emplace_back(s.verts[vi].z, static_cast<int>(vi));
        for (auto& kv : xy) {
            auto& zs = kv.second; if (zs.size() < 2) continue; std::sort(zs.begin(), zs.end());
            for (size_t i = 1; i < zs.size(); ++i) if (zs[i].first - zs[i-1].first >= 1e-3 && zs[i].first - zs[i-1].first < g.rules.sameLevelDz) {
                ++s.cracks; Surface::CrackSample cs; cs.xy = s.verts[static_cast<size_t>(zs[i].second)].xy; cs.dz = zs[i].first - zs[i-1].first;
                for (const auto& zv : zs) cs.owners.push_back(vertOwner[static_cast<size_t>(zv.second)]);
                if (s.crackSamples.size() < 400) s.crackSamples.push_back(cs); break;
            }
        }
        std::sort(s.crackSamples.begin(), s.crackSamples.end(), [](const Surface::CrackSample& a, const Surface::CrackSample& b) { return a.dz > b.dz; });
        if (s.crackSamples.size() > 6) s.crackSamples.resize(6);
        std::set<int> os(s.triOwner.begin(), s.triOwner.end()); s.owners.assign(os.begin(), os.end()); s.thick = 0;
        for (int o : s.owners) { const Lane& l = L.lanes[static_cast<size_t>(o)]; s.thick = std::max(s.thick, g.classes.at(l.cls).thick); }
    }
    tick(1.0);
    std::fprintf(stderr, "lanelab: surfaces %zu tris: cdt %.1f s, cover %.1f s, heights %.1f s (%u threads), weld %.1f s, decks %.1f s\n", T.tris.size(), sCdt, sCover, sHeights, nThreads, sWeld, std::chrono::duration<double>(std::chrono::steady_clock::now() - tD0).count());
}

std::vector<FlatMesh> layerMeshes(const RoadLabGraph& g, const DeckHeight& H, const PolySet& layer, const std::vector<int>& roads, std::vector<Vec2>* spanning, const std::vector<double>* band, const std::vector<int>* storey) {
    std::vector<FlatMesh> out; const std::vector<char> want = H.edgeFlags(roads);
    const std::vector<char> own = storey ? H.edgeFlags(*storey) : std::vector<char>();
    // ON THE SHARED POOL (#317 step 2): every polygon triangulated, then every vertex's height, each its own item (a
    // sidewalk layer is a few polygons the size of a town, so the vertices, not the polygons, are what spread), then
    // each polygon's steep triangles dropped -- all of it written per polygon and gathered in polygon order below
    const size_t np = layer.size();
    std::vector<FlatMesh> meshes(np);
    parallelRows(static_cast<int>(np), [&](int i) { if (!roads.empty()) meshes[static_cast<size_t>(i)] = triangulateConstrained(layer[static_cast<size_t>(i)]); }, 1);
    std::vector<std::pair<uint32_t, uint32_t>> vertexOf;   // (polygon, vertex) of every vertex to lift
    for (size_t i = 0; i < np; ++i)
        if (!meshes[i].tris.empty())
            for (size_t k = 0; k < meshes[i].verts.size(); ++k) vertexOf.emplace_back(static_cast<uint32_t>(i), static_cast<uint32_t>(k));
    parallelRows(static_cast<int>(vertexOf.size()), [&](int j) {
        DeckVertex& v = meshes[vertexOf[static_cast<size_t>(j)].first].verts[vertexOf[static_cast<size_t>(j)].second];
        v.z = H.layerHeight(want, roads, v.xy, band, storey ? &own : nullptr);
    });
    std::vector<std::vector<Vec2>> spanningOf(np);
    std::vector<char> kept(np, 0);
    parallelRows(static_cast<int>(np), [&](int i) {
        FlatMesh& m = meshes[static_cast<size_t>(i)]; if (m.tris.empty() || roads.empty()) return;
        std::vector<Vec2>* spanning = &spanningOf[static_cast<size_t>(i)];
        // a triangle steeper than any road can be (its plane's slope over 0.35, and a quarter metre or more of rise)
        // joins two levels: drop it and rebuild the boundary so the slab's side faces follow the cut. The SLOPE, not
        // rise over the longest edge: a sliver 10 m long and a centimetre wide climbing 1.2 m across its width read
        // 12% and stayed -- a fin standing up beside the deck, its 0.3 m underside dropped straight down under it,
        // so its top 0.3 m showed its back from one side (the island's see-through audit, 2026-10-14).
        std::vector<std::array<int, 3>> keep; keep.reserve(m.tris.size());
        for (const auto& t : m.tris) {
            const DeckVertex& a = m.verts[static_cast<size_t>(t[0])]; const DeckVertex& b = m.verts[static_cast<size_t>(t[1])]; const DeckVertex& c = m.verts[static_cast<size_t>(t[2])];
            const double rise = std::max({a.z, b.z, c.z}) - std::min({a.z, b.z, c.z});
            const Vec2 ab = b.xy - a.xy, ac = c.xy - a.xy;
            const double plan = std::fabs(cross(ab, ac));   // |n_up|, twice the plan area
            const double nx = ab.y * (c.z - a.z) - (b.z - a.z) * ac.y, ny = (b.z - a.z) * ac.x - ab.x * (c.z - a.z);
            if (rise > 0.25 && std::hypot(nx, ny) > 0.35 * plan) { if (spanning) spanning->push_back((a.xy + b.xy + c.xy) / 3.0); continue; }
            keep.push_back(t);
        }
        if (keep.size() != m.tris.size()) {
            // the boundary as the triangles wind it (interior on the left), so a side faces outward
            m.tris = std::move(keep); m.boundary.clear(); std::map<std::pair<int, int>, int> count; std::map<std::pair<int, int>, std::pair<int, int>> oriented;
            for (const auto& tri : m.tris) for (int k = 0; k < 3; ++k) { int a = tri[k], b = tri[(k + 1) % 3]; const std::pair<int, int> key{std::min(a, b), std::max(a, b)}; count[key]++; oriented.emplace(key, std::make_pair(a, b)); }
            for (const auto& kv : count) if (kv.second == 1) m.boundary.push_back(oriented[kv.first]);
            if (m.tris.empty()) return;
        }
        kept[static_cast<size_t>(i)] = 1;
    });
    for (size_t i = 0; i < np; ++i) {
        if (spanning) spanning->insert(spanning->end(), spanningOf[i].begin(), spanningOf[i].end());
        if (kept[i]) out.push_back(std::move(meshes[i]));
    }
    (void)g; return out;
}

std::vector<FlatMesh> layerMeshes(const RoadLabGraph& g, const DeckHeight& H, const Pavement& pavement, LayerKind kind, std::vector<Vec2>* spanning, std::vector<int>* storeyOf) {
    const std::vector<int> roads = layerRoads(g, kind == kMedianLayer);
    const std::vector<double> band = layerBands(g, kind);
    std::vector<FlatMesh> out;
    if (roads.empty()) return out;
    for (size_t k = 0; k < pavement.storeys.size(); ++k) {
        const Storey& s = pavement.storeys[k];
        for (FlatMesh& m : layerMeshes(g, H, kind == kShoulderLayer ? s.shoulder : kind == kSidewalkLayer ? s.sidewalk : s.median, roads, spanning, &band, &s.roads)) {
            out.push_back(std::move(m)); if (storeyOf) storeyOf->push_back(static_cast<int>(k));
        }
    }
    return out;
}

std::vector<int> layerRoads(const RoadLabGraph& g, bool anyRoad) {
    std::vector<int> roads;
    for (size_t i = 0; i < g.edges.size(); ++i) { const RoadClassSpec& c = g.cls(g.edges[i]); if (g.edges[i].laneCount() > 0 && (anyRoad || c.sidewalk > 0 || c.shoulder > 0 || c.median > 0)) roads.push_back(static_cast<int>(i)); }
    return roads;
}

std::vector<double> layerBands(const RoadLabGraph& g, LayerKind kind) {
    std::vector<double> w(g.edges.size(), 0.0);
    for (size_t i = 0; i < g.edges.size(); ++i) {
        if (g.edges[i].laneCount() == 0) continue; const RoadClassSpec& c = g.cls(g.edges[i]);
        w[i] = kind == kSidewalkLayer ? c.sidewalk : kind == kShoulderLayer ? c.shoulder : c.median;
    }
    return w;
}

}  // namespace roads::lanes
}  // namespace engine
