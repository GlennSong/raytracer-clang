#include "city_plan.h"
#include "plan_scene.h"   // the freeway both sides build: what the plan clears for the scene
#include "../../../../curve.h"
#include "../../../../hash.h"   // frozenCityPlanHash
#include "../../noise.h"   // latticeValueNoise
#include "land_shape.h"   // a city shaped by its land (world.land.shape)
#include "../roads/lanes/road_graph_spec.h"   // stations
#include "../roads/lanes/polyline_ops.h"
#include "../polyline.h"   // distToPolyline, distToSegment, lineCross, nearestOnPolyline
#include "../roads/lanes/geom2d.h"          // constrainedTriangulation: the towns' cells     // pointAt, tangentAtStation: the loop's frame

#include "../parcel.h"
#include "../site_plan.h"
#include <queue>   // the commute sample's quickest way (planScore)

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <unordered_map>

namespace engine {
namespace plan {

namespace {


// ---- noise -------------------------------------------------------------------
// (the planner's own hash: hash.h's frozen one, kept until the plans' next tag)
uint32_t hash3(int x, int y, uint32_t s) { return frozenCityPlanHash(x, y, s); }
Real valueNoise(Real x, Real y, uint32_t s) {   // -1..1, smooth: procgen/noise.h's, over the planner's lattice
    return latticeValueNoise(x, y, [s](int64_t a, int64_t b) {
        return (hash3(static_cast<int>(a), static_cast<int>(b), s) & 0xFFFF) / 65535.0 * 2.0 - 1.0;
    });
}
// Periodic in theta: a closed ring stays closed.
Real ringNoise(Real theta, int k, uint32_t s) {
    Real v = 0, norm = 0;
    for (int h = 2; h <= 5; ++h) {
        const uint32_t hh = hash3(k, h, s);
        const Real phase = (hh & 0xFFFF) / 65535.0 * 2 * PI;
        const Real amp = 1.0 / h;
        v += amp * std::sin(h * theta + phase);
        norm += amp;
    }
    return v / norm;
}

// ---- roads as polylines ------------------------------------------------------
struct Polyline {
    std::vector<Vec2> pts;
    RoadClass klass = RoadClass::Local;
    Real width = 12;
    bool closed = false;
};

struct Frame {
    Vec2 c, u, v;
    Vec2 toWorld(Real a, Real b) const { return c + u * a + v * b; }
};

// Grid line positions from the centre outward: denser near the middle, the block
// growing toward midtown's rim.
std::vector<std::pair<Real, int>> gridPositions(Real coreBlock, Real midBlock, Real coreR, Real midR) {
    std::vector<std::pair<Real, int>> out{{0.0, 0}};
    for (int dir = -1; dir <= 1; dir += 2) {
        Real s = 0;
        for (int i = 1; i < 200; ++i) {
            const Real t = smoothstep01((s - coreR * 0.6) / std::max(Real(1), midR - coreR * 0.6));
            const Real step = coreBlock + (midBlock - coreBlock) * t;
            s += step;
            if (s > midR * 1.15) break;
            out.push_back({dir * s, dir * i});
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

// ---- planarize polylines (spatially hashed) ------------------------------------
struct SegRef { int road, seg; };

RoadGraph planarizePolylines(const std::vector<Polyline>& roads, Real snap = 0.6) {
    // All segments.
    std::vector<std::vector<std::vector<Real>>> cuts(roads.size());
    std::vector<std::pair<Vec2, Vec2>> segs;
    std::vector<SegRef> refs;
    for (std::size_t r = 0; r < roads.size(); ++r) {
        const auto& P = roads[r].pts;
        const std::size_t n = P.size();
        const std::size_t ns = roads[r].closed ? n : (n > 0 ? n - 1 : 0);
        cuts[r].assign(ns, {});
        for (std::size_t i = 0; i < ns; ++i) {
            segs.push_back({P[i], P[(i + 1) % n]});
            refs.push_back({static_cast<int>(r), static_cast<int>(i)});
        }
    }
    const Real cell = 40.0;
    std::unordered_map<long long, std::vector<int>> grid;
    auto key = [](int cx, int cy) { return (static_cast<long long>(cx) << 32) ^ static_cast<uint32_t>(cy); };
    for (int si = 0; si < static_cast<int>(segs.size()); ++si) {
        const Vec2& a = segs[si].first; const Vec2& b = segs[si].second;
        const int x0 = static_cast<int>(std::floor((std::min(a.x, b.x) - snap) / cell));
        const int x1 = static_cast<int>(std::floor((std::max(a.x, b.x) + snap) / cell));
        const int y0 = static_cast<int>(std::floor((std::min(a.y, b.y) - snap) / cell));
        const int y1 = static_cast<int>(std::floor((std::max(a.y, b.y) + snap) / cell));
        for (int cx = x0; cx <= x1; ++cx)
            for (int cy = y0; cy <= y1; ++cy) grid[key(cx, cy)].push_back(si);
    }
    std::set<std::pair<int, int>> tested;
    auto nearestT = [](const Vec2& p, const Vec2& a, const Vec2& b, Real& d) {
        const Vec2 ab = b - a; const Real L2 = ab.lengthSquared();
        Real t = L2 > 1e-12 ? dot(p - a, ab) / L2 : 0.0;
        t = std::max(Real(0), std::min(Real(1), t));
        d = (p - (a + ab * t)).length();
        return t;
    };
    for (const auto& [k, list] : grid) {
        for (std::size_t i = 0; i < list.size(); ++i)
            for (std::size_t j = i + 1; j < list.size(); ++j) {
                int s0 = list[i], s1 = list[j];
                if (s0 > s1) std::swap(s0, s1);
                if (!tested.insert({s0, s1}).second) continue;
                const SegRef& A = refs[s0]; const SegRef& B = refs[s1];
                if (A.road == B.road) {
                    const int n = static_cast<int>(cuts[A.road].size());
                    const int d = std::abs(A.seg - B.seg);
                    if (d <= 1 || (roads[A.road].closed && d == n - 1)) continue;   // neighbours share a vertex
                }
                const Vec2 p = segs[s0].first, q = segs[s0].second, a = segs[s1].first, b = segs[s1].second;
                Real t = 0, u = 0;   // (polyline.h)
                if (lineCross(p, q, a, b, t, u)) {
                    if (t > 1e-6 && t < 1 - 1e-6 && u > 1e-6 && u < 1 - 1e-6) {
                        cuts[A.road][A.seg].push_back(t);
                        cuts[B.road][B.seg].push_back(u);
                        continue;
                    }
                }
                // T-junctions within the snap distance: an end of one on the other.
                Real d;
                for (const Vec2* e : {&p, &q}) {
                    const Real t = nearestT(*e, a, b, d);
                    if (d < snap && t > 1e-6 && t < 1 - 1e-6) cuts[B.road][B.seg].push_back(t);
                }
                for (const Vec2* e : {&a, &b}) {
                    const Real t = nearestT(*e, p, q, d);
                    if (d < snap && t > 1e-6 && t < 1 - 1e-6) cuts[A.road][A.seg].push_back(t);
                }
            }
    }
    // Nodes, snapped on a hash.
    RoadGraph g;
    std::unordered_map<long long, std::vector<int>> nodeGrid;
    const Real ncell = 2.0;
    auto nodeAt = [&](const Vec2& p) {
        const int cx = static_cast<int>(std::floor(p.x / ncell)), cy = static_cast<int>(std::floor(p.y / ncell));
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy) {
                auto it = nodeGrid.find(key(cx + dx, cy + dy));
                if (it == nodeGrid.end()) continue;
                for (int ni : it->second)
                    if ((g.nodes[static_cast<std::size_t>(ni)].pos - p).length() < snap) return ni;
            }
        const int id = static_cast<int>(g.nodes.size());
        g.nodes.push_back(RoadNode{p});
        nodeGrid[key(cx, cy)].push_back(id);
        return id;
    };
    std::set<std::pair<int, int>> have;
    auto addEdge = [&](int a, int b, const Polyline& R) {
        if (a == b) return;
        const std::pair<int, int> k2 = {std::min(a, b), std::max(a, b)};
        if (!have.insert(k2).second) return;
        RoadEdge e{a, b, R.width, R.klass};
        g.edges.push_back(e);
    };
    for (std::size_t r = 0; r < roads.size(); ++r) {
        const auto& P = roads[r].pts;
        const std::size_t n = P.size();
        int prev = -1;
        for (std::size_t i = 0; i < cuts[r].size(); ++i) {
            const Vec2 a = P[i], b = P[(i + 1) % n];
            if (prev < 0) prev = nodeAt(a);
            std::vector<Real>& ts = cuts[r][i];
            std::sort(ts.begin(), ts.end());
            for (Real t : ts) { const int m = nodeAt(a + (b - a) * t); addEdge(prev, m, roads[r]); prev = m; }
            const int e = nodeAt(b);
            addEdge(prev, e, roads[r]);
            prev = e;
        }
    }
    return g;
}

// Remove dead-end chains shorter than `stub` (the overshoot past a crossing road).
// A LINK SHORTER THAN THE ROADS THAT MEET THERE IS NOT A LINK, it is one junction the
// planarizer found twice — two grid lines crossing a boulevard a few metres apart leave a
// triangle whose inside is narrower than the pavement around it. The plan cannot see the
// harm (the block insets to nothing and drops out of the count) but the builder paves it,
// and its lanes then sit inside each other's footprints. So the two ends become one node.
// `chains`: measure a link as the whole CHAIN between two junctions (through its 15 m samples), not one
// sample -- a 20 m connector of two samples between two arterials sat inside both their junctions and
// no lane of it owned any pavement (the island's shaped cities, where contours, spokes and the grid meet)
void collapseShortLinks(RoadGraph& g, Real sidewalk, bool chains = false) {
    // Where each node STARTED, through every pass: a merge may not move any of them further than the link it
    // collapses is long (2026-10-09). Uncapped, the union chained -- A to B, B to C, pass after pass -- and a
    // cluster of near-misses 100 m across became one junction with 17 streets pulled into it.
    std::vector<std::vector<Vec2>> origin(g.nodes.size());
    for (std::size_t i = 0; i < g.nodes.size(); ++i) origin[i] = {g.nodes[i].pos};
    for (int pass = 0; pass < 6; ++pass) {
        // Only a link BETWEEN JUNCTIONS counts: the graph's edges are 15 m samples along a
        // road, and collapsing those would fold every street into a point.
        std::vector<int> degree(g.nodes.size(), 0);
        for (const RoadEdge& e : g.edges) { ++degree[static_cast<std::size_t>(e.a)]; ++degree[static_cast<std::size_t>(e.b)]; }
        std::vector<Real> widest(g.nodes.size(), 0);
        for (const RoadEdge& e : g.edges) {
            widest[static_cast<std::size_t>(e.a)] = std::max(widest[static_cast<std::size_t>(e.a)], e.width);
            widest[static_cast<std::size_t>(e.b)] = std::max(widest[static_cast<std::size_t>(e.b)], e.width);
        }
        std::vector<int> merge(g.nodes.size());
        for (std::size_t i = 0; i < merge.size(); ++i) merge[i] = static_cast<int>(i);
        std::function<int(int)> find = [&](int a) { while (merge[static_cast<std::size_t>(a)] != a) a = merge[static_cast<std::size_t>(a)] = merge[static_cast<std::size_t>(merge[static_cast<std::size_t>(a)])]; return a; };
        bool any = false;
        std::vector<std::vector<Vec2>> group = origin;   // per root: every original position merged into it
        // join two groups only while the whole of the result stays within `cap` across
        auto join = [&](int a, int b, Real cap) {
            const int ra = find(a), rb = find(b);
            if (ra == rb) return true;
            for (const Vec2& p : group[static_cast<std::size_t>(ra)])
                for (const Vec2& q : group[static_cast<std::size_t>(rb)])
                    if ((p - q).length() > cap) return false;
            const int lo = std::min(ra, rb), hi = std::max(ra, rb);
            merge[static_cast<std::size_t>(hi)] = lo;
            auto& G = group[static_cast<std::size_t>(lo)];
            G.insert(G.end(), group[static_cast<std::size_t>(hi)].begin(), group[static_cast<std::size_t>(hi)].end());
            any = true;
            return true;
        };
        for (const RoadEdge& e : g.edges) {
            const Vec2 pa = g.nodes[static_cast<std::size_t>(e.a)].pos, pb = g.nodes[static_cast<std::size_t>(e.b)].pos;
            if (degree[static_cast<std::size_t>(e.a)] < 3 || degree[static_cast<std::size_t>(e.b)] < 3) continue;
            const Real want = 0.5 * (widest[static_cast<std::size_t>(e.a)] + widest[static_cast<std::size_t>(e.b)]) + 4 * sidewalk;
            if ((pb - pa).length() >= want) continue;
            join(e.a, e.b, want);
        }
        if (chains) {
            std::vector<std::vector<std::pair<int, int>>> adj(g.nodes.size());   // node -> (other node, edge)
            for (std::size_t ei = 0; ei < g.edges.size(); ++ei) {
                adj[static_cast<std::size_t>(g.edges[ei].a)].push_back({g.edges[ei].b, static_cast<int>(ei)});
                adj[static_cast<std::size_t>(g.edges[ei].b)].push_back({g.edges[ei].a, static_cast<int>(ei)});
            }
            for (std::size_t j = 0; j < g.nodes.size(); ++j) {
                if (degree[j] < 3) continue;
                for (const auto& [first, e0] : adj[j]) {
                    // walk the chain through degree-2 nodes to the next junction
                    std::vector<int> interior;
                    int prev = static_cast<int>(j), cur = first;
                    Real len = (g.nodes[static_cast<std::size_t>(cur)].pos - g.nodes[j].pos).length();
                    while (degree[static_cast<std::size_t>(cur)] == 2 && len < 80.0) {
                        interior.push_back(cur);
                        int next = -1;
                        for (const auto& [o, ei] : adj[static_cast<std::size_t>(cur)]) if (o != prev) { next = o; break; }
                        if (next < 0) break;
                        len += (g.nodes[static_cast<std::size_t>(next)].pos - g.nodes[static_cast<std::size_t>(cur)].pos).length();
                        prev = cur; cur = next;
                    }
                    if (degree[static_cast<std::size_t>(cur)] < 3 || cur == static_cast<int>(j)) continue;
                    const Real want = 0.5 * (widest[j] + widest[static_cast<std::size_t>(cur)]) + 4 * sidewalk;
                    if (len >= want) continue;
                    // the chain's interior goes with it only if the two ends could join
                    std::vector<int> saved = merge;
                    std::vector<std::vector<Vec2>> savedGroup = group;
                    const bool wasAny = any;
                    bool ok = join(static_cast<int>(j), cur, want);
                    for (int q : interior) ok = ok && join(static_cast<int>(j), q, want);
                    if (!ok) { merge.swap(saved); group.swap(savedGroup); any = wasAny; }
                }
            }
        }
        if (!any) return;
        // Rebuild: merged nodes keep the average position (or, merging chains, the position of the node on
        // the widest road -- an average put a kink in the arterial through it, and the next street crossed
        // the kink beside the node), edges within a group disappear.
        std::vector<Vec2> sum(g.nodes.size(), Vec2(0, 0));
        std::vector<int> count(g.nodes.size(), 0);
        std::vector<int> keep(g.nodes.size(), -1);
        for (std::size_t i = 0; i < g.nodes.size(); ++i) {
            const int r = find(static_cast<int>(i));
            sum[static_cast<std::size_t>(r)] = sum[static_cast<std::size_t>(r)] + g.nodes[i].pos;
            ++count[static_cast<std::size_t>(r)];
            int& k = keep[static_cast<std::size_t>(r)];
            if (k < 0 || widest[i] > widest[static_cast<std::size_t>(k)] + 1e-9 ||
                (std::fabs(widest[i] - widest[static_cast<std::size_t>(k)]) <= 1e-9 && degree[i] > degree[static_cast<std::size_t>(k)])) k = static_cast<int>(i);
        }
        if (chains)
            for (std::size_t r = 0; r < g.nodes.size(); ++r)
                if (keep[r] >= 0 && count[r] > 1) { sum[r] = g.nodes[static_cast<std::size_t>(keep[r])].pos * static_cast<double>(count[r]); }
        RoadGraph out;
        std::vector<std::vector<Vec2>> outOrigin;
        std::vector<int> remap(g.nodes.size(), -1);
        for (std::size_t i = 0; i < g.nodes.size(); ++i) {
            const int r = find(static_cast<int>(i));
            if (remap[static_cast<std::size_t>(r)] < 0) {
                remap[static_cast<std::size_t>(r)] = static_cast<int>(out.nodes.size());
                RoadNode n = g.nodes[static_cast<std::size_t>(r)];
                n.pos = sum[static_cast<std::size_t>(r)] * (1.0 / std::max(1, count[static_cast<std::size_t>(r)]));
                out.nodes.push_back(n);
                outOrigin.emplace_back();
            }
            remap[i] = remap[static_cast<std::size_t>(r)];
            auto& O = outOrigin[static_cast<std::size_t>(remap[i])];
            O.insert(O.end(), origin[i].begin(), origin[i].end());
        }
        std::set<std::pair<int, int>> seen;
        for (const RoadEdge& e : g.edges) {
            RoadEdge n = e;
            n.a = remap[static_cast<std::size_t>(e.a)];
            n.b = remap[static_cast<std::size_t>(e.b)];
            if (n.a == n.b) continue;
            if (!seen.insert({std::min(n.a, n.b), std::max(n.a, n.b)}).second) continue;
            out.edges.push_back(n);
        }
        g = std::move(out);
        origin = std::move(outOrigin);
    }
}

// A dead end whose free end satisfies `near` goes back to its junction whatever its length:
// a street cut short by a keep-out is not a cul-de-sac anyone designed.
void pruneStubsNear(RoadGraph& g, const std::function<bool(const Vec2&)>& near) {
    for (int pass = 0; pass < 8; ++pass) {
        std::vector<std::vector<int>> inc(g.nodes.size());
        for (int e = 0; e < static_cast<int>(g.edges.size()); ++e) {
            inc[static_cast<std::size_t>(g.edges[e].a)].push_back(e);
            inc[static_cast<std::size_t>(g.edges[e].b)].push_back(e);
        }
        std::vector<char> drop(g.edges.size(), 0);
        bool any = false;
        for (int v = 0; v < static_cast<int>(g.nodes.size()); ++v) {
            if (inc[static_cast<std::size_t>(v)].size() != 1 || !near(g.nodes[static_cast<std::size_t>(v)].pos)) continue;
            int cur = v, e = inc[static_cast<std::size_t>(v)][0];
            while (true) {
                drop[static_cast<std::size_t>(e)] = 1;
                any = true;
                const RoadEdge& E = g.edges[static_cast<std::size_t>(e)];
                const int nxt = E.a == cur ? E.b : E.a;
                if (inc[static_cast<std::size_t>(nxt)].size() != 2) break;   // reached a junction (or another end)
                const auto& ie = inc[static_cast<std::size_t>(nxt)];
                e = ie[0] == e ? ie[1] : ie[0];
                cur = nxt;
            }
        }
        if (!any) break;
        std::vector<RoadEdge> kept;
        for (std::size_t i = 0; i < g.edges.size(); ++i) if (!drop[i]) kept.push_back(g.edges[i]);
        g.edges.swap(kept);
    }
}

// THIN AND TINY BLOCKS (Glenn, 2026-09-23: "very close and criss crossing roads ... will make weird
// blocks"). A block is judged by its own shape — its area, and 2 * area / perimeter, about the radius
// of the largest circle that fits in it — because that is what fails: a block narrower than a street's
// half-width and sidewalk each side, plus room to build, holds nothing, and its corners are the
// shallow junctions the lanes builder handles worst. Each failing block loses one side, merging it with
// its neighbour: the longest LOCAL street segment (junction to junction) on its boundary — never an
// arterial or a collector, which carry the main streets, frontage roads and the streets under the
// freeways. Dead ends that leaves are pruned. `where` limits the pass to blocks whose centroid it
// accepts. With `dryRun` it only counts. Returns the blocks that failed (before any removal).
int simplifyThinBlocks(RoadGraph& g, Real minArea, Real minRadius, const std::function<bool(const Vec2&)>& where, bool dryRun, int* removedOut) {
    std::vector<char> alive(g.edges.size(), 1);
    auto other = [&](int e, int n) { const RoadEdge& E = g.edges[static_cast<std::size_t>(e)]; return E.a == n ? E.b : E.a; };
    int firstBad = -1, removed = 0;
    std::set<long long> hopeless;
    for (int iter = 0; iter < 2000; ++iter) {
        // the faces: at each node its live edges by angle; a face turns to the next edge clockwise
        std::vector<std::vector<std::pair<Real, int>>> at(g.nodes.size());
        for (int e = 0; e < static_cast<int>(g.edges.size()); ++e) {
            if (!alive[static_cast<std::size_t>(e)]) continue;
            const RoadEdge& E = g.edges[static_cast<std::size_t>(e)];
            if (E.a == E.b) continue;
            const Vec2 pa = g.nodes[static_cast<std::size_t>(E.a)].pos, pb = g.nodes[static_cast<std::size_t>(E.b)].pos;
            at[static_cast<std::size_t>(E.a)].push_back({std::atan2(pb.y - pa.y, pb.x - pa.x), e});
            at[static_cast<std::size_t>(E.b)].push_back({std::atan2(pa.y - pb.y, pa.x - pb.x), e});
        }
        for (auto& v : at) std::sort(v.begin(), v.end());
        std::vector<char> seen(g.edges.size() * 2, 0);
        struct Face { Real area = 0, perim = 0; Vec2 centroid; std::vector<int> edges; };
        const Face* worst = nullptr; Face worstFace; Real worstScore = 1e30; int bad = 0;
        for (int h0 = 0; h0 < static_cast<int>(g.edges.size()) * 2; ++h0) {
            if (seen[static_cast<std::size_t>(h0)] || !alive[static_cast<std::size_t>(h0 / 2)]) continue;
            Face f; Real cx = 0, cy = 0; int h = h0, guard = 0;
            while (!seen[static_cast<std::size_t>(h)] && guard++ < 100000) {
                seen[static_cast<std::size_t>(h)] = 1;
                const int e = h / 2; const RoadEdge& E = g.edges[static_cast<std::size_t>(e)];
                const int u = h % 2 ? E.b : E.a, v = h % 2 ? E.a : E.b;
                const Vec2 pu = g.nodes[static_cast<std::size_t>(u)].pos, pv = g.nodes[static_cast<std::size_t>(v)].pos;
                const Real cr = pu.x * pv.y - pv.x * pu.y;
                f.area += cr; cx += (pu.x + pv.x) * cr; cy += (pu.y + pv.y) * cr;
                f.perim += (pv - pu).length();
                f.edges.push_back(e);
                // at v, the edge just clockwise of the one we came in on
                const auto& lst = at[static_cast<std::size_t>(v)];
                std::size_t k = 0;
                for (; k < lst.size(); ++k) if (lst[k].second == e && other(e, v) == u) break;
                const int nxt = lst[(k + lst.size() - 1) % lst.size()].second;
                h = 2 * nxt + (g.edges[static_cast<std::size_t>(nxt)].a == v ? 0 : 1);
            }
            f.area *= 0.5;
            if (f.area <= 1.0) continue;   // the outer face (and degenerate ones)
            f.centroid = Vec2(cx / (6 * f.area), cy / (6 * f.area));
            if (!where(f.centroid)) continue;
            const Real radius = 2 * f.area / std::max(Real(1), f.perim);
            if (f.area >= minArea && radius >= minRadius) continue;
            long long key = 0; for (int e : f.edges) key = key * 1000003 + e;
            if (hopeless.count(key)) continue;
            ++bad;
            if (radius < worstScore) { worstScore = radius; worstFace = f; worst = &worstFace; }
        }
        if (firstBad < 0) firstBad = bad;
        if (dryRun || !worst) break;
        // the longest local segment on its boundary, junction to junction
        auto degree = [&](int n) { return at[static_cast<std::size_t>(n)].size(); };
        std::vector<int> best; Real bestLen = -1;
        std::set<int> tried;
        for (int e0 : worst->edges) {
            if (tried.count(e0) || g.edges[static_cast<std::size_t>(e0)].klass != RoadClass::Local) continue;
            std::vector<int> seg{e0}; tried.insert(e0);
            for (int dir = 0; dir < 2; ++dir) {
                int e = e0, n = dir ? g.edges[static_cast<std::size_t>(e0)].b : g.edges[static_cast<std::size_t>(e0)].a;
                while (degree(n) == 2) {
                    const auto& lst = at[static_cast<std::size_t>(n)];
                    const int nx = lst[0].second == e ? lst[1].second : lst[0].second;
                    if (g.edges[static_cast<std::size_t>(nx)].klass != RoadClass::Local || tried.count(nx)) break;
                    seg.push_back(nx); tried.insert(nx); n = other(nx, n); e = nx;
                }
            }
            Real len = 0;
            for (int e : seg) len += (g.nodes[static_cast<std::size_t>(g.edges[static_cast<std::size_t>(e)].a)].pos - g.nodes[static_cast<std::size_t>(g.edges[static_cast<std::size_t>(e)].b)].pos).length();
            if (len > bestLen) { bestLen = len; best = seg; }
        }
        if (best.empty()) { long long key = 0; for (int e : worst->edges) key = key * 1000003 + e; hopeless.insert(key); continue; }
        for (int e : best) alive[static_cast<std::size_t>(e)] = 0;
        ++removed;
        // dead ends the removal left: back to their junction, local streets only
        for (int pass = 0; pass < 8; ++pass) {
            std::vector<int> deg(g.nodes.size(), 0);
            for (std::size_t e = 0; e < g.edges.size(); ++e) if (alive[e]) { ++deg[static_cast<std::size_t>(g.edges[e].a)]; ++deg[static_cast<std::size_t>(g.edges[e].b)]; }
            bool any = false;
            for (std::size_t e = 0; e < g.edges.size(); ++e) {
                if (!alive[e] || g.edges[e].klass != RoadClass::Local) continue;
                for (int end : {g.edges[e].a, g.edges[e].b})
                    if (deg[static_cast<std::size_t>(end)] == 1 && (end == best.front() || true)) {
                        // only dead ends the pass made: next to a removed segment's junctions
                        bool near = false;
                        for (int r : best) for (int q : {g.edges[static_cast<std::size_t>(r)].a, g.edges[static_cast<std::size_t>(r)].b})
                            if ((g.nodes[static_cast<std::size_t>(q)].pos - g.nodes[static_cast<std::size_t>(end)].pos).length() < 200) near = true;
                        if (near) { alive[e] = 0; any = true; break; }
                    }
            }
            if (!any) break;
        }
    }
    if (!dryRun) {
        std::vector<RoadEdge> kept;
        for (std::size_t e = 0; e < g.edges.size(); ++e) if (alive[e]) kept.push_back(g.edges[e]);
        g.edges.swap(kept);
    }
    if (removedOut) *removedOut = removed;
    return std::max(0, firstBad);
}

// NEAR MISSES. The planariser makes a T only where a street's end lies within its snap (0.6 m) of
// another; a street that stops 1-5 m short -- cut back from a keep-out, clipped by the land, or laid
// to a boundary the other street does not quite follow -- stops INSIDE that street's pavement and is
// never joined to it: a dead end no car can turn out of, which the scorecard counted as metres
// "paved into another" (886 m on metro_v2_test, 1890 m on metro_planned) and which made 13 of
// metro_v2_test's 17 dead ends. Each such street is carried STRAIGHT ON, along its own heading over
// its last 12 m, to the street it was running into, if that is within the other's half-width + 2 m
// and it crosses at 30 degrees or more. Moving the end sideways onto the nearest point instead swung
// the last 4 m piece of a cut street through a sliver angle (river_town's slivers went 4 -> 22).
void joinNearMisses(RoadGraph& g, Real sidewalk) {
    std::vector<std::vector<int>> inc(g.nodes.size());
    for (int e = 0; e < static_cast<int>(g.edges.size()); ++e) {
        inc[static_cast<std::size_t>(g.edges[e].a)].push_back(e);
        inc[static_cast<std::size_t>(g.edges[e].b)].push_back(e);
    }
    // Not where collapseShortLinks would fuse the new T with the next junction along that street
    // (closer than half their widest streets + 4 sidewalks): a fifth arm 4 degrees off another was
    // metro_planned's new sliver junctions. Walked along the street both ways from the T.
    auto tooNearJunction = [&](int e, Real t, Real tWidest) {
        const RoadEdge& E = g.edges[static_cast<std::size_t>(e)];
        const Real L = (g.nodes[static_cast<std::size_t>(E.b)].pos - g.nodes[static_cast<std::size_t>(E.a)].pos).length();
        for (int side = 0; side < 2; ++side) {
            int cur = side ? E.b : E.a, via = e;
            Real dist = side ? (1 - t) * L : t * L;
            for (int hops = 0; hops < 64 && dist < 60.0; ++hops) {
                const std::vector<int>& ie = inc[static_cast<std::size_t>(cur)];
                if (ie.size() >= 3) {
                    Real widest = tWidest;
                    for (int k : ie) widest = std::max(widest, g.edges[static_cast<std::size_t>(k)].width);
                    if (dist < widest + 4 * sidewalk) return true;
                    break;
                }
                if (ie.size() != 2) break;
                via = ie[0] == via ? ie[1] : ie[0];
                const RoadEdge& N = g.edges[static_cast<std::size_t>(via)];
                const int nxt = N.a == cur ? N.b : N.a;
                dist += (g.nodes[static_cast<std::size_t>(nxt)].pos - g.nodes[static_cast<std::size_t>(cur)].pos).length();
                cur = nxt;
            }
        }
        return false;
    };
    const int nNodes = static_cast<int>(g.nodes.size());
    for (int v = 0; v < nNodes; ++v) {
        if (inc[static_cast<std::size_t>(v)].size() != 1) continue;
        const RoadEdge own = g.edges[static_cast<std::size_t>(inc[static_cast<std::size_t>(v)][0])];
        const int nb = own.a == v ? own.b : own.a;
        const Vec2 p = g.nodes[static_cast<std::size_t>(v)].pos;
        // its heading over its last 12 m (back through plain chain vertices)
        Vec2 back = g.nodes[static_cast<std::size_t>(nb)].pos;
        for (int cur = v, e = inc[static_cast<std::size_t>(v)][0], hops = 0; hops < 8 && (back - p).length() < 12.0; ++hops) {
            const RoadEdge& E = g.edges[static_cast<std::size_t>(e)];
            const int nxt = E.a == cur ? E.b : E.a;
            back = g.nodes[static_cast<std::size_t>(nxt)].pos;
            if (inc[static_cast<std::size_t>(nxt)].size() != 2) break;
            e = inc[static_cast<std::size_t>(nxt)][0] == e ? inc[static_cast<std::size_t>(nxt)][1] : inc[static_cast<std::size_t>(nxt)][0];
            cur = nxt;
        }
        if ((p - back).length() < 1e-6) continue;
        const Vec2 heading = normalize(p - back);
        int best = -1; Real bs = 1e30, bt = 0;
        for (std::size_t e = 0; e < g.edges.size(); ++e) {
            const RoadEdge& E = g.edges[e];
            if (E.a == v || E.b == v || E.a == nb || E.b == nb) continue;   // its own street, at its own end
            const Vec2 a = g.nodes[static_cast<std::size_t>(E.a)].pos, ab = g.nodes[static_cast<std::size_t>(E.b)].pos - a;
            const Real L = ab.length();
            if (L < 1e-6) continue;
            const Real den = cross(heading, ab);
            if (std::fabs(den) < 0.5 * L) continue;   // shallower than 30 degrees: a sliver the builder cannot pave
            const Real sRay = cross(a - p, ab) / den, t = cross(a - p, heading) / den;
            // ahead of the end, or behind it: a street that overshot the centreline ended inside the
            // pavement past it, and goes back to the line
            const Real reach = E.width * Real(0.5) + 2.0;
            if (sRay < -reach || sRay > reach || t < 0 || t > 1 || std::fabs(sRay) >= std::fabs(bs)) continue;
            if (tooNearJunction(static_cast<int>(e), t, std::max(E.width, own.width))) continue;
            best = static_cast<int>(e); bs = sRay; bt = t;
        }
        if (best < 0) continue;
        const RoadEdge E = g.edges[static_cast<std::size_t>(best)];
        const Vec2 a = g.nodes[static_cast<std::size_t>(E.a)].pos, b = g.nodes[static_cast<std::size_t>(E.b)].pos;
        const Real len = (b - a).length();
        // onto the nearer end of that segment if the T would land within 1 m of it, else a new node
        int w;
        if (bt * len < 1.0) w = E.a;
        else if ((1 - bt) * len < 1.0) w = E.b;
        else {
            w = static_cast<int>(g.nodes.size());
            g.nodes.push_back(RoadNode{a + (b - a) * bt});
            const int restId = static_cast<int>(g.edges.size());
            g.edges[static_cast<std::size_t>(best)].b = w;
            RoadEdge rest = E;
            rest.a = w;
            g.edges.push_back(rest);
            for (int& ie : inc[static_cast<std::size_t>(E.b)]) if (ie == best) ie = restId;
            inc.push_back({best, restId});
        }
        // the street's end moves on to the T, straight ahead of it
        const int oId = inc[static_cast<std::size_t>(v)][0];
        RoadEdge& o = g.edges[static_cast<std::size_t>(oId)];
        (o.a == v ? o.a : o.b) = w;
        inc[static_cast<std::size_t>(w)].push_back(oId);
        inc[static_cast<std::size_t>(v)].clear();
    }
}

// A STREET BROKEN IN TWO: two dead ends facing each other within 6 m (a cut that took a few metres
// out of one street) become one node again; up to 20 m apart, facing and in line, the piece between is laid again (a
// town's ring left 16 m short of itself, Kingswood's, ADR-0324).
void joinFacingEnds(RoadGraph& g) {
    std::vector<std::vector<int>> inc(g.nodes.size());
    for (int e = 0; e < static_cast<int>(g.edges.size()); ++e) {
        inc[static_cast<std::size_t>(g.edges[e].a)].push_back(e);
        inc[static_cast<std::size_t>(g.edges[e].b)].push_back(e);
    }
    auto heading = [&](int v) {
        const RoadEdge& E = g.edges[static_cast<std::size_t>(inc[static_cast<std::size_t>(v)][0])];
        const int nb = E.a == v ? E.b : E.a;
        return normalize(g.nodes[static_cast<std::size_t>(v)].pos - g.nodes[static_cast<std::size_t>(nb)].pos);
    };
    std::vector<int> ends;
    for (int v = 0; v < static_cast<int>(inc.size()); ++v) if (inc[static_cast<std::size_t>(v)].size() == 1) ends.push_back(v);
    std::vector<char> used(g.nodes.size(), 0);
    for (std::size_t i = 0; i < ends.size(); ++i)
        for (std::size_t j = i + 1; j < ends.size(); ++j) {
            const int u = ends[i], v = ends[j];
            if (used[static_cast<std::size_t>(u)] || used[static_cast<std::size_t>(v)]) continue;
            const Vec2 pu = g.nodes[static_cast<std::size_t>(u)].pos, pv = g.nodes[static_cast<std::size_t>(v)].pos;
            const Real d = (pv - pu).length();
            if (d > 20.0) continue;
            const Vec2 hu = heading(u), hv = heading(v);
            if (dot(hu, hv) > -0.85 || (d > 0.5 && dot(hu, (pv - pu) / d) < 0.85)) continue;   // facing, and in line
            used[static_cast<std::size_t>(u)] = used[static_cast<std::size_t>(v)] = 1;
            if (d > 6.0) {   // the missing piece, as the street it belongs to
                RoadEdge link = g.edges[static_cast<std::size_t>(inc[static_cast<std::size_t>(u)][0])];
                link.a = u;
                link.b = v;
                link.oneWay = false;
                g.edges.push_back(link);
                continue;
            }
            g.nodes[static_cast<std::size_t>(u)].pos = (pu + pv) * Real(0.5);
            RoadEdge& o = g.edges[static_cast<std::size_t>(inc[static_cast<std::size_t>(v)][0])];
            (o.a == v ? o.a : o.b) = u;
        }
}

// LOOPS HANGING OFF ONE JUNCTION (Glenn, 2026-10-29: "We should prune weird looped single roads"):
// a cycle of streets whose only way to the rest of the network is one junction -- in the block-cut
// tree of the street graph, a leaf block that is a cycle. Small ones are scraps of a crossing the
// planariser left (2-6 m triangles where three streets cross within a few metres); a large one is a
// street round a block a keep-out cut every other link to (river_town's seed 41, 526 m round). No
// street plan lays one on purpose. Its edges go; pruneStubs then takes what dangled from it.
std::vector<char> findHangingLoopEdges(const RoadGraph& g) {
    const int n = static_cast<int>(g.nodes.size());
    std::vector<std::vector<std::pair<int, int>>> adj(static_cast<std::size_t>(n));   // node -> (other node, edge)
    for (int e = 0; e < static_cast<int>(g.edges.size()); ++e) {
        if (g.edges[e].a == g.edges[e].b) continue;
        adj[static_cast<std::size_t>(g.edges[e].a)].push_back({g.edges[e].b, e});
        adj[static_cast<std::size_t>(g.edges[e].b)].push_back({g.edges[e].a, e});
    }
    // Tarjan's biconnected components, iterative: each component is a list of edges
    std::vector<int> tin(static_cast<std::size_t>(n), -1), low(static_cast<std::size_t>(n), 0);
    std::vector<int> artCount(static_cast<std::size_t>(n), 0);   // >0: an articulation point
    std::vector<std::vector<int>> comps;
    std::vector<int> estack;
    int timer = 0;
    struct Frame { int v, parentEdge; std::size_t next; int children; };
    for (int root = 0; root < n; ++root) {
        if (tin[static_cast<std::size_t>(root)] >= 0 || adj[static_cast<std::size_t>(root)].empty()) continue;
        std::vector<Frame> st{{root, -1, 0, 0}};
        tin[static_cast<std::size_t>(root)] = low[static_cast<std::size_t>(root)] = timer++;
        while (!st.empty()) {
            Frame& f = st.back();
            if (f.next < adj[static_cast<std::size_t>(f.v)].size()) {
                const auto [u, e] = adj[static_cast<std::size_t>(f.v)][f.next++];
                if (e == f.parentEdge) continue;
                if (tin[static_cast<std::size_t>(u)] < 0) {
                    estack.push_back(e);
                    tin[static_cast<std::size_t>(u)] = low[static_cast<std::size_t>(u)] = timer++;
                    ++f.children;
                    st.push_back({u, e, 0, 0});
                } else if (tin[static_cast<std::size_t>(u)] < tin[static_cast<std::size_t>(f.v)]) {
                    estack.push_back(e);
                    low[static_cast<std::size_t>(f.v)] = std::min(low[static_cast<std::size_t>(f.v)], tin[static_cast<std::size_t>(u)]);
                }
                continue;
            }
            const Frame done = f;
            st.pop_back();
            if (st.empty()) {
                if (done.children > 1) artCount[static_cast<std::size_t>(done.v)] = 1;
                continue;
            }
            Frame& parent = st.back();
            low[static_cast<std::size_t>(parent.v)] = std::min(low[static_cast<std::size_t>(parent.v)], low[static_cast<std::size_t>(done.v)]);
            if (low[static_cast<std::size_t>(done.v)] >= tin[static_cast<std::size_t>(parent.v)]) {
                if (st.size() > 1 || parent.children > 1) artCount[static_cast<std::size_t>(parent.v)] = 1;
                std::vector<int> comp;
                while (!estack.empty()) {
                    const int x = estack.back();
                    estack.pop_back();
                    comp.push_back(x);
                    if (x == done.parentEdge) break;
                }
                comps.push_back(std::move(comp));
            }
        }
    }
    // the root of a DFS tree with more than one child is an articulation point too (set above)
    std::vector<char> drop(g.edges.size(), 0);
    // (the largest block is the network itself, never a loop hanging off it: a terraced town's streets are ONE block,
    // and a single stub off it read as "the whole town hangs off one junction", ADR-0326)
    std::size_t largest = 0;
    for (std::size_t k = 1; k < comps.size(); ++k) if (comps[k].size() > comps[largest].size()) largest = k;
    for (std::size_t ci = 0; ci < comps.size(); ++ci) {
        const std::vector<int>& c = comps[ci];
        if (ci == largest) continue;
        if (c.size() < 2) continue;   // a bridge, not a cycle
        std::vector<int> vs;
        for (int e : c) { vs.push_back(g.edges[static_cast<std::size_t>(e)].a); vs.push_back(g.edges[static_cast<std::size_t>(e)].b); }
        std::sort(vs.begin(), vs.end());
        vs.erase(std::unique(vs.begin(), vs.end()), vs.end());
        int arts = 0;
        for (int v : vs) arts += artCount[static_cast<std::size_t>(v)];
        if (arts == 1) for (int e : c) drop[static_cast<std::size_t>(e)] = 1;
    }
    return drop;
}

void dropHangingLoops(RoadGraph& g) {
    const std::vector<char> drop = findHangingLoopEdges(g);
    std::vector<RoadEdge> kept;
    for (std::size_t i = 0; i < g.edges.size(); ++i) if (!drop[i]) kept.push_back(g.edges[i]);
    g.edges.swap(kept);
}

void pruneStubs(RoadGraph& g, Real stub) {
    for (int pass = 0; pass < 4; ++pass) {
        std::vector<std::vector<int>> inc(g.nodes.size());
        for (int e = 0; e < static_cast<int>(g.edges.size()); ++e) {
            inc[static_cast<std::size_t>(g.edges[e].a)].push_back(e);
            inc[static_cast<std::size_t>(g.edges[e].b)].push_back(e);
        }
        std::vector<char> drop(g.edges.size(), 0);
        bool any = false;
        for (int v = 0; v < static_cast<int>(g.nodes.size()); ++v) {
            if (inc[static_cast<std::size_t>(v)].size() != 1) continue;
            std::vector<int> chain;
            Real len = 0;
            int cur = v, e = inc[static_cast<std::size_t>(v)][0];
            while (true) {
                chain.push_back(e);
                const RoadEdge& E = g.edges[static_cast<std::size_t>(e)];
                const int nxt = E.a == cur ? E.b : E.a;
                len += (g.nodes[static_cast<std::size_t>(nxt)].pos - g.nodes[static_cast<std::size_t>(cur)].pos).length();
                if (len > stub) break;
                if (inc[static_cast<std::size_t>(nxt)].size() != 2) {   // reached a junction (or another end)
                    for (int c : chain) drop[static_cast<std::size_t>(c)] = 1;
                    any = true;
                    break;
                }
                const auto& ie = inc[static_cast<std::size_t>(nxt)];
                e = ie[0] == e ? ie[1] : ie[0];
                cur = nxt;
            }
        }
        if (!any) break;
        std::vector<RoadEdge> kept;
        for (std::size_t i = 0; i < g.edges.size(); ++i) if (!drop[i]) kept.push_back(g.edges[i]);
        g.edges.swap(kept);
    }
}

Real polylineLength(const RoadGraph& g) {
    Real L = 0;
    for (const RoadEdge& e : g.edges) L += (g.nodes[static_cast<std::size_t>(e.a)].pos - g.nodes[static_cast<std::size_t>(e.b)].pos).length();
    return L;
}

const char* planClassName(RoadClass k) {
    switch (k) {
        case RoadClass::Freeway: return "freeway";
        case RoadClass::Arterial: return "arterial";
        case RoadClass::Collector: return "collector";
        case RoadClass::Ramp: return "ramp";
        default: return "local";
    }
}

// The nearest point on a polyline: its distance, and the direction the polyline runs there.
// Distance alone cannot tell a CROSSING from a shared line — a street crossing a 22 m arterial
// is inside its corridor for fifty metres — so everything that asks "are these two roads on top
// of each other" asks about the angle too.
Real distToPolylineDir(const Vec2& p, const std::vector<Vec2>& P, Vec2* dirOut, bool* pastEndOut) {
    // BESIDE the road, or PAST THE END of it? A road that continues where another stops -- the same street on the far
    // side of a junction -- is nearest to that road's last vertex, not to any point along it. That is a continuation,
    // not two roads sharing a line, and it is most of what a naive distance test reports. (polyline.h; `dirOut` keeps
    // the caller's when no segment had a direction)
    const PolylineNearest n = nearestOnPolyline(p, P);
    if (dirOut && n.dir.lengthSquared() > 0) *dirOut = n.dir;
    if (pastEndOut && n.dist < 1e30) *pastEndOut = n.pastEnd;
    return n.dist;
}

// Two roads share a line when they are inside each other's corridor AND running the same way.
constexpr Real kParallelSin = 0.35;   // ~20 degrees: anything more open is a crossing
bool sharesLine(const Vec2& dirA, const Vec2& dirB) { return std::fabs(cross(dirA, dirB)) < kParallelSin; }

// Distance between two segments: 0 when they cross, else the nearest endpoint approach.
Real segmentDistance(const Vec2& a0, const Vec2& a1, const Vec2& b0, const Vec2& b1) {
    Real t = 0, u = 0;
    if (lineCross(a0, a1, b0, b1, t, u) && t >= 0 && t <= 1 && u >= 0 && u <= 1) return 0;
    return std::min(std::min(distToSegment(a0, b0, b1), distToSegment(a1, b0, b1)),
                    std::min(distToSegment(b0, a0, a1), distToSegment(b1, a0, a1)));
}

// MEETING EXACTLY (2026-10-09, Glenn: "many roads merged together"). The shaped layout lays its street
// families separately -- grid, contours, spokes, wedge streets -- and each used to stop NEAR the next: a grid
// street a few metres short of the boulevard or past it, a wedge street starting 8 m inside it, 20 m from where
// a grid street came in. Planarizing joins only what touches (0.6 m), so the near-misses were overlapping
// pavements with no junction, and collapseShortLinks then pulled them into one star. These put a street's end
// ON the line it meets.

// Every place polyline P crosses one of `lines`, as (station along P, point), by station.
std::vector<std::pair<Real, Vec2>> crossingsWith(const std::vector<Vec2>& P, const std::vector<std::vector<Vec2>>& lines) {
    std::vector<std::pair<Real, Vec2>> out;
    Real st = 0;
    for (std::size_t i = 0; i + 1 < P.size(); ++i) {
        const Vec2 a0 = P[i], r = P[i + 1] - P[i];
        const Real len = r.length();
        for (const std::vector<Vec2>& L : lines)
            for (std::size_t j = 0; j + 1 < L.size(); ++j) {
                Real t = 0, u = 0;   // (polyline.h; half-open along the line: a crossing at a vertex counts once)
                if (!lineCross(a0, P[i + 1], L[j], L[j + 1], t, u)) continue;
                if (t >= 0 && t < 1 && u >= 0 && u <= 1) out.push_back({st + t * len, a0 + r * t});
            }
        st += len;
    }
    std::sort(out.begin(), out.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
    return out;
}

// P between stations s0 and s1, its ends interpolated exactly.
std::vector<Vec2> cutPolyline(const std::vector<Vec2>& P, Real s0, Real s1) {
    std::vector<Vec2> out;
    Real st = 0;
    for (std::size_t i = 0; i + 1 < P.size(); ++i) {
        const Real len = (P[i + 1] - P[i]).length(), e = st + len;
        auto at = [&](Real s) { return P[i] + (P[i + 1] - P[i]) * (len > 1e-12 ? (s - st) / len : 0.0); };
        if (out.empty() && s0 <= e) out.push_back(at(std::max(s0, st)));
        if (!out.empty()) {
            if (s1 <= e) { out.push_back(at(s1)); break; }
            if (e > s0) out.push_back(P[i + 1]);
        }
        st = e;
    }
    // drop near-duplicate points the cuts leave
    std::vector<Vec2> clean;
    for (const Vec2& q : out) if (clean.empty() || (q - clean.back()).length() > 0.5) clean.push_back(q);
    if (clean.size() == 1 && out.size() > 1) clean.push_back(out.back());
    return clean;
}

std::vector<std::size_t> dpKeep(const Poly2& P, Real tol) {
    if (P.size() < 4) { std::vector<std::size_t> all(P.size()); for (std::size_t i = 0; i < P.size(); ++i) all[i] = i; return all; }
    return simplifyRun(P, tol);   // (polyline.h)
}

// Cut roads where `blocked(point, half-width)` holds -- walked at 4 m so a cut lands within a few
// metres of the edge, not a vertex away -- keeping the pieces between longer than `minLen`.
std::vector<Polyline> cutRoadsWhere(const std::vector<Polyline>& roads, Real sidewalk,
                                    const std::function<bool(const Vec2&, Real)>& blocked, Real minLen = 30.0) {
    std::vector<Polyline> kept;
    for (const Polyline& p : roads) {
        const Real half = p.width / 2 + sidewalk;
        std::vector<Vec2> dense;
        const std::size_t n = p.pts.size(), segs = p.closed ? n : n - 1;
        for (std::size_t i = 0; n >= 2 && i < segs; ++i) {
            const Vec2 a = p.pts[i], b = p.pts[(i + 1) % n];
            const int m = std::max(1, static_cast<int>(std::ceil((b - a).length() / 4.0)));
            for (int k = 0; k < m; ++k) dense.push_back(a + (b - a) * (Real(k) / m));
        }
        if (!p.closed && n) dense.push_back(p.pts.back());
        bool any = false;
        for (const Vec2& q : dense) if (blocked(q, half)) { any = true; break; }
        if (!any) { kept.push_back(p); continue; }
        Polyline cur = p;
        cur.closed = false;
        cur.pts.clear();
        auto flush = [&] {
            if (cur.pts.size() >= 2 && stations(cur.pts).back() > minLen) kept.push_back(cur);
            cur.pts.clear();
        };
        for (const Vec2& q : dense) {
            if (blocked(q, half)) flush();
            else cur.pts.push_back(q);
        }
        flush();
    }
    return kept;
}

}  // namespace

std::vector<char> hangingLoopEdges(const RoadGraph& g) { return findHangingLoopEdges(g); }

// ---- brief I/O -------------------------------------------------------------------
Brief briefFromJson(const nlohmann::json& j) {
    Brief b;
    b.name = j.value("name", b.name);
    b.seed = j.value("seed", b.seed);
    b.size = j.value("size", b.size);
    if (j.contains("center") && j["center"].is_array() && j["center"].size() == 2)
        b.center = Vec2(j["center"][0].get<Real>(), j["center"][1].get<Real>());
    if (j.contains("core")) {
        const auto& c = j["core"];
        b.coreRadius = c.value("radius", b.coreRadius);
        if (c.contains("block") && c["block"].size() == 2) { b.coreBlockU = c["block"][0]; b.coreBlockV = c["block"][1]; }
        b.gridAngleDeg = c.value("angle", b.gridAngleDeg);
        b.arterialEvery = c.value("arterialEvery", b.arterialEvery);
    }
    if (j.contains("midtown")) {
        const auto& m = j["midtown"];
        b.midRadius = m.value("radius", b.midRadius);
        if (m.contains("block") && m["block"].size() == 2) { b.midBlockU = m["block"][0]; b.midBlockV = m["block"][1]; }
        b.warp = m.value("warp", b.warp);
    }
    if (j.contains("outskirts")) {
        const auto& o = j["outskirts"];
        b.ringSpacing = o.value("ringSpacing", b.ringSpacing);
        b.spokes = o.value("spokes", b.spokes);
        b.curvature = o.value("curvature", b.curvature);
        b.wedgeStreetSpacing = o.value("streetSpacing", b.wedgeStreetSpacing);
        b.outerMargin = o.value("margin", b.outerMargin);
    }
    if (j.contains("freeway")) {
        const auto& f = j["freeway"];
        b.freewayRadius = f.value("radius", b.freewayRadius);
        b.freewayRadials = f.value("radials", b.freewayRadials);
        b.freewayWobble = f.value("wobble", b.freewayWobble);
    }
    b.relief = j.value("relief", b.relief);
    if (j.contains("world")) b.world = j["world"];
    if (j.contains("roads")) {
        const auto& r = j["roads"];
        b.localWidth = r.value("local", b.localWidth);
        b.collectorWidth = r.value("collector", b.collectorWidth);
        b.arterialWidth = r.value("arterial", b.arterialWidth);
        b.freewayWidth = r.value("freeway", b.freewayWidth);
        b.sidewalk = r.value("sidewalk", b.sidewalk);
    }
    return b;
}

nlohmann::json briefToJson(const Brief& b) {
    nlohmann::json j = {{"name", b.name}, {"seed", b.seed}, {"size", b.size}, {"center", {b.center.x, b.center.y}},
            {"core", {{"radius", b.coreRadius}, {"block", {b.coreBlockU, b.coreBlockV}}, {"angle", b.gridAngleDeg},
                      {"arterialEvery", b.arterialEvery}}},
            {"midtown", {{"radius", b.midRadius}, {"block", {b.midBlockU, b.midBlockV}}, {"warp", b.warp}}},
            {"outskirts", {{"ringSpacing", b.ringSpacing}, {"spokes", b.spokes}, {"curvature", b.curvature},
                           {"streetSpacing", b.wedgeStreetSpacing}, {"margin", b.outerMargin}}},
            {"freeway", {{"radius", b.freewayRadius}, {"radials", b.freewayRadials}, {"wobble", b.freewayWobble}}},
            {"relief", b.relief},
            {"roads", {{"local", b.localWidth}, {"collector", b.collectorWidth}, {"arterial", b.arterialWidth},
                       {"freeway", b.freewayWidth}, {"sidewalk", b.sidewalk}}}};
    if (!b.world.is_null()) j["world"] = b.world;
    return j;
}

Brief variantOf(const Brief& b, int k) {
    if (k <= 0) return b;
    Brief v = b;
    auto u = [&](int salt) { return (hash3(k, salt, b.seed) & 0xFFFF) / 65535.0; };   // 0..1
    v.name = b.name + "_v" + std::to_string(k);
    v.seed = b.seed * 7919u + static_cast<uint32_t>(k) * 104729u;
    v.gridAngleDeg = b.gridAngleDeg + (u(1) - 0.5) * 40.0;
    const Real bs = 0.85 + 0.3 * u(2);
    v.coreBlockU *= bs; v.coreBlockV *= bs;
    v.midBlockU *= 0.85 + 0.3 * u(3); v.midBlockV *= 0.85 + 0.3 * u(3);
    v.arterialEvery = 2 + static_cast<int>(u(4) * 2.99);
    v.warp = b.warp * (0.5 + u(5));
    v.spokes = std::max(6, b.spokes + static_cast<int>((u(6) - 0.5) * 8));
    v.curvature = b.curvature * (0.5 + u(7));
    v.ringSpacing = b.ringSpacing * (0.85 + 0.3 * u(8));
    v.freewayRadius = b.freewayRadius * (0.92 + 0.12 * u(9));
    v.freewayRadials = static_cast<int>(u(10) * 3.99);
    v.coreRadius = b.coreRadius * (0.85 + 0.3 * u(11));
    return v;
}

const char* blockUseName(BlockUse u) {
    switch (u) {
        case BlockUse::Lots: return "lots";
        case BlockUse::Landmark: return "landmark";
        case BlockUse::Park: return "park";
        case BlockUse::RightOfWay: return "right_of_way";
    }
    return "?";
}

// ---- generate -----------------------------------------------------------------------
CityPlan generatePlan(const Brief& B) {
    CityPlan plan;
    plan.brief = B;
    const Real ang = B.gridAngleDeg * PI / 180.0;
    const Frame F{B.center, Vec2(std::cos(ang), std::sin(ang)), Vec2(-std::sin(ang), std::cos(ang))};
    const Real outerR = B.size * 0.5 - B.outerMargin;
    const Real corridorHalf = freewaySection(B).frontage;   // out to the frontage roads either side of the ring
    // --- LAND (world.land, ADR-0106): a city sited on an island is shaped BY the island. Glenn: "The
    // city also needs to fit the terrain. Part of the city is in the water and another part looks
    // embedded into the mountain." So the land comes first: the city's FOOTPRINT is the buildable
    // ground connected to its centre -- dry (above seaLevel + minHeight; a river is the river step's),
    // gentle (maxSlope, measured over 40 m) and not far above the centre (maxRise: a city climbs its
    // foothills, not the mountain) -- and the plan is drawn to it:
    //   * midtown's rim follows the footprint's edge (a waterfront boulevard along the coast);
    //   * the freeway ring pulls in along the foot of the slopes, and where it meets the sea it opens
    //     into a C against the coast (plan.ringArc);
    //   * every street outside the footprint is cut (below, before the river step).
    const nlohmann::json landSpec = B.world.is_object() ? B.world.value("land", nlohmann::json()) : nlohmann::json();
    struct LandMask { Vec2 o; Real cell = 10; int n = 0; std::vector<char> dry, fit, base; };
    LandMask land;
    // SHAPED (world.land.shape): the city's limits grown over its land to a target area, and the
    // streets laid in them by depth (land_shape.h) -- not a circle trimmed to fit
    const bool shaped = landSpec.is_object() && landSpec.value("shape", false);
    LandShape shape;
    std::shared_ptr<const Hydrology> landHy;   // the world's water, for the shape's inner edges and its bridges
    constexpr int kBins = 360;
    std::vector<Real> edgeR(kBins, 1e30);       // the footprint's reach along each bearing (smoothed)
    std::vector<Real> edgeSea(kBins, 0);        // ...and how much of it ends at the water (0..1)
    if (landSpec.is_object()) {
        const HeightField g = sceneGround(B);
        const std::shared_ptr<const Hydrology> hy = worldHydrology(B);
        landHy = hy;
        const Real sea = B.world.value("seaLevel", 0.0) + landSpec.value("minHeight", 1.5);
        const Real maxSlope = landSpec.value("maxSlope", 0.08), maxRise = landSpec.value("maxRise", 50.0);
        // the mask reaches the city and 200 m past it -- and, when the brief sites towns at the expressways' ends, the
        // whole ground grid they are sited in: a town past the mask was "not land" and lost every street (ADR-0670)
        const Real half = std::max(Real(B.size * 0.5 + 200),
                                   B.world.contains("towns") ? Real(B.world.value("grid", B.size * 0.5 + 60)) : Real(0));
        land.o = B.center - Vec2(half, half);
        land.n = static_cast<int>(std::ceil(2 * half / land.cell)) + 1;
        const int N = land.n;
        auto at = [N](int i, int j) { return static_cast<std::size_t>(j) * static_cast<std::size_t>(N) + static_cast<std::size_t>(i); };
        std::vector<Real> h(static_cast<std::size_t>(N) * N);
        std::vector<char> river(h.size(), 0);
        for (int j = 0; j < N; ++j)
            for (int i = 0; i < N; ++i) {
                const Vec2 p(land.o.x + i * land.cell, land.o.y + j * land.cell);
                h[at(i, j)] = g(p.x, p.y);
                // a RIVER is not sea: its channel is carved below the beach, and a street across it is
                // the river step's to bridge or stop -- as are its steep banks
                river[at(i, j)] = hy && hy->distanceToRiver(p.x, p.y, 60.0) < 40.0;
            }
        const Real hc = g(B.center.x, B.center.y);
        land.dry.assign(h.size(), 0);
        land.base.assign(h.size(), 0);
        std::vector<char> ok(h.size(), 0);
        for (int j = 0; j < N; ++j)
            for (int i = 0; i < N; ++i) {
                const int i0 = std::max(0, i - 2), i1 = std::min(N - 1, i + 2), j0 = std::max(0, j - 2), j1 = std::min(N - 1, j + 2);
                const Real sx = (h[at(i1, j)] - h[at(i0, j)]) / (land.cell * std::max(1, i1 - i0));
                const Real sy = (h[at(i, j1)] - h[at(i, j0)]) / (land.cell * std::max(1, j1 - j0));
                const std::size_t k = at(i, j);
                land.dry[k] = h[k] > sea || river[k];
                land.base[k] = land.dry[k] && (river[k] || std::hypot(sx, sy) < maxSlope);
                ok[k] = land.base[k] && (river[k] || h[k] - hc < maxRise);
            }
        // the footprint: what of it is connected to the centre (the nearest fit ground, if the centre isn't)
        land.fit.assign(h.size(), 0);
        int ci = N / 2, cj = N / 2;
        for (int r = 0; r < 40 && !ok[at(ci, cj)]; ++r)
            for (int dj = -r; dj <= r; ++dj)
                for (int di = -r; di <= r; ++di)
                    if (!ok[at(ci, cj)] && ok[at(N / 2 + di, N / 2 + dj)]) { ci = N / 2 + di; cj = N / 2 + dj; }
        if (ok[at(ci, cj)]) {
            std::vector<std::pair<int, int>> stack{{ci, cj}};
            land.fit[at(ci, cj)] = 1;
            while (!stack.empty()) {
                const auto [i, j] = stack.back();
                stack.pop_back();
                const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
                for (const auto& d : nb) {
                    const int u = i + d[0], v = j + d[1];
                    if (u < 0 || v < 0 || u >= N || v >= N || land.fit[at(u, v)] || !ok[at(u, v)]) continue;
                    land.fit[at(u, v)] = 1;
                    stack.push_back({u, v});
                }
            }
        }
        // its reach along each bearing, and what stops it
        std::vector<Real> raw(kBins);
        std::vector<char> rawSea(kBins, 0);
        for (int b = 0; b < kBins; ++b) {
            const Real th = 2 * PI * b / kBins;
            const Vec2 d(std::cos(th), std::sin(th));
            Real r = 0;
            for (; r < half - 20; r += land.cell * 0.5) {
                const Vec2 p = B.center + d * r;
                const int i = static_cast<int>(std::lround((p.x - land.o.x) / land.cell)), j = static_cast<int>(std::lround((p.y - land.o.y) / land.cell));
                if (!land.fit[at(i, j)]) {
                    // the COAST, if the water is within 200 m on: a bluff over the beach is the shore,
                    // not a mountainside to pull the ring in from
                    for (Real r2 = r; r2 < r + 200 && !rawSea[b]; r2 += land.cell) {
                        const Vec2 q = B.center + d * r2;
                        const int u = static_cast<int>(std::lround((q.x - land.o.x) / land.cell)), v = static_cast<int>(std::lround((q.y - land.o.y) / land.cell));
                        rawSea[b] = u < 0 || v < 0 || u >= N || v >= N || !land.dry[at(u, v)];
                    }
                    break;
                }
            }
            raw[b] = r;
        }
        // smoothed: the least reach within 5 degrees (a gully is not a gap), then averaged over 7
        std::vector<Real> lo(kBins);
        for (int b = 0; b < kBins; ++b) {
            Real m = 1e30;
            for (int k = -5; k <= 5; ++k) m = std::min(m, raw[static_cast<std::size_t>((b + k + kBins) % kBins)]);
            lo[static_cast<std::size_t>(b)] = m;
        }
        for (int b = 0; b < kBins; ++b) {
            Real sum = 0;
            int sea = 0;
            for (int k = -7; k <= 7; ++k) { sum += lo[static_cast<std::size_t>((b + k + kBins) % kBins)]; sea += rawSea[static_cast<std::size_t>((b + k + kBins) % kBins)]; }
            edgeR[static_cast<std::size_t>(b)] = sum / 15;
            edgeSea[static_cast<std::size_t>(b)] = sea / Real(15);
        }
        if (shaped) {
            LandShapeParams sp;
            sp.cell = land.cell;
            sp.targetArea = landSpec.value("area", PI * B.size * B.size * 0.16);
            sp.slopeWeight = landSpec.value("slopeWeight", sp.slopeWeight);
            sp.riseWeight = landSpec.value("riseWeight", sp.riseWeight);
            sp.seaLevel = B.world.value("seaLevel", -1e9);
            sp.coastPull = landSpec.value("coastPull", sp.coastPull);
            sp.coastReach = landSpec.value("coastReach", sp.coastReach);
            sp.smooth = landSpec.value("smooth", 60.0);
            if (hy && landSpec.value("waterEdges", true)) sp.water = [hy](const Vec2& q) { return hy->isWet(q.x, q.y, 0.0); };
            auto base = [&](const Vec2& q) {
                const int i = static_cast<int>(std::lround((q.x - land.o.x) / land.cell)), j = static_cast<int>(std::lround((q.y - land.o.y) / land.cell));
                return i >= 0 && j >= 0 && i < N && j < N && land.base[at(i, j)] != 0;
            };
            shape = growLandShape(g, base, B.center, half - 20, sp);
        }
    }
    auto edgeAt = [&](Real th, Real* seaOut = nullptr) {
        const int b = ((static_cast<int>(std::lround(th / (2 * PI) * kBins)) % kBins) + kBins) % kBins;
        if (seaOut) *seaOut = edgeSea[static_cast<std::size_t>(b)];
        return edgeR[static_cast<std::size_t>(b)];
    };
    auto landAt = [&](const Vec2& p, bool streets) {
        if (land.n == 0) return true;
        const int i = static_cast<int>(std::lround((p.x - land.o.x) / land.cell)), j = static_cast<int>(std::lround((p.y - land.o.y) / land.cell));
        if (i < 0 || j < 0 || i >= land.n || j >= land.n) return false;
        const std::size_t k = static_cast<std::size_t>(j) * static_cast<std::size_t>(land.n) + static_cast<std::size_t>(i);
        // the limits, and a street's overshoot; the city's own water is the river step's to judge
        if (streets && shaped) return shape.depthAt(p) > -12.0 || shape.isWater(p);
        return streets ? land.fit[k] != 0 : land.dry[k] != 0;
    };
    // The freeway ring and its corridor: the ring's centreline radius at an angle, and the
    // half-width out to the frontage roads either side of it. On land it keeps its outer frontage
    // road off the slopes; toward the sea it holds its radius and is cut there into a C.
    auto freewayR = [&](Real th) {
        const Real r = B.freewayRadius + B.freewayWobble * ringNoise(th, 777, B.seed);
        Real sea = 0;
        const Real e = edgeAt(th, &sea);
        const Real onLand = std::min(r, e - corridorHalf - 30);
        return onLand + (r - onLand) * smoothstep01((sea - 0.3) / 0.4);   // blended, so a C has no kink where coast meets foothill
    };
    auto midR = [&](Real theta) {
        const Real r = B.midRadius * (1.0 + 0.05 * ringNoise(theta, 99, B.seed));
        if (land.n == 0) return r;
        // inside the ring's corridor, and inside the footprint: along the coast, a waterfront boulevard
        Real lim = edgeAt(theta) - 40;
        if (B.freewayRadius > 0) lim = std::min(lim, freewayR(theta) - corridorHalf - 40);
        return std::max(std::min(r, lim), std::min(r, Real(150)));
    };
    // A ring at the city's edge has its frontage roads too: with its corridor reaching past the
    // outskirts (river_town's ring stands at the outskirts' own radius), the outskirts' streets ran out
    // under it and stopped -- 22 dead ends round river_town's ring, and metro_v2_test's west side.
    const bool haveFreeway = B.freewayRadius > B.midRadius + corridorHalf && B.freewayRadius - corridorHalf < outerR;
    // The warp field: zero in the core, full at midtown's rim — and zero again across the
    // freeway's corridor. The freeway is not warped (at 260 m a 19 m warp bends it tighter
    // than a motorway can), so a warped frontage road wandered 37-69 m from it: too close
    // for a ramp beside the deck in places, and never parallel enough to land one along.
    auto warped = [&](const Vec2& p) {
        const Vec2 d = p - B.center;
        const Real r = d.length();
        Real w = B.warp * smoothstep01((r - B.coreRadius) / std::max(Real(1), B.midRadius - B.coreRadius));
        if (haveFreeway && w > 0) {
            const Real off = std::fabs(r - freewayR(std::atan2(d.y, d.x)));
            w *= smoothstep01((off - corridorHalf - 10) / 80.0);
        }
        if (w <= 0) return p;
        const Real s = 1.0 / 260.0;
        return p + Vec2(valueNoise(p.x * s, p.y * s, B.seed + 11), valueNoise(p.x * s + 17.3, p.y * s + 5.1, B.seed + 23)) * w;
    };
    std::vector<Polyline> roads;
    // --- the grid (core + midtown), clipped to midtown's (wobbly) rim, overshooting it a little ---
    const auto posU = gridPositions(B.coreBlockU, B.midBlockU, B.coreRadius, B.midRadius);
    const auto posV = gridPositions(B.coreBlockV, B.midBlockV, B.coreRadius, B.midRadius);
    auto gridLine = [&](Real fixed, bool alongV, int idx) {
        const bool arterial = idx % std::max(1, B.arterialEvery) == 0;
        Polyline cur;
        cur.klass = arterial ? RoadClass::Arterial : RoadClass::Local;
        cur.width = arterial ? B.arterialWidth : B.localWidth;
        const Real L = B.midRadius * 1.25, step = 15.0;
        // A grid line ENDS ON the rim boulevard — it does not run 25 m past it. Overshooting
        // put the last stretch of every grid line inside the boulevard's corridor, and a line
        // that leaves tangentially stayed in it for hundreds of metres: two roads on one line.
        // A grid line CROSSES the rim boulevard and stops just past it: a real crossing, which
        // the planarizer splits into a junction (an analytic "rim point" of my own landed a
        // metre off the boulevard's own vertices and made TWO nodes, which is a road running
        // beside itself). The overshoot is short enough for pruneStubs to take back.
        const Real overshoot = 10.0;
        auto flush = [&] { if (cur.pts.size() >= 2) roads.push_back(cur); cur.pts.clear(); };
        const Vec2 dirLine = alongV ? F.v : F.u;
        for (Real t = -L; t <= L; t += step) {
            const Vec2 p = alongV ? F.toWorld(fixed, t) : F.toWorld(t, fixed);
            const Vec2 d = p - B.center;
            const Real th = std::atan2(d.y, d.x);
            // A line that leaves TANGENTIALLY would run inside the boulevard's corridor for
            // hundreds of metres — two roads on one line. Within 20 degrees of parallel, it
            // stops before the corridor instead of grazing along it. Parallel to the RIM as it
            // runs, and that far from it: where the land flattens the rim (midR held in from a
            // coast or a mountain front), a circle's tangent and the difference of radii said a
            // grid arterial 30 m inside a straight stretch of rim crossed it at 40 degrees -- the
            // two ran side by side, paved into each other, on every seed of metro_v2_test's coast.
            const Real rim = midR(th), dist = d.length();
            const Vec2 radial = dist > 1e-6 ? d * (1 / dist) : Vec2(1, 0);
            const Real e = 0.01;
            const Vec2 rimAt = B.center + radial * rim;
            const Vec2 tangent = normalize(B.center + Vec2(std::cos(th + e), std::sin(th + e)) * midR(th + e) -
                                           (B.center + Vec2(std::cos(th - e), std::sin(th - e)) * midR(th - e)));
            const Real gap = std::fabs(cross(tangent, p - rimAt));
            const bool grazing = !std::getenv("RT_PLAN_NOGRAZE") &&
                                 std::fabs(cross(dirLine, tangent)) < 0.35 && dist <= rim &&
                                 gap < B.arterialWidth / 2 + B.sidewalk + cur.width / 2 + B.sidewalk;
            if (dist <= rim + overshoot && !grazing) cur.pts.push_back(warped(p));
            else flush();
        }
        flush();
    };
    for (const auto& [s, i] : posU) gridLine(s, true, std::abs(i));
    for (const auto& [s, i] : posV) gridLine(s, false, std::abs(i));
    // --- midtown's rim: a boulevard the grid Ts into ---
    auto ringAt = [&](std::function<Real(Real)> radius, RoadClass k, Real w) {
        Polyline ring; ring.klass = k; ring.width = w; ring.closed = true;
        const Real r0 = radius(0);
        const int n = std::max(24, static_cast<int>(2 * PI * r0 / 15.0));
        for (int i = 0; i < n; ++i) {
            const Real th = 2 * PI * i / n;
            const Real r = radius(th);
            ring.pts.push_back(warped(B.center + Vec2(std::cos(th), std::sin(th)) * r));
        }
        return ring;
    };
    roads.push_back(ringAt(midR, RoadClass::Arterial, B.arterialWidth));
    // --- outskirts: rings (collectors), spokes (arterials), wedge locals ---
    // The freeway runs between two FRONTAGE roads (collectors hugging its right-of-way).
    // No local street crosses that corridor, so the blocks either side stay whole — with
    // locals running across it, every block in the freeway's band straddled the freeway
    // and the whole ring of land was right-of-way.
    struct BandEdge { Real base; std::function<Real(Real)> r; bool corridorInner; };
    std::vector<BandEdge> bandEdges{{B.midRadius, midR, false}};
    if (haveFreeway) {
        auto inner = [&, freewayR, corridorHalf](Real th) { return freewayR(th) - corridorHalf; };
        auto outer = [&, freewayR, corridorHalf](Real th) { return freewayR(th) + corridorHalf; };
        roads.push_back(ringAt(inner, RoadClass::Collector, B.collectorWidth));
        roads.push_back(ringAt(outer, RoadClass::Collector, B.collectorWidth));
        bandEdges.push_back({B.freewayRadius - corridorHalf, inner, true});
        bandEdges.push_back({B.freewayRadius + corridorHalf, outer, false});
    }
    for (int k = 1; ; ++k) {
        const Real rk = B.midRadius + k * B.ringSpacing;
        if (rk > outerR) break;
        auto rf = [&, rk, k](Real th) { return rk + B.curvature * ringNoise(th, k, B.seed); };
        // Keep a ring clear of the corridor and its frontage roads (the frontage roads ARE its
        // rings there) — at every angle: both wobble, so bases 100 m apart can still touch.
        if (haveFreeway) {
            const Real want = B.collectorWidth + 2 * B.sidewalk + 10;
            bool touches = false;
            for (int i = 0; i < 72 && !touches; ++i) {
                const Real th = 2 * PI * i / 72;
                touches = std::fabs(rf(th) - (freewayR(th) - corridorHalf)) < want ||
                          std::fabs(rf(th) - (freewayR(th) + corridorHalf)) < want;
            }
            if (touches) continue;
        }
        roads.push_back(ringAt(rf, RoadClass::Collector, B.collectorWidth));
        bandEdges.push_back({rk, rf, false});
    }
    std::sort(bandEdges.begin(), bandEdges.end(), [](const BandEdge& a, const BandEdge& b) { return a.base < b.base; });
    std::vector<Real> spokeTheta;
    std::vector<std::vector<Vec2>> spokeLines;   // a spoke MEANDERS: its angle is not where it is
    for (int s = 0; s < B.spokes; ++s) {
        const Real th0 = 2 * PI * (s + 0.5 * ((hash3(s, 3, B.seed) & 0xFF) / 255.0 - 0.5)) / B.spokes;
        spokeTheta.push_back(th0);
        Polyline sp; sp.klass = RoadClass::Arterial; sp.width = B.arterialWidth;
        for (Real r = midR(th0) - 8.0; r <= outerR + 8.0; r += 15.0) {
            const Real th = th0 + (B.curvature / std::max(Real(200), r)) * valueNoise(r / 180.0, s * 3.1, B.seed + 41);
            sp.pts.push_back(warped(B.center + Vec2(std::cos(th), std::sin(th)) * r));
        }
        spokeLines.push_back(sp.pts);
        roads.push_back(sp);
    }
    std::sort(spokeTheta.begin(), spokeTheta.end());
    // STREETS UNDER THE RING. Only the spokes used to cross the freeway's corridor, ten crossings
    // round a 6.4 km ring; with the system interchanges taking the stretch round each expressway,
    // the diamonds that fitted all landed on one side (Glenn: "on-ramps on one side but not the
    // other"). A collector now crosses the corridor midway between each pair of spokes, frontage
    // road to frontage road, passing under the ring — twice the places a diamond can stand, evenly
    // round it. Where one meets a system interchange, its keep-out cuts it, like any street there.
    // It runs on, like a spoke, to the ring each side of the corridor: a ramp lands on it at a
    // four-way out past the band, and a street that stopped at the frontage road left no room
    // for one — every diamond on the new crossings fell back to the frontage road and failed.
    std::vector<Real> underTheta;
    if (haveFreeway && spokeTheta.size() >= 2) {
        std::size_t ci = 0;
        while (ci < bandEdges.size() && !bandEdges[ci].corridorInner) ++ci;
        for (std::size_t sI = 0; sI < spokeTheta.size() && ci < bandEdges.size(); ++sI) {
            const Real a = spokeTheta[sI], b = spokeTheta[(sI + 1) % spokeTheta.size()] + (sI + 1 == spokeTheta.size() ? 2 * PI : 0);
            const Real th = 0.5 * (a + b);
            Polyline c; c.klass = RoadClass::Collector; c.width = B.collectorWidth;
            const Real r0 = (ci > 0 ? bandEdges[ci - 1].r(th) : freewayR(th) - corridorHalf) - 8;
            const Real r1 = (ci + 2 < bandEdges.size() ? bandEdges[ci + 2].r(th) : freewayR(th) + corridorHalf + 120) + 8;
            const int n = std::max(2, static_cast<int>((r1 - r0) / 15.0));
            for (int i = 0; i <= n; ++i) c.pts.push_back(warped(B.center + Vec2(std::cos(th), std::sin(th)) * (r0 + (r1 - r0) * i / n)));
            roads.push_back(c);
            underTheta.push_back(th);
        }
    }
    // Wedge locals: short radial streets across each band, staggered band to band.
    for (std::size_t bi = 0; bi + 1 < bandEdges.size(); ++bi) {
        if (bandEdges[bi].corridorInner) continue;   // the freeway corridor: no local crosses it
        const auto& inner = bandEdges[bi].r;
        const auto& outer = bandEdges[bi + 1].r;
        const Real rMid = 0.5 * (inner(0) + outer(0));
        const Real dTheta = B.wedgeStreetSpacing / std::max(Real(100), rMid);
        const Real stagger = (bi % 2) * 0.5 * dTheta;
        for (Real th = stagger; th < 2 * PI; th += dTheta) {
            bool nearSpoke = false;
            const bool besideCorridor = bandEdges[bi + 1].corridorInner || (bi > 0 && bandEdges[bi - 1].corridorInner);
            for (const std::vector<Real>* at : {&spokeTheta, besideCorridor ? &underTheta : &spokeTheta})
                for (Real st : *at) {
                    Real d = std::fabs(std::remainder(th - st, 2 * PI));
                    if (d * rMid < 0.45 * B.wedgeStreetSpacing) nearSpoke = true;
                }
            if (nearSpoke) continue;
            Polyline ls; ls.klass = RoadClass::Local; ls.width = B.localWidth;
            const Real r0 = inner(th) - 8.0, r1 = outer(th) + 8.0;
            for (int i = 0; i <= 8; ++i) {
                const Real r = r0 + (r1 - r0) * i / 8.0;
                const Real bend = (B.curvature * 0.4 / rMid) * std::sin(PI * i / 8.0) * valueNoise(th * 3.0, bi * 1.7, B.seed + 7);
                ls.pts.push_back(warped(B.center + Vec2(std::cos(th + bend), std::sin(th + bend)) * r));
            }
            // ...and the spoke it is parallel to may have MEANDERED into it since: both are
            // radial, so a spoke that wandered 40 m sideways is not a street's neighbour, it is
            // the same street twice. Measured against the spoke's line, not against its angle.
            const Real keep = B.arterialWidth / 2 + B.localWidth / 2 + 2 * B.sidewalk + 6;
            bool onSpoke = false;
            for (const std::vector<Vec2>& sl : spokeLines)
                for (const Vec2& q : ls.pts)
                    if (distToPolyline(q, sl, false) < keep) { onSpoke = true; break; }
            if (onSpoke) continue;
            roads.push_back(ls);
        }
    }
    // --- SHAPED: the streets laid by the land's depth instead (land_shape.h) ---
    Real shapeRim = 0, shapeCore = 0;
    if (shaped && shape.area > 0) {
        roads.clear();
        spokeTheta.clear();
        const Real edgeDepth = landSpec.value("edgeDepth", 45.0);
        shapeRim = shape.depthHolding(landSpec.value("midShare", 0.35));
        shapeCore = shape.depthHolding(landSpec.value("coreShare", 0.12));
        // THE GRID in the deep part, in the brief's frame round the heart, block sizes growing out
        // from it as they do round a centre; each line crossing midtown's rim and stopping just past
        const Frame G{shape.heart, F.u, F.v};
        Real reach = 0;
        for (int j = 0; j < shape.n; ++j)
            for (int i = 0; i < shape.n; ++i)
                if (shape.depth[static_cast<std::size_t>(j) * shape.n + i] >= shapeRim)
                    reach = std::max(reach, (shape.origin + Vec2(i * shape.cell, j * shape.cell) - shape.heart).length());
        const Real coreR = std::sqrt(std::max(Real(1), shape.area * landSpec.value("coreShare", 0.12)) / PI);
        std::vector<Polyline> grid;
        for (int axis = 0; axis < 2; ++axis) {
            const bool alongV = axis == 0;
            for (const auto& [off, idx] : gridPositions(alongV ? B.coreBlockU : B.coreBlockV, alongV ? B.midBlockU : B.midBlockV, coreR, reach)) {
                const bool arterial = std::abs(idx) % std::max(1, B.arterialEvery) == 0;
                Polyline cur;
                cur.klass = arterial ? RoadClass::Arterial : RoadClass::Local;
                cur.width = arterial ? B.arterialWidth : B.localWidth;
                const Vec2 dirLine = alongV ? G.v : G.u;
                auto flush = [&] { if (cur.pts.size() >= 2) grid.push_back(cur); cur.pts.clear(); };
                for (Real t = -reach - 20; t <= reach + 20; t += 15.0) {
                    const Vec2 p = alongV ? G.toWorld(off, t) : G.toWorld(t, off);
                    const Real d = shape.depthAt(p);
                    // grazing the rim (running along its contour) it stops short, as round a centre
                    const bool grazing = std::fabs(dot(dirLine, shape.gradient(p))) < 0.35 &&
                                         d - shapeRim < B.arterialWidth / 2 + B.sidewalk + cur.width / 2 + B.sidewalk;
                    if (d >= shapeRim - 10.0 && !grazing) cur.pts.push_back(p);
                    else flush();
                }
                flush();
            }
        }
        // MIDTOWN'S RIM, a boulevard along the depth contour -- and the OUTSKIRTS' rings, contours
        // further out, evenly between it and the last one near the limits
        // smoothed along their length: the outer ones follow a ragged shore, and a street there
        // should drive as a curve, not a zigzag
        const Real smoothM = landSpec.value("streetSmooth", 90.0);
        auto contourRoads = [&](Real level, RoadClass k, Real w) {
            std::vector<std::vector<Vec2>> lines;
            for (const std::vector<Vec2>& c : shape.contour(level, 15.0, 250.0, smoothM)) {
                Polyline pl; pl.klass = k; pl.width = w; pl.pts = c;
                pl.closed = c.size() > 2 && (c.front() - c.back()).length() < 30.0;
                // a LOOP too thin to hold a block (twice its area over its length, its mean width, under 80 m): a
                // sliver of deep ground, and its two sides one street on top of the other -- not a boulevard
                if (pl.closed) {
                    Real area = 0, perim = 0;
                    for (std::size_t i = 0; i < c.size(); ++i) {
                        const Vec2 a2 = c[i], b2 = c[(i + 1) % c.size()];
                        area += cross(a2, b2);
                        perim += (b2 - a2).length();
                    }
                    if (std::fabs(area) / std::max(Real(1), perim) < 80.0) continue;
                }
                roads.push_back(pl);
                lines.push_back(c);
                if (pl.closed) lines.back().push_back(c.front());   // crossings test the closing segment too
            }
            return lines;
        };
        std::vector<std::vector<std::vector<Vec2>>> ringLines{contourRoads(shapeRim, RoadClass::Arterial, B.arterialWidth)};
        std::vector<Real> levels{shapeRim};
        const int nRings = std::max(1, static_cast<int>(std::lround((shapeRim - edgeDepth) / std::max(Real(60), B.ringSpacing))));
        for (int k = 1; k <= nRings && shapeRim - edgeDepth > 60; ++k) {
            levels.push_back(shapeRim - (shapeRim - edgeDepth) * k / nRings);
            ringLines.push_back(contourRoads(levels.back(), RoadClass::Collector, B.collectorWidth));
        }
        // THE GRID MEETS THE RIM. A grid street running alongside the boulevard (inside its corridor, within ~37
        // degrees of its line) is cut out there. A grid street that comes to the boulevard ENDS ON IT -- cut back
        // to where it crosses, or carried on to it when it stopped short -- if it meets it squarely enough (40
        // degrees or more). Any other end, a glancing meeting or a dead end, goes back to the street's last crossing
        // with another grid street: a grid street meeting a curve at 25 degrees made a skewed junction with a sliver
        // of block beside it, and a cut-off stub poked into the gap. The ends on the boulevard are where the streets
        // beyond start (below), so the grid carries on across it instead of missing it by 20 m.
        const std::vector<std::vector<Vec2>>& rim = ringLines.front();
        // JUNCTIONS ON A CONTOUR are one point or this far apart: collapseShortLinks merges junctions closer than
        // (about) this along a road, and two of them 38 m apart on the boulevard came out as a street kinked into
        // the other's node
        const Real junctionGap = B.arterialWidth + 4 * B.sidewalk + 3.0;
        struct Arrival { Vec2 at; RoadClass klass; };
        std::vector<Arrival> gridEnds;
        std::vector<std::vector<Vec2>> gridLines;   // as laid, for the streets beyond to keep clear of
        {
            const Real reachBack = 60.0, reachOn = 30.0, squarely = 0.64;   // sin 40 degrees
            // alongside the boulevard: split there
            struct Piece { std::vector<Vec2> pts; const Polyline* from; bool rim0 = false, rim1 = false; };
            std::vector<Piece> pieces;
            for (const Polyline& g : grid) {
                const Real besideRim = B.arterialWidth / 2 + g.width / 2 + 2 * B.sidewalk;
                pieces.push_back({{}, &g});
                for (std::size_t i = 0; i < g.pts.size(); ++i) {
                    const Vec2 dir = g.pts[std::min(i + 1, g.pts.size() - 1)] - g.pts[i > 0 && i + 1 == g.pts.size() ? i - 1 : i];
                    bool beside = false;
                    for (const std::vector<Vec2>& r : rim) {
                        Vec2 rd(1, 0);
                        bool past = false;
                        // within ~37 degrees: a grid street at 30 degrees to the boulevard's curve, inside its
                        // corridor, is a second carriageway beside it with a sliver of block between
                        if (distToPolylineDir(g.pts[i], r, &rd, &past) < besideRim && !past && dir.length() > 1e-9 &&
                            std::fabs(cross(dir * (1 / dir.length()), rd)) < 0.6) { beside = true; break; }
                    }
                    if (beside) { if (!pieces.back().pts.empty()) pieces.push_back({{}, &g}); }
                    else pieces.back().pts.push_back(g.pts[i]);
                }
            }
            // each end onto the boulevard: the nearest crossing within 60 m back along the street or 30 m on, met squarely
            for (Piece& pc : pieces) {
                std::vector<Vec2>& pts = pc.pts;
                if (pts.size() < 2) continue;
                const Vec2 d0 = (pts[0] - pts[1]) * (1 / std::max(Real(1e-9), (pts[0] - pts[1]).length()));
                const Vec2 d1 = (pts.back() - pts[pts.size() - 2]) * (1 / std::max(Real(1e-9), (pts.back() - pts[pts.size() - 2]).length()));
                std::vector<Vec2> ext{pts[0] + d0 * reachOn};
                ext.insert(ext.end(), pts.begin(), pts.end());
                ext.push_back(pts.back() + d1 * reachOn);
                const Real total = stations(ext).back();
                auto square = [&](const Vec2& at, const Vec2& d) {
                    Real best = 1e30;
                    Vec2 rd(1, 0);
                    for (const std::vector<Vec2>& r : rim) {
                        Vec2 dd(1, 0);
                        const Real dist = distToPolylineDir(at, r, &dd, nullptr);
                        if (dist < best) { best = dist; rd = dd; }
                    }
                    return std::fabs(cross(d, rd)) >= squarely;
                };
                Real s0 = reachOn, s1 = total - reachOn;
                for (const auto& [st, q] : crossingsWith(ext, rim))
                    if (st <= reachOn + reachBack && st < total / 2 && (!pc.rim0 || std::fabs(st - reachOn) < std::fabs(s0 - reachOn))) { s0 = st; pc.rim0 = true; }
                for (const auto& [st, q] : crossingsWith(ext, rim))
                    if (st >= total - reachOn - reachBack && st > total / 2 && (!pc.rim1 || std::fabs(st - (total - reachOn)) < std::fabs(s1 - (total - reachOn)))) { s1 = st; pc.rim1 = true; }
                std::vector<Vec2> cut = s1 - s0 >= 20.0 ? cutPolyline(ext, s0, s1) : std::vector<Vec2>{};
                if (cut.size() >= 2) {
                    pc.rim0 = pc.rim0 && square(cut.front(), d0);
                    pc.rim1 = pc.rim1 && square(cut.back(), d1);
                }
                pts = cut;
            }
            // two grid streets meeting the boulevard closer than junctionGap -- or crossing each other within 1.6 of
            // it of both their ends: a grid corner just inside the boulevard, a triangle of block between the three
            // -- the less important one (a local before an avenue, then the less square) stops at its last crossing
            {
                struct End { std::size_t piece; bool last; Vec2 at; bool arterial; Real sq; };
                std::vector<End> ends;
                for (std::size_t i = 0; i < pieces.size(); ++i) {
                    const Piece& pc = pieces[i];
                    if (pc.pts.size() < 2) continue;
                    for (bool last : {false, true}) {
                        if (!(last ? pc.rim1 : pc.rim0)) continue;
                        const Vec2 at = last ? pc.pts.back() : pc.pts.front();
                        const Vec2 nb = last ? pc.pts[pc.pts.size() - 2] : pc.pts[1];
                        Vec2 rd(1, 0), d = at - nb;
                        Real best = 1e30;
                        for (const std::vector<Vec2>& r : rim) { Vec2 dd(1, 0); const Real dist = distToPolylineDir(at, r, &dd, nullptr); if (dist < best) { best = dist; rd = dd; } }
                        ends.push_back({i, last, at, pc.from->klass == RoadClass::Arterial, std::fabs(cross(d * (1 / std::max(Real(1e-9), d.length())), rd))});
                    }
                }
                std::vector<char> gone(ends.size(), 0);
                for (std::size_t a = 0; a < ends.size(); ++a)
                    for (std::size_t b = a + 1; b < ends.size(); ++b) {
                        if (gone[a] || gone[b] || ends[a].piece == ends[b].piece) continue;
                        bool close = (ends[a].at - ends[b].at).length() < junctionGap;
                        if (!close && (ends[a].at - ends[b].at).length() < 4 * junctionGap)
                            for (const auto& [st, q] : crossingsWith(pieces[ends[a].piece].pts, {pieces[ends[b].piece].pts}))
                                if ((q - ends[a].at).length() < 1.6 * junctionGap && (q - ends[b].at).length() < 1.6 * junctionGap) { close = true; break; }
                        if (!close) continue;
                        const bool loseA = ends[a].arterial != ends[b].arterial ? !ends[a].arterial : ends[a].sq < ends[b].sq;
                        const End& l = ends[loseA ? a : b];
                        gone[loseA ? a : b] = 1;
                        (l.last ? pieces[l.piece].rim1 : pieces[l.piece].rim0) = false;
                    }
            }
            // the other ends back to their last grid crossing -- against the pieces still standing, again until
            // nothing moves (a piece cut back can leave another's crossing dangling)
            for (int pass = 0; pass < 4; ++pass) {
                bool moved = false;
                std::vector<std::vector<Vec2>> standing;
                std::vector<std::size_t> standingOf;
                for (std::size_t i = 0; i < pieces.size(); ++i) if (pieces[i].pts.size() >= 2) { standing.push_back(pieces[i].pts); standingOf.push_back(i); }
                for (std::size_t pi = 0; pi < pieces.size(); ++pi) {
                    Piece& pc = pieces[pi];
                    if (pc.pts.size() < 2 || (pc.rim0 && pc.rim1)) continue;
                    std::vector<std::vector<Vec2>> others;
                    for (std::size_t k = 0; k < standing.size(); ++k) if (standingOf[k] != pi) others.push_back(standing[k]);
                    const Real total = stations(pc.pts).back();
                    Real lo = pc.rim0 ? 0 : 1e30, hi = pc.rim1 ? total : -1e30;
                    for (const auto& [st, q] : crossingsWith(pc.pts, others)) {
                        if (!pc.rim0) lo = std::min(lo, st);
                        if (!pc.rim1) hi = std::max(hi, st);
                    }
                    if (lo > 0.5 || hi < total - 0.5) moved = true;
                    pc.pts = hi - lo >= 20.0 ? cutPolyline(pc.pts, lo, hi) : std::vector<Vec2>{};
                }
                if (!moved) break;
            }
            for (const Piece& pc : pieces) {
                if (pc.pts.size() < 2) continue;
                if (pc.rim0) gridEnds.push_back({pc.pts.front(), pc.from->klass});
                if (pc.rim1) gridEnds.push_back({pc.pts.back(), pc.from->klass});
                Polyline cut = *pc.from;
                cut.pts = pc.pts;
                gridLines.push_back(cut.pts);
                roads.push_back(cut);
            }
        }
        // A street going OUT from a contour: down the depth from `from` (on that contour), ending where it meets
        // the next contour out (or, past the last one, where the depth runs out).
        auto outward = [&](const Vec2& from, std::size_t band) {
            const std::size_t next = std::min(band + 1, levels.size() - 1);
            std::vector<Vec2> line = descendDepth(shape, from, levels[next] - 8.0);
            if (line.size() < 2 || next == band) return line;
            for (const auto& [st, q] : crossingsWith(line, ringLines[next]))
                if (st > 10.0) return cutPolyline(line, 0.0, st);
            return line;
        };
        // Starting a street where one arrives: a start within `snap` of an arriving street's end moves onto it,
        // so the two are one street through the junction, not two junctions a car-length apart.
        auto snapTo = [](Vec2 p, const std::vector<Arrival>& arrivals, Real snap, RoadClass* klass) {
            Real best = snap;
            for (const Arrival& a : arrivals)
                if ((a.at - p).length() < best && (!klass || *klass == RoadClass::Local || a.klass == *klass)) { best = (a.at - p).length(); p = a.at; }
            return p;
        };
        // SPOKES: arterials from the rim down the depth to the last ring, every spokeSpacing along the rim -- each
        // carrying on a grid avenue where one meets the rim near it
        std::vector<std::vector<Vec2>> spokeLines;
        const Real spokeSpacing = landSpec.value("spokeSpacing", 480.0);
        for (const std::vector<Vec2>& r : rim) {
            const std::vector<double> st = stations(r);
            const int k = std::max(1, static_cast<int>(std::lround(st.back() / spokeSpacing)));
            for (int i = 0; i < k; ++i) {
                RoadClass art = RoadClass::Arterial;
                const Vec2 at = roads::lanes::pointAt(r, st, st.back() * (i + 0.5) / k);
                Vec2 p = snapTo(at, gridEnds, 0.2 * spokeSpacing, &art);   // carrying on an avenue,
                if ((p - at).length() < 1e-9) p = snapTo(at, gridEnds, junctionGap, nullptr);   // or any street close by
                Polyline sp; sp.klass = RoadClass::Arterial; sp.width = B.arterialWidth;
                // to the last ring, crossing the ones between
                sp.pts = descendDepth(shape, p, levels.back() - 8.0);
                if (levels.size() > 1) {
                    const auto xs = crossingsWith(sp.pts, ringLines.back());
                    for (const auto& [s, q] : xs) if (s > 10.0) { sp.pts = cutPolyline(sp.pts, 0.0, s); break; }
                }
                if (sp.pts.size() >= 3) { spokeLines.push_back(sp.pts); roads.push_back(sp); }
            }
        }
        // WEDGE STREETS across each band, square to its contours, staggered band to band, never beside a spoke, a
        // grid street, or crowding the street before it where the lines converge (an inlet's shore). Each starts ON
        // its band's inner contour -- where a street arrives from inside if one is within 0.42 of the spacing (the
        // grid's ends on the rim, the last band's wedge streets on a ring) -- and ends on the next one out.
        const Real keep = B.arterialWidth / 2 + B.localWidth / 2 + 2 * B.sidewalk + 6;
        std::vector<Arrival> arrivals = gridEnds;
        for (std::size_t bi = 0; bi + 1 < levels.size(); ++bi) {
            std::vector<std::vector<Vec2>> placed;
            std::vector<Arrival> ends;
            for (const std::vector<Vec2>& inner : ringLines[bi]) {
                const std::vector<double> st = stations(inner);
                const Real stagger = (bi % 2) * 0.5 * B.wedgeStreetSpacing;
                for (Real s0 = stagger + 0.5 * B.wedgeStreetSpacing; s0 < st.back(); s0 += B.wedgeStreetSpacing) {
                    const Vec2 p = snapTo(roads::lanes::pointAt(inner, st, s0), arrivals, std::max(0.42 * B.wedgeStreetSpacing, junctionGap), nullptr);
                    std::vector<Vec2> line = outward(p, bi);
                    if (line.size() < 2 || stations(line).back() < 30.0) continue;
                    bool clash = false;
                    for (const auto* set : {&spokeLines, &placed, &gridLines}) {
                        for (const std::vector<Vec2>& o : *set) {
                            for (const Vec2& q : line) {
                                // where it starts it meets what it carries on from: only further out is crowding
                                if ((q - p).length() < keep) continue;
                                // a spoke crosses every ring: a wedge street starting or ending beside that
                                // crossing is the junction-gap problem again, so spokes are kept further off
                                if (distToPolyline(q, o, false) < (set == &spokeLines ? std::max(keep, junctionGap) : keep)) { clash = true; break; }
                            }
                            if (clash) break;
                        }
                        if (clash) break;
                    }
                    // ending on the next contour beside another's end (the lines converge toward an inlet): one
                    // junction or none
                    for (const Arrival& e : ends) if ((e.at - line.back()).length() < junctionGap) { clash = true; break; }
                    if (clash) continue;
                    Polyline ls; ls.klass = RoadClass::Local; ls.width = B.localWidth; ls.pts = line;
                    placed.push_back(line);
                    ends.push_back({line.back(), RoadClass::Local});
                    roads.push_back(ls);
                }
            }
            arrivals = ends;
        }
        // BRIDGES. The river is an edge of the depth, so nothing crosses it by accident: each bridge
        // is placed. Where an arterial comes down to the water (a spoke, a grid avenue), it crosses --
        // no two within minBridgeGap -- and any stretch of river in the city longer than maxBridgeGap
        // without one gets one midway. Each runs square across, from past the riverside street on one
        // bank to past it on the other; the river step (below) keeps it as a bridge.
        if (landHy && !shape.water.empty()) {
            const nlohmann::json rp = B.world.value("riverPlan", nlohmann::json::object());
            const Real minGap = rp.value("minBridgeGap", 250.0), maxGap = rp.value("maxBridgeGap", 600.0);
            std::vector<Polyline> arterialsNow;
            for (const Polyline& r : roads) if (r.klass == RoadClass::Arterial && !r.closed) arterialsNow.push_back(r);
            int bridges = 0;
            for (const River& rv : landHy->rivers()) {
                std::vector<Vec2> line;
                for (const RiverNode& nd : rv.nodes) line.push_back(nd.p);
                if (line.size() < 2) continue;
                const std::vector<double> st = stations(line);
                // the river's runs inside the city (its water cells in the footprint), by station
                std::vector<std::pair<double, double>> runs;
                bool in = false;
                for (double sAt = 0; sAt <= st.back(); sAt += 10.0) {
                    const bool w = shape.isWater(roads::lanes::pointAt(line, st, sAt));
                    if (w && !in) { runs.push_back({sAt, sAt}); in = true; }
                    if (w) runs.back().second = sAt;
                    if (!w) in = false;
                }
                // where arterials come down to it: the station, the arterial's end and its heading there --
                // a bridge there CONTINUES the arterial from its end, so the two are one street through one
                // junction with the riverside street (a separate bridge beside it crossed that street 5 m
                // from the arterial, and the builder read the pair as an overpass: a 10 m junction)
                struct Want { double s; Vec2 end, dir; };
                std::vector<Want> want;
                for (const Polyline& r : arterialsNow)
                    for (int side = 0; side < 2; ++side) {
                        const Vec2 end = side ? r.pts.back() : r.pts.front();
                        const Vec2 prev = side ? r.pts[r.pts.size() - 2] : r.pts[1];
                        if (landHy->distanceToRiver(end.x, end.y, 200.0) > edgeDepth + 25) continue;
                        const roads::lanes::Projection pr = roads::lanes::project(line, st, end);
                        const Vec2 d = end - prev;
                        if (pr.distance < edgeDepth + 80 && shape.isWater(roads::lanes::pointAt(line, st, pr.station)) && d.length() > 1e-6)
                            want.push_back({pr.station, end, d * (1.0 / d.length())});
                    }
                std::sort(want.begin(), want.end(), [](const Want& a2, const Want& b2) { return a2.s < b2.s; });
                std::vector<double> at;
                std::map<double, Want> fromArterial;
                for (const Want& w2 : want) if (at.empty() || w2.s - at.back() >= minGap) { at.push_back(w2.s); fromArterial[w2.s] = w2; }
                // and the gaps, run by run
                std::vector<double> filled;
                for (const auto& [r0, r1] : runs) {
                    if (r1 - r0 < 60.0) continue;
                    std::vector<double> e{r0};
                    for (double a2 : at) if (a2 > r0 && a2 < r1) e.push_back(a2);
                    e.push_back(r1);
                    for (std::size_t k = 0; k + 1 < e.size(); ++k) {
                        const bool end0 = k == 0, end1 = k + 2 == e.size();
                        // from a run's end (the city's edge) only half the gap counts: the first bridge
                        // stands within maxGap/2 of where the river comes in
                        const double span = e[k + 1] - e[k], limit = (end0 || end1) ? maxGap * 0.5 : maxGap;
                        if (span <= limit) continue;
                        const int extra = static_cast<int>(std::ceil(span / maxGap - ((end0 || end1) ? 0.5 : 0.0)));
                        for (int q = 1; q <= std::max(1, extra); ++q) {
                            const double f = end0 && !end1 ? 1.0 - (q - 0.5) / std::max(1, extra) * 0.999
                                           : end1 && !end0 ? (q - 0.5) / std::max(1, extra)
                                                           : static_cast<double>(q) / (std::max(1, extra) + 1);
                            filled.push_back(e[k] + span * std::clamp(f, 0.0, 1.0));
                        }
                    }
                }
                at.insert(at.end(), filled.begin(), filled.end());
                for (double sAt : at) {
                    if (auto fa = fromArterial.find(sAt); fa != fromArterial.end()) {
                        // on from the arterial's end, the way it was heading, to past the far bank's riverside street
                        const Vec2 E = fa->second.end, d = fa->second.dir;
                        Real t1 = -1;
                        bool wet = false;
                        for (Real t = 5; t <= 400; t += 5) {
                            const Vec2 q = E + d * t;
                            if (!shape.inside(q)) break;
                            if (shape.isWater(q)) wet = true;
                            else if (wet && shape.depthAt(q) >= edgeDepth + 12) { t1 = t; break; }
                        }
                        if (t1 > 0) {
                            Polyline br; br.klass = RoadClass::Arterial; br.width = B.arterialWidth;
                            const int m = std::max(2, static_cast<int>(std::ceil(t1 / 15.0)));
                            for (int k = 0; k <= m; ++k) br.pts.push_back(E + d * (t1 * k / m));
                            roads.push_back(br);
                            ++bridges;
                            continue;
                        }
                    }
                    const Vec2 P = roads::lanes::pointAt(line, st, sAt);
                    const Vec2 T = roads::lanes::pointAt(line, st, std::min(st.back(), sAt + 20)) - roads::lanes::pointAt(line, st, std::max(0.0, sAt - 20));
                    if (T.length() < 1e-6) continue;
                    const Vec2 Nn = Vec2(-T.y, T.x) * (1.0 / T.length());
                    // out each way to past the riverside contour
                    auto reach = [&](const Vec2& dir) {
                        for (Real t = 5; t <= 260; t += 5) {
                            const Vec2 q = P + dir * t;
                            if (!shape.inside(q)) return Real(-1);
                            if (!shape.isWater(q) && shape.depthAt(q) >= edgeDepth + 12) return t;
                        }
                        return Real(-1);
                    };
                    const Real t0 = reach(Nn * -1.0), t1 = reach(Nn);
                    if (t0 < 0 || t1 < 0) continue;
                    Polyline br; br.klass = RoadClass::Arterial; br.width = B.arterialWidth;
                    const int m = std::max(2, static_cast<int>(std::ceil((t0 + t1) / 15.0)));
                    for (int k = 0; k <= m; ++k) br.pts.push_back(P + Nn * (-t0 + (t0 + t1) * k / m));
                    roads.push_back(br);
                    ++bridges;
                }
            }
            if (std::getenv("RT_PLAN_WHY")) std::printf("[plan] shaped: %d bridges placed\n", bridges);
        }
        plan.limits = shape.limits;
    }
    // --- STRIP (world.strip; ~/.claude/plans/beach-town.md): a town laid along the road it grew from -- a beach town
    // along its stretch of the coast road (Glenn: the coast road "where the beach towns grow out of"). The SPINE is
    // its seafront street (an arterial: the coast road's ends join it); `rows` streets run behind it every `row` m
    // inland, following its curve; cross streets every `cross` m from the spine to the last row, every third a
    // collector. Its limits are the strip's outline, `sea` m out over the spine's sea side (the promenade, the sand).
    const nlohmann::json stripSpec = B.world.is_object() ? B.world.value("strip", nlohmann::json()) : nlohmann::json();
    if (stripSpec.is_object() && stripSpec.contains("spine") && stripSpec["spine"].size() >= 2) {
        roads.clear();
        // the spine, resampled every 10 m and smoothed over ~60 m: its offsets must not kink where it bends
        std::vector<Vec2> raw;
        for (const auto& q : stripSpec["spine"]) raw.push_back(Vec2(q[0].get<double>(), q[1].get<double>()));
        const std::vector<double> rs = stations(raw);
        std::vector<Vec2> spine;
        for (Real sv = 0; sv < rs.back(); sv += 10) spine.push_back(roads::lanes::pointAt(raw, rs, sv));
        spine.push_back(raw.back());
        for (int pass = 0; pass < 3; ++pass) {
            std::vector<Vec2> sm = spine;
            for (std::size_t i = 1; i + 1 < spine.size(); ++i) sm[i] = (spine[i - 1] + spine[i] * 2.0 + spine[i + 1]) * 0.25;
            spine.swap(sm);
        }
        const Vec2 inlandHint(stripSpec["inland"][0].get<double>(), stripSpec["inland"][1].get<double>());
        const int rows = stripSpec.value("rows", 3);
        const Real row = stripSpec.value("row", 85.0), cross = stripSpec.value("cross", 100.0), seaOut = stripSpec.value("sea", 30.0);
        // THE BEACHFRONT (Glenn: "buildings on the other side of that road that are along the beach"): a promenade
        // `promenade` m out on the sand side, the cross streets carried down to it -- a row of blocks between the
        // seafront and the promenade (0: none)
        const Real prom = stripSpec.value("promenade", 0.0);
        // BOTH SIDES (a hamlet's street, ~/.claude/plans/mountain-towns.md): its rows run either side of the spine, the
        // cross streets right across; no sea side, no promenade
        const bool both = stripSpec.value("both", false);
        // each spine point's inland normal (the side the hint points to)
        std::vector<Vec2> nrm(spine.size());
        for (std::size_t i = 0; i < spine.size(); ++i) {
            const Vec2 t = spine[std::min(i + 1, spine.size() - 1)] - spine[i > 0 ? i - 1 : 0];
            Vec2 n = t.length() > 1e-9 ? Vec2(-t.y, t.x) * (1.0 / t.length()) : inlandHint;
            if (dot(n, inlandHint) < 0) n = n * Real(-1);
            nrm[i] = n;
        }
        auto offset = [&](Real off) {
            std::vector<Vec2> o(spine.size());
            for (std::size_t i = 0; i < spine.size(); ++i) o[i] = spine[i] + nrm[i] * off;
            return o;
        };
        auto add = [&](std::vector<Vec2> pts, RoadClass k, Real w) {
            Polyline p; p.klass = k; p.width = w; p.pts = std::move(pts);
            roads.push_back(std::move(p));
        };
        // the seafront (or a hamlet's street: `main`, its class)
        const std::string mainClass = stripSpec.value("main", std::string("arterial"));
        if (mainClass == "local") add(spine, RoadClass::Local, B.localWidth);
        else if (mainClass == "collector") add(spine, RoadClass::Collector, B.collectorWidth);
        else add(spine, RoadClass::Arterial, B.arterialWidth);
        for (int k = 1; k <= rows; ++k) add(offset(row * k), RoadClass::Local, B.localWidth);
        if (both)
            for (int k = 1; k <= rows; ++k) add(offset(-row * k), RoadClass::Local, B.localWidth);
        if (prom > 0) add(offset(-prom), RoadClass::Local, B.localWidth);                   // the promenade
        const std::vector<double> ss = stations(spine);
        // (both sides: cross streets at its two ends too, 10 m in, so each row closes into blocks -- a row past its last
        // cross street is a dead end the stub pruning takes back, and a hamlet's short street had only its middle left)
        const int nCross = both ? std::max(2, static_cast<int>(std::lround((ss.back() - 20.0) / cross)) + 1) : std::max(1, static_cast<int>(ss.back() / cross));
        const Real gap = both ? (ss.back() - 20.0) / (nCross - 1) : cross;
        const Real first = both ? Real(10) : (ss.back() - (nCross - 1) * cross) * 0.5;
        for (int j = 0; j < nCross; ++j) {
            const Real sv = first + j * gap;
            const std::size_t i = std::min<std::size_t>(spine.size() - 1, static_cast<std::size_t>(std::upper_bound(ss.begin(), ss.end(), sv) - ss.begin()));
            const bool trunk = (j - nCross / 2) % 3 == 0;
            std::vector<Vec2> pts;
            for (Real off = both ? -row * rows - 2 : prom > 0 ? 0 : -2; off <= row * rows + 2; off += 15) pts.push_back(spine[i] + nrm[i] * off);   // (from the seafront itself when the lane below meets it there)
            pts.push_back(spine[i] + nrm[i] * (row * rows + 2));
            add(pts, trunk ? RoadClass::Collector : RoadClass::Local, trunk ? B.collectorWidth : B.localWidth);
            if (prom > 0) {   // ...and down to the promenade: a local lane across the beachfront row
                std::vector<Vec2> down;
                for (Real off = -prom - 2; off <= 0; off += 15) down.push_back(spine[i] + nrm[i] * off);
                down.push_back(spine[i]);
                add(down, RoadClass::Local, B.localWidth);
            }
        }
        std::vector<Vec2> outline = offset(both ? -(row * rows + 25.0) : -prom - seaOut);
        const std::vector<Vec2> back = offset(row * rows + 25.0);
        outline.insert(outline.end(), back.rbegin(), back.rend());
        plan.limits = {outline};
        if (std::getenv("RT_PLAN_WHY"))
            std::printf("[plan] strip: %.0f m of seafront, %d rows, %d cross streets\n", ss.back(), rows, nCross);
    }
    // --- TERRACES (world.terraces; ~/.claude/plans/mountain-towns.md, ADR-0326): a HILL TOWN on the shelves its regrade cut
    // (Glenn, 2026-11-04: "towns with terraces"). Each shelf's street runs along its BACK, against the bank of the shelf
    // above -- the contour where the bank starts (`step` x k, just over), set down the slope off it by the street's half
    // width and its sidewalk, so the carriageway stands on the flat -- and the shelf's lots look out over the open side.
    // RAMPS join each street to the one below at alternate ends, so the way up zigzags shelf to shelf. Its limits are
    // its disc.
    const nlohmann::json terrSpec = B.world.is_object() ? B.world.value("terraces", nlohmann::json()) : nlohmann::json();
    if (terrSpec.is_object() && !(stripSpec.is_object() && stripSpec.contains("spine"))) {
        roads.clear();
        const Vec2 c = B.center;
        const Real R = terrSpec.value("radius", 300.0), step = terrSpec.value("step", 6.0);
        const HeightField g = sceneGround(B);
        const Real cell = 4.0;
        const int n = static_cast<int>(std::ceil(2.0 * R / cell)) + 1;
        const Vec2 origin = c - Vec2(R, R);
        std::vector<float> field(static_cast<std::size_t>(n) * n);
        Real lo = 1e30, hi = -1e30;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const Vec2 q = origin + Vec2(i * cell, j * cell);
                const Real h = g(q.x, q.y);
                field[static_cast<std::size_t>(j) * n + i] = static_cast<float>(h);
                if ((q - c).length() <= R) { lo = std::min(lo, h); hi = std::max(hi, h); }
            }
        auto add = [&](std::vector<Vec2> pts, RoadClass k, Real w) {
            Polyline p; p.klass = k; p.width = w; p.pts = std::move(pts);
            roads.push_back(std::move(p));
        };
        auto downhill = [&](const Vec2& q) {
            const Real d = 6.0;
            const Vec2 gr(g(q.x + d, q.y) - g(q.x - d, q.y), g(q.x, q.y + d) - g(q.x, q.y - d));
            return gr.length() > 1e-9 ? gr * Real(-1.0 / gr.length()) : Vec2(0, 0);
        };
        const Real off = B.localWidth * 0.5 + B.sidewalk + 1.0, inside = R - 15.0;
        // each shelf's street: its runs inside the disc, at least 100 m long, longest first
        std::vector<std::vector<std::vector<Vec2>>> levels;
        for (Real k = std::ceil(lo / step); k * step <= hi; k += 1) {
            std::vector<std::vector<Vec2>> runs;
            for (const std::vector<Vec2>& line : isoLines(field, n, origin, cell, k * step + 0.25, 10.0, 80.0, 20.0)) {
                std::vector<Vec2> run;
                auto flush = [&] {
                    Real len = 0;
                    for (std::size_t i = 1; i < run.size(); ++i) len += (run[i] - run[i - 1]).length();
                    if (len >= 100.0) runs.push_back(run);
                    run.clear();
                };
                for (const Vec2& q : line) {
                    const Vec2 p = q + downhill(q) * off;
                    if ((p - c).length() <= inside) run.push_back(p);
                    else flush();
                }
                flush();
            }
            std::sort(runs.begin(), runs.end(), [](const std::vector<Vec2>& a, const std::vector<Vec2>& b) { return a.size() > b.size(); });
            if (std::getenv("RT_PLAN_WHY"))
                for (const std::vector<Vec2>& r : runs)
                    std::printf("[plan] terraces: shelf %.0f m: a street of %zu points (%.0f, %.0f) .. (%.0f, %.0f)\n", k * step, r.size(), r.front().x, r.front().y,
                                r.back().x, r.back().y);
            for (const std::vector<Vec2>& r : runs) add(r, RoadClass::Local, B.localWidth);
            if (!runs.empty()) levels.push_back(runs);
        }
        // THE HAIRPINS: each shelf's longest street, at BOTH its ends, carried on round a U-TURN down to the end of the
        // shelf street below -- a switchback bend, leaving one street's end along its own way and arriving along the
        // other's, bulging just past the town's edge (onto the regrade's margin). A ladder: a shelf street open at an end
        // is a dead end the stub pruning eats whole. Each bend is a cubic from end to end, its handles grown until it
        // holds a car's grade (12 % over the step) and a turning radius of 15 m: straight ramps met the streets in sharp
        // corners (Glenn, 2026-11-05: "the hairpins are undrivable. The corners are too sharp ... if the hairpins were
        // more curved") and, run on the slant, crossed each other.
        int ramps = 0;
        auto outward = [](const std::vector<Vec2>& run, bool atFront) {
            const Vec2 a = atFront ? run[0] : run.back(), b = atFront ? run[std::min<std::size_t>(3, run.size() - 1)] : run[run.size() - 1 - std::min<std::size_t>(3, run.size() - 1)];
            const Vec2 d = a - b;
            return d.length() > 1e-9 ? d * (1.0 / d.length()) : Vec2(1, 0);
        };
        for (std::size_t L = 1; L < levels.size(); ++L) {
            const std::vector<Vec2>& up = levels[L].front();
            const std::vector<Vec2>& dn = levels[L - 1].front();
            if (up.size() < 4 || dn.size() < 4) continue;
            for (const bool front : {true, false}) {
                // (each end's way leant out from the town's middle: a contour meets the town's edge on the slant, and
                // along its own way alone the bend kinked where it left the street -- 6-10 m radii)
                auto lean = [&](const Vec2& end, const Vec2& way) {
                    const Vec2 radial = end - c, w = way + (radial.length() > 1e-9 ? radial * (1.5 / radial.length()) : Vec2(0, 0));
                    return w.length() > 1e-9 ? w * (1.0 / w.length()) : way;
                };
                const Vec2 a = front ? up.front() : up.back(), ta = lean(a, outward(up, front));
                const bool dnFront = (dn.front() - a).length() < (dn.back() - a).length();
                const Vec2 b = dnFront ? dn.front() : dn.back(), tb = lean(b, outward(dn, dnFront));
                const Real chord = (b - a).length();
                if (chord < 15.0 || chord > 200.0) continue;
                std::vector<Vec2> best;
                for (const Real kScale : {0.7, 0.9, 1.2, 1.6}) {
                    const Real k = std::max(Real(20), chord * kScale);
                    const Vec2 p1 = a + ta * k, p2 = b + tb * k;
                    std::vector<Vec2> pts;
                    for (int q = 0; q <= 48; ++q) {
                        const Real t = q / 48.0, v = 1 - t;
                        pts.push_back(a * (v * v * v) + p1 * (3 * v * v * t) + p2 * (3 * v * t * t) + b * (t * t * t));
                    }
                    Real len = 0, tightest = 1e30;
                    for (std::size_t q = 1; q < pts.size(); ++q) len += (pts[q] - pts[q - 1]).length();
                    for (std::size_t q = 1; q + 1 < pts.size(); ++q) {   // the circle through three samples
                        const Vec2 e1 = pts[q] - pts[q - 1], e2 = pts[q + 1] - pts[q];
                        const Real cr = std::fabs(e1.x * e2.y - e1.y * e2.x);
                        if (cr > 1e-9) tightest = std::min(tightest, e1.length() * e2.length() * (pts[q + 1] - pts[q - 1]).length() / (2 * cr));
                    }
                    if (std::getenv("RT_PLAN_WHY"))
                        std::printf("[plan] terraces: hairpin (%.0f, %.0f) -> (%.0f, %.0f): %.0f m, %.1f %%, radius %.0f m\n", a.x, a.y, b.x, b.y, len,
                                    100.0 * step / len, tightest);
                    if (step / len <= 0.12 && tightest >= 15.0) { best = pts; break; }
                }
                if (best.empty()) continue;
                add(best, RoadClass::Local, B.localWidth);
                ++ramps;
            }
        }
        // THE LANES DOWN: every `cross` m along each shelf's streets, a FOOTWAY straight down to the nearest point of a street
        // on the shelf below, stepped where it is steep (the builder's footway). As streets they crossed each bank at 28 %
        // -- too steep to drive, and their sidewalks stood in flat slabs across the climbing road (Glenn: "this area is not
        // really walkable or drivable")
        const Real cross = terrSpec.value("cross", 140.0);
        int lanes = 0;
        for (std::size_t L = 1; L < levels.size(); ++L)
            for (const std::vector<Vec2>& run : levels[L]) {
                Real along = cross * 0.5;
                for (std::size_t i = 1; i < run.size(); ++i) {
                    along += (run[i] - run[i - 1]).length();
                    if (along < cross || i + 1 >= run.size()) continue;
                    along = 0;
                    const Vec2 p = run[i];
                    Vec2 best = p;
                    Real bd = 1e30;
                    for (const std::vector<Vec2>& below : levels[L - 1])
                        for (const Vec2& q : below) if ((q - p).length() < bd) { bd = (q - p).length(); best = q; }
                    if (bd < 25.0 || bd > 160.0) continue;
                    const Vec2 u = (best - p) * (1.0 / bd);
                    std::vector<Vec2> pts;
                    for (Real t = 0.0; t < bd; t += 10.0) pts.push_back(p + u * t);
                    pts.push_back(best);
                    plan.footways.push_back(pts);
                    ++lanes;
                }
            }

        std::vector<Vec2> disc;
        for (int q = 0; q < 48; ++q) disc.push_back(c + Vec2(std::cos(2.0 * PI * q / 48.0), std::sin(2.0 * PI * q / 48.0)) * R);
        plan.limits = {disc};
        if (std::getenv("RT_PLAN_WHY"))
            std::printf("[plan] terraces: %zu shelves (%.0f .. %.0f m, every %.0f m), %zu streets, %d ramps, %d footways down\n", levels.size(), lo, hi, step,
                        roads.size() - static_cast<std::size_t>(ramps), ramps, lanes);
    }
    // --- the towns at the expressways' far ends ---
    // A site: the farthest point along the expressway's line, past the city by `gap` and inside the
    // ground grid, where the whole town — `depth` along the expressway, `halfWidth` either side —
    // stands 5 m clear of the sea. The coast is why it slides: the NE expressway points at it.
    const nlohmann::json townSpec = B.world.is_null() ? nlohmann::json() : B.world.value("towns", nlohmann::json());
    const HeightField townGround = townSpec.is_null() ? HeightField() : sceneGround(B);
    const Real townDepth = townSpec.is_null() ? 0 : townSpec.value("depth", 420.0), townHalf = townSpec.is_null() ? 0 : townSpec.value("halfWidth", 240.0);
    // Past the city the expressway may BEND toward its town: straight on first, then 10 degrees at a
    // time up to 50 either side, taking the smallest bend with a dry site — the NE expressway points
    // straight at the coast. The bend is one smooth curve from where it leaves the city (`leave`)
    // to the town's gate, and the whole of it must stand clear of the sea too.
    auto siteTown = [&](const Vec2& dir, std::vector<Vec2>& head) {
        CityPlan::Town t;
        if (townSpec.is_null()) return t;
        const Real sea = B.world.value("seaLevel", -1e30), gridHalf = B.world.value("grid", B.size * 0.5 + 60);
        const Vec2 leave = B.center + dir * (outerR + 60);
        auto dry = [&](const Vec2& q, Real above) {
            return std::fabs(q.x - B.center.x) <= gridHalf - 150 && std::fabs(q.y - B.center.y) <= gridHalf - 150 && townGround(q.x, q.y) >= sea + above;
        };
        for (int k = 0; k <= 10; ++k) {
            const Real bend = (k == 0 ? 0 : (k % 2 ? 1 : -1) * ((k + 1) / 2) * 10.0) * PI / 180.0;
            const Vec2 d(dir.x * std::cos(bend) - dir.y * std::sin(bend), dir.x * std::sin(bend) + dir.y * std::cos(bend));
            const Vec2 left(-d.y, d.x);
            for (Real r = gridHalf * Real(1.41); r >= townSpec.value("gap", 500.0); r -= 20) {
                const Vec2 gate = leave + d * r;
                bool ok = true;
                for (Real u = -150; u <= townDepth + 60 && ok; u += 40)
                    for (Real v = -townHalf - 60; v <= townHalf + 60 && ok; v += 40) ok = dry(gate + d * u + left * v, 5);
                if (!ok) continue;
                // the curve from the gate back to where the expressway leaves the city
                const Real k2 = (gate - leave).length() * Real(0.4);
                std::vector<Vec2> path;
                const int n = std::max(4, static_cast<int>((gate - leave).length() / 20));
                for (int i = 0; i < n; ++i) {
                    const Real tt = Real(i) / n, uu = 1 - tt;
                    const Vec2 p0 = gate, p1 = gate - d * k2, p2 = leave + dir * k2, p3 = leave;
                    path.push_back(p0 * (uu * uu * uu) + p1 * (3 * uu * uu * tt) + p2 * (3 * uu * tt * tt) + p3 * (tt * tt * tt));
                }
                for (const Vec2& q : path) if (!dry(q, 2)) ok = false;
                if (!ok) continue;
                t.built = true; t.gate = gate; t.axis = d; t.centre = gate + d * (townDepth * Real(0.5));
                head = std::move(path);
                return t;
            }
        }
        return t;
    };
    // The streets: a MAIN STREET across the expressway's end at the gate (an arterial), cross
    // streets behind it every `block`[0], and streets running out from it every `block`[1] — but
    // none within 40 m of the expressway's line, where its boulevard pair meets the main street at
    // two Ts 40 m apart. Each street overshoots the one it ends on by 2 m, so the planariser finds
    // the T, and pruneStubs takes the overshoot back.
    std::vector<Polyline> townRoads;
    auto layTown = [&](const CityPlan::Town& t) {
        const Vec2 left(-t.axis.y, t.axis.x);
        const Real bu = townSpec.contains("block") ? townSpec["block"][0].get<double>() : 100.0;
        const Real bv = townSpec.contains("block") ? townSpec["block"][1].get<double>() : 80.0;
        auto at = [&](Real u, Real v) { return t.gate + t.axis * u + left * v; };
        auto street = [&](Vec2 a, Vec2 b, RoadClass k, Real w) {
            Polyline p; p.klass = k; p.width = w;
            const int n = std::max(1, static_cast<int>((b - a).length() / 20.0));
            for (int i = 0; i <= n; ++i) p.pts.push_back(a + (b - a) * (Real(i) / n));
            townRoads.push_back(p);
        };
        std::vector<Real> vs;
        for (Real v = 40; v <= townHalf + 1; v += bv) { vs.push_back(v); vs.push_back(-v); }
        const Real vMax = vs.empty() ? 40 : *std::max_element(vs.begin(), vs.end());
        // the town rounds off away from the city: its streets shorten toward the far corners
        auto reach = [&](Real v) { return townDepth * std::sqrt(std::max(Real(0.25), 1 - (v / (vMax + bv)) * (v / (vMax + bv)))); };
        street(at(0, -vMax - 2), at(0, vMax + 2), RoadClass::Arterial, B.arterialWidth);
        // cross streets first, each as wide as the side streets that reach it; then each side
        // street runs out to the last cross street that spans it, so every block closes and
        // nothing is left dangling past the edge of town
        std::vector<std::pair<Real, Real>> cross;   // (u, half-width)
        for (Real u = bu; u <= townDepth - 20; u += bu) {
            Real w = 0;
            for (Real v : vs) if (reach(v) >= u + 20) w = std::max(w, std::fabs(v));
            if (w > 0) { cross.push_back({u, w}); street(at(u, -w - 2), at(u, w + 2), RoadClass::Local, B.localWidth); }
        }
        for (Real v : vs) {
            Real end = 0;
            for (const auto& c : cross) if (c.second >= std::fabs(v) - 0.5) end = std::max(end, c.first);
            if (end > 0) street(at(-2, v), at(end + 2, v), RoadClass::Local, B.localWidth);
        }
    };

    // --- the outer loop and its places ---
    const nlohmann::json loopSpec = B.world.is_null() ? nlohmann::json() : B.world.value("loop", nlohmann::json());
    // A PLACE along the loop, in the loop's own frame (station along it, offset from it): its main
    // street 50 m in on the city side (an arterial), `depth` - 1 more streets parallel behind it, a
    // back road 50 m out on the mountain side, and cross streets every 110 m from the back road to
    // the last parallel, passing under the freeway. The two roads 50 m either side are where the
    // loop's diamonds land, as the ring's land on its frontage roads.
    std::vector<Polyline> placeRoads;
    auto layPlace = [&](CityPlan::Place& pl, int depth, const HeightField& g) {
        (void)g;
        const std::vector<double> st = stations(plan.loop);
        auto frame = [&](Real s, Real off) {
            const Vec2 p = roads::lanes::pointAt(plan.loop, st, s), t = roads::lanes::tangentAtStation(plan.loop, st, s);
            const Vec2 n(-t.y, t.x);
            const Real in = dot(n, B.center - p) > 0 ? 1 : -1;   // + offsets toward the city
            return p + n * (in * off);
        };
        auto street = [&](Real s0, Real s1, Real off0, Real off1, RoadClass k, Real w) {
            Polyline p; p.klass = k; p.width = w;
            if (off0 == off1) {   // along the loop, curving with it
                for (Real s = s0; s < s1; s += 20) p.pts.push_back(frame(s, off0));
                p.pts.push_back(frame(s1, off0));
            } else {              // across it
                const int n = std::max(1, static_cast<int>(std::fabs(off1 - off0) / 20));
                for (int i = 0; i <= n; ++i) p.pts.push_back(frame(s0, off0 + (off1 - off0) * i / n));
            }
            placeRoads.push_back(p);
        };
        const Real bv = 90, bu = 110;
        const Real inner = 50 + (depth - 1) * bv;
        street(pl.s0 - 2, pl.s1 + 2, 50, 50, RoadClass::Arterial, B.arterialWidth);                  // main street
        for (int k = 1; k < depth; ++k) street(pl.s0 - 2, pl.s1 + 2, 50 + k * bv, 50 + k * bv, RoadClass::Local, B.localWidth);
        street(pl.s0 - 2, pl.s1 + 2, -50, -50, RoadClass::Collector, B.collectorWidth);             // back road
        // Every fifth cross street passes under the freeway to the back road; the rest stop at the
        // main street. With all of them crossing, 110 m apart, every diamond had a ramp coming down
        // across one — the generator refused all 40 — and at every fourth, a diamond's decel or aux
        // lane still reached over the next. A diamond sits on a crossing street, its ramps touching
        // down on the main street and back road between them.
        // Counted from the MIDDLE cross street, so a short town's one crossing is at its centre,
        // with main street and back road running on both ways for its ramps to land along.
        const int nCross = static_cast<int>((pl.s1 + 1 - pl.s0) / bu) + 1, mid = nCross / 2;
        int j = 0;
        for (Real s = pl.s0; s <= pl.s1 + 1; s += bu, ++j) {
            const bool under = (j - mid) % 5 == 0;
            street(s, s, under ? -52 : 48, inner + 2, under ? RoadClass::Collector : RoadClass::Local, under ? B.collectorWidth : B.localWidth);
        }
        pl.hub = frame((pl.s0 + pl.s1) / 2, 50 + (depth - 1) * bv / 2);
    };

    // AN ORGANIC TOWN on the loop (Glenn, 2026-09-23: "organic cellular lot growth — curvy residential
    // areas and gridded town centers"). What its diamond needs from a strip place — main street and back
    // road 50 m either side of the loop, one street under it at the centre — then a gridded CENTRE on the
    // city side of the main street, and around it RESIDENTIAL streets that are the edges of cells: seeds
    // scattered at least `cell` apart, their Voronoi cells (the dual of their Delaunay triangulation),
    // each edge bowed into a gentle curve. Cells meet three to a junction at near 120 degrees, which is
    // also the junction the lanes builder is happiest with. The cells stop short of the freeway, the
    // centre, steep ground (6%), the sea and the edge of the ground grid, so the town's edge is ragged.
    auto layTown2 = [&](CityPlan::Place& pl, const nlohmann::json& pj, const HeightField& g) {
        const std::vector<double> st = stations(plan.loop);
        const Real sc = (pl.s0 + pl.s1) / 2;
        auto frameAt = [&](Real s, Real off, Vec2& origin, Vec2& along, Vec2& in) {
            origin = roads::lanes::pointAt(plan.loop, st, s);
            along = roads::lanes::tangentAtStation(plan.loop, st, s);
            const Vec2 n(-along.y, along.x);
            in = dot(n, B.center - origin) > 0 ? n : n * Real(-1);
            origin = origin + in * off;
        };
        auto frame = [&](Real s, Real off) { Vec2 o, a, i; frameAt(s, 0, o, a, i); return o + i * off; };
        auto street = [&](std::vector<Vec2> pts, RoadClass k, Real w) { Polyline p; p.klass = k; p.width = w; p.pts = std::move(pts); placeRoads.push_back(p); };
        auto along = [&](Real s0, Real s1, Real off, RoadClass k, Real w) {
            std::vector<Vec2> pts; for (Real s = s0; s < s1; s += 20) pts.push_back(frame(s, off)); pts.push_back(frame(s1, off)); street(pts, k, w);
        };
        auto across = [&](Real s, Real off0, Real off1, RoadClass k, Real w) {
            std::vector<Vec2> pts; const int n = std::max(1, static_cast<int>(std::fabs(off1 - off0) / 20));
            for (int i = 0; i <= n; ++i) pts.push_back(frame(s, off0 + (off1 - off0) * i / n)); street(pts, k, w);
        };
        // THE CENTRE: a grid behind the main street, `grid` blocks each way — or, for a CITY on the
        // loop, `gridAlong` blocks along it by `gridDeep` deep — its streets square to the loop and
        // curving with it. The main street is its front edge; the back road runs as far on the far
        // side. Streets pass under the freeway the least interchange spacing apart, counted from the centre (a town's one is
        // at its middle): with more, every diamond's ramps or merge lanes reached over one and it was
        // refused. A city's DOWNTOWN is its middle, a financial hub of its own: towers, not smaller
        // blocks (half-size ones fall under the three-lot minimum and the thin-block pass took them).
        const int nb = pj.value("grid", 3);
        const int nbU = pj.value("gridAlong", nb), nbV = pj.value("gridDeep", nb);
        const Real bu = pj.value("blockAlong", 90.0), bv = pj.value("blockDeep", 75.0);
        const Real half = nbU * bu / 2, depth = 50 + nbV * bv;
        const bool town = nbU == nb && nbV == nb;
        along(sc - half - 2, sc + half + 2, 50, RoadClass::Arterial, B.arterialWidth);
        // (a city's runs on past its end crossing far enough for that diamond's ramps to land along it:
        // touch-down, run along it and the shift across, 30 + 20 + 50 m)
        const Real backRun = town ? 32 : 110;
        along(sc - half - backRun, sc + half + backRun, -50, RoadClass::Collector, B.collectorWidth);
        const int underEvery = std::max(1, static_cast<int>(std::ceil(SceneOptions{}.interchangeSpacing / bu)));   // a diamond at each
        for (int i = 0; i <= nbU; ++i) {
            const int fromMid = i - nbU / 2;
            const bool under = town ? i == nbU / 2 : fromMid % underEvery == 0;
            const bool main = i == nbU / 2 || under;
            across(sc - half + i * bu, under ? -52 : 48, depth + 2, main ? RoadClass::Collector : RoadClass::Local, main ? B.collectorWidth : B.localWidth);
        }
        for (int j = 1; j <= nbV; ++j) along(sc - half - 2, sc + half + 2, 50 + j * bv, RoadClass::Local, B.localWidth);
        Vec2 o, a, in; frameAt(sc, 0, o, a, in);
        const Vec2 centre = o + in * (50 + nbV * bv / 2);
        if (town) pl.hubs.push_back({centre, pl.kind});
        else {
            // a city's quarters: downtown in the middle, shops and offices a third of the way out
            // each side, industry at the far end by the freeway, housing beyond (the cells' hub)
            pl.hubs.push_back({centre, "financial"});
            for (Real f : {-0.36, 0.36}) pl.hubs.push_back({frame(sc + f * 2 * half, 50 + nbV * bv / 2), "commercial"});
            pl.hubs.push_back({frame(sc + half * 0.9, 50 + nbV * bv * 0.4), "industrial"});
        }
        // inside the centre's grid, in the loop's own (station, offset) frame, so a grid kilometres
        // long follows the loop's curve (a town's straight frame at its middle was close enough)
        const std::vector<double> gst = stations(plan.loop);
        auto inGrid = [&](const Vec2& p, Real margin) {
            const roads::lanes::Projection pr = roads::lanes::project(plan.loop, gst, p);
            const Vec2 foot = roads::lanes::pointAt(plan.loop, gst, pr.station);
            const Real u = pr.station - sc, v = dot(p - foot, in) > 0 ? pr.distance : -pr.distance;
            return u > -half - margin && u < half + margin && v > 50 - margin && v < depth + margin;
        };
        // THE CELLS: seeds at least `cell` apart, a jittered lattice thinned by distance
        const Real cell = pj.value("cell", 105.0), radius = pj.value("radius", 520.0), fringe = pj.value("fringe", 0.0);
        const Real sea = B.world.value("seaLevel", -1e30), gridHalf = B.world.value("grid", B.size * 0.5 + 60);
        const Vec2 tc = o + in * (50 + nbV * bv * Real(0.5));
        const std::vector<double> lst = stations(plan.loop);
        auto open = [&](const Vec2& p) {   // may a residential street stand here?
            if (town ? (p - tc).length() > radius : !inGrid(p, fringe)) return false;
            // on the town's own side of the loop: across it, nothing reaches a cell
            const roads::lanes::Projection pr = roads::lanes::project(plan.loop, lst, p);
            if (dot(p - roads::lanes::pointAt(plan.loop, lst, pr.station), in) < 0) return false;
            if (std::fabs(p.x - B.center.x) > gridHalf - 150 || std::fabs(p.y - B.center.y) > gridHalf - 150) return false;
            if (distToPolyline(p, plan.loop, false) < 62) return false;
            if (g(p.x, p.y) < sea + 3) return false;
            const Real e = 10, sx = g(p.x + e, p.y) - g(p.x - e, p.y), sy = g(p.x, p.y + e) - g(p.x, p.y - e);
            return std::hypot(sx, sy) / (2 * e) < 0.06;
        };
        std::vector<Vec2> seeds;
        const uint32_t salt = static_cast<uint32_t>(std::hash<std::string>{}(pl.name));
        // the seed lattice spans the town's disc, or the city's grid and its fringe
        Vec2 lo = tc - Vec2(radius, radius), hi = tc + Vec2(radius, radius);
        if (!town) {
            lo = Vec2(1e30, 1e30); hi = Vec2(-1e30, -1e30);
            for (Real su = sc - half - fringe; su <= sc + half + fringe + 1; su += 40)
                for (Real sv : {Real(50) - fringe, depth + fringe}) {
                    const Vec2 q = frame(su, sv);
                    lo = Vec2(std::min(lo.x, q.x), std::min(lo.y, q.y)); hi = Vec2(std::max(hi.x, q.x), std::max(hi.y, q.y));
                }
        }
        for (Real y = lo.y - tc.y - cell; y <= hi.y - tc.y + cell; y += cell * Real(0.55))
            for (Real x = lo.x - tc.x - cell; x <= hi.x - tc.x + cell; x += cell * Real(0.55)) {
                const int ix = static_cast<int>(std::lround(x)), iy = static_cast<int>(std::lround(y));
                const Real jx = ((hash3(ix, iy, B.seed ^ salt) & 0xFFFF) / 65535.0 - 0.5) * cell * 0.5;
                const Real jy = ((hash3(iy, ix, B.seed ^ salt ^ 0x9E37u) & 0xFFFF) / 65535.0 - 0.5) * cell * 0.5;
                const Vec2 q = tc + Vec2(x + jx, y + jy);
                bool ok = true;
                for (const Vec2& s2 : seeds) if ((s2 - q).lengthSquared() < cell * cell) { ok = false; break; }
                if (ok) seeds.push_back(q);
            }
        const roads::lanes::Triangulation tri = roads::lanes::constrainedTriangulation(seeds, {});
        auto circumcentre = [&](const std::array<int, 3>& t) {
            const Vec2 A = tri.verts[static_cast<std::size_t>(t[0])], Bv = tri.verts[static_cast<std::size_t>(t[1])], C = tri.verts[static_cast<std::size_t>(t[2])];
            const Real d = 2 * (A.x * (Bv.y - C.y) + Bv.x * (C.y - A.y) + C.x * (A.y - Bv.y));
            if (std::fabs(d) < 1e-9) return (A + Bv + C) / Real(3);
            const Real a2 = A.lengthSquared(), b2 = Bv.lengthSquared(), c2 = C.lengthSquared();
            return Vec2((a2 * (Bv.y - C.y) + b2 * (C.y - A.y) + c2 * (A.y - Bv.y)) / d, (a2 * (C.x - Bv.x) + b2 * (A.x - C.x) + c2 * (Bv.x - A.x)) / d);
        };
        std::map<std::pair<int, int>, std::vector<std::size_t>> byEdge;   // Delaunay edge -> its triangles
        for (std::size_t ti = 0; ti < tri.tris.size(); ++ti)
            for (int k = 0; k < 3; ++k) {
                const int u = tri.tris[ti][static_cast<std::size_t>(k)], v = tri.tris[ti][static_cast<std::size_t>((k + 1) % 3)];
                byEdge[{std::min(u, v), std::max(u, v)}].push_back(ti);
            }
        // The cells' corners are the triangles' circumcentres. Near-cocircular seeds put two corners
        // metres apart; those MERGE into one junction (dropping the short edge between them instead
        // left every cell an island).
        std::vector<std::size_t> root(tri.tris.size());
        for (std::size_t i = 0; i < root.size(); ++i) root[i] = i;
        std::function<std::size_t(std::size_t)> find = [&](std::size_t i) { return root[i] == i ? i : root[i] = find(root[i]); };
        std::vector<Vec2> cc(tri.tris.size());
        for (std::size_t ti = 0; ti < tri.tris.size(); ++ti) cc[ti] = circumcentre(tri.tris[ti]);
        for (const auto& kv : byEdge)
            if (kv.second.size() == 2 && (cc[kv.second[0]] - cc[kv.second[1]]).length() < 30) root[find(kv.second[0])] = find(kv.second[1]);
        std::map<std::size_t, std::pair<Vec2, int>> merged;
        for (std::size_t ti = 0; ti < tri.tris.size(); ++ti) { auto& m = merged[find(ti)]; m.first = m.first + cc[ti]; ++m.second; }
        auto corner = [&](std::size_t ti) { const auto& m = merged[find(ti)]; return m.first / Real(m.second); };
        std::set<std::pair<std::size_t, std::size_t>> done;
        int streets = 0;
        // Every street already laid out here — this town's grid and main street, the loop's other
        // places — as a cell street may cross one (a junction) but not run beside one: a cell edge
        // that ends near a grid ran along its edge street 10-18 m off, two roads where one belongs.
        const std::size_t before = placeRoads.size();
        auto runsBeside = [&](const std::vector<Vec2>& pts) {
            const std::vector<double> ss = stations(pts);
            for (Real sv = 10; sv < ss.back() - 10; sv += 6) {
                const Vec2 q = roads::lanes::pointAt(pts, ss, sv), t = roads::lanes::tangentAtStation(pts, ss, sv);
                for (std::size_t k = 0; k < before; ++k) {
                    const std::vector<Vec2>& o2 = placeRoads[k].pts;
                    const std::vector<double> os = stations(o2);
                    const roads::lanes::Projection pr = roads::lanes::project(o2, os, q);
                    if (pr.distance < 24 && std::fabs(dot(t, roads::lanes::tangentAtStation(o2, os, pr.station))) > 0.8) return true;
                }
            }
            return false;
        };
        for (const auto& kv : byEdge) {
            if (kv.second.size() != 2) continue;   // a hull edge: no Voronoi edge of finite length
            const std::size_t ra = find(kv.second[0]), rb = find(kv.second[1]);
            if (ra == rb || !done.insert({std::min(ra, rb), std::max(ra, rb)}).second) continue;
            Vec2 p = corner(kv.second[0]), q = corner(kv.second[1]);
            // into the centre's grid, only as far as its edge (3 m on, for the planariser's T)
            const bool pIn = inGrid(p, 0), qIn = inGrid(q, 0);
            if (pIn && qIn) continue;
            if (pIn || qIn) {
                const Vec2 inside = pIn ? p : q, out = pIn ? q : p;
                Real lo = 0, hi = 1;   // bisect for the rectangle's edge
                for (int it = 0; it < 30; ++it) { const Real m = (lo + hi) / 2; if (inGrid(out + (inside - out) * m, 0)) hi = m; else lo = m; }
                const Vec2 edge = out + (inside - out) * lo;
                const Vec2 dir = normalize(inside - out);
                p = out; q = edge + dir * Real(3);
            }
            if (!open(p) && !inGrid(p, 5)) continue;
            if (!open(q) && !inGrid(q, 5)) continue;
            // bowed into a curve: the midpoint pushed aside by up to 12% of the street's length
            const Vec2 d = q - p, n(-d.y / d.length(), d.x / d.length());
            const Real bow = ((hash3(kv.first.first, kv.first.second, B.seed ^ salt) & 0xFF) / 255.0 - 0.5) * 0.24 * d.length();
            const Vec2 m = (p + q) * Real(0.5) + n * bow;
            std::vector<Vec2> pts;
            for (int i = 0; i <= 6; ++i) { const Real t = Real(i) / 6, u = 1 - t; pts.push_back(p * (u * u) + m * (2 * u * t) + q * (t * t)); }
            if (!open(m) && !inGrid(m, 5)) continue;
            if (runsBeside(pts)) continue;
            street(pts, RoadClass::Local, B.localWidth);
            ++streets;
        }
        // the residential hub: the mean of the seeds that stand in open ground
        // (a city's, one per third of its length: one mean over a city kilometres long lands downtown)
        const int bins = town ? 1 : 3;
        std::vector<Vec2> sum(static_cast<std::size_t>(bins), Vec2(0, 0)); std::vector<int> n(static_cast<std::size_t>(bins), 0);
        for (const Vec2& s2 : seeds) {
            if (!open(s2) || inGrid(s2, 20)) continue;
            const Real u = roads::lanes::project(plan.loop, gst, s2).station - sc;
            const int k = std::clamp(static_cast<int>((u + half + fringe) / (2 * (half + fringe)) * bins), 0, bins - 1);
            sum[static_cast<std::size_t>(k)] = sum[static_cast<std::size_t>(k)] + s2; ++n[static_cast<std::size_t>(k)];
        }
        for (int k = 0; k < bins; ++k) if (n[static_cast<std::size_t>(k)]) pl.hubs.push_back({sum[static_cast<std::size_t>(k)] / Real(n[static_cast<std::size_t>(k)]), "residential"});
        pl.hub = centre;
        if (std::getenv("RT_PLAN_WHY")) std::printf("[plan] %s: a %dx%d centre, %d cell streets from %zu seeds, hubs", pl.name.c_str(), nbU, nbV, streets, seeds.size());
        if (std::getenv("RT_PLAN_WHY")) { for (const auto& h : pl.hubs) std::printf(" %s", h.second.c_str()); std::printf("\n"); }
    };

    // THE MOUNTAIN FRONT, ray by ray from the centre: the first place past the city where the
    // ground turns steep (6% over 20 m). The loop keeps `setback` short of it, clamped between
    // room for the places inside and the edge of the ground grid, and is smoothed along its arc.
    // Of the two arcs between the expressways it takes the one with more front: the mountain side.
    auto buildLoop = [&](const std::vector<Real>& th, std::vector<Real>& start) {
        const HeightField g = sceneGround(B);
        const Real gridHalf = B.world.value("grid", B.size * 0.5 + 60);
        const Real setback = loopSpec.value("setback", 250.0);
        const Real rMin = outerR + loopSpec.value("inner", 650.0), rMax = gridHalf - 350;
        auto front = [&](Real a) {
            const Vec2 d(std::cos(a), std::sin(a));
            for (Real r = rMin; r <= rMax + setback; r += 20) {
                const Vec2 p = B.center + d * r, q = B.center + d * (r + 20);
                if (std::fabs(q.x - B.center.x) > gridHalf - 100 || std::fabs(q.y - B.center.y) > gridHalf - 100) return Real(1e9);
                if (g(q.x, q.y) - g(p.x, p.y) > 0.06 * 20) return r;
            }
            return Real(1e9);
        };
        const Real deg = PI / 180;
        Real a0 = th[0], a1 = th[1];
        auto sweep = [&](Real from, Real to, Real sign) {   // angles from `from` to `to` going `sign`-wise, 1 degree apart
            std::vector<Real> out;
            Real span = std::remainder(to - from, 2 * PI);
            if (span * sign < 0) span += sign * 2 * PI;
            for (Real t = 0; t <= std::fabs(span) + 1e-9; t += deg) out.push_back(from + sign * t);
            return out;
        };
        int hitsUp = 0, hitsDown = 0;
        for (Real a : sweep(a0, a1, +1)) if (front(a) < 1e8) ++hitsUp;
        for (Real a : sweep(a0, a1, -1)) if (front(a) < 1e8) ++hitsDown;
        const Real sign = hitsUp >= hitsDown ? 1 : -1;
        const std::vector<Real> arc = sweep(a0, a1, sign);
        std::vector<Real> r(arc.size());
        for (std::size_t i = 0; i < arc.size(); ++i) r[i] = std::clamp(front(arc[i]) - setback, rMin, rMax);
        for (int pass = 0; pass < 4; ++pass) {   // +-8 degrees, four times: a curve a freeway can drive
            std::vector<Real> sm(r.size());
            for (std::size_t i = 0; i < r.size(); ++i) {
                Real sum = 0; int n = 0;
                for (int k = -8; k <= 8; ++k) { const long j = static_cast<long>(i) + k; if (j < 0 || j >= static_cast<long>(r.size())) continue; sum += r[static_cast<std::size_t>(j)]; ++n; }
                sm[i] = sum / n;
            }
            r.swap(sm);
        }
        // THE JOINTS: each spur runs out to 450 m short of the loop's radius at its angle and bends
        // into the loop 25 degrees along, on one cubic — a 90-degree turn at a freeway's radius
        // (350 m and 20 degrees made the NE joint's tightest curve 250 m).
        const std::size_t bend = std::min<std::size_t>(25, arc.size() / 4);
        auto at = [&](std::size_t i) { return B.center + Vec2(std::cos(arc[i]), std::sin(arc[i])) * r[i]; };
        auto tangent = [&](std::size_t i) { return normalize(at(std::min(i + 1, arc.size() - 1)) - at(i > 0 ? i - 1 : 0)); };
        const Vec2 dA(std::cos(a0), std::sin(a0)), dB(std::cos(a1), std::sin(a1));
        const Vec2 jA = B.center + dA * (r.front() - 450), jB = B.center + dB * (r.back() - 450);
        start = {r.front() - 450, r.back() - 450};
        const std::size_t iA = bend, iB = arc.size() - 1 - bend;
        auto curve = [&](const Vec2& p0, const Vec2& t0, const Vec2& p3, const Vec2& t3) {
            const Real k = (p3 - p0).length() * Real(0.45);
            const Vec2 p1 = p0 + t0 * k, p2 = p3 - t3 * k;
            std::vector<Vec2> out;
            const int n = std::max(4, static_cast<int>((p3 - p0).length() / 20));
            for (int i = 0; i < n; ++i) out.push_back(engine::bezier(p0, p1, p2, p3, Real(i) / n));
            return out;
        };
        plan.loop = curve(jA, dA, at(iA), tangent(iA));
        for (std::size_t i = iA; i <= iB; ++i) plan.loop.push_back(at(i));
        const std::vector<Vec2> tail = curve(at(iB), tangent(iB), jB, dB * Real(-1));
        plan.loop.insert(plan.loop.end(), tail.begin() + 1, tail.end());
        plan.loop.push_back(jB);
        plan.loopFrom = 0; plan.loopTo = 1;
        // THE PLACES: each at the loop's point nearest its angle, `length` along the loop.
        const std::vector<double> st = stations(plan.loop);
        for (const nlohmann::json& pj : loopSpec.value("places", nlohmann::json::array())) {
            const Real want = pj.value("at", 180.0) * deg;
            std::size_t best = 0; Real bd = 1e9;
            for (std::size_t i = 0; i < plan.loop.size(); ++i) {
                const Vec2 d = plan.loop[i] - B.center;
                const Real e = std::fabs(std::remainder(std::atan2(d.y, d.x) - want, 2 * PI));
                if (e < bd) { bd = e; best = i; }
            }
            CityPlan::Place pl;
            pl.name = pj.value("name", std::string("place"));
            pl.kind = pj.value("kind", std::string("oldtown"));
            const Real len = pj.value("length", 500.0);
            pl.s0 = std::max(400.0, st[best] - len / 2);
            pl.s1 = std::min(st.back() - 400.0, st[best] + len / 2);
            if (pl.s1 - pl.s0 < 200) continue;
            if (pj.value("style", std::string("strip")) == "town") layTown2(pl, pj, g);
            else { layPlace(pl, pj.value("depth", 2), g); pl.hubs.push_back({pl.hub, pl.kind}); }
            plan.places.push_back(pl);
        }
    };

    // --- freeway: a ring and radial spurs toward downtown ---
    std::vector<Polyline> fw;
    bool ringKept = B.freewayRadius > 0 && !shaped;   // a shaped city's freeways are the region's, not a ring
    {
        Polyline ring; ring.klass = RoadClass::Freeway; ring.width = B.freewayWidth; ring.closed = true;
        const int n = static_cast<int>(2 * PI * B.freewayRadius / 20.0);
        for (int i = 0; i < n; ++i) {
            const Real th = 2 * PI * i / n;
            ring.pts.push_back(B.center + Vec2(std::cos(th), std::sin(th)) * freewayR(th));
        }
        // AGAINST THE COAST: the ring's longest run over land, as an open C. Less than 40% of it left
        // and the city is a strip along the shore with no ring at all.
        if (land.n && n >= 8) {
            std::vector<char> ok(static_cast<std::size_t>(n));
            bool all = true;
            for (int i = 0; i < n; ++i) { ok[static_cast<std::size_t>(i)] = landAt(ring.pts[static_cast<std::size_t>(i)], false); all = all && ok[static_cast<std::size_t>(i)]; }
            if (!all) {
                int bestAt = 0, bestLen = 0;
                for (int i = 0; i < n; ++i) {
                    if (!ok[static_cast<std::size_t>(i)] || ok[static_cast<std::size_t>((i + n - 1) % n)]) continue;   // a run's start
                    int len = 0;
                    while (len < n && ok[static_cast<std::size_t>((i + len) % n)]) ++len;
                    if (len > bestLen) { bestLen = len; bestAt = i; }
                }
                std::vector<Vec2> arc;
                for (int k = 0; k < bestLen; ++k) arc.push_back(ring.pts[static_cast<std::size_t>((bestAt + k) % n)]);
                // no hook at its ends: where the C comes out over the ragged shore the radius blend
                // turns it sharply in its last few hundred metres -- it ends before the turn
                for (int side = 0; side < 2 && arc.size() > 40; ++side) {
                    std::size_t cut = 0;
                    for (std::size_t k = 1; k < 15; ++k) {
                        const Vec2 d0 = arc[k] - arc[k - 1], d1 = arc[k + 1] - arc[k];
                        const Real c = dot(d0, d1) / std::max(Real(1e-9), d0.length() * d1.length());
                        if (c < std::cos(20.0 * PI / 180.0)) cut = k + 1;
                    }
                    arc.erase(arc.begin(), arc.begin() + static_cast<std::ptrdiff_t>(cut));
                    std::reverse(arc.begin(), arc.end());
                }
                ring.pts = arc;
                ring.closed = false;
                if (bestLen >= n * 2 / 5) plan.ringArc = arc;
                else ringKept = false;
            }
        }
        fw.push_back(ring);
        std::vector<Real> spurTheta;
        for (int i = 0; i < B.freewayRadials; ++i) {
            // Midway between two spokes, so the spur never runs down an arterial.
            Real th0 = 2 * PI * (i + 0.25) / std::max(1, B.freewayRadials);
            if (!spokeTheta.empty()) {
                Real best = 1e9, pick = th0;
                for (std::size_t s = 0; s < spokeTheta.size(); ++s) {
                    const Real a = spokeTheta[s], b = spokeTheta[(s + 1) % spokeTheta.size()] + (s + 1 == spokeTheta.size() ? 2 * PI : 0);
                    const Real mid = 0.5 * (a + b);
                    const Real d = std::fabs(std::remainder(mid - th0, 2 * PI));
                    if (d < best) { best = d; pick = mid; }
                }
                th0 = pick;
            }
            spurTheta.push_back(th0);
        }
        // THE OUTER LOOP: round the mountain side, from one expressway's outer end to the other's.
        std::vector<Real> spurStart(spurTheta.size(), 0);   // where each spur begins, if the loop sets it
        if (!loopSpec.is_null() && spurTheta.size() == 2) buildLoop(spurTheta, spurStart);
        // ROOM FOR THE SYSTEM INTERCHANGE. A spur with no town and no loop runs in from the map edge, and
        // the interchange's corner connectors leave and join it linkReach out from the ring. Where the ring
        // stands nearer the edge than that, a gore fell past the end of the spur's stub: metro_v2_test's NW
        // spur, 120 m long, left one link ramp no street could reach (ADR-0269). The gore must stand on the
        // stub, 20 m to spare; the builder fits the decel and aux lanes behind it to what is left (river_town's
        // spurs, 220-242 m out, build every ramp reachable). INSIDE the ring it must run on past the loops'
        // gores, since plan_scene's spurFreeway stops it 80 m short of midtown's boulevard: moved into the west
        // of metro_v2_test, where midtown's rim stands 90 m from the ring, the spur ended at the crossing and its
        // carriageways led nowhere. The loops' gore and the 80 m, 20 m to spare (river_town's spurs: 175 m). Such a spur takes the
        // nearest gap between the spokes with the room; with none the city has no radial expressway
        // (RT_PLAN_WHY says so).
        const roads::lanes::SystemOptions spurSo = systemOptions();
        const FreewaySection spurF = freewaySection(B);
        const Real kSpurRoom = static_cast<Real>(spurSo.linkReach + 20.0);
        const Real kSpurInside = static_cast<Real>(spurF.edgeReach + spurSo.rampHalf + spurSo.bandGap + spurSo.loopR - spurSo.diverge + 80.0 + 20.0);
        const Real edgeStart = B.world.is_null() ? B.size * Real(0.5) + 30 : B.world.value("grid", B.size * 0.5 + 60) - 120;
        std::vector<Real> taken;
        for (std::size_t i = 0; i < spurTheta.size(); ++i) {
            Real th0 = spurTheta[i];
            // A RADIAL EXPRESSWAY: in from the loop, a town or the map edge — the region's road
            // into the city — across the ring at a system interchange, to midtown's boulevard.
            Polyline spur; spur.klass = RoadClass::Freeway; spur.width = B.freewayWidth;
            std::vector<Vec2> head;   // gate -> where it leaves the city, when it bends to a town
            CityPlan::Town town;
            if (spurStart[i] <= 0) {
                std::vector<Real> cands{th0};   // the spur's own gap first, then the others nearest it
                std::vector<Real> gaps;
                for (std::size_t s = 0; s < spokeTheta.size(); ++s) {
                    const Real a0 = spokeTheta[s], b0 = spokeTheta[(s + 1) % spokeTheta.size()] + (s + 1 == spokeTheta.size() ? 2 * PI : 0);
                    gaps.push_back(0.5 * (a0 + b0));
                }
                std::sort(gaps.begin(), gaps.end(), [&](Real u, Real v) { return std::fabs(std::remainder(u - th0, 2 * PI)) < std::fabs(std::remainder(v - th0, 2 * PI)); });
                cands.insert(cands.end(), gaps.begin(), gaps.end());
                bool placed = false;
                for (Real c : cands) {
                    bool used = false;
                    for (Real u : taken) used = used || std::fabs(std::remainder(u - c, 2 * PI)) < 1e-6;
                    if (used) continue;
                    if (freewayR(c) - midR(c) < kSpurInside) {   // (first: a radius against a number, before siting a town)
                        if (std::getenv("RT_PLAN_WHY"))
                            std::printf("[plan] expressway %zu at %.0f deg: %.1f m between midtown's rim and the ring, the spur needs %.1f\n",
                                        i, c * 180 / PI, freewayR(c) - midR(c), kSpurInside);
                        continue;
                    }
                    std::vector<Vec2> h;
                    CityPlan::Town tw = siteTown(Vec2(std::cos(c), std::sin(c)), h);
                    if (!tw.built && edgeStart - freewayR(c) < kSpurRoom) {
                        if (std::getenv("RT_PLAN_WHY"))
                            std::printf("[plan] expressway %zu at %.0f deg: %.1f m between the ring and the map edge, the interchange needs %.1f\n",
                                        i, c * 180 / PI, edgeStart - freewayR(c), kSpurRoom);
                        continue;
                    }
                    th0 = c; town = tw; head = h; placed = true;
                    break;
                }
                if (!placed) {
                    if (std::getenv("RT_PLAN_WHY")) std::printf("[plan] expressway %zu: no gap between the spokes has room, none built\n", i);
                    continue;
                }
            }
            taken.push_back(th0);
            const Real rEnd = midR(th0);
            const Vec2 dir(std::cos(th0), std::sin(th0));
            const Real rStart = spurStart[i] > 0 ? spurStart[i]
                                : town.built ? outerR + 60
                                : edgeStart;
            if (town.built) layTown(town);
            plan.towns.push_back(town);
            spur.pts = head;
            for (Real r = rStart; r >= rEnd; r -= 20.0)
                spur.pts.push_back(B.center + dir * r);
            spur.pts.push_back(warped(B.center + dir * rEnd));
            fw.push_back(spur);
            plan.interchanges.push_back(spur.pts.back());   // the spur lands on midtown's boulevard
            if (town.built) plan.interchanges.push_back(town.gate);   // and on its town's main street
        }
        if (!plan.loop.empty()) {
            Polyline lp; lp.klass = RoadClass::Freeway; lp.width = B.freewayWidth; lp.pts = plan.loop;
            fw.push_back(lp);
        }
    }
    if (!ringKept || fw.front().pts.size() < 2) fw.front().pts.clear();
    {
        std::vector<Polyline> drawn;
        for (const Polyline& p : fw) if (p.pts.size() >= 2) drawn.push_back(p);
        plan.freeway = planarizePolylines(drawn);
    }
    if (plan.ringArc.empty() && ringKept) plan.ring = fw.front().pts;   // the closed ring; an open C is ringArc
    for (std::size_t i = 1; i < fw.size(); ++i) if (plan.loop.empty() || i + 1 < fw.size()) plan.spurs.push_back(fw[i].pts);   // the loop is last, not a spur
    // NO STREET RUNS DOWN THE FREEWAY'S RIGHT-OF-WAY. The ring already has its two frontage
    // roads and nothing crosses between them, but a radial SPUR had no such rule: ring roads
    // and wedge streets ran inside its right-of-way for hundreds of metres, which builds as a
    // street paved over a motorway. Crossing it is untouched — that is a bridge.
    {
        // Just the carriageway and its shoulder — the frontage roads are DESIGNED to run
        // beside the freeway at the corridor's edge, and a keep-out wide enough to catch a
        // ring road caught them too (and took a third of the city's buildings with them).
        const Real rowHalf = B.freewayWidth * 0.5 + 6.0;
        std::vector<Polyline> kept;
        for (const Polyline& p : roads) {
            const Real half = p.width / 2 + B.sidewalk;
            Polyline cur = p;
            cur.pts.clear();
            cur.closed = false;
            bool split = false;
            for (std::size_t i = 0; i < p.pts.size(); ++i) {
                const Vec2 q = p.pts[i];
                const Vec2 dir = i + 1 < p.pts.size() ? p.pts[i + 1] - q : q - p.pts[i - 1];
                const Vec2 mine = dir.lengthSquared() > 1e-12 ? normalize(dir) : Vec2(1, 0);
                bool inROW = false;
                for (const Polyline& f : fw) {
                    Vec2 theirs(1, 0);
                    bool pastEnd = false;
                    if (distToPolylineDir(q, f.pts, &theirs, &pastEnd) < rowHalf + half && !pastEnd &&
                        sharesLine(mine, theirs)) { inROW = true; break; }
                }
                if (inROW) {
                    if (cur.pts.size() >= 2) { kept.push_back(cur); split = true; }
                    cur.pts.clear();
                } else {
                    cur.pts.push_back(q);
                }
            }
            if (cur.pts.size() >= 2) kept.push_back(cur);
            else if (!split && cur.pts.size() == p.pts.size()) kept.push_back(p);
        }
        roads.swap(kept);
    }
    // THE SYSTEM INTERCHANGES CLEAR THEIR GROUND. Where an expressway crosses the ring it runs
    // at ground level under the ring's deck, so no street may cross it there, and its four
    // ramps sweep through the quadrants round the crossing. Streets are cut back from both —
    // the same ramps the scene will build (plan_scene.h), so what is cleared is what is built
    // — and the dead ends that leaves are pruned to their last junction below.
    std::vector<std::vector<Vec2>> keepOut;
    std::vector<Real> keepReach;
    {
        const FreewaySection fs = freewaySection(B);
        const roads::lanes::SystemOptions so = systemOptions();
        for (const SystemAt& at : systemInterchanges(plan, ringChains(plan))) {
            if (!at.r.built) continue;
            for (const nlohmann::json& r : at.r.ramps) {
                std::vector<Vec2> sp;
                for (const nlohmann::json& p : r["path"]["points"]) sp.push_back(Vec2(p[0].get<double>(), p[1].get<double>()));
                keepOut.push_back(sp);
                keepReach.push_back(so.rampHalf + 3);
            }
            // the expressway at ground level: from 150 m outside the ring (where it is still
            // climbing to bridge the suburbs) to where its freeway ends inside
            const std::vector<Vec2> fwy = spurFreeway(plan, at.spur);
            const std::vector<double> st = stations(fwy);
            std::vector<Vec2> low;
            for (std::size_t i = 0; i < fwy.size(); ++i) if (st[i] >= at.r.sStem - 150.0) low.push_back(fwy[i]);
            if (low.size() >= 2) { keepOut.push_back(low); keepReach.push_back(fs.edgeReach + 3); }
        }
        if (!keepOut.empty()) {
            auto blocked = [&](const Vec2& q, Real half) {
                for (std::size_t k = 0; k < keepOut.size(); ++k)
                    if (distToPolyline(q, keepOut[k], false) < keepReach[k] + half) return true;
                return false;
            };
            roads = cutRoadsWhere(roads, B.sidewalk, blocked);
        }
    }
    // --- the street graph ---
    roads.insert(roads.end(), townRoads.begin(), townRoads.end());
    roads.insert(roads.end(), placeRoads.begin(), placeRoads.end());
    roads.erase(std::remove_if(roads.begin(), roads.end(), [](const Polyline& p) { return p.pts.size() < 2; }), roads.end());
    if (land.n) {
        const std::size_t before = roads.size();
        roads = cutRoadsWhere(roads, B.sidewalk, [&](const Vec2& q, Real) { return !landAt(q, true); }, 60.0);
        if (std::getenv("RT_PLAN_WHY")) std::printf("[plan] land: %zu roads in, %zu pieces kept on land%s\n", before, roads.size(),
                                                    plan.ringArc.empty() ? (plan.ring.empty() ? ", no ring" : "") : ", the ring a C against the coast");
    }
    // --- RIVERS (ADR-0104). Glenn: "regenerate the city into two halves cut by the river and then
    // create a handful of bridges. Not every road would become a bridge. Look at Chicago." The river
    // is the world's (its hydrology). A street that crosses it is a BRIDGE only if it is a main
    // street -- an arterial -- or the river would otherwise run too far without one (a collector is
    // promoted in the middle of the gap). Every other street stops at a RIVERSIDE street that runs
    // along each bank inside the city (Chicago's Wacker Drive), in a T.
    if (const std::shared_ptr<const Hydrology> hy = worldHydrology(B)) {
        const nlohmann::json rp = B.world.value("riverPlan", nlohmann::json::object());
        const Real quay = rp.value("quay", 4.0);                         // bank to the riverside street's kerb
        const Real sideHalf = B.collectorWidth * 0.5 + B.sidewalk;       // the riverside street's half-width
        const Real sideAt = quay + sideHalf;                              // its centreline, from the bank
        const Real maxGap = rp.value("maxBridgeGap", 650.0);
        const Real maxBridge = rp.value("maxBridge", 220.0);
        // a shaped city's riverside street is its depth contour along the bank already
        const bool riverside = rp.value("riversideStreets", !shaped);
        auto bank = [&](const Vec2& q) { return hy->distanceToRiver(q.x, q.y, 300.0); };
        auto inCity = [&](const Vec2& q) { return shaped ? shape.depthAt(q) > 20.0 : (q - B.center).length() < outerR - 20.0; };
        // where each river crossing is along its river: (river, station) -> for the gap rule
        auto riverStation = [&](const Vec2& q, int* which, Vec2* tangent = nullptr) {
            double best = 1e30, bestS = 0.0;
            int bw = -1;
            Vec2 bt(1, 0);
            for (std::size_t ri = 0; ri < hy->rivers().size(); ++ri) {
                const auto& nodes = hy->rivers()[ri].nodes;
                double acc = 0.0;
                for (std::size_t k = 0; k + 1 < nodes.size(); ++k) {
                    const Vec2 a2 = nodes[k].p, ab = nodes[k + 1].p - a2;
                    const double L2 = dot(ab, ab), L = std::sqrt(L2);
                    const double t = L2 > 1e-12 ? std::clamp(dot(q - a2, ab) / L2, 0.0, 1.0) : 0.0;
                    const double d = (q - (a2 + ab * t)).length();
                    if (d < best) { best = d; bestS = acc + L * t; bw = static_cast<int>(ri); if (L > 1e-9) bt = ab / L; }
                    acc += L;
                }
            }
            if (which) *which = bw;
            if (tangent) *tangent = bt;
            return bestS;
        };
        struct Crossing { std::size_t road; int river; double station; bool bridge; };
        std::vector<Crossing> crossings;
        std::vector<std::vector<Vec2>> dense(roads.size());
        std::vector<char> wetRoad(roads.size(), 0), bridgeRoad(roads.size(), 0);
        for (std::size_t i = 0; i < roads.size(); ++i) {
            const Polyline& pl = roads[i];
            const std::size_t n = pl.pts.size(), segs = pl.closed ? n : n - 1;
            for (std::size_t k = 0; k < segs; ++k) {
                const Vec2 a2 = pl.pts[k], b2 = pl.pts[(k + 1) % n];
                const int m = std::max(1, static_cast<int>(std::ceil((b2 - a2).length() / 4.0)));
                for (int j = 0; j < m; ++j) dense[i].push_back(a2 + (b2 - a2) * (Real(j) / m));
            }
            if (!pl.closed && n) dense[i].push_back(pl.pts.back());
            const Real half = pl.width * 0.5 + B.sidewalk + quay;
            // its wet runs
            std::vector<std::pair<std::size_t, std::size_t>> runs;
            bool in = false;
            std::size_t r0 = 0;
            for (std::size_t k = 0; k < dense[i].size(); ++k) {
                const bool wet = bank(dense[i][k]) < half;
                if (wet && !in) { in = true; r0 = k; }
                if (!wet && in) { in = false; runs.push_back({r0, k}); }
            }
            if (in) runs.push_back({r0, dense[i].size() - 1});
            if (runs.empty()) continue;
            wetRoad[i] = 1;
            // a candidate bridge: every wet run inside it, short (a crossing, not a street along the bank)
            bool candidate = !pl.closed;
            for (const auto& r : runs) {
                const Real len = 4.0 * static_cast<Real>(r.second - r.first);
                if (r.first == 0 || r.second + 1 >= dense[i].size() || len > maxBridge) candidate = false;
            }
            // and it crosses, not glances: a street at a shallow angle would be a long diagonal deck
            for (const auto& r : runs) {
                const std::size_t mid = (r.first + r.second) / 2;
                const Vec2 d0 = dense[i][mid > 2 ? mid - 2 : 0], d1 = dense[i][std::min(mid + 2, dense[i].size() - 1)];
                Vec2 rt;
                riverStation(dense[i][mid], nullptr, &rt);
                const Vec2 sd = d1 - d0;
                if (sd.length() > 1e-9 && std::fabs(cross(sd / sd.length(), rt)) < std::sin(40.0 * 3.14159265358979 / 180.0)) candidate = false;
            }
            if (!candidate) continue;
            for (const auto& r : runs) {
                int which = -1;
                const double st = riverStation(dense[i][(r.first + r.second) / 2], &which);
                crossings.push_back({i, which, st, pl.klass == RoadClass::Arterial});
            }
        }
        // the gap rule: along each river, between consecutive bridges (and from the city's edge),
        // promote the collector crossing nearest the middle of any gap over maxGap
        for (std::size_t ri = 0; ri < hy->rivers().size(); ++ri) {
            for (int round = 0; round < 12; ++round) {
                std::vector<double> at;
                for (const Crossing& c : crossings) if (c.river == static_cast<int>(ri) && c.bridge) at.push_back(c.station);
                std::sort(at.begin(), at.end());
                // the gaps between the city's own crossings (candidates bound the city's extent)
                double lo = 1e30, hi = -1e30;
                for (const Crossing& c : crossings) if (c.river == static_cast<int>(ri)) { lo = std::min(lo, c.station); hi = std::max(hi, c.station); }
                if (lo > hi) break;
                std::vector<double> edges2{lo};
                edges2.insert(edges2.end(), at.begin(), at.end());
                edges2.push_back(hi);
                double worst = 0.0, mid = 0.0;
                for (std::size_t k = 0; k + 1 < edges2.size(); ++k)
                    if (edges2[k + 1] - edges2[k] > worst) { worst = edges2[k + 1] - edges2[k]; mid = 0.5 * (edges2[k] + edges2[k + 1]); }
                if (worst <= maxGap) break;
                int pick = -1;
                double pd = 1e30;
                for (std::size_t c = 0; c < crossings.size(); ++c) {
                    const Crossing& x = crossings[c];
                    if (x.river != static_cast<int>(ri) || x.bridge) continue;
                    if (roads[x.road].klass != RoadClass::Collector && roads[x.road].klass != RoadClass::Arterial) continue;
                    if (std::fabs(x.station - mid) < pd) { pd = std::fabs(x.station - mid); pick = static_cast<int>(c); }
                }
                if (pick < 0 || pd > worst * 0.5) break;
                for (Crossing& x : crossings) if (x.road == crossings[static_cast<std::size_t>(pick)].road) x.bridge = true;
            }
        }
        for (const Crossing& c : crossings) if (c.bridge) bridgeRoad[c.road] = 1;
        // cut the rest back to just past the riverside street's centreline (a T once planarized; the
        // pruner takes the overhang)
        const Real cutAt = riverside ? sideAt - 2.0 : quay + 2.0;
        std::vector<Polyline> kept;
        int bridges = 0, cut = 0;
        for (std::size_t i = 0; i < roads.size(); ++i) {
            if (!wetRoad[i] && !(riverside && roads[i].pts.size() >= 2)) { kept.push_back(roads[i]); continue; }
            if (bridgeRoad[i]) { kept.push_back(roads[i]); ++bridges; continue; }
            bool near = false;
            for (const Vec2& q : dense[i]) if (bank(q) < cutAt) { near = true; break; }
            if (!near) { kept.push_back(roads[i]); continue; }
            ++cut;
            Polyline cur = roads[i];
            cur.closed = false;
            cur.pts.clear();
            for (const Vec2& q : dense[i]) {
                if (bank(q) < cutAt) {
                    if (cur.pts.size() >= 2 && stations(cur.pts).back() > 20.0) kept.push_back(cur);
                    cur.pts.clear();
                } else {
                    cur.pts.push_back(q);
                }
            }
            if (cur.pts.size() >= 2 && stations(cur.pts).back() > 20.0) kept.push_back(cur);
        }
        roads.swap(kept);
        // the riverside streets: each bank of each river, where it runs through the city
        int sideRuns = 0;
        if (riverside)
            for (const River& rv : hy->rivers()) {
                for (int sgn : {-1, 1}) {
                    Polyline cur;
                    cur.klass = RoadClass::Collector;
                    cur.width = B.collectorWidth;
                    auto flush = [&] {
                        if (cur.pts.size() >= 2 && stations(cur.pts).back() > 80.0) { roads.push_back(cur); ++sideRuns; }
                        cur.pts.clear();
                    };
                    double since = 1e30;
                    for (std::size_t k = 0; k < rv.nodes.size(); ++k) {
                        const Vec2 prev = rv.nodes[k > 0 ? k - 1 : 0].p, next = rv.nodes[std::min(k + 1, rv.nodes.size() - 1)].p;
                        Vec2 t = next - prev;
                        if (t.length() < 1e-9) continue;
                        t = t / t.length();
                        const Vec2 q = rv.nodes[k].p + perp(t) * (sgn * (rv.nodes[k].width * 0.5 + sideAt));
                        bool ok = inCity(q) && bank(q) > sideAt - 3.0;   // inside the city, and not over another reach
                        for (std::size_t kk = 0; ok && kk < keepOut.size(); ++kk)
                            if (distToPolyline(q, keepOut[kk], false) < keepReach[kk] + sideHalf) ok = false;
                        if (!ok) { flush(); since = 1e30; continue; }
                        if (k > 0) since += (rv.nodes[k].p - rv.nodes[k - 1].p).length();
                        if (cur.pts.empty() || since >= 12.0) { cur.pts.push_back(q); since = 0.0; }
                    }
                    flush();
                }
            }
        std::printf("[plan] rivers: %zu; %d bridges (main streets%s), %d streets stop at the water, %d riverside street runs\n",
                    hy->rivers().size(), bridges, maxGap < 1e29 ? " + gap-fillers" : "", cut, sideRuns);
    }
    plan.streets = planarizePolylines(roads);
    joinFacingEnds(plan.streets);
    joinNearMisses(plan.streets, B.sidewalk);
    collapseShortLinks(plan.streets, B.sidewalk, shaped);   // chains too, for now only where the depth layout makes them
    pruneStubs(plan.streets, 45.0);
    {
        // thin and tiny blocks, counted over the whole map, split: the city, and the places out past it
        // Both from the street and the lot, not tuned: 2A/P is a strip's whole width, so a strip
        // narrower than a local street's pavement (carriageway + a sidewalk each side, measured
        // centreline to centreline) holds nothing; and a block whose land, once that pavement is
        // taken off, is less than three stock lots (ParcelParams: 16 x 28 m) is too small to lot.
        const ParcelParams lot;
        const Real pavement = B.localWidth + 2 * B.sidewalk;
        const Real minRadius = pavement;
        const Real minArea = std::pow(pavement + std::sqrt(3 * lot.frontWidth * lot.lotDepth), 2);
        auto inCity = [&](const Vec2& p) { return shaped ? shape.depthAt(p) > -60.0 : (p - B.center).length() < outerR + 60; };
        int removed = 0;
        const int city = simplifyThinBlocks(plan.streets, minArea, minRadius, inCity, true, nullptr);
        const int out = simplifyThinBlocks(plan.streets, minArea, minRadius, [&](const Vec2& p) { return !inCity(p); }, !(B.world.is_object() ? B.world.value("simplifyBlocks", true) : true), &removed);
        if (std::getenv("RT_PLAN_WHY"))
            std::printf("[plan] thin or tiny blocks (< %.0f m2, or 2A/P < %.0f m): %d in the city (left), %d beyond it (%d streets removed)\n",
                        minArea, minRadius, city, out, removed);
    }
    // a street the LAND cut short goes back to its junction: up a hillside it is a whisker, not a lane
    // anyone laid, and toward the sea it ended in the sand -- the land stops 2 m above the water, so a
    // street "running down to the water" stopped 50-100 m short of it, a dozen dead ends along
    // metro_v2_test's beach. The city's edge street along the shore is the waterfront.
    if (land.n)
        pruneStubsNear(plan.streets, [&](const Vec2& p) {
            // eight bearings, two reaches: a street cut on the slant ends with the cut off-axis
            for (int k = 0; k < 8; ++k)
                for (const Real r : {Real(10), Real(20)})
                    if (!landAt(p + Vec2(std::cos(k * PI / 4), std::sin(k * PI / 4)) * r, true)) return true;
            return false;
        });
    if (!keepOut.empty())
        pruneStubsNear(plan.streets, [&](const Vec2& p) {
            for (std::size_t k = 0; k < keepOut.size(); ++k)
                if (distToPolyline(p, keepOut[k], false) < keepReach[k] + 40.0) return true;
            return false;
        });
    // loops the prunes above left hanging (a corner that held an overshoot was a junction until then)
    dropHangingLoops(plan.streets);
    pruneStubs(plan.streets, 45.0);
    // WHISKERS: a street end still standing inside another street's pavement is one joinNearMisses
    // could not make a T of -- too close to a junction on that street, where a T would be fused into it
    // -- so a stub no car can turn out of. It goes back to its own last junction, and the two blocks it
    // half divided become one.
    {
        std::map<std::pair<Real, Real>, int> at;
        std::vector<int> degree(plan.streets.nodes.size(), 0);
        for (const RoadEdge& e : plan.streets.edges) { ++degree[static_cast<std::size_t>(e.a)]; ++degree[static_cast<std::size_t>(e.b)]; }
        for (std::size_t i = 0; i < plan.streets.nodes.size(); ++i)
            if (degree[i] == 1) at[{plan.streets.nodes[i].pos.x, plan.streets.nodes[i].pos.y}] = static_cast<int>(i);
        pruneStubsNear(plan.streets, [&](const Vec2& p) {
            const auto it = at.find({p.x, p.y});
            if (it == at.end()) return false;
            const int v = it->second;
            for (const RoadEdge& e : plan.streets.edges) {
                if (e.a == v || e.b == v) continue;
                const Vec2 a = plan.streets.nodes[static_cast<std::size_t>(e.a)].pos, ab = plan.streets.nodes[static_cast<std::size_t>(e.b)].pos - a;
                const Real L2 = ab.lengthSquared();
                const Real t = L2 > 1e-12 ? std::clamp(dot(p - a, ab) / L2, Real(0), Real(1)) : 0;
                if ((a + ab * t - p).length() < e.width * Real(0.5)) return true;
            }
            return false;
        });
    }
    // FOOTWAYS THAT LAND (a hill town's stairs, ADR-0326): each end on a street the plan KEPT -- the pruning above took
    // streets a stair was laid to, and it stood ending in the air (Glenn, 2026-11-05: "some of them just end in the
    // sky which isn't useful")
    if (!plan.footways.empty()) {
        auto onStreet = [&](const Vec2& p) {
            for (const RoadEdge& e : plan.streets.edges)
                if (distToSegment(p, plan.streets.nodes[static_cast<std::size_t>(e.a)].pos, plan.streets.nodes[static_cast<std::size_t>(e.b)].pos) <
                    e.width * 0.5 + 1.5)
                    return true;
            return false;
        };
        const std::size_t before = plan.footways.size();
        plan.footways.erase(std::remove_if(plan.footways.begin(), plan.footways.end(),
                                           [&](const std::vector<Vec2>& f) { return f.size() < 2 || !onStreet(f.front()) || !onStreet(f.back()); }),
                            plan.footways.end());
        if (std::getenv("RT_PLAN_WHY"))
            std::printf("[plan] footways: %zu of %zu land on a street both ends\n", plan.footways.size(), before);
    }
    // Interchanges: where the ring crosses an arterial (a spoke).
    for (const RoadEdge& e : plan.streets.edges) {
        if (e.klass != RoadClass::Arterial) continue;
        const Vec2 a = plan.streets.nodes[static_cast<std::size_t>(e.a)].pos, b = plan.streets.nodes[static_cast<std::size_t>(e.b)].pos;
        const Real ra = (a - B.center).length(), rb = (b - B.center).length();
        const Real thA = std::atan2(a.y - B.center.y, a.x - B.center.x);
        const Real rf = freewayR(thA);
        if ((ra - rf) * (rb - rf) <= 0) {
            const Real t = std::fabs(ra - rb) > 1e-9 ? (rf - ra) / (rb - ra) : 0.5;
            const Vec2 p = a + (b - a) * t;
            if (plan.ring.empty() && (plan.ringArc.empty() || distToPolyline(p, plan.ringArc, false) > 40.0)) continue;   // no ring there
            bool dup = false;
            for (const Vec2& q : plan.interchanges) if ((q - p).length() < 150.0) dup = true;
            if (!dup) plan.interchanges.push_back(p);
        }
    }
    // --- blocks: faces of the street graph, inset by each street's half-width + sidewalk ---
    std::map<std::pair<long long, long long>, Real> widthOf;
    auto q = [](const Vec2& p) { return (static_cast<long long>(std::llround(p.x * 10)) << 32) ^ static_cast<uint32_t>(std::llround(p.y * 10)); };
    for (const RoadEdge& e : plan.streets.edges) {
        const long long ka = q(plan.streets.nodes[static_cast<std::size_t>(e.a)].pos), kb = q(plan.streets.nodes[static_cast<std::size_t>(e.b)].pos);
        widthOf[{std::min(ka, kb), std::max(ka, kb)}] = e.width;
    }
    for (Poly2 rawFace : extractBlocks(plan.streets, 300.0)) {
        ensureCCW(rawFace);
        const std::size_t nr = rawFace.size();
        // Each raw edge's street width (the face walks graph edges node to node).
        std::vector<Real> rawW(nr, B.localWidth);
        for (std::size_t i = 0; i < nr; ++i) {
            const long long ka = q(rawFace[i]), kb = q(rawFace[(i + 1) % nr]);
            auto it = widthOf.find({std::min(ka, kb), std::max(ka, kb)});
            if (it != widthOf.end()) rawW[i] = it->second;
        }
        // THE BLOCK'S REAL CORNERS. A face carries every 15 m sample of its streets and the
        // slivers a junction leaves; offsetting that dense outline folded little loops into
        // every corner (rectangularity read 0.74 on a plainly rectangular block). Simplify
        // the ring first, keeping a corner wherever the STREET changes too, and carry each
        // street's width onto the simplified edge it becomes.
        std::size_t start = 0;
        for (std::size_t i = 1; i < nr; ++i) if (rawFace[i].x < rawFace[start].x) start = i;   // an extreme point is a true corner
        Poly2 open;
        std::vector<Real> openW;
        for (std::size_t k = 0; k <= nr; ++k) { open.push_back(rawFace[(start + k) % nr]); openW.push_back(rawW[(start + k) % nr]); }
        std::vector<std::size_t> keep = dpKeep(open, 1.0);
        {   // also keep every vertex where the street width changes
            std::set<std::size_t> ks(keep.begin(), keep.end());
            for (std::size_t k = 1; k < nr; ++k) if (std::fabs(openW[k] - openW[k - 1]) > 0.1) ks.insert(k);
            keep.assign(ks.begin(), ks.end());
        }
        Poly2 face;
        std::vector<Real> out;
        for (std::size_t k = 0; k + 1 < keep.size(); ++k) {
            face.push_back(open[keep[k]]);
            out.push_back(-(openW[keep[k]] * 0.5 + B.sidewalk));
        }
        if (face.size() < 3) continue;
        Real mean = 0;
        for (Real o : out) mean += -o;
        mean /= static_cast<Real>(out.size());
        Poly2 bld = offsetPolygonEdges(face, out);
        const Real fa = area(face);
        if (bld.size() < 3 || signedArea(bld) <= 0 || area(bld) >= fa || area(bld) < 0.1 * fa) bld = inset(face, mean);
        if (bld.size() < 3 || area(bld) < 150.0) continue;
        PlanBlock pb;
        pb.face = std::move(face);
        pb.buildable = std::move(bld);
        if (shaped && shape.area > 0) {
            const Real d = shape.depthAt(centroid(pb.buildable));
            pb.district = d >= shapeCore ? 0 : d >= shapeRim ? 1 : 2;
        } else {
            const Real r = (centroid(pb.buildable) - B.center).length();
            pb.district = r < B.coreRadius ? 0 : r < B.midRadius ? 1 : 2;
        }
        plan.blocks.push_back(std::move(pb));
    }
    return plan;
}

// ---- evaluate -------------------------------------------------------------------------

std::vector<PlanChain> chainsOf(const RoadGraph& g) {
    std::vector<std::vector<std::pair<int, int>>> adj(g.nodes.size());
    for (std::size_t e = 0; e < g.edges.size(); ++e) {
        adj[static_cast<std::size_t>(g.edges[e].a)].push_back({static_cast<int>(e), g.edges[e].b});
        adj[static_cast<std::size_t>(g.edges[e].b)].push_back({static_cast<int>(e), g.edges[e].a});
    }
    auto sameRoad = [&](int e1, int e2) {
        return g.edges[static_cast<std::size_t>(e1)].klass == g.edges[static_cast<std::size_t>(e2)].klass &&
               std::fabs(g.edges[static_cast<std::size_t>(e1)].width - g.edges[static_cast<std::size_t>(e2)].width) < 0.01;
    };
    auto through = [&](int n, int viaEdge, int& nextEdge) {
        const auto& at = adj[static_cast<std::size_t>(n)];
        if (at.size() != 2) return false;
        const int other = at[0].first == viaEdge ? at[1].first : at[0].first;
        if (!sameRoad(viaEdge, other)) return false;
        nextEdge = other;
        return true;
    };
    std::vector<bool> used(g.edges.size(), false);
    std::vector<PlanChain> out;
    auto walk = [&](int startEdge, int startNode) {
        PlanChain c;
        c.klass = g.edges[static_cast<std::size_t>(startEdge)].klass;
        c.width = g.edges[static_cast<std::size_t>(startEdge)].width;
        int e = startEdge, n = startNode;
        c.pts.push_back(g.nodes[static_cast<std::size_t>(n)].pos);
        c.nodes.push_back(n);
        while (true) {
            used[static_cast<std::size_t>(e)] = true;
            const int far = g.edges[static_cast<std::size_t>(e)].a == n ? g.edges[static_cast<std::size_t>(e)].b
                                                                       : g.edges[static_cast<std::size_t>(e)].a;
            c.pts.push_back(g.nodes[static_cast<std::size_t>(far)].pos);
            c.nodes.push_back(far);
            int next = -1;
            if (!through(far, e, next) || used[static_cast<std::size_t>(next)]) break;
            e = next;
            n = far;
        }
        if (c.pts.size() >= 2) out.push_back(std::move(c));
    };
    for (std::size_t n = 0; n < g.nodes.size(); ++n) {
        if (adj[n].size() == 2) continue;   // junctions and dead ends start a chain
        for (const auto& [e, other] : adj[n]) { (void)other; if (!used[static_cast<std::size_t>(e)]) walk(e, static_cast<int>(n)); }
    }
    for (std::size_t n = 0; n < g.nodes.size(); ++n)   // what is left is a closed loop
        for (const auto& [e, other] : adj[n]) { (void)other; if (!used[static_cast<std::size_t>(e)]) walk(e, static_cast<int>(n)); }
    return out;
}

PlanScore evaluatePlan(CityPlan& plan) {
    const Brief& B = plan.brief;
    PlanScore s;
    // Freeway geometry for right-of-way tests.
    std::vector<std::vector<Vec2>> fwLines;
    for (const RoadEdge& e : plan.freeway.edges)
        fwLines.push_back({plan.freeway.nodes[static_cast<std::size_t>(e.a)].pos, plan.freeway.nodes[static_cast<std::size_t>(e.b)].pos});
    const Real rowHalf = B.freewayWidth * 0.5 + 25.0;
    Real gridAll = 0, gridRect = 0;
    Real rectArea = 0, allArea = 0, coreRect = 0, coreAll = 0;
    int lotsInLotBlocks = 0;
    for (PlanBlock& b : plan.blocks) {
        b.area = area(b.buildable);
        const OBB2 ob = orientedBoundingBox(b.buildable);
        const Real obbArea = 4 * ob.half[0] * ob.half[1];
        b.rectangularity = obbArea > 0 ? b.area / obbArea : 0;
        b.narrow = 2 * std::min(ob.half[0], ob.half[1]);
        b.edges = static_cast<int>(dpKeep(b.buildable, 1.5).size());
        // On the freeway: any buildable vertex (or the centroid) inside its right-of-way.
        bool onFreeway = false;
        const Vec2 c = centroid(b.buildable);
        for (const auto& L : fwLines) {
            if (distToPolyline(c, L, false) < rowHalf) { onFreeway = true; break; }
            for (const Vec2& v : b.buildable) if (distToPolyline(v, L, false) < rowHalf * 0.6) { onFreeway = true; break; }
            if (onFreeway) break;
        }
        // A dry-run of the engine's parcel walk at the district grain (the lot pass's).
        ParcelParams pp;
        if (b.district == 0) { pp.frontWidth = 45; pp.lotDepth = 50; pp.targetArea = 2400; }
        else if (b.district == 1) { pp.frontWidth = 22; pp.lotDepth = 36; pp.targetArea = 700; }
        else { pp.frontWidth = 18; pp.lotDepth = 27; pp.targetArea = 400; }
        pp.seed = static_cast<uint32_t>(std::llround(c.x * 3.1 + c.y * 7.7)) ^ B.seed;
        int lots = 0;
        for (const Lot& L : subdivideBlock(b.buildable, pp, b.district))
            if (!L.court && area(L.footprint) >= pp.minArea) ++lots;
        b.lots = lots;
        if (onFreeway) b.use = BlockUse::RightOfWay;
        else if (b.area < 700.0 || b.narrow < 16.0) b.use = BlockUse::Park;
        else if (lots <= 2) b.use = BlockUse::Landmark;
        else b.use = BlockUse::Lots;
        b.predictedBuildings = b.use == BlockUse::Lots ? static_cast<int>(std::lround(lots * 0.9))
                               : b.use == BlockUse::Landmark ? 1 : 0;
        ++s.blocks;
        switch (b.use) {
            case BlockUse::Lots: ++s.lotBlocks; lotsInLotBlocks += lots; break;
            case BlockUse::Landmark: ++s.landmarkBlocks; break;
            case BlockUse::Park: ++s.parkBlocks; break;
            case BlockUse::RightOfWay: ++s.rowBlocks; break;
        }
        s.predictedBuildings += b.predictedBuildings;
        s.lots += b.use == BlockUse::Lots ? lots : 0;
        if (b.use != BlockUse::RightOfWay) {
            allArea += b.area;
            if (b.rectangularity >= 0.85) rectArea += b.area;
            if (b.district <= 1) { coreAll += b.area; if (b.rectangularity >= 0.85) coreRect += b.area; }
            if (b.district == 0) { gridAll += b.area; if (b.rectangularity >= 0.85) gridRect += b.area; }
        }
    }
    s.rectilinearShare = allArea > 0 ? rectArea / allArea : 0;
    s.coreRectilinearShare = coreAll > 0 ? coreRect / coreAll : 0;
    s.gridRectilinearShare = gridAll > 0 ? gridRect / gridAll : 0;
    s.meanLotsPerLotBlock = s.lotBlocks ? static_cast<Real>(lotsInLotBlocks) / s.lotBlocks : 0;
    s.streetKm = polylineLength(plan.streets) / 1000.0;
    s.freewayKm = polylineLength(plan.freeway) / 1000.0;
    // Street connectivity (undirected components that carry an edge).
    {
        std::vector<int> parent(plan.streets.nodes.size());
        for (std::size_t i = 0; i < parent.size(); ++i) parent[i] = static_cast<int>(i);
        std::function<int(int)> find = [&](int a) { while (parent[a] != a) a = parent[a] = parent[parent[a]]; return a; };
        for (const RoadEdge& e : plan.streets.edges) parent[find(e.a)] = find(e.b);
        std::set<int> roots;
        for (const RoadEdge& e : plan.streets.edges) roots.insert(find(e.a));
        s.streetComponents = static_cast<int>(roots.size());
    }
    // CORRIDORS THAT OVERLAP: two ROADS planned so close that one is paved over the other
    // (what the lanes builder reports as a lane that does not own its footprint).
    //
    // The measure is a RUN, not a point. Two roads that CROSS are inside each other's
    // corridor for a few metres and that is a junction (or, over the freeway, a bridge);
    // two roads drawn along the same line are inside it for their whole length, and that is
    // the fault. Chain to chain, because consecutive edges of one curve are always within a
    // lane of each other, and away from any junction the two roads share.
    {
        struct Road { std::vector<Vec2> pts; std::set<int> nodes; Real half; Vec2 lo, hi; RoadClass klass; };
        std::vector<Road> roads;
        auto addChains = [&](const RoadGraph& g, Real sidewalk, int nodeBase) {
            for (const PlanChain& c : chainsOf(g)) {
                Road r;
                r.pts = c.pts;
                for (int n : c.nodes) r.nodes.insert(nodeBase + n);
                r.half = c.width / 2 + sidewalk;
                r.klass = c.klass;
                r.lo = r.hi = c.pts.front();
                for (const Vec2& p : c.pts) {
                    r.lo = Vec2(std::min(r.lo.x, p.x), std::min(r.lo.y, p.y));
                    r.hi = Vec2(std::max(r.hi.x, p.x), std::max(r.hi.y, p.y));
                }
                roads.push_back(std::move(r));
            }
        };
        addChains(plan.streets, plan.brief.sidewalk, 0);
        addChains(plan.freeway, 0, static_cast<int>(plan.streets.nodes.size()));
        constexpr Real kStep = 5;        // sample along the road
        constexpr Real kRun = 25;        // a run this long is two roads sharing a line
        for (std::size_t i = 0; i < roads.size(); ++i)
            for (std::size_t j = i + 1; j < roads.size(); ++j) {
                const Road& A = roads[i];
                const Road& B = roads[j];
                const Real want = A.half + B.half;
                if (A.lo.x - want > B.hi.x || B.lo.x - want > A.hi.x) continue;   // boxes apart
                if (A.lo.y - want > B.hi.y || B.lo.y - want > A.hi.y) continue;
                std::vector<Vec2> shared;
                for (int n : A.nodes)
                    if (B.nodes.count(n)) {
                        const bool street = n < static_cast<int>(plan.streets.nodes.size());
                        const RoadGraph& g = street ? plan.streets : plan.freeway;
                        const int idx = street ? n : n - static_cast<int>(plan.streets.nodes.size());
                        shared.push_back(g.nodes[static_cast<std::size_t>(idx)].pos);
                    }
                const Real junctionReach = want * 2;
                Real run = 0, best = 0, worst = 0;
                for (std::size_t p = 0; p + 1 < A.pts.size(); ++p) {
                    const Vec2 a = A.pts[p], b = A.pts[p + 1];
                    const Real L = (b - a).length();
                    const int steps = std::max(1, static_cast<int>(L / kStep));
                    const Vec2 mine = L > 1e-6 ? (b - a) * (1 / L) : Vec2(1, 0);
                    for (int k = 0; k <= steps; ++k) {
                        const Vec2 q = a + (b - a) * (static_cast<Real>(k) / steps);
                        bool atJunction = false;
                        for (const Vec2& sn : shared) atJunction |= (q - sn).length() < junctionReach;
                        Vec2 theirs(1, 0);
                        bool pastEnd = false;
                        Real d = atJunction ? want : distToPolylineDir(q, B.pts, &theirs, &pastEnd);
                        if (!atJunction && (pastEnd || !sharesLine(mine, theirs))) d = want;   // a continuation, or a crossing
                        if (d < want - 0.5) {
                            run += L / steps;
                            worst = std::max(worst, want - d);
                            best = std::max(best, run);
                        } else {
                            run = 0;
                        }
                    }
                }
                if (best >= kRun) {
                    ++s.corridorOverlaps;
                    s.worstOverlap = std::max(s.worstOverlap, worst);
                    if (const char* why = std::getenv("RT_PLAN_WHY"); why && std::string(why) == "2" && worst > 30) {
                        std::printf("[plan] WORST PAIR A:");
                        for (const Vec2& q : A.pts) std::printf(" (%.1f,%.1f)", static_cast<double>(q.x), static_cast<double>(q.y));
                        std::printf("\n[plan]            B:");
                        for (const Vec2& q : B.pts) std::printf(" (%.1f,%.1f)", static_cast<double>(q.x), static_cast<double>(q.y));
                        std::printf("\n");
                    }
                    if (std::getenv("RT_PLAN_WHY")) {
                        const Vec2 at = A.pts[A.pts.size() / 2];
                        std::printf("[plan] overlap %-9s x %-9s %5.1f m deep for %4.0f m near (%.0f, %.0f) r=%.0f "
                                    "| A (%.0f,%.0f)->(%.0f,%.0f) %zu pts, B (%.0f,%.0f)->(%.0f,%.0f) %zu pts, shared %zu\n",
                                    planClassName(A.klass), planClassName(B.klass), static_cast<double>(worst),
                                    static_cast<double>(best), static_cast<double>(at.x), static_cast<double>(at.y),
                                    static_cast<double>((at - plan.brief.center).length()),
                                    static_cast<double>(A.pts.front().x), static_cast<double>(A.pts.front().y),
                                    static_cast<double>(A.pts.back().x), static_cast<double>(A.pts.back().y), A.pts.size(),
                                    static_cast<double>(B.pts.front().x), static_cast<double>(B.pts.front().y),
                                    static_cast<double>(B.pts.back().x), static_cast<double>(B.pts.back().y), B.pts.size(),
                                    shared.size());
                    }
                }
            }
    }
    // MERGED STREETS (see PlanScore). Junctions: how many streets meet, and the narrowest angle between two
    // leaving it. Overlap: every 2 m along each road (chain), the nearest OTHER road; inside its roadway (the two
    // half widths, no sidewalks) counts, unless within twice that of a node the two share -- that is their
    // junction, or a crossing (the graph is planar). A street that stops a few metres short of another, or runs
    // into its side without a node, is counted: the builder paves the two into one blob.
    {
        const RoadGraph& g = plan.streets;
        std::vector<std::vector<Vec2>> leaving(g.nodes.size());
        for (const RoadEdge& e : g.edges) {
            const Vec2 d = g.nodes[static_cast<std::size_t>(e.b)].pos - g.nodes[static_cast<std::size_t>(e.a)].pos;
            if (d.length() < 1e-9) continue;
            leaving[static_cast<std::size_t>(e.a)].push_back(d * (1 / d.length()));
            leaving[static_cast<std::size_t>(e.b)].push_back(d * (-1 / d.length()));
        }
        const Real tightCos = std::cos(15.0 * PI / 180.0);
        std::vector<std::pair<int, Vec2>> crowded;
        for (std::size_t n = 0; n < leaving.size(); ++n) {
            const auto& L = leaving[n];
            s.worstJunction = std::max(s.worstJunction, static_cast<int>(L.size()));
            if (L.size() >= 5) { ++s.crowdedJunctions; crowded.push_back({static_cast<int>(L.size()), g.nodes[n].pos}); }
            for (std::size_t i = 0; i < L.size(); ++i)
                for (std::size_t j = i + 1; j < L.size(); ++j)
                    if (dot(L[i], L[j]) > tightCos) ++s.tightTurns;
        }
        const std::vector<PlanChain> chains = chainsOf(g);
        // segments on a 40 m hash
        constexpr Real kCell = 40;
        std::unordered_map<long long, std::vector<std::pair<int, int>>> cells;   // -> (chain, segment)
        auto key = [](long long i, long long j) { return (i << 32) ^ (j & 0xffffffffLL); };
        Real maxHalf = 0;
        for (const PlanChain& c : chains) maxHalf = std::max(maxHalf, c.width / 2);
        for (int ci = 0; ci < static_cast<int>(chains.size()); ++ci) {
            const auto& P = chains[static_cast<std::size_t>(ci)].pts;
            for (int k = 0; k + 1 < static_cast<int>(P.size()); ++k) {
                const Vec2 a = P[static_cast<std::size_t>(k)], b = P[static_cast<std::size_t>(k) + 1];
                const long long x0 = static_cast<long long>(std::floor(std::min(a.x, b.x) / kCell)), x1 = static_cast<long long>(std::floor(std::max(a.x, b.x) / kCell));
                const long long y0 = static_cast<long long>(std::floor(std::min(a.y, b.y) / kCell)), y1 = static_cast<long long>(std::floor(std::max(a.y, b.y) / kCell));
                for (long long x = x0; x <= x1; ++x)
                    for (long long y = y0; y <= y1; ++y) cells[key(x, y)].push_back({ci, k});
            }
        }
        std::vector<std::set<int>> nodesOf(chains.size());
        for (std::size_t ci = 0; ci < chains.size(); ++ci) nodesOf[ci].insert(chains[ci].nodes.begin(), chains[ci].nodes.end());
        struct Spot { Real m; Vec2 at; };
        std::vector<Spot> spots;   // overlap, clustered 100 m
        constexpr Real kStep = 2;
        const int reach = static_cast<int>(std::ceil(2 * maxHalf / kCell)) + 1;
        for (int ci = 0; ci < static_cast<int>(chains.size()); ++ci) {
            const PlanChain& A = chains[static_cast<std::size_t>(ci)];
            for (std::size_t k = 0; k + 1 < A.pts.size(); ++k) {
                const Vec2 a = A.pts[k], b = A.pts[k + 1];
                const Real L = (b - a).length();
                const int steps = std::max(1, static_cast<int>(L / kStep));
                for (int t = 0; t < steps; ++t) {
                    const Vec2 q = a + (b - a) * ((t + 0.5) / steps);
                    const long long cx = static_cast<long long>(std::floor(q.x / kCell)), cy = static_cast<long long>(std::floor(q.y / kCell));
                    bool hit = false;
                    for (long long x = cx - reach; x <= cx + reach && !hit; ++x)
                        for (long long y = cy - reach; y <= cy + reach && !hit; ++y) {
                            const auto it = cells.find(key(x, y));
                            if (it == cells.end()) continue;
                            for (const auto& [cj, sk] : it->second) {
                                if (cj == ci) continue;
                                const PlanChain& B = chains[static_cast<std::size_t>(cj)];
                                const Real lim = (A.width + B.width) / 2;
                                if (distToSegment(q, B.pts[static_cast<std::size_t>(sk)], B.pts[static_cast<std::size_t>(sk) + 1]) >= lim) continue;
                                bool atJunction = false;
                                for (int n : A.nodes)
                                    if (nodesOf[static_cast<std::size_t>(cj)].count(n) && (g.nodes[static_cast<std::size_t>(n)].pos - q).length() < 2 * lim) { atJunction = true; break; }
                                if (atJunction) continue;
                                hit = true;
                                break;
                            }
                        }
                    if (!hit) continue;
                    const Real m = L / steps;
                    s.pavedOverlapM += m;
                    bool merged = false;
                    for (Spot& sp : spots) if ((sp.at - q).length() < 100) { sp.m += m; merged = true; break; }
                    if (!merged) spots.push_back({m, q});
                }
            }
        }
        std::sort(spots.begin(), spots.end(), [](const Spot& x, const Spot& y) { return x.m > y.m; });
        std::sort(crowded.begin(), crowded.end(), [](const auto& x, const auto& y) { return x.first > y.first; });
        for (const Spot& sp : spots) if (s.messAt.size() < 3 && sp.m >= 20) s.messAt.push_back(sp.at);
        for (const auto& c : crowded) if (s.messAt.size() < 5) s.messAt.push_back(c.second);
        if (s.pavedOverlapM >= 100 || s.worstJunction >= 6 || s.tightTurns > 0) {
            std::string n = std::to_string(static_cast<int>(std::round(s.pavedOverlapM))) + " m of street paved into another, worst junction " +
                            std::to_string(s.worstJunction) + " streets (" + std::to_string(s.crowdedJunctions) + " of 5+), " +
                            std::to_string(s.tightTurns) + " under 15 deg; look at";
            for (const Vec2& at : s.messAt) n += " (" + std::to_string(static_cast<int>(std::round(at.x))) + ", " + std::to_string(static_cast<int>(std::round(at.y))) + ")";
            s.notes.push_back(n);
        }
    }
    if (s.corridorOverlaps)
        s.notes.push_back(std::to_string(s.corridorOverlaps) + " road pairs overlap (worst " +
                          std::to_string(static_cast<int>(std::round(s.worstOverlap))) + " m into each other)");
    // The route-choice test: commutes from the outskirts and midtown into the core, on the
    // engine's own router (with its street-junction delay), streets + freeway + interchanges.
    {
        RoadGraph all = plan.streets;
        const int off = static_cast<int>(all.nodes.size());
        for (const RoadNode& n : plan.freeway.nodes) all.nodes.push_back(n);
        for (RoadEdge e : plan.freeway.edges) { e.a += off; e.b += off; e.layer = 1; all.edges.push_back(e); }
        auto nearest = [&](const Vec2& p, int from, int to, bool arterialOnly) {
            int best = -1; Real bd = 1e30;
            for (int i = from; i < to; ++i) {
                const Real d = (all.nodes[static_cast<std::size_t>(i)].pos - p).length();
                if (d < bd) { bd = d; best = i; }
            }
            (void)arterialOnly;
            return best;
        };
        for (const Vec2& p : plan.interchanges) {
            const int fn = nearest(p, off, static_cast<int>(all.nodes.size()), false);
            const int sn = nearest(p, 0, off, true);
            if (fn >= 0 && sn >= 0) {
                RoadEdge r{fn, sn, 8.0, RoadClass::Ramp};
                all.edges.push_back(r);
            }
        }
        // THE QUICKEST WAY over the plan's own graph (PlanGraphRouter): does it use the freeway
        const PlanGraphRouter router(all);
        const int N = static_cast<int>(all.nodes.size());
        auto nearestNode = [&](const Vec2& p) { return router.nearestNode(p); };
        auto quickest = [&](int from, int to, bool& viaFreeway) { return !router.quickest(from, to, &viaFreeway).empty(); };
        std::vector<int> homes, jobs;
        for (std::size_t i = 0; i < plan.blocks.size(); ++i) {
            const PlanBlock& b = plan.blocks[i];
            if (b.use == BlockUse::RightOfWay || b.use == BlockUse::Park) continue;
            if (b.district == 0) jobs.push_back(static_cast<int>(i));
            else homes.push_back(static_cast<int>(i));
        }
        int via = 0, routed = 0;
        if (!homes.empty() && !jobs.empty() && N > 1) {
            for (int k = 0; k < 300; ++k) {
                const uint32_t h = hash3(k, 91, B.seed);
                const PlanBlock& hb = plan.blocks[static_cast<std::size_t>(homes[h % homes.size()])];
                const PlanBlock& jb = plan.blocks[static_cast<std::size_t>(jobs[(h >> 12) % jobs.size()])];
                const int hn = nearestNode(centroid(hb.buildable)), jn = nearestNode(centroid(jb.buildable));
                if (hn < 0 || jn < 0 || hn == jn) continue;
                bool fw = false;
                if (!quickest(hn, jn, fw)) continue;
                ++routed;
                via += fw ? 1 : 0;
            }
        }
        s.commutesSampled = routed;
        s.freewayCommuteShare = routed ? static_cast<Real>(via) / routed : 0;
    }
    if (s.streetComponents != 1) s.notes.push_back("the street network is in " + std::to_string(s.streetComponents) + " pieces");
    if (s.coreRectilinearShare < 0.6) s.notes.push_back("the core and midtown are less than 60% rectilinear by area");
    return s;
}

// ---- the quickest way over a plan's graph ------------------------------------------------------------------------------
PlanGraphRouter::PlanGraphRouter(const RoadGraph& g) : g_(g), at_(g.nodes.size()) {
    const int N = static_cast<int>(g.nodes.size());
    for (int e = 0; e < static_cast<int>(g.edges.size()); ++e) {
        const RoadEdge& E = g.edges[static_cast<std::size_t>(e)];
        if (E.a < 0 || E.b < 0 || E.a >= N || E.b >= N) continue;
        at_[static_cast<std::size_t>(E.a)].push_back(e);
        at_[static_cast<std::size_t>(E.b)].push_back(e);
    }
}

int PlanGraphRouter::nearestNode(const Vec2& p) const {
    int best = -1;
    Real bd = 1e30;
    for (std::size_t i = 0; i < at_.size(); ++i) {
        if (at_[i].empty()) continue;
        const Real d = (g_.nodes[i].pos - p).length();
        if (d < bd) {
            bd = d;
            best = static_cast<int>(i);
        }
    }
    return best;
}

std::vector<int> PlanGraphRouter::quickest(int from, int to, bool* viaFreeway) const {
    const int N = static_cast<int>(at_.size());
    if (from < 0 || to < 0 || from >= N || to >= N) return {};
    std::vector<Real> cost(static_cast<std::size_t>(N), 1e30);
    std::vector<int> byEdge(static_cast<std::size_t>(N), -1);
    using Item = std::pair<Real, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    cost[static_cast<std::size_t>(from)] = 0;
    open.push({0, from});
    while (!open.empty()) {
        const Item it = open.top();
        open.pop();
        const int u = it.second;
        if (it.first > cost[static_cast<std::size_t>(u)]) continue;
        if (u == to) break;
        for (int e : at_[static_cast<std::size_t>(u)]) {
            const RoadEdge& E = g_.edges[static_cast<std::size_t>(e)];
            const int v = E.a == u ? E.b : E.a;
            const Real len = (g_.nodes[static_cast<std::size_t>(v)].pos - g_.nodes[static_cast<std::size_t>(u)].pos).length();
            // (a street edge into a street junction waits there; a freeway or a ramp does not)
            const bool street = E.klass != RoadClass::Freeway && E.klass != RoadClass::Ramp;
            const Real wait = street && v != to && at_[static_cast<std::size_t>(v)].size() >= 3 ? 6.0 : 0.0;
            const Real c = it.first + len / classSpeed(E.klass) + wait;
            if (c < cost[static_cast<std::size_t>(v)]) {
                cost[static_cast<std::size_t>(v)] = c;
                byEdge[static_cast<std::size_t>(v)] = e;
                open.push({c, v});
            }
        }
    }
    if (cost[static_cast<std::size_t>(to)] >= 1e29) return {};
    std::vector<int> nodes{to};
    bool fw = false;
    for (int v = to; v != from && byEdge[static_cast<std::size_t>(v)] >= 0;) {
        const RoadEdge& E = g_.edges[static_cast<std::size_t>(byEdge[static_cast<std::size_t>(v)])];
        fw = fw || E.klass == RoadClass::Freeway;
        v = E.a == v ? E.b : E.a;
        nodes.push_back(v);
    }
    std::reverse(nodes.begin(), nodes.end());
    if (viaFreeway) *viaFreeway = fw;
    return nodes;
}

std::vector<Vec2> PlanGraphRouter::quickestLine(const Vec2& from, const Vec2& to) const {
    const std::vector<int> nodes = quickest(nearestNode(from), nearestNode(to));
    std::vector<Vec2> out{from};
    for (int n : nodes) out.push_back(g_.nodes[static_cast<std::size_t>(n)].pos);
    out.push_back(to);
    return out;
}

// ---- output --------------------------------------------------------------------------------
nlohmann::json planToJson(const CityPlan& plan, const PlanScore& s) {
    nlohmann::json j;
    j["brief"] = briefToJson(plan.brief);
    auto graphJson = [](const RoadGraph& g) {
        nlohmann::json nodes = nlohmann::json::array(), edges = nlohmann::json::array();
        for (const RoadNode& n : g.nodes) nodes.push_back({n.pos.x, n.pos.y});
        for (const RoadEdge& e : g.edges) {
            const char* k = e.klass == RoadClass::Freeway ? "freeway" : e.klass == RoadClass::Arterial ? "arterial"
                          : e.klass == RoadClass::Collector ? "collector" : e.klass == RoadClass::Ramp ? "ramp" : "local";
            edges.push_back({{"a", e.a}, {"b", e.b}, {"class", k}, {"width", e.width}});
        }
        return nlohmann::json{{"nodes", nodes}, {"edges", edges}};
    };
    j["streets"] = graphJson(plan.streets);
    j["freeway"] = graphJson(plan.freeway);
    nlohmann::json ic = nlohmann::json::array();
    for (const Vec2& p : plan.interchanges) ic.push_back({p.x, p.y});
    j["interchanges"] = ic;
    nlohmann::json blocks = nlohmann::json::array();
    for (const PlanBlock& b : plan.blocks) {
        nlohmann::json poly = nlohmann::json::array();
        for (const Vec2& v : b.buildable) poly.push_back({std::round(v.x * 10) / 10, std::round(v.y * 10) / 10});
        blocks.push_back({{"polygon", poly}, {"district", b.district == 0 ? "core" : b.district == 1 ? "midtown" : "outskirts"},
                          {"use", blockUseName(b.use)}, {"area", std::round(b.area)}, {"rectangularity", std::round(b.rectangularity * 100) / 100},
                          {"narrow", std::round(b.narrow * 10) / 10}, {"lots", b.lots}, {"buildings", b.predictedBuildings}});
    }
    j["blocks"] = blocks;
    j["score"] = {{"blocks", s.blocks}, {"lotBlocks", s.lotBlocks}, {"landmarkBlocks", s.landmarkBlocks}, {"parkBlocks", s.parkBlocks},
                  {"rightOfWayBlocks", s.rowBlocks}, {"predictedBuildings", s.predictedBuildings}, {"lots", s.lots},
                  {"rectilinearShare", s.rectilinearShare}, {"coreRectilinearShare", s.coreRectilinearShare}, {"gridRectilinearShare", s.gridRectilinearShare},
                  {"meanLotsPerLotBlock", s.meanLotsPerLotBlock}, {"streetComponents", s.streetComponents},
                  {"commutesSampled", s.commutesSampled}, {"freewayCommuteShare", s.freewayCommuteShare},
                  {"streetKm", s.streetKm}, {"freewayKm", s.freewayKm},
                  {"corridorOverlaps", s.corridorOverlaps}, {"worstOverlap", s.worstOverlap},
                  {"worstJunction", s.worstJunction}, {"crowdedJunctions", s.crowdedJunctions}, {"tightTurns", s.tightTurns},
                  {"pavedOverlapM", std::round(s.pavedOverlapM)}, {"notes", s.notes}};
    return j;
}

std::string planToSvg(const CityPlan& plan, const PlanScore& s) {
    const Brief& B = plan.brief;
    const Real half = B.size * 0.5;
    const Real panel = B.size * 0.36;
    std::ostringstream o;
    o.setf(std::ios::fixed); o.precision(1);
    const Real x0 = B.center.x - half, y0 = B.center.y - half;
    o << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='" << x0 << " " << y0 << " " << (B.size + panel) << " " << B.size
      << "' width='" << (B.size + panel) * 0.5 << "' height='" << B.size * 0.5 << "' font-family='Helvetica, Arial, sans-serif'>\n";
    o << "<rect x='" << x0 << "' y='" << y0 << "' width='" << B.size + panel << "' height='" << B.size << "' fill='#f4f1ea'/>\n";
    auto poly = [&](const Poly2& p, const char* fill, const char* stroke, Real sw) {
        o << "<polygon points='";
        for (const Vec2& v : p) o << v.x << "," << v.y << " ";
        o << "' fill='" << fill << "' stroke='" << stroke << "' stroke-width='" << sw << "'/>\n";
    };
    for (const PlanBlock& b : plan.blocks) {
        const char* fill = "#e3dcc0";
        if (b.use == BlockUse::RightOfWay) fill = "#e2e2e2";
        else if (b.use == BlockUse::Park) fill = "#b9d4a2";
        else if (b.use == BlockUse::Landmark) fill = "#b0896a";
        else fill = b.district == 0 ? "#c9b79c" : b.district == 1 ? "#d8c9a8" : "#e6dfc4";
        poly(b.buildable, fill, "#8a7d6b", 1.2);
    }
    auto roadsSvg = [&](const RoadGraph& g, bool fwy) {
        for (const RoadEdge& e : g.edges) {
            const Vec2 a = g.nodes[static_cast<std::size_t>(e.a)].pos, b = g.nodes[static_cast<std::size_t>(e.b)].pos;
            const char* col = fwy ? "#262626" : e.klass == RoadClass::Arterial ? "#6a6a6a" : e.klass == RoadClass::Collector ? "#858585" : "#a3a3a3";
            o << "<line x1='" << a.x << "' y1='" << a.y << "' x2='" << b.x << "' y2='" << b.y << "' stroke='" << col
              << "' stroke-width='" << e.width << "' stroke-linecap='round'/>\n";
        }
    };
    roadsSvg(plan.streets, false);
    roadsSvg(plan.freeway, true);
    for (const Vec2& p : plan.interchanges)
        o << "<circle cx='" << p.x << "' cy='" << p.y << "' r='30' fill='none' stroke='#e07a1f' stroke-width='8'/>\n";
    // The scorecard.
    const Real tx = B.center.x + half + 40, ty = y0 + 90;
    const Real fs = B.size / 60.0;
    int line = 0;
    auto text = [&](const std::string& t, bool bold = false) {
        o << "<text x='" << tx << "' y='" << ty + line * fs * 1.5 << "' font-size='" << (bold ? fs * 1.3 : fs)
          << "'" << (bold ? " font-weight='bold'" : "") << ">" << t << "</text>\n";
        ++line;
    };
    char buf[256];
    text(B.name, true);
    std::snprintf(buf, sizeof buf, "%.1f x %.1f km, grid %.0f deg, core %.0fx%.0f m", B.size / 1000, B.size / 1000, B.gridAngleDeg, B.coreBlockU, B.coreBlockV); text(buf);
    ++line;
    std::snprintf(buf, sizeof buf, "blocks %d: lots %d, landmark %d, park %d, freeway %d", s.blocks, s.lotBlocks, s.landmarkBlocks, s.parkBlocks, s.rowBlocks); text(buf);
    std::snprintf(buf, sizeof buf, "predicted buildings %d (%d lots, %.1f per block)", s.predictedBuildings, s.lots, s.meanLotsPerLotBlock); text(buf);
    std::snprintf(buf, sizeof buf, "rectilinear: %.0f%% of block area (core+midtown %.0f%%)", 100 * s.rectilinearShare, 100 * s.coreRectilinearShare); text(buf);
    std::snprintf(buf, sizeof buf, "streets %.1f km, freeway %.1f km, %zu interchanges", s.streetKm, s.freewayKm, plan.interchanges.size()); text(buf);
    std::snprintf(buf, sizeof buf, "freeway share of commutes: %.0f%% (%d sampled)", 100 * s.freewayCommuteShare, s.commutesSampled); text(buf);
    std::snprintf(buf, sizeof buf, "core grid %.0f%% rectangles; roads that share a line: %d",
                  100 * static_cast<double>(s.gridRectilinearShare), s.corridorOverlaps); text(buf);
    std::snprintf(buf, sizeof buf, "street network: %d piece%s", s.streetComponents, s.streetComponents == 1 ? "" : "s"); text(buf);
    std::snprintf(buf, sizeof buf, "streets meet: %.0f m paved into another, worst junction %d, %d under 15 deg",
                  static_cast<double>(s.pavedOverlapM), s.worstJunction, s.tightTurns); text(buf);
    for (const std::string& n : s.notes) text("! " + n);
    ++line;
    struct Key { const char* fill; const char* label; };
    for (const Key& k : {Key{"#c9b79c", "core lots"}, Key{"#d8c9a8", "midtown lots"}, Key{"#e6dfc4", "outskirts lots"},
                         Key{"#b0896a", "landmark (one building + plaza)"}, Key{"#b9d4a2", "park"}, Key{"#e2e2e2", "freeway right-of-way"}}) {
        o << "<rect x='" << tx << "' y='" << ty + line * fs * 1.5 - fs << "' width='" << fs * 1.4 << "' height='" << fs * 1.1
          << "' fill='" << k.fill << "' stroke='#8a7d6b'/>\n";
        o << "<text x='" << tx + fs * 2 << "' y='" << ty + line * fs * 1.5 << "' font-size='" << fs << "'>" << k.label << "</text>\n";
        ++line;
    }
    o << "</svg>\n";
    return o.str();
}

}  // namespace plan
}  // namespace engine
