#include "engine/procgen/lanelab/road_twin.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace engine {
namespace lanelab {

namespace {

struct Line { std::vector<Vec2> pts; std::vector<double> z, s; RoadClass k; double w = 8; bool deck = false; double lotsFrom = -1, lotsTo = -1; };

RoadClass classOf(const EdgeSpec& e) {
    if (e.isRamp() || e.cls == "ramp") return RoadClass::Ramp;
    if (e.cls == "freeway") return RoadClass::Freeway;
    if (e.cls == "arterial") return RoadClass::Arterial;
    if (e.cls == "collector") return RoadClass::Collector;
    if (e.cls == "alley") return RoadClass::Alley;
    return RoadClass::Local;
}

// Segment p+t(q-p) against a+u(b-a): true with t,u when the lines are not parallel.
bool lineParams(const Vec2& p, const Vec2& q, const Vec2& a, const Vec2& b, double& t, double& u) {
    const Vec2 r = q - p, s = b - a; const double den = r.x * s.y - r.y * s.x;
    if (std::fabs(den) < 1e-12) return false;
    const Vec2 ap = a - p;
    t = (ap.x * s.y - ap.y * s.x) / den; u = (ap.x * r.y - ap.y * r.x) / den; return true;
}

// Parameter along a-b of the point nearest p, and the distance to it.
double nearestParam(const Vec2& p, const Vec2& a, const Vec2& b, double& dist) {
    const Vec2 d = b - a; const double L2 = d.x * d.x + d.y * d.y;
    double u = L2 > 0 ? ((p.x - a.x) * d.x + (p.y - a.y) * d.y) / L2 : 0.0; u = std::max(0.0, std::min(1.0, u));
    const Vec2 c(a.x + d.x * u, a.y + d.y * u); dist = std::hypot(p.x - c.x, p.y - c.y); return u;
}

// Douglas-Peucker on a polyline, returning the indices kept (endpoints always), then
// splitting any run longer than `maxSpan` metres (station-based) so long curves still sample.
std::vector<size_t> simplifyIndices(const std::vector<Vec2>& pts, double tol, double maxSpan, const std::vector<double>& s) {
    std::vector<char> keep(pts.size(), 0); keep.front() = keep.back() = 1;
    std::vector<std::pair<size_t, size_t>> stack{{0, pts.size() - 1}};
    while (!stack.empty()) {
        auto [a, b] = stack.back(); stack.pop_back(); if (b <= a + 1) continue;
        const Vec2 d = pts[b] - pts[a]; const double L = std::hypot(d.x, d.y); size_t best = a; double bd = -1;
        for (size_t i = a + 1; i < b; ++i) {
            const Vec2 v = pts[i] - pts[a];
            const double dist = L > 1e-9 ? std::fabs(v.x * d.y - v.y * d.x) / L : std::hypot(v.x, v.y);
            if (dist > bd) { bd = dist; best = i; }
        }
        const bool tooLong = s.size() == pts.size() && s[b] - s[a] > maxSpan;
        if (bd > tol || tooLong) { if (bd <= tol) best = (a + b) / 2; keep[best] = 1; stack.push_back({a, best}); stack.push_back({best, b}); }
    }
    std::vector<size_t> out; for (size_t i = 0; i < pts.size(); ++i) if (keep[i]) out.push_back(i); return out;
}

}  // namespace

RoadEntity roadTwin(const Result& r, double nodeSpacing) {
    RoadEntity net; net.look.sidewalk = 3.5; net.look.autoRoundabout = false;   // lanelab owns its junctions
    std::vector<Line> lines;
    for (const EdgeSpec& e : r.graph.edges) {
        if (e.xy.size() < 2) continue;
        Line L; L.k = classOf(e); L.deck = L.k == RoadClass::Freeway || L.k == RoadClass::Ramp;
        L.w = 2.0 * (r.graph.hw(e) + r.graph.cls(e).shoulder);
        // Corners only (Douglas-Peucker at 0.25 m), capped at `nodeSpacing` between nodes: a straight
        // street becomes ONE chord between its junctions. The lot pass insets each block face by
        // the sidewalk with a miter offset that collapses on runs of collinear vertices — a face
        // with a node every 8 m along a straight edge came back with zero area (ring city: all 16
        // grid blocks lost). Curves keep the vertices their deviation needs.
        std::vector<size_t> keep = simplifyIndices(e.xy, 0.25, nodeSpacing, e.s);
        for (size_t i : keep) { L.pts.push_back(e.xy[i]); L.z.push_back(i < e.z.size() ? e.z[i] : 0.0); L.s.push_back(i < e.s.size() ? e.s[i] : 0.0); }
        L.lotsFrom = e.lotsFrom; L.lotsTo = e.lotsTo;
        if (L.k == RoadClass::Freeway) net.plan.freewayPlans.push_back(e.xy);
        lines.push_back(std::move(L));
    }
    // --- planarise the street subgraph: split parameters per segment ---
    const double tol = 0.5, eps = 1e-6, cell = 40.0;
    std::vector<std::vector<std::vector<double>>> splits(lines.size());
    struct Ref { int line, seg; };
    std::unordered_map<long long, std::vector<Ref>> cells;
    auto key = [](int ix, int iy) { return (static_cast<long long>(ix) << 32) ^ static_cast<long long>(static_cast<unsigned>(iy)); };
    auto cellsOf = [&](const Vec2& a, const Vec2& b, auto&& fn) {
        const int x0 = static_cast<int>(std::floor((std::min(a.x, b.x) - tol) / cell)), x1 = static_cast<int>(std::floor((std::max(a.x, b.x) + tol) / cell));
        const int y0 = static_cast<int>(std::floor((std::min(a.y, b.y) - tol) / cell)), y1 = static_cast<int>(std::floor((std::max(a.y, b.y) + tol) / cell));
        for (int ix = x0; ix <= x1; ++ix) for (int iy = y0; iy <= y1; ++iy) fn(key(ix, iy));
    };
    for (size_t li = 0; li < lines.size(); ++li) {
        splits[li].assign(lines[li].pts.size() > 0 ? lines[li].pts.size() - 1 : 0, {});
        if (lines[li].deck) continue;
        for (size_t si = 0; si + 1 < lines[li].pts.size(); ++si)
            cellsOf(lines[li].pts[si], lines[li].pts[si + 1], [&](long long k) { cells[k].push_back({static_cast<int>(li), static_cast<int>(si)}); });
    }
    for (size_t li = 0; li < lines.size(); ++li) {
        if (lines[li].deck) continue;
        for (size_t si = 0; si + 1 < lines[li].pts.size(); ++si) {
            const Vec2 &p = lines[li].pts[si], &q = lines[li].pts[si + 1];
            std::vector<Ref> seen;
            cellsOf(p, q, [&](long long k) { auto it = cells.find(k); if (it != cells.end()) seen.insert(seen.end(), it->second.begin(), it->second.end()); });
            for (const Ref& o : seen) {
                if (o.line == static_cast<int>(li)) continue;                                   // a line never splits itself
                if (o.line < static_cast<int>(li)) continue;                                    // each pair once
                const Vec2 &a = lines[static_cast<size_t>(o.line)].pts[static_cast<size_t>(o.seg)], &b = lines[static_cast<size_t>(o.line)].pts[static_cast<size_t>(o.seg) + 1];
                double t, u;
                if (lineParams(p, q, a, b, t, u) && t > eps && t < 1 - eps && u > eps && u < 1 - eps) {   // a proper crossing
                    splits[li][si].push_back(t); splits[static_cast<size_t>(o.line)][static_cast<size_t>(o.seg)].push_back(u); continue;
                }
                double d;   // a T: an endpoint of one segment on the interior of the other
                for (const Vec2* ep : {&p, &q}) { const double uu = nearestParam(*ep, a, b, d); if (d < tol && uu > eps && uu < 1 - eps) splits[static_cast<size_t>(o.line)][static_cast<size_t>(o.seg)].push_back(uu); }
                for (const Vec2* ep : {&a, &b}) { const double tt = nearestParam(*ep, p, q, d); if (d < tol && tt > eps && tt < 1 - eps) splits[li][si].push_back(tt); }
            }
        }
    }
    // --- the graph ---
    for (size_t li = 0; li < lines.size(); ++li) {
        const Line& L = lines[li]; int prev = -1; double prevS = 0;
        auto node = [&](const Vec2& p, double z, double st) {
            const int n = net.graph.addNode(p, tol);
            if (L.deck) { net.graph.nodes[static_cast<size_t>(n)].elev = z; net.graph.nodes[static_cast<size_t>(n)].elevAbsolute = true; }
            if (prev >= 0 && prev != n) {
                net.graph.addEdge(prev, n, L.w, L.k);
                // outside the edge's lots_range the street is right-of-way: no block frontage, no rim lots
                // (a landing street beyond the freeway; an arterial's run outside the ring). `baked` is
                // exactly what growLotBuildingsOnNets skips as a block/lot source while keeping the
                // clearance band.
                const double mid = 0.5 * (prevS + st);
                if ((L.lotsFrom >= 0 && mid < L.lotsFrom) || (L.lotsTo >= 0 && mid > L.lotsTo)) net.graph.edges.back().baked = true;
            }
            prev = n; prevS = st;
        };
        for (size_t si = 0; si + 1 < L.pts.size(); ++si) {
            node(L.pts[si], L.z[si], L.s[si]);
            std::vector<double>& ts = splits[li][si]; std::sort(ts.begin(), ts.end());
            for (double t : ts) node(Vec2(L.pts[si].x + (L.pts[si + 1].x - L.pts[si].x) * t, L.pts[si].y + (L.pts[si + 1].y - L.pts[si].y) * t), L.z[si] + (L.z[si + 1] - L.z[si]) * t, L.s[si] + (L.s[si + 1] - L.s[si]) * t);
        }
        if (!L.pts.empty()) node(L.pts.back(), L.z.back(), L.s.back());
    }
    return net;
}

}  // namespace lanelab
}  // namespace engine
