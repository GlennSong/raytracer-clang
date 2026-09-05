#include "engine/procgen/lanelab/terrain_conform.h"
#include "engine/procgen/lanelab/polyline_ops.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace engine {
namespace lanelab {

void conformGrid(const RoadLabGraph& g, const LaneSet& L, const DeckHeight& H, HeightGrid& grid, ConformStats& stats) {
    const Rules& R = g.rules; double W = R.conformW; size_t nl = L.lanes.size();
    // owners: lanes first (by rank desc), then road envelopes (rank - 0.1)
    struct Owner { bool lane; int index; double rank; double halfWidth; std::unique_ptr<SegmentGrid> grid; double x0, x1, y0, y1; };
    std::vector<Owner> owners;
    auto box = [](const std::vector<Vec2>& xy, Owner& o) { o.x0 = o.y0 = 1e300; o.x1 = o.y1 = -1e300; for (const Vec2& p : xy) { o.x0 = std::min(o.x0, p.x); o.x1 = std::max(o.x1, p.x); o.y0 = std::min(o.y0, p.y); o.y1 = std::max(o.y1, p.y); } };
    for (size_t li = 0; li < nl; ++li) { owners.push_back({true, static_cast<int>(li), L.rank(static_cast<int>(li), g), L.lanes[li].w / 2, nullptr, 0, 0, 0, 0}); box(L.lanes[li].xy, owners.back()); }
    for (size_t ei = 0; ei < g.edges.size(); ++ei) {
        const EdgeSpec& e = g.edges[ei]; if (e.laneCount() == 0) continue; const RoadClassSpec& c = g.cls(e);
        owners.push_back({false, static_cast<int>(ei), c.rank - 0.1, g.hw(e) + c.shoulder + c.sidewalk, std::make_unique<SegmentGrid>(e.xy, 8.0), 0, 0, 0, 0}); box(e.xy, owners.back());
    }
    std::stable_sort(owners.begin(), owners.end(), [](const Owner& a, const Owner& b) { return a.rank > b.rank; });
    size_t N = grid.z.size(); std::vector<double> T0 = grid.z; std::vector<int> owner(N, -1); std::vector<double> odist(N, std::numeric_limits<double>::infinity());
    std::vector<double> ownZ(N, 0.0); std::vector<char> ownerIsLane(N, 0);
    for (size_t oi = 0; oi < owners.size(); ++oi) {
        const Owner& o = owners[oi]; double reach = W + o.halfWidth + 1.0;
        int i0 = std::max(0, static_cast<int>((o.x0 - reach - grid.x0) / grid.res)), i1 = std::min(grid.nx - 1, static_cast<int>((o.x1 + reach - grid.x0) / grid.res) + 1);
        int j0 = std::max(0, static_cast<int>((o.y0 - reach - grid.y0) / grid.res)), j1 = std::min(grid.ny - 1, static_cast<int>((o.y1 + reach - grid.y0) / grid.res) + 1);
        for (int j = j0; j <= j1; ++j) for (int i = i0; i <= i1; ++i) {
            size_t n = static_cast<size_t>(j) * grid.nx + i; Vec2 p(grid.x0 + i * grid.res, grid.y0 + j * grid.res);
            double d = o.lane ? H.distanceToLane(o.index, p, W) : std::max(0.0, o.grid->distanceWithin(p, W + o.halfWidth) - o.halfWidth);
            if (!(d < W)) continue;
            if (d > odist[n] || (d == odist[n] && !(o.lane && !ownerIsLane[n]))) continue;   // nearer wins; on a tie a lane (the built deck) beats an envelope (its sidewalk)
            double z = o.lane ? H.own(o.index, p) : H.ownRoad(o.index, p);
            if (z - T0[n] > R.bridgeH) {                                                // looks like structure: confirm with the BUILT deck (a connector's raw height is a straight line between its ends)
                z = o.lane ? H.deck(o.index, p) : H.deckRoad(o.index, p);
                if (z - T0[n] > R.bridgeH) continue;
            }
            owner[n] = static_cast<int>(oi); odist[n] = d; ownZ[n] = z; ownerIsLane[n] = o.lane ? 1 : 0;
        }
    }
    for (size_t oi = 0; oi < owners.size(); ++oi) {
        const Owner& o = owners[oi];
        for (size_t n = 0; n < N; ++n) {
            if (owner[n] != static_cast<int>(oi)) continue;
            Vec2 p(grid.x0 + static_cast<double>(n % static_cast<size_t>(grid.nx)) * grid.res, grid.y0 + static_cast<double>(n / static_cast<size_t>(grid.nx)) * grid.res);
            double r = o.lane ? H.deck(o.index, p) : H.deckRoad(o.index, p), t0 = T0[n], dn = odist[n];
            double skirt = std::max(R.skirt, 1.25 * grid.res);            // a heightfield cannot hold a sharper edge than its own cell
            bool inside = dn <= skirt; double dnOut = std::max(dn - skirt, 0.0);
            double tgt = inside ? r - R.skirtDrop : (r > t0 ? r - R.slope * dnOut : r + R.slope * dnOut);
            grid.z[n] = r > t0 ? std::max(t0, tgt) : std::min(t0, tgt);
        }
    }
    stats.nodeOwner.assign(N, "-"); stats.nodeDist.assign(N, -1);
    for (size_t n = 0; n < N; ++n) if (owner[n] >= 0) { const Owner& o = owners[static_cast<size_t>(owner[n])]; stats.nodeOwner[n] = o.lane ? L.lanes[static_cast<size_t>(o.index)].id : g.edges[static_cast<size_t>(o.index)].id + "(envelope)"; stats.nodeDist[n] = odist[n]; }
    stats.cutM3 = stats.fillM3 = 0; double cell = grid.cellArea();
    for (size_t n = 0; n < N; ++n) { double dz = grid.z[n] - T0[n]; if (dz < 0) stats.cutM3 -= dz * cell; else stats.fillM3 += dz * cell; }
}

void terrainVsDeck(const std::vector<Surface>& decks, const HeightGrid& grid, ConformStats& stats) {
    stats.samples = stats.above = 0; stats.maxExcess = -1e300; stats.worst.clear();
    auto sample = [&](const Vec2& p, double z, int owner) {
        if (!grid.inside(p.x, p.y)) return; double ex = grid.sample(p.x, p.y) - z; ++stats.samples; stats.maxExcess = std::max(stats.maxExcess, ex);
        if (ex > 0.01) {
            ++stats.above; int i = static_cast<int>(std::lround((p.x - grid.x0) / grid.res)), j = static_cast<int>(std::lround((p.y - grid.y0) / grid.res)); size_t n = static_cast<size_t>(j) * grid.nx + i;
            stats.worst.push_back({p, ex, owner, n < stats.nodeOwner.size() ? stats.nodeOwner[n] : "?", n < stats.nodeDist.size() ? stats.nodeDist[n] : -1});
        }
    };
    for (const Surface& s : decks) {
        std::vector<int> vertOwner(s.verts.size(), -1);
        for (size_t ti = 0; ti < s.tris.size(); ++ti) for (int k : s.tris[ti]) vertOwner[static_cast<size_t>(k)] = s.triOwner[ti];
        for (size_t vi = 0; vi < s.verts.size(); ++vi) sample(s.verts[vi].xy, s.verts[vi].z, vertOwner[vi]);
        for (size_t ti = 0; ti < s.tris.size(); ++ti) { const auto& t = s.tris[ti]; Vec2 c = (s.verts[static_cast<size_t>(t[0])].xy + s.verts[static_cast<size_t>(t[1])].xy + s.verts[static_cast<size_t>(t[2])].xy) / 3.0; double z = (s.verts[static_cast<size_t>(t[0])].z + s.verts[static_cast<size_t>(t[1])].z + s.verts[static_cast<size_t>(t[2])].z) / 3.0; sample(c, z, s.triOwner[ti]); }
    }
    std::sort(stats.worst.begin(), stats.worst.end(), [](const ExcessSample& a, const ExcessSample& b) { return a.excess > b.excess; });
    if (stats.worst.size() > 5) stats.worst.resize(5);
}

}  // namespace lanelab
}  // namespace engine
