#include "tree_room.h"

#include "shape_grammar.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace {

constexpr Real kCell = 24.0;
constexpr Real kFar = 1e9;
constexpr Real kBrush = 0.25;   // m a leaf may go into a wall: less than the wall is thick, so none shows in the room
constexpr Real kTau = 6.283185307179586;
constexpr Real kStep = kTau / TreeReach::kSectors;

int cellOf(Real v) { return static_cast<int>(std::floor(v / kCell)); }
int64_t cellKey(int x, int z) { return (static_cast<int64_t>(x) << 32) ^ static_cast<uint32_t>(z); }

// How far along the ray the plan is entered (0 when it starts inside, kFar when it misses)
Real entryAt(const Poly2& plan, const Vec2& from, const Vec2& dir) {
    if (pointInPolygon(plan, from)) return 0;
    Real best = kFar;
    for (std::size_t i = 0; i < plan.size(); ++i) {
        const Vec2 a = plan[i], e = plan[(i + 1) % plan.size()] - a, d = a - from;
        const Real den = dir.x * e.y - dir.y * e.x;
        if (std::fabs(den) < 1e-9) continue;
        const Real t = (d.x * e.y - d.y * e.x) / den, u = (d.x * dir.y - d.y * dir.x) / den;
        if (t >= 0 && u >= 0 && u <= 1) best = std::min(best, t);
    }
    return best;
}

}  // namespace

void TreeReach::add(const RenderMesh& mesh) {
    for (const Vertex& v : mesh.vertices) {
        const std::size_t b = static_cast<std::size_t>(std::max(Real(0), std::floor(v.position.y / kBand)));
        if (b >= bands.size()) bands.resize(b + 1, std::array<float, kSectors>{});
        const int s = static_cast<int>(std::lround(std::atan2(v.position.z, v.position.x) / kStep) + kSectors) % kSectors;
        float& r = bands[b][static_cast<std::size_t>(s)];
        r = std::max(r, static_cast<float>(std::hypot(v.position.x, v.position.z)));
    }
}

Real TreeReach::widest() const {
    Real w = 0;
    for (const std::array<float, kSectors>& b : bands)
        for (const float r : b) w = std::max(w, static_cast<Real>(r));
    return w;
}

TreeRoom::TreeRoom(const std::vector<BuildingRecord>& records) : records_(records) {
    for (uint32_t i = 0; i < records.size(); ++i) {
        if (records[i].plan.size() < 3) continue;
        Vec2 lo = records[i].plan[0], hi = lo;
        for (const Vec2& p : records[i].plan) {
            lo = Vec2(std::min(lo.x, p.x), std::min(lo.y, p.y));
            hi = Vec2(std::max(hi.x, p.x), std::max(hi.y, p.y));
        }
        for (int x = cellOf(lo.x); x <= cellOf(hi.x); ++x)
            for (int z = cellOf(lo.y); z <= cellOf(hi.y); ++z) cells_[cellKey(x, z)].push_back(i);
    }
}

std::vector<std::array<Real, TreeReach::kSectors>> TreeRoom::freeAt(const Vec3& foot, Real yaw, Real reach, int metres) {
    std::array<Real, TreeReach::kSectors> open;
    open.fill(kFar);
    std::vector<std::array<Real, TreeReach::kSectors>> free(static_cast<std::size_t>(metres), open);
    const Vec2 at(foot.x, foot.z);
    std::vector<uint32_t> close;
    for (int x = cellOf(at.x - reach); x <= cellOf(at.x + reach); ++x)
        for (int z = cellOf(at.y - reach); z <= cellOf(at.y + reach); ++z) {
            const auto it = cells_.find(cellKey(x, z));
            if (it != cells_.end()) close.insert(close.end(), it->second.begin(), it->second.end());
        }
    std::sort(close.begin(), close.end());
    close.erase(std::unique(close.begin(), close.end()), close.end());
    for (const uint32_t i : close) {
        const BuildingRecord& r = records_[i];
        auto it = storeys_.find(i);
        if (it == storeys_.end()) {
            Poly2 plan = r.plan;
            ensureCCW(plan);
            it = storeys_.emplace(i, storeyPlans(plan, r.params)).first;
        }
        for (const StoreyPlan& st : it->second) {
            const Real y0 = r.baseY + st.y0 - foot.y, y1 = y0 + st.h;
            const int b0 = std::max(0, static_cast<int>(std::floor(y0))), b1 = std::min(metres - 1, static_cast<int>(std::ceil(y1)) - 1);
            if (b0 > b1) continue;
            for (int s = 0; s < TreeReach::kSectors; ++s) {
                Real d = kFar;
                for (const Real off : {-0.5, -0.25, 0.0, 0.25, 0.5}) {   // (across the sector: a corner may stand in it)
                    // the model's angle a stands at a - yaw in the world (Quat about +Y)
                    const Real a = (s + off) * kStep - yaw;
                    d = std::min(d, entryAt(st.plan, at, Vec2(std::cos(a), std::sin(a))));
                }
                for (int b = b0; b <= b1; ++b) {
                    Real& f = free[static_cast<std::size_t>(b)][static_cast<std::size_t>(s)];
                    f = std::min(f, d);
                }
            }
        }
    }
    return free;
}

namespace {

// How far into the walls the tree goes at this size, turned `turn` sectors on from the frame `free` was measured in
Real worst(const TreeReach& reach, const std::vector<std::array<Real, TreeReach::kSectors>>& free, int turn, Real scale) {
    Real w = 0;
    for (std::size_t b = 0; b < reach.bands.size(); ++b) {
        const std::size_t lo = static_cast<std::size_t>(b * TreeReach::kBand * scale);
        const std::size_t hi = static_cast<std::size_t>((b + 1) * TreeReach::kBand * scale);
        for (int s = 0; s < TreeReach::kSectors; ++s) {
            const Real r = reach.bands[b][static_cast<std::size_t>(s)] * scale;
            // turning the tree on by `turn` sectors carries its sector s to where s - turn stood
            const std::size_t at = static_cast<std::size_t>((s - turn + TreeReach::kSectors) % TreeReach::kSectors);
            for (std::size_t y = lo; y <= hi && y < free.size(); ++y) w = std::max(w, r - free[y][at]);
        }
    }
    return w;
}

}  // namespace

Real TreeRoom::into(const TreeReach& reach, const Vec3& foot, Real yaw, Real scale) {
    const int metres = static_cast<int>(std::ceil(reach.bands.size() * TreeReach::kBand * scale)) + 1;
    return worst(reach, freeAt(foot, yaw, reach.widest() * scale, metres), 0, scale);
}

TreeFit TreeRoom::fit(const TreeReach& reach, const Vec3& foot, Real yaw, Real scale, Real minScale) {
    TreeFit f;
    f.yaw = yaw;
    f.scale = scale;
    const int metres = static_cast<int>(std::ceil(reach.bands.size() * TreeReach::kBand * scale)) + 1;
    const std::vector<std::array<Real, TreeReach::kSectors>> free = freeAt(foot, yaw, reach.widest() * scale, metres);
    f.touched = worst(reach, free, 0, scale) > kBrush;
    for (Real part = 1.0; part > minScale - 1e-6; part -= 0.1)
        for (int k = 0; k < TreeReach::kSectors; ++k) {   // the least turn that does: 0, 1, -1, 2, -2, ...
            const int turn = (k % 2 ? 1 : -1) * ((k + 1) / 2);
            if (worst(reach, free, turn, scale * part) > kBrush) continue;
            f.yaw = yaw + turn * kStep;
            f.scale = scale * part;
            f.fits = true;
            return f;
        }
    return f;
}

}  // namespace engine
