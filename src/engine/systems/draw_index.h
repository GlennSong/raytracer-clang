#ifndef RAYTRACER_ENGINE_DRAW_INDEX_H
#define RAYTRACER_ENGINE_DRAW_INDEX_H

// THE DRAW INDEX (RenderSystem's encode walk; Glenn: "see what kind of performance you can eke out of the system").
// The island visited ~27,000 entities and ~50,000 instance groups every frame to draw ~340 and ~410 of them: 6 ms of
// encode, nearly all of it finding things off screen.
//
// Static drawables -- by their DrawClass: terrain, structure, scenery, furniture, ground paint -- are bucketed into
// square world cells by where they stand; a frame tests each cell's box against the view and visits only the members
// of the visible ones. Everything else (bodies, effects, the unclassed) sits on a short list visited every frame.
//
// It keeps itself right with no help from whoever creates, moves or destroys drawables: each frame re-classifies a
// slice of the pools (new ones, moved ones, reclassed ones); a member whose entity index no longer holds a drawable is
// dropped on its visit. A wholesale change (a level load, a big stream) is re-classified at once. So a static thing
// that moves is in its new cell within a few frames, and nothing is lost. Keyed by ENTITY INDEX: a reused index is
// whatever drawable holds it now, the pools being the truth.

#include "../components.h"
#include "../world.h"
#include "../../renderer/renderer.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <unordered_map>
#include <string>
#include <vector>

namespace engine {

class DrawIndex {
public:
    // metres: 70, not 200 (ADR-0625) -- a frame visits every member of a cell it can see, and in a 200 m cell most of
    // them it cannot (2,213 of the 3,994 buildings' pieces visited at the tower view were out of view and out of the
    // shadows' reach); the more cells to test cost less than the members passed over
    static constexpr Real kCell = 70.0;
    static constexpr std::size_t kSlice = 4000;   // re-classified per frame, per pool

    static bool isStatic(DrawClass c) {
        return c == DrawClass::Terrain || c == DrawClass::Structure || c == DrawClass::Scenery ||
               c == DrawClass::Furniture || c == DrawClass::GroundPaint;
    }

    // policy: the level's DrawPolicy (nullptr: every class unlimited) -- each cell remembers the farthest any member
    // of it can be seen from, and is skipped beyond that (a view down an avenue reaches the horizon; scenery does not)
    void refresh(SparseSet<Transform>& tPool, SparseSet<Renderable>& rPool, SparseSet<InstanceGroup>* gPool,
                 const Renderer& renderer, const DrawPolicy* policy) {
        refreshWith(tPool, rPool, gPool, [&renderer](MeshHandle m) { return renderer.getMeshBounds(m); }, policy);
    }
    // ...with the meshes' bounds from `bounds(mesh)` (a test's own meshes)
    template <typename Bounds>
    void refreshWith(SparseSet<Transform>& tPool, SparseSet<Renderable>& rPool, SparseSet<InstanceGroup>* gPool, Bounds&& bounds,
                 const DrawPolicy* policy) {
        policy_ = policy;
        // THE NEW ONES FIRST, the frame they come (ADR-0641's follow-up): a drawable added -- a streamed tile's merged
        // mesh, likely on a reused entity and mesh slot -- is filed now, not ~7 frames later when the slice comes round
        // (Manoa's front, gone a moment after each stream-in)
        rPool.setTrackAdds(true);
        tPool.setTrackAdds(true);   // (and a pose written: a drawable given its place after its look)
        rPool.takeAdded(added_);
        for (uint32_t i : added_) classifyEntity(i, tPool, rPool, bounds);
        tPool.takeAdded(added_);
        for (uint32_t i : added_)
            if (rPool.containsIndex(i)) classifyEntity(i, tPool, rPool, bounds);
        const std::vector<uint32_t>& ents = rPool.entityIndices();
        if (eCount_ < ents.size() * 9 / 10 || ents.size() < kSlice) {
            for (uint32_t i : ents) classifyEntity(i, tPool, rPool, bounds);
        } else {
            for (std::size_t k = 0; k < kSlice; ++k) {
                if (eCursor_ >= ents.size()) eCursor_ = 0;
                classifyEntity(ents[eCursor_++], tPool, rPool, bounds);
            }
        }
        if (!gPool) return;
        // (the new groups the frame they come, as the entities above: a room's furniture, a grass tile's clumps, a
        //  bolt -- else unfiled, so undrawn, until the slice reached them, up to ~13 frames on the island; a reused
        //  index is filed again at once, not left in the old group's cell)
        gPool->setTrackAdds(true);
        gPool->takeAdded(added_);
        for (uint32_t i : added_) classifyGroup(i, *gPool);
        const std::vector<uint32_t>& grps = gPool->entityIndices();
        if (gCount_ < grps.size() * 9 / 10 || grps.size() < kSlice) {
            for (uint32_t i : grps) classifyGroup(i, *gPool);
        } else {
            for (std::size_t k = 0; k < kSlice; ++k) {
                if (gCursor_ >= grps.size()) gCursor_ = 0;
                classifyGroup(grps[gCursor_++], *gPool);
            }
        }
    }

    // fe(index) / fg(index): draw that entity / group; false = nothing drawable holds the index any more (dropped).
    // tEntities: stamped between the two halves (the encode stats).
    // groupDistance: the live vegetation slider (> 0 overrides every group's distance, as the walk does);
    // cellOk(lo, hi, distance): a last say per visible cell (the occlusion test, for cells too far to shadow anything);
    // inReach(lo, hi): a cell out of view that is visited all the same, its members' shadows able to fall in the sun's
    // cascades (ADR-0581: the members decide, each drawn shadow-only or not at all)
    template <typename FE, typename FG, typename FC, typename FR>
    void visit(const Frustum& frustum, const Vec3& eye, Real groupDistance, FE&& fe, FG&& fg, FC&& cellOk, FR&& inReach,
               std::chrono::steady_clock::time_point& tEntities) {
        visible_.clear();
        for (int c = 0; c < static_cast<int>(cells_.size()); ++c) {
            const Cell& cell = cells_[static_cast<std::size_t>(c)];
            if (cell.ents.empty() && cell.groups.empty()) continue;
            const bool inView = frustum.containsAABB(cell.lo, cell.hi);
            if (!inView && !inReach(cell.lo, cell.hi)) continue;
            // beyond the farthest any member draws: none of them would (the walk's own distance tests, cell-wide)
            const Real reach = std::max(cell.unlimited ? Real(1e30) : cell.reach, groupDistance > 0 && !cell.groups.empty() ? groupDistance : Real(0));
            const Real dx = std::max({cell.lo.x - eye.x, Real(0), eye.x - cell.hi.x});
            const Real dy = std::max({cell.lo.y - eye.y, Real(0), eye.y - cell.hi.y});
            const Real dz = std::max({cell.lo.z - eye.z, Real(0), eye.z - cell.hi.z});
            const Real d2 = dx * dx + dy * dy + dz * dz;
            if (reach < 1e29 && d2 > reach * reach) continue;
            if (inView && !cellOk(cell.lo, cell.hi, std::sqrt(d2))) continue;
            visible_.push_back(c);
        }
        drop_.clear();
        for (int c : visible_)
            for (uint32_t i : cells_[static_cast<std::size_t>(c)].ents)
                if (!fe(i)) drop_.push_back(i);
        for (uint32_t i : dynEnts_)
            if (!fe(i)) drop_.push_back(i);
        for (uint32_t i : drop_) removeFrom(eSlot_, i, true);
        tEntities = std::chrono::steady_clock::now();
        drop_.clear();
        for (int c : visible_)
            for (uint32_t i : cells_[static_cast<std::size_t>(c)].groups)
                if (!fg(i)) drop_.push_back(i);
        for (uint32_t i : dynGroups_)
            if (!fg(i)) drop_.push_back(i);
        for (uint32_t i : drop_) removeFrom(gSlot_, i, false);
    }

    // THE INDEX'S OWN CHECK (a test's): every filed entity is in its cell's list exactly once, at its slot's place; its box,
    // from `bounds`, lies in its cell's box; and its cell is the one its box's centre falls in. The count of faults.
    template <typename Bounds>
    int faults(SparseSet<Transform>& tPool, SparseSet<Renderable>& rPool, Bounds&& bounds) const {
        int bad = 0;
        std::unordered_map<uint32_t, int> seen;
        for (const Cell& c : cells_)
            for (uint32_t i : c.ents) ++seen[i];
        for (uint32_t i = 0; i < eSlot_.size(); ++i) {
            const Slot& s = eSlot_[i];
            if (s.where < 0) continue;
            const Cell& c = cells_[static_cast<std::size_t>(s.where)];
            if (seen[i] != 1 || s.pos < 0 || static_cast<std::size_t>(s.pos) >= c.ents.size() || c.ents[static_cast<std::size_t>(s.pos)] != i) {
                ++bad;
                continue;
            }
            const Transform* t = tPool.get(i);
            const Renderable* r = rPool.get(i);
            if (!t || !r) continue;   // (gone since: the next walk drops it)
            const BoundingSphere b = bounds(r->mesh);
            Vec3 lo, hi;
            transformedAABB(t->matrix(), b.boxMin, b.boxMax, lo, hi);
            const Vec3 m = (lo + hi) * 0.5;
            const int64_t cx = static_cast<int64_t>(std::floor(m.x / kCell)), cz = static_cast<int64_t>(std::floor(m.z / kCell));
            const auto it = cellOf_.find((cx << 32) ^ (cz & 0xffffffff));
            const bool inBox = lo.x >= c.lo.x - 1e-6 && lo.z >= c.lo.z - 1e-6 && hi.x <= c.hi.x + 1e-6 && hi.z <= c.hi.z + 1e-6;
            if (it == cellOf_.end() || it->second != s.where || !inBox) ++bad;
        }
        return bad;
    }

    // (RT_DUMP_DRAWS_NEAR's index line, #364 follow-up: where entity i is filed -- its cell, the cell's box and reach,
    // whether it is in the cell's list and the cell in this frame's visible list)
    std::string explain(uint32_t i, const Vec3& eye) const {
        char b[512];
        if (i >= eSlot_.size() || eSlot_[i].where == -2) return "not filed";
        const Slot& s = eSlot_[i];
        if (s.where == -1) return "on the short list";
        const Cell& c = cells_[static_cast<std::size_t>(s.where)];
        const bool listed = s.pos >= 0 && static_cast<std::size_t>(s.pos) < c.ents.size() && c.ents[static_cast<std::size_t>(s.pos)] == i;
        const bool vis = std::find(visible_.begin(), visible_.end(), s.where) != visible_.end();
        const Real dx = std::max({c.lo.x - eye.x, Real(0), eye.x - c.hi.x}), dz = std::max({c.lo.z - eye.z, Real(0), eye.z - c.hi.z});
        std::snprintf(b, sizeof b, "cell %d box (%.0f,%.0f,%.0f)-(%.0f,%.0f,%.0f) reach %.0f%s, %zu members, listed %d, visible %d, eye %.1f m from its box (xz)",
                      s.where, c.lo.x, c.lo.y, c.lo.z, c.hi.x, c.hi.y, c.hi.z, c.reach, c.unlimited ? " (unlimited)" : "",
                      c.ents.size(), listed ? 1 : 0, vis ? 1 : 0, std::sqrt(dx * dx + dz * dz));
        return b;
    }
    std::size_t cellCount() const { return cells_.size(); }
    std::size_t visibleCells() const { return visible_.size(); }

    // THE OTHER WALKS (ADR-0583): what a question about "what is near" needs from the index, read only -- no drop, no
    // visible list. fe(index) / fg(index) see entity and group indices; a member the pools no longer hold is theirs to
    // skip (the draw walk drops it).
    // visitDynamic: every member of the short list -- the bodies, effects and unclassed, everything not in a cell.
    template <typename FE, typename FG>
    void visitDynamic(FE&& fe, FG&& fg) const {
        for (uint32_t i : dynEnts_) fe(i);
        for (uint32_t i : dynGroups_) fg(i);
    }
    // visitNear: the members of every cell that can hold one whose bounding sphere comes within `radius` of `p`, then
    // the short list's. (A member's box lies in its cell's, so its centre is no nearer than the cell's box and its
    // sphere is no bigger than the cell's half-diagonal: a cell farther than radius + that half-diagonal holds none.)
    template <typename FE, typename FG>
    void visitNear(const Vec3& p, Real radius, FE&& fe, FG&& fg) const {
        for (const Cell& cell : cells_) {
            if (cell.ents.empty() && cell.groups.empty()) continue;
            const Real dx = std::max({cell.lo.x - p.x, Real(0), p.x - cell.hi.x});
            const Real dy = std::max({cell.lo.y - p.y, Real(0), p.y - cell.hi.y});
            const Real dz = std::max({cell.lo.z - p.z, Real(0), p.z - cell.hi.z});
            const Real reach = radius + (cell.hi - cell.lo).length() * 0.5;
            if (dx * dx + dy * dy + dz * dz > reach * reach) continue;
            for (uint32_t i : cell.ents) fe(i);
            for (uint32_t i : cell.groups) fg(i);
        }
        visitDynamic(fe, fg);
    }

private:
    struct Cell {
        std::vector<uint32_t> ents, groups;
        Vec3 lo{1e30, 1e30, 1e30}, hi{-1e30, -1e30, -1e30};   // grows with what is put in it
        Real reach = 0;          // the farthest any member draws from (grows)
        bool unlimited = false;  // ...or one draws at any distance
    };
    // slack: a member measured from elsewhere than its own box (a lodCell centre, a model's own point) can be that much nearer
    void note(Cell& c, Real explicitDist, DrawClass cls, Real slack = 0) {
        const Real d = explicitDist > 0 ? explicitDist : (policy_ ? policy_->distanceFor(cls) : Real(0));
        if (d <= 0) c.unlimited = true;
        else c.reach = std::max(c.reach, d + slack);
    }
    struct Slot {
        int32_t where = -2;   // -2 nowhere, -1 the dynamic list, else a cell
        int32_t pos = -1;
        uint64_t stamp = 0;   // what it was filed by (stampOf): the same again, it is where it was (ADR-0588)
    };
    // WHAT A DRAWABLE WAS FILED BY (ADR-0588): its pose, mesh, class and distances, hashed. The refresh re-files a slice
    // of 4,000 entities and 4,000 groups a frame, and nearly all of them have not moved: one whose stamp is the one it
    // was filed by is passed over (no bounds, no box, no cell lookup). A word at a time: a multiply and a rotate each (a
    // byte at a time cost as much as the filing it saves).
    static uint64_t stampBytes(uint64_t h, const void* p, std::size_t n) {
        const unsigned char* b = static_cast<const unsigned char*>(p);
        for (std::size_t k = 0; k < n; k += 8) {
            uint64_t w = 0;
            std::memcpy(&w, b + k, std::min<std::size_t>(8, n - k));
            h = (h ^ w) * 0x9E3779B97F4A7C15ull;
            h ^= h >> 29;
        }
        return h;
    }
    static uint64_t stampOf(const Transform& t, const Renderable& r) {
        uint64_t h = 14695981039346656037ull;
        const Real f[] = {t.position.x, t.position.y, t.position.z, t.orientation.x, t.orientation.y, t.orientation.z,
                          t.orientation.w, t.scale.x, t.scale.y, t.scale.z, r.drawDistance, r.lodCell, r.lodAnchorReach};
        h = stampBytes(h, f, sizeof f);
        // (the mesh by its handle WHOLE -- index and generation: a streamed building's merged mesh, freed and its slot given
        // to the next tile's, has the same index and the same identity pose, and with the index alone it was "filed as is"
        // in the old tile's cell, kilometres off, and never drawn: Manoa Market's walls, 2026-12-04)
        const uint32_t u[] = {r.mesh.index, r.mesh.generation, static_cast<uint32_t>(r.drawClass), r.lodAnchored ? 1u : 0u};
        h = stampBytes(h, u, sizeof u);
        return h ? h : 1;
    }
    static uint64_t stampOf(const InstanceGroup& g) {
        uint64_t h = 14695981039346656037ull;
        const Real f[] = {g.boundsCenter.x, g.boundsCenter.y, g.boundsCenter.z, g.boundsRadius, g.drawDistance};
        h = stampBytes(h, f, sizeof f);
        const uint32_t u[] = {static_cast<uint32_t>(g.drawClass)};
        h = stampBytes(h, u, sizeof u);
        return h ? h : 1;
    }
    static bool filedAsIs(const std::vector<Slot>& slots, uint32_t i, uint64_t stamp) {
        return i < slots.size() && slots[i].where != -2 && slots[i].stamp == stamp;
    }

    int cellFor(const Vec3& p) {
        const int64_t cx = static_cast<int64_t>(std::floor(p.x / kCell)), cz = static_cast<int64_t>(std::floor(p.z / kCell));
        const int64_t key = (cx << 32) ^ (cz & 0xffffffff);
        auto it = cellOf_.find(key);
        if (it != cellOf_.end()) return it->second;
        cells_.emplace_back();
        cellOf_.emplace(key, static_cast<int>(cells_.size()) - 1);
        return static_cast<int>(cells_.size()) - 1;
    }
    std::vector<uint32_t>& listOf(int where, bool entity) {
        if (where == -1) return entity ? dynEnts_ : dynGroups_;
        Cell& c = cells_[static_cast<std::size_t>(where)];
        return entity ? c.ents : c.groups;
    }
    void removeFrom(std::vector<Slot>& slots, uint32_t i, bool entity) {
        if (i >= slots.size() || slots[i].where == -2) return;
        std::vector<uint32_t>& v = listOf(slots[i].where, entity);
        const std::size_t pos = static_cast<std::size_t>(slots[i].pos);
        const uint32_t moved = v.back();
        v[pos] = moved;
        v.pop_back();
        if (moved != i) slots[moved].pos = static_cast<int32_t>(pos);
        slots[i] = Slot{};
        --(entity ? eCount_ : gCount_);
    }
    void placeIn(std::vector<Slot>& slots, uint32_t i, int where, bool entity) {
        if (i >= slots.size()) slots.resize(i + 1);
        if (slots[i].where == where) return;
        removeFrom(slots, i, entity);
        std::vector<uint32_t>& v = listOf(where, entity);
        slots[i].where = where;
        slots[i].pos = static_cast<int32_t>(v.size());
        v.push_back(i);
        ++(entity ? eCount_ : gCount_);
    }
    static void grow(Cell& c, const Vec3& lo, const Vec3& hi) {
        c.lo = Vec3(std::min(c.lo.x, lo.x), std::min(c.lo.y, lo.y), std::min(c.lo.z, lo.z));
        c.hi = Vec3(std::max(c.hi.x, hi.x), std::max(c.hi.y, hi.y), std::max(c.hi.z, hi.z));
    }

    template <typename Bounds>
    void classifyEntity(uint32_t i, SparseSet<Transform>& tPool, SparseSet<Renderable>& rPool, Bounds& bounds) {
        const Transform* t = tPool.get(i);
        const Renderable* r = rPool.get(i);
        if (!t || !r) { removeFrom(eSlot_, i, true); return; }
        const uint64_t stamp = stampOf(*t, *r);
        if (filedAsIs(eSlot_, i, stamp)) return;
        if (!isStatic(r->drawClass)) { placeIn(eSlot_, i, -1, true); eSlot_[i].stamp = stamp; return; }
        const BoundingSphere b = bounds(r->mesh);
        Vec3 lo, hi;
        transformedAABB(t->matrix(), b.boxMin, b.boxMax, lo, hi);
        const int c = cellFor((lo + hi) * 0.5);
        grow(cells_[static_cast<std::size_t>(c)], lo, hi);
        note(cells_[static_cast<std::size_t>(c)], r->drawDistance, r->drawClass, std::max(r->lodCell, r->lodAnchored ? r->lodAnchorReach : Real(0)));
        placeIn(eSlot_, i, c, true);
        eSlot_[i].stamp = stamp;
    }
    void classifyGroup(uint32_t i, SparseSet<InstanceGroup>& gPool) {
        const InstanceGroup* g = gPool.get(i);
        if (!g) { removeFrom(gSlot_, i, false); return; }
        if (!isStatic(g->drawClass)) { placeIn(gSlot_, i, -1, false); return; }   // (a mover's bounds change every bake)
        const uint64_t stamp = stampOf(*g);
        if (filedAsIs(gSlot_, i, stamp)) return;
        const Vec3 r(g->boundsRadius, g->boundsRadius, g->boundsRadius);
        const int c = cellFor(g->boundsCenter);
        grow(cells_[static_cast<std::size_t>(c)], g->boundsCenter - r, g->boundsCenter + r);
        note(cells_[static_cast<std::size_t>(c)], g->drawDistance, g->drawClass);
        placeIn(gSlot_, i, c, false);
        gSlot_[i].stamp = stamp;
    }

    std::unordered_map<int64_t, int> cellOf_;
    std::vector<Cell> cells_;
    std::vector<Slot> eSlot_, gSlot_;
    std::vector<uint32_t> dynEnts_, dynGroups_, drop_;
    std::vector<int> visible_;
    std::vector<uint32_t> added_;   // (this frame's new drawables, from the pool's notes)
    std::size_t eCursor_ = 0, gCursor_ = 0, eCount_ = 0, gCount_ = 0;
    const DrawPolicy* policy_ = nullptr;
};

}  // namespace engine

#endif
