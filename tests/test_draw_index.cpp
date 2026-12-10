// THE DRAW INDEX (ADR-0583/0588; render_system's draw_index.h) keeps itself right as drawables come, go and come back:
// every member listed once in the cell its box's centre falls in -- even when a streamed tile's merged mesh is freed and
// the next tile's takes the same entity and the same mesh slot (Manoa Market's walls, filed kilometres off, 2026-12-04).

#include "test_framework.h"
#include "../src/engine/systems/draw_index.h"
#include <unordered_map>

using namespace engine;

namespace {
// A test's meshes: each handle's own box (the renderer's getMeshBounds), a slot reused with the next generation
struct Meshes {
    std::unordered_map<uint64_t, BoundingSphere> box;
    MeshHandle make(uint32_t index, uint32_t generation, const Vec3& lo, const Vec3& hi) {
        MeshHandle m;
        m.index = index;
        m.generation = generation;
        box[(static_cast<uint64_t>(generation) << 32) | index] = BoundingSphere{(lo + hi) * 0.5, (hi - lo).length() * 0.5, lo, hi};
        return m;
    }
    BoundingSphere operator()(MeshHandle m) const {
        const auto it = box.find((static_cast<uint64_t>(m.generation) << 32) | m.index);
        return it != box.end() ? it->second : BoundingSphere{};
    }
};
Entity structure(World& w, MeshHandle m) {
    const Entity e = w.create();
    w.add<Transform>(e);   // (identity: a merged tile's vertices are in world space)
    Renderable r;
    r.mesh = m;
    r.drawClass = DrawClass::Structure;
    r.drawDistance = 300;
    w.add<Renderable>(e, r);
    return e;
}
}  // namespace

TEST_CASE(draw_index_files_a_reused_mesh_slot_where_its_new_box_is) {
    World w;
    Meshes meshes;
    DrawIndex index;
    // a tile at x -3,900, filed; then streamed out, and the next tile's mesh takes its slot (index 7, generation 2) and
    // its entity, at x +4,300 -- the same identity pose
    const Entity old = structure(w, meshes.make(7, 1, Vec3(-4000, 0, -300), Vec3(-3800, 80, -100)));
    for (int f = 0; f < 3; ++f) index.refreshWith(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), nullptr, meshes, nullptr);
    CHECK(index.faults(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), meshes) == 0);
    w.destroy(old);
    const Entity next = structure(w, meshes.make(7, 2, Vec3(4230, 10, -518), Vec3(4518, 80, -225)));
    CHECK(next.index == old.index);   // (the world gives the index back: the case this checks)
    for (int f = 0; f < 3; ++f) index.refreshWith(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), nullptr, meshes, nullptr);
    const int bad = index.faults(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), meshes);
    std::printf("    [draw-index] after the slot's reuse: %d member(s) filed wrong\n", bad);
    CHECK(bad == 0);
}

TEST_CASE(draw_index_keeps_every_member_listed_once_through_churn) {
    World w;
    Meshes meshes;
    DrawIndex index;
    std::vector<Entity> live;
    uint32_t h = 2463534242u, gen = 1;
    const auto rnd = [&h] { h ^= h << 13; h ^= h >> 17; h ^= h << 5; return h; };
    int worst = 0;
    for (int frame = 0; frame < 400; ++frame) {
        // a few made, a few gone, a few moved to another tile's mesh in the same slot, every frame
        for (int k = 0; k < 6; ++k) {
            const uint32_t op = rnd() % 3;
            if (op == 0 || live.empty()) {
                const Real x = static_cast<Real>(rnd() % 20000) - 10000.0, z = static_cast<Real>(rnd() % 20000) - 10000.0;
                const Real s = 1.0 + static_cast<Real>(rnd() % 300);
                live.push_back(structure(w, meshes.make(rnd() % 64, ++gen, Vec3(x, 0, z), Vec3(x + s, 30, z + s))));
            } else if (op == 1) {
                const std::size_t i = rnd() % live.size();
                w.destroy(live[i]);
                live[i] = live.back();
                live.pop_back();
            } else {
                Renderable* r = w.get<Renderable>(live[rnd() % live.size()]);
                const Real x = static_cast<Real>(rnd() % 20000) - 10000.0, z = static_cast<Real>(rnd() % 20000) - 10000.0;
                if (r) r->mesh = meshes.make(r->mesh.index, ++gen, Vec3(x, 0, z), Vec3(x + 50, 30, z + 50));
            }
        }
        index.refreshWith(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), nullptr, meshes, nullptr);
    }
    // (the refresh re-files a slice a frame: a few more frames and everything has had its turn)
    for (int f = 0; f < 8; ++f) index.refreshWith(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), nullptr, meshes, nullptr);
    worst = index.faults(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), meshes);
    std::printf("    [draw-index] after 400 frames of churn: %zu live, %d filed wrong\n", live.size(), worst);
    CHECK(worst == 0);
}

TEST_CASE(draw_index_files_a_new_drawable_the_frame_it_comes) {
    // past the slice (4,000 a frame), so the slow refresh would reach a new member only after some frames
    World w;
    Meshes meshes;
    DrawIndex index;
    std::vector<Entity> made;
    for (int k = 0; k < 9000; ++k) {
        const Real x = static_cast<Real>((k % 100) * 50), z = static_cast<Real>((k / 100) * 50);
        made.push_back(structure(w, meshes.make(static_cast<uint32_t>(k), 1, Vec3(x, 0, z), Vec3(x + 10, 10, z + 10))));
    }
    for (int f = 0; f < 4; ++f) index.refreshWith(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), nullptr, meshes, nullptr);
    CHECK(index.faults(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), meshes) == 0);
    // a tile leaves; the next takes its entity and its mesh slot, kilometres off -- ONE frame later it is where it is
    w.destroy(made[4321]);
    const Entity next = structure(w, meshes.make(4321, 2, Vec3(-8000, 0, -8000), Vec3(-7700, 80, -7700)));
    CHECK(next.index == made[4321].index);
    index.refreshWith(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), nullptr, meshes, nullptr);
    const int bad = index.faults(*w.componentPool<Transform>(), *w.componentPool<Renderable>(), meshes);
    std::printf("    [draw-index] one frame after a reused slot's new tile came: %d member(s) filed wrong\n", bad);
    CHECK(bad == 0);
}
