// THE ROOM PROBES' POOL (src/renderer/room_probe_pool.h): a grid in the next set keeps its slots and its light; one that is
// not fades over its ramp and then gives the slots up; a new one counts only once all its probes have been gathered; a
// full pool drops the fading ones first and leaves out whole what still does not fit.
#include "test_framework.h"

#include "../src/renderer/room_probe_pool.h"

using namespace engine;

namespace {

struct Set {
    std::vector<Vec3> positions;
    std::vector<uint8_t> placed;
    std::vector<Renderer::RoomProbeGrid> grids;
    void add(float x, int u, int up, int across) {
        Renderer::RoomProbeGrid g;
        g.centre[0] = x;
        g.halfU = g.halfV = 2.0f;
        g.ceilY = 3.0f;
        g.count[0] = u;
        g.count[1] = up;
        g.count[2] = across;
        g.first = static_cast<int>(positions.size());
        for (int k = 0; k < u * up * across; ++k) {
            positions.push_back(Vec3(x, k, 0));
            placed.push_back(k != 1);   // (its second point is in a wall)
        }
        grids.push_back(g);
    }
};

const RoomProbePool::Grid* gridAt(const RoomProbePool& pool, float x) {
    for (const RoomProbePool::Grid& g : pool.grids())
        if (g.box.centre[0] == x) return &g;
    return nullptr;
}

}  // namespace

TEST_CASE(room_probe_pool_keeps_fades_and_reuses) {
    RoomProbePool pool;
    Set a;
    a.add(1, 2, 2, 2);
    a.add(2, 3, 2, 2);
    pool.set(a.positions, a.placed, a.grids, 1, 0.0);
    CHECK(pool.top() == 20);
    CHECK(pool.grids().size() == 2);
    std::vector<RoomProbePool::Write> writes = pool.takeWrites();
    CHECK(writes.size() == 2);
    float slot[4];
    pool.slot(writes[1], 0, slot);
    CHECK(slot[0] == 2.0f && slot[3] == -1.0f);   // (a probe, not gathered yet)
    pool.slot(writes[1], 1, slot);
    CHECK(slot[3] == -2.0f);                      // (no probe)

    // its light counts once the whole pool has been gathered, and comes in over the ramp
    pool.gathered(12, 1.0);
    CHECK(gridAt(pool, 1)->weight(9.0) == 0.0f);
    pool.gathered(12, 2.0);
    CHECK(gridAt(pool, 1)->weight(2.0) == 0.0f);
    CHECK_APPROX(gridAt(pool, 1)->weight(2.25), 0.5f, 1e-4);
    CHECK(gridAt(pool, 1)->weight(9.0) == 1.0f);

    // the second stays where it is, the first fades, a third goes after them
    Set b;
    b.add(2, 3, 2, 2);
    b.add(3, 2, 2, 2);
    pool.set(b.positions, b.placed, b.grids, 2, 10.0);
    CHECK(gridAt(pool, 2)->box.first == 8);
    CHECK(gridAt(pool, 2)->weight(10.0) == 1.0f);
    CHECK_APPROX(gridAt(pool, 1)->weight(10.25), 0.5f, 1e-4);
    CHECK(gridAt(pool, 3)->box.first == 20);
    CHECK(gridAt(pool, 3)->weight(10.25) == 0.0f);
    pool.takeWrites();
    pool.release(10.25);
    CHECK(gridAt(pool, 1) != nullptr);

    // back before it is gone: up again from where it was
    Set c = b;
    c.add(1, 2, 2, 2);
    pool.set(c.positions, c.placed, c.grids, 3, 10.25);
    CHECK_APPROX(gridAt(pool, 1)->weight(10.25), 0.5f, 1e-4);
    CHECK(gridAt(pool, 1)->box.first == 0);
    CHECK(pool.takeWrites().empty());

    // let go for good: its slots are written as no probe, and the next grid has them
    pool.set(b.positions, b.placed, b.grids, 4, 20.0);
    pool.release(21.0);
    CHECK(gridAt(pool, 1) == nullptr);
    writes = pool.takeWrites();
    CHECK(writes.size() == 1 && writes[0].first == 0 && writes[0].count == 8 && !writes[0].probes);
    Set d = b;
    d.add(4, 2, 2, 2);
    pool.set(d.positions, d.placed, d.grids, 5, 22.0);
    CHECK(gridAt(pool, 4)->box.first == 0);
}

TEST_CASE(room_probe_pool_full) {
    RoomProbePool pool;
    Set a;
    a.add(1, 16, 16, 16);   // half of it
    a.add(2, 16, 16, 16);   // ...and the rest
    a.add(3, 2, 2, 2);      // (no room)
    pool.set(a.positions, a.placed, a.grids, 1, 0.0);
    CHECK(pool.grids().size() == 2);
    CHECK(pool.top() == RoomProbePool::SLOTS);
    Set b;
    b.add(2, 16, 16, 16);
    b.add(3, 2, 2, 2);
    pool.set(b.positions, b.placed, b.grids, 2, 0.0);   // (the first, though still fading, makes way at once)
    CHECK(gridAt(pool, 1) == nullptr);
    CHECK(gridAt(pool, 3) != nullptr && gridAt(pool, 3)->box.first == 0);
}
