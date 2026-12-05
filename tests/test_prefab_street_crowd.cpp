// THE TEST STREET's CROWD (#377 / prefab_street): its main street and cross street are a lanes graph the level names
// (assets/lanelab/prefab_street.json), so the city's walkers have walks to walk -- they spawned nobody on the street the
// Lua drew -- and its hand-drawn blocks (citysim.blocks) are still its own: the same buildings on them as before.
#include "test_framework.h"

#include "crowd_test_rig.h"
#include "../src/engine/procgen/city/building_records.h"

#include <cstdio>
#include <cstdlib>
#include <string>

using namespace engine;

TEST_CASE(prefab_street_has_walks_and_walkers_on_its_own_blocks) {
    // (RT_PREFAB_STREET_LEVEL: another copy of the level, to compare -- the one before its roads, say)
    const char* other = std::getenv("RT_PREFAB_STREET_LEVEL");
    crowdtest::LoadedCrowd lc(other ? other : "prefab_street.json");
    int buildings = 0;
    lc.world.each<CityBuildings>([&](Entity, CityBuildings& c) { buildings += static_cast<int>(c.records.size()); });
    std::printf("    [prefab street] %d buildings\n", buildings);
    CHECK(lc.ok);
    if (!lc.ok) return;
    const citysim::CitySim& sim = lc.city.sim();
    const int walkers = static_cast<int>(sim.agents().size());
    const int streetPoints = sim.walkPoints().streetNodeCount();
    // (where they are: the walkers near the street's crossing, the rain spots' corner)
    int nearCrossing = 0;
    for (const citysim::Agent& a : sim.agents())
        if (std::abs(a.pos.x) < 80.0 && std::abs(a.pos.y) < 60.0) ++nearCrossing;
    std::printf("    [prefab street] %d buildings, %d street walk points, %d walkers (%d within the crossing's 80 m)\n", buildings,
                streetPoints, walkers, nearCrossing);
    CHECK(streetPoints > 20);
    CHECK(walkers >= 8);
    CHECK(nearCrossing >= 1);
    CHECK(buildings >= 32);   // (the hand-drawn blocks keep their buildings: 32 before the roads, 32 after)
}
