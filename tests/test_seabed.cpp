// THE SEABED (ADR-0631, procgen/terrain.cpp): with island.seabed on, the sea floor is a beach's concave profile across
// the shelf, the continental slope and the ocean floor, with bars and reefs -- and the LAND is exactly as it was, so
// the coast, the beaches and the lots stay where they are.
#include "test_framework.h"
#include "../src/engine/level_params.h"
#include "../src/engine/procgen/terrain.h"
#include "../src/engine/procgen/noise.h"
#include "../src/engine/procgen/hydrology.h"

#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>

using namespace engine;

namespace {
// island_8's terrain block, without the parts that bake (rivers, erosion, the weather): the base height is the shape
uint32_t island8Seed() {
    std::ifstream f(std::string(RT_SOURCE_DIR) + "/assets/levels/island_8_nature.json");
    return nlohmann::json::parse(f)["terrain"].value("seed", 0u);
}
TerrainParams island8(bool seabed) {
    std::ifstream f(std::string(RT_SOURCE_DIR) + "/assets/levels/island_8_nature.json");
    nlohmann::json level = nlohmann::json::parse(f);
    nlohmann::json t = level["terrain"];
    for (const char* k : {"rivers", "erode", "erodeDroplets", "weather", "forest", "groundCover", "trails", "cdlod", "settled"}) t.erase(k);
    if (seabed) t["island"]["seabed"] = nlohmann::json::object();
    else t["island"].erase("seabed");
    return readTerrainParams(t);
}
}  // namespace

TEST_CASE(the_seabed_leaves_the_land_exactly_as_it_was) {
    const TerrainParams off = island8(false), on = island8(true);
    CHECK(on.island.seabed.on && !off.island.seabed.on);
    const Noise noise(island8Seed());
    int land = 0, sea = 0, deeper = 0;
    for (double z = -10000; z <= 10000; z += 97.0)
        for (double x = -10000; x <= 10000; x += 97.0) {
            const double a = terrainBaseHeight(off, noise, x, z), b = terrainBaseHeight(on, noise, x, z);
            if (islandLand(off, noise, x, z) > 0.0) {
                ++land;
                CHECK(a == b);   // byte for byte
            } else {
                ++sea;
                if (b < a - 1.0) ++deeper;
                CHECK(b < 0.7);   // (the sea floor never stands above the water but for the coast's small noise)
            }
        }
    CHECK(land > 5000 && sea > 5000);
    CHECK(deeper > sea / 2);   // the open sea is the ocean now, not 45 m of flat shelf
}

TEST_CASE(the_seabed_is_a_shelf_a_slope_and_an_ocean_with_bars_and_reefs) {
    const TerrainParams p = island8(true);
    const TerrainParams::Island::Seabed& S = p.island.seabed;
    const Noise noise(island8Seed());
    // out from the centre to the west-south-west, past the coast: depth by distance offshore
    const double dx = -0.906, dz = 0.423;
    double coast = -1;
    for (double r = 0; r < 20000 && coast < 0; r += 5) if (islandLand(p, noise, dx * r, dz * r) <= 0.0) coast = r;
    CHECK(coast > 2000);
    auto at = [&](double off) { const double r = coast + off; return terrainBaseHeight(p, noise, dx * r, dz * r); };
    CHECK(at(30) > -4.0 && at(30) < 0.5);                       // the beach face
    CHECK(at(S.shelfWidth) < -0.6 * p.island.shelfDepth);      // the shelf's edge
    CHECK(at(S.shelfWidth + S.slopeWidth + 2000) < -0.9 * S.oceanDepth);   // the ocean floor
    CHECK(at(40000) < -0.9 * S.oceanDepth);                     // past the old +-10 km too
    // bars: along most rays out from the island, somewhere between the beach and the second bar's offshore distance
    // the floor rises again going out (a crest with a trough shoreward of it) -- not on every ray, as the bars are
    // broken along the shore. (Measured against islandOffshore, the distance the profile is laid out by.)
    int withBar = 0;
    for (int k = 0; k < 16; ++k) {
        const double a = k * 3.14159265358979 / 8.0, ex = std::cos(a), ez = std::sin(a);
        double c = -1;
        for (double r = 0; r < 20000 && c < 0; r += 5) if (islandLand(p, noise, ex * r, ez * r) <= 0.0) c = r;
        bool bar = false;
        double prev = 1e9;
        for (double o = 20; o < 900 && !bar; o += 3) {
            const double x = ex * (c + o), z = ez * (c + o);
            const double d = islandOffshore(p, noise, x, z);
            if (d < S.barFirst * 0.5 || d > S.barFirst * S.barGrowth * 1.6) continue;
            const double hh = terrainBaseHeight(p, noise, x, z);
            if (prev < 1e8 && hh > prev + 0.05) bar = true;
            prev = hh;
        }
        withBar += bar;
    }
    CHECK(withBar >= 8);
    // reefs: over the shelf some floor stands within a few metres of the surface, far from the beach
    int reef = 0;
    for (double z = -10000; z <= 10000; z += 53.0)
        for (double x = -10000; x <= 10000; x += 53.0) {
            const double o = islandOffshore(p, noise, x, z);
            if (o > S.reefFrom + 150 && o < S.reefTo - 300 && terrainBaseHeight(p, noise, x, z) > -S.reefTop - 1.5) ++reef;
        }
    CHECK(reef > 20);
}

// AN ISLAND ON A SEA THAT IS NOT AT 0 (ADR-0803; ci_town's is at -8 m): it stands on its level's own sea, is under water all
// round, and well inside it the ground is the plain relief, which is what keeps a town where it was
namespace {
nlohmann::json readJson(const std::string& path) {
    std::ifstream f(std::string(RT_SOURCE_DIR) + path);
    return nlohmann::json::parse(f);
}
nlohmann::json ciTownGround() { return readJson("/assets/lanelab/planned/ci_town_lanelab.json")["terrain"]["base"]; }
}  // namespace

TEST_CASE(an_island_stands_on_its_levels_own_sea) {
    nlohmann::json t = ciTownGround(), bare = t;
    bare.erase("island");
    const TerrainParams isle = readTerrainParams(t), plain = readTerrainParams(bare);
    const Noise noise(t.value("seed", 0u));
    CHECK(isle.island.on && isle.seaLevel < -1.0);
    for (double a = 0.0; a < 6.283; a += 0.05) {
        for (double r = 0.0; r <= 500.0; r += 50.0) {   // the town, inside its ring
            const double x = r * std::cos(a), z = r * std::sin(a);
            CHECK(std::fabs(terrainBaseHeight(isle, noise, x, z) - terrainBaseHeight(plain, noise, x, z)) < 0.01);
        }
        const double half = isle.size * 0.5;   // nowhere does the land reach the edge of the ground
        CHECK(terrainBaseHeight(isle, noise, half * std::cos(a), half * std::sin(a)) < isle.seaLevel);
    }
}

// the city's ground grid is built from the road file's copy of the ground, the country round it from the level's: were they
// two grounds, the mountain would stand on one side of the seam only
TEST_CASE(ci_towns_road_file_and_level_stand_on_one_ground) {
    const nlohmann::json level = readJson("/assets/levels/tests/ci_town.json"), roads = ciTownGround();
    for (const auto& [key, value] : roads.items()) {
        if (key == "cdlod") continue;   // (how it is drawn)
        CHECK((key == "seaLevel" ? level["water"][key] : level["terrain"][key]) == value);
    }
}

TEST_CASE(a_river_that_rises_part_way_keeps_its_course) {
    nlohmann::json t = ciTownGround(), whole = t;
    whole["rivers"]["courses"][0].erase("rises");
    const auto part = readTerrainParams(t).hydro, all = readTerrainParams(whole).hydro;
    CHECK(part && all && part->rivers().size() == 1 && all->rivers().size() == 1);
    const River &p = part->rivers()[0], &a = all->rivers()[0];
    CHECK(p.nodes.size() < a.nodes.size() && p.nodes.front().width < 3.0);   // a stream at its source
    const std::size_t skip = a.nodes.size() - p.nodes.size();
    for (std::size_t k = p.nodes.size() / 2; k < p.nodes.size(); ++k) {
        CHECK((p.nodes[k].p - a.nodes[skip + k].p).length() < 1e-6);
        CHECK(std::fabs(p.nodes[k].width - a.nodes[skip + k].width) < 1e-6);
    }
}
