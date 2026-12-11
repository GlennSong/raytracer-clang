#ifndef RT_TESTS_LEVEL_HEAVY_H
#define RT_TESTS_LEVEL_HEAVY_H
// THE PUSH RUN'S HEAVY-LEVEL RULE, one rule for every level_tests file (ADR-0600, #371; since ADR-0671 the folder): the
// shipped levels walk (test_levels_playable.cpp) and the city cases (test_city_brain.cpp, test_bus_study.cpp) skip the
// same levels on push.
#include <cstdio>
#include <cstdlib>
#include <string>

#include "../src/engine/asset_root.h"   // levelFile: which folder a level is in

namespace leveltests {

// THE HEAVY LEVELS (ADR-0671): every level outside assets/levels/tests/. The tests' levels are ci_town and the small
// fixtures, built to load in seconds; the scenes (the game's cities, the web gallery) are loaded nightly to show they
// still load, and the benches in labs/ are never walked. (Was a list of seven by name, measured cold on runners:
// metro_mountain 366 s, island_8_nature's minutes of bake, mountain_town_lab 1093-1134 s, scale_lab growing its trees
// on every load -- ADR-0600.) RT_LEVEL_TESTS_SKIP_HEAVY=1 (the push workflow) leaves them out; the nightly runs the
// scenes. A test level the push run loads for longer than kPushLoadBudget fails every_shipped_level_loads: make it
// smaller, or it is not a test level.
inline bool skipHeavy() {
    const char* e = std::getenv("RT_LEVEL_TESTS_SKIP_HEAVY");
    return e && *e && std::string(e) != "0";
}
inline bool isHeavyLevel(const std::string& name) {
    if (name.rfind("tests/", 0) == 0) return false;                     // (a walked name: "tests/ci_town.json")
    if (name.find("lanelab/levels/") != std::string::npos) return false;   // (the road labs: small, walked on push)
#ifdef RT_SOURCE_DIR
    const std::string found = engine::levelFile(name, RT_SOURCE_DIR);
#else
    const std::string found = engine::levelFile(name);
#endif
    return found.find("/levels/tests/") == std::string::npos;
}
// A case that loads one level by name: true (and a printed line) when the push run leaves that level out, so the
// case returns before loading it. The nightly runs it.
inline bool skippedAsHeavy(const std::string& level) {
    if (!skipHeavy() || !isHeavyLevel(level)) return false;
    std::printf("    [levels] skipped (heavy, RT_LEVEL_TESTS_SKIP_HEAVY): %s\n", level.c_str());
    return true;
}

// A case too long for the push run whatever level it loads (ADR-0600: river_town's crowd cases simulate up to half an
// hour of the town's day, 7 min on 24 cores and past the push cap on a runner): true (and a printed line) on push, so
// the case returns at once. The nightly runs it.
inline bool nightlyOnly(const char* what) {
    if (!skipHeavy()) return false;
    std::printf("    [levels] nightly only (RT_LEVEL_TESTS_SKIP_HEAVY): %s\n", what);
    return true;
}

}  // namespace leveltests

#endif
