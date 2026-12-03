#ifndef RT_TESTS_LEVEL_HEAVY_H
#define RT_TESTS_LEVEL_HEAVY_H
// THE PUSH RUN'S HEAVY-LEVEL RULE, one list for every level_tests file (ADR-0600, #371): the shipped levels walk
// (test_levels_playable.cpp) and the crowd and island cases (test_island_brain.cpp, test_bus_study.cpp) skip the same
// levels on push.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace leveltests {

// THE HEAVY LEVELS: over a minute each to build cold on a CI runner (measured on the 2026-09-26 macOS run:
// metro_mountain 366 s, metro_planned 323 s, island_8_weathered 168 s, island_8_saltwood 159 s, piedmont 99 s --
// with them the gate never finished inside ctest's 30 minutes, so CI was red on a timeout, not on a finding).
// island_8_rocky (tracked 2026-10-19) and island_8_nature (2026-10-21) joined them when the push runs timed out
// again: the island's cold bake is minutes, and four print cases in test_levels_playable.cpp load island_8_nature once it exists.
// Then (2026-10-22 run, cold, Linux / macOS) piedmont_roads 578 / 418 s, tree_lab 193 s (macOS), scale_lab 169 /
// 172 s -- and scale_lab grows its hero trees on EVERY load (156 s again warm), in every case that walks the levels.
// mountain_town_lab (ADR-0323, 2026-11-04) bakes island 8's weathered ground like the island levels: 1093-1134 s
// cold on Linux, two thirds of the 1800 s cap on its own, and every push run timed out from then until it joined
// (2026-11-10). The regrade it shows is unit-tested on small ground (test_regrade.cpp); the lab is the island view.
// RT_LEVEL_TESTS_SKIP_HEAVY=1 (the push workflow) leaves them out; the nightly workflow runs everything. A level that
// the push run loads for longer than kPushLoadBudget fails every_shipped_level_loads (kPushLoadBudget, test_levels_playable.cpp), naming itself: join it here.
inline bool skipHeavy() {
    const char* e = std::getenv("RT_LEVEL_TESTS_SKIP_HEAVY");
    return e && *e && std::string(e) != "0";
}
inline bool isHeavyLevel(const std::string& name) {
    static const char* kHeavy[] = {"metro_mountain.json", "metro_planned.json", "island_8_weathered.json", "piedmont.json",
                                   "island_8_rocky.json", "island_8_nature.json",
                                   "tree_lab.json", "scale_lab.json", "mountain_town_lab.json"};
    for (const char* h : kHeavy) if (name == h || (name.size() > std::strlen(h) && name.compare(name.size() - std::strlen(h), std::string::npos, h) == 0 && name[name.size() - std::strlen(h) - 1] == '/')) return true;
    return false;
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
