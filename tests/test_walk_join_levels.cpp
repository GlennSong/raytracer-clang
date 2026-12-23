// THE SHIPPED LEVELS' WALKS AND THE SIM (#306 task 4, piece 6; ADR-0480): every lanes level hands the city sim its road
// model, and what its walks are.
//
// (DELETED in piece 6 W3: the level test that set ADR-0468's comparison beside the one query -- the comparison of the
// street map's three look-ups -- placing a place, starting a walk, finishing one -- with the road model's one answer,
// RoadModel::walkJoinOn / walkJoinNear. The sim's walks now start and end at that one answer, and the street map's
// look-ups it compared against -- CitySim::walkStartNode, kerbSideLink, kerbLinkNear, the stop-short -- are deleted.)
//
//   RT_TEST_FILTER=level_every_lanes_level ./build-viewer/level_tests

#include "test_framework.h"

#include "../src/engine/procgen/city/roads/road_model.h"
#include "../src/engine/procgen/city/roads/lanes/city_producer.h"      // cityEntities: a level's lane-built cities
#include "../src/engine/procgen/city/roads/lanes/road_model_cache.h"   // obtainLevelRoadModel: the level's one road model
#include "../src/engine/bundle/bake.h"                                  // loadLevelInputs
#include "../src/engine/components.h"                                   // LevelRoadModel::builtCity
#include "../src/apps/citysim/city_sim.h"
#include "crowd_test_rig.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace engine;

// EVERY LANES LEVEL HANDS THE SIM ITS ROAD MODEL (ADR-0480; #306 piece 6, W1), whether or not it drives: the built model
// (its lane level, with the walks people will walk by) goes to the sim by the same two calls the city host makes
// (CityRenderSystem::build: LevelRoadModel::builtCity, then CitySim::setRoads), on the model the loader publishes
// (obtainLevelRoadModel, from its cache or built). Every shipped level with a lane-built city and a city sim is asked,
// and the ones that have no built model to hand are named.
TEST_CASE(level_every_lanes_level_hands_the_sim_its_road_model) {
    const std::set<std::string> inProgress;   // (Glenn's untracked levels in progress sit in the scenes' folder, not here)
    std::vector<std::filesystem::path> files;
    for (const std::filesystem::directory_entry& f : std::filesystem::directory_iterator(std::string(RT_SOURCE_DIR) + "/assets/levels/tests"))   // (the tests' levels, ADR-0671)
        if (f.path().extension() == ".json" && !inProgress.count(f.path().filename().string())) files.push_back(f.path());
    std::sort(files.begin(), files.end());
    int lanesLevels = 0, handed = 0, withWalks = 0;
    std::vector<std::string> notHanded;
    std::map<std::string, std::size_t> walksOf;   // per level handed: its walks
    for (const std::filesystem::path& p : files) {
        bundle::LevelInputs in;
        std::string err;
        if (!bundle::loadLevelInputs(p.string(), in, &err) || !in.level.contains("citysim")) continue;
        if (roads::lanes::cityEntities(in.level).empty()) continue;
        ++lanesLevels;
        const roads::lanes::LevelBuiltRoads built = roads::lanes::obtainLevelRoadModel(in, roads::lanes::levelRoadModelCacheDir());
        LevelRoadModel published;
        published.cities = built.cities;
        published.laneLevelReport = roads::lanes::describeLevelRoadModel(built);
        citysim::CitySim sim;
        sim.setRoads(published.builtCity(), published.laneLevelReport);
        const RoadModel* m = sim.roads();
        const std::size_t walks = m ? m->laneLevel.walks.size() : 0;
        handed += m ? 1 : 0;
        withWalks += walks > 0 ? 1 : 0;
        if (!m) notHanded.push_back(p.filename().string() + " (" + (built.error.empty() ? "no built model" : built.error) + ")");
        std::printf("    [lanes levels] %-24s %s; %zu walks; %s\n", p.filename().string().c_str(),
                    m ? "the sim holds its road model" : "NO ROAD MODEL", walks, built.fromCache ? "from the cache" : "built");
        for (const std::string& n : built.notes) std::printf("        note: %s\n", n.c_str());
        if (!m) continue;
        walksOf[p.filename().string()] = walks;
        // what the walks are, and how much of the sidewalks one walker can get round (the parts on foot, ADR-0466)
        const LaneGraph& G = m->laneLevel;
        std::map<std::string, uint32_t> kinds;
        for (uint32_t w = 0; w < G.walks.size(); ++w) ++kinds[m->walkKind(WalkId(w))];
        const ReachableParts parts = reachableWalks(G, m->openTo("walker").walks);
        uint32_t sidewalks = 0, inLargest = 0;
        for (uint32_t w = 0; w < G.walks.size(); ++w) {
            if (m->walkKind(WalkId(w)) != "sidewalk") continue;
            ++sidewalks;
            inLargest += parts.partOf[w] == parts.largest ? 1u : 0u;
        }
        std::printf("        ");
        for (const std::pair<const std::string, uint32_t>& k : kinds) std::printf("%u %s, ", k.second, k.first.c_str());
        std::printf("%zu lane paths; %zu parts on foot, %u of %u sidewalks (%.1f%%) in the largest\n", G.paths.size(),
                    parts.sizes.size(), inLargest, sidewalks, sidewalks ? 100.0 * inLargest / sidewalks : 0.0);
    }
    std::printf("    [lanes levels] %d levels with a lane-built city and a city sim; %d hand the sim their road model, %d with walks\n",
                lanesLevels, handed, withWalks);
    for (const std::string& n : notHanded) std::printf("        not handed: %s\n", n.c_str());
    // Every test level whose first city IS built hands it over, walks and all (ADR-0671: the tests' levels; the scenes and
    // labs are not walked here). light_rail_lab's road file does not state what the lane level needs (lane rules, junction
    // arms in ring order, every junction's control), so the loader publishes only the planned layer and it has no walks: a
    // rail lab, its roads are scenery. Measured 2026-12-10 over tests/: 5 levels, 4 handed. When a level gains its lane
    // level, take it out of the list below.
    const std::set<std::string> roadFileStatesNoLaneLevel = {"light_rail_lab.json"};
    std::set<std::string> notHandedNames;
    for (const std::string& n : notHanded) notHandedNames.insert(n.substr(0, n.find(' ')));
    CHECK(lanesLevels == 6);   // (5 -> 6, 2026-12-22: ci_town_hot, ci_town in a hot climate)
    CHECK(handed == 5 && withWalks == handed);
    CHECK(notHandedNames == roadFileStatesNoLaneLevel);
    CHECK(walksOf.count("ci_town.json") == 1u && walksOf["ci_town.json"] > 0u);   // (the test city: 730 walks at ADR-0671)
}

// A WALKER'S LINE NEVER DOUBLES BACK (ADR-0701; Glenn, 2026-12-13: "the green agent line moving around in circles around
// the corners of the sidewalks"). Over four minutes of ci_town every route walked is posed end to end the way the brain
// overlay draws it (CitySim::walkPoses, half a metre a pose), and every sharp turn back (more than 120 degrees between
// two half-metre moves) is counted -- unless the route's own steps turn back there (a block's acute corner, a cul-de-sac's
// turning circle: the way itself goes back). Corner walks laid off the sidewalks' ends (#423) made one at nearly every
// corner: 29 over 31 routes before the join easing and the corner stubs went.
TEST_CASE(level_walker_lines_never_double_back) {
    crowdtest::LoadedCrowd lc("ci_town.json");
    CHECK(lc.ok);
    if (!lc.ok) return;
    constexpr Real kStep = 1.0 / 60.0;
    constexpr Real kPose = 0.5;
    constexpr Real kNearJoin = 3.0;   // m: a turn this near a step's end is the join's
    const int ticks = static_cast<int>(4 * 60 / kStep);
    std::set<std::pair<int, uint32_t>> seen;   // (agent, its trip): each route posed once
    int routes = 0, reversals = 0, routesOwn = 0;
    for (int t = 0; t < ticks; ++t) {
        lc.city.step(lc.world, kStep);
        if (t % 600 != 0) continue;   // (every ten seconds)
        const citysim::CitySim& sim = lc.city.sim();
        const LaneGraph& G = sim.roads()->laneLevel;
        for (int i = 0; i < static_cast<int>(sim.agents().size()); ++i) {
            const citysim::Agent& a = sim.agents()[static_cast<std::size_t>(i)];
            if (!citysim::CitySim::onRoute(a) || !seen.insert({i, a.trips}).second) continue;
            ++routes;
            // (a step's heading a metre in from its start, and a metre short of its end)
            const auto heading = [&](int q, bool atEnd) {
                const roads::WalkStep& st = a.route.steps[static_cast<std::size_t>(q)];
                const Real sgn = st.forward ? 1.0 : -1.0, in = std::min(Real(1), std::fabs(st.to - st.from));
                const Vec2 v = atEnd ? G.pointAt(st.walk, st.to) - G.pointAt(st.walk, st.to - sgn * in)
                                     : G.pointAt(st.walk, st.from + sgn * in) - G.pointAt(st.walk, st.from);
                const Real l = v.length();
                return l > 1e-6 ? v * (1.0 / l) : Vec2(0, 0);
            };
            const auto routeTurnsBack = [&](int leg, Real d) {
                const int steps = static_cast<int>(a.route.steps.size());
                const roads::WalkStep& st = a.route.steps[static_cast<std::size_t>(leg)];
                int from = -1;
                if (d < kNearJoin && leg > 0) from = leg - 1;
                else if (d > std::fabs(st.to - st.from) - kNearJoin && leg + 1 < steps) from = leg;
                if (from < 0) return false;
                const Vec2 u = heading(from, true), v = heading(from + 1, false);
                return u.x * v.x + u.y * v.y < -0.5;
            };
            std::vector<Vec2> pts;
            std::vector<std::pair<int, Real>> at;   // (each pose's step and metres along it)
            sim.walkPoses(i, kPose, [&](const citysim::Agent& c) {
                if (!pts.empty() && (c.pos - pts.back()).length() <= 0.2) return;
                pts.push_back(c.pos);
                at.push_back({c.leg, c.distOnLeg});
            });
            for (std::size_t k = 2; k < pts.size(); ++k) {
                const Vec2 u = pts[k - 1] - pts[k - 2], v = pts[k] - pts[k - 1];
                const Real cosTurn = (u.x * v.x + u.y * v.y) / (u.length() * v.length());
                if (cosTurn >= -0.5) continue;
                if (routeTurnsBack(at[k - 1].first, at[k - 1].second)) {
                    ++routesOwn;
                    continue;
                }
                if (reversals < 8)
                    std::printf("    [lines] agent %d doubles back at %.1f %.1f (step %d, %.1f m along)\n", i, pts[k - 1].x,
                                pts[k - 1].y, at[k - 1].first, at[k - 1].second);
                ++reversals;
            }
        }
    }
    std::printf("    [lines] %d routes posed, %d sharp turns back (and %d where the route itself turns back)\n", routes,
                reversals, routesOwn);
    CHECK(routes >= 20);
    CHECK(reversals == 0);
}
