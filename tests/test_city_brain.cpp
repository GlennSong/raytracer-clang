// THE BRAIN RUNS A WHOLE CITY (ADR-0496; the one-brain plan, step 4; on ci_town since ADR-0670): a level with every
// household run by the agent brain (citysim.brainPeople -1, set here before the city is built), its households driving
// their own cars (ADR-0533), and the player standing away from its towns, so the brain's attention (ADR-0493) has most of
// the city far: far drives on the clock, their cars away (ADR-0516..0518).
//
// What it measures: how many people, how long the brain takes to start, what a tick costs, how many are far, and
// whether their days go on -- out, to work inside their shift, nobody at a shut place, nothing erring.
//
// The level is ci_town (a city and a town on a spur, town and regional bus lines, a rail loop: ADR-0670), small enough
// for push CI. RT_BRAIN_LEVEL=island_8_nature.json runs the island instead (the scale study: 113k people; heavy, its
// lots baked first with rt_bake), with its own pins below.
//
//   RT_TEST_FILTER=level_city_brain ./build-viewer/level_tests   (RT_BRAIN_MINUTES: how many minutes, default 5)

#include "test_framework.h"

#include "crowd_test_rig.h"
#include "level_heavy.h"
#include "../src/sim_phase.h"
#include "../src/apps/citysim/city_car.h"
#include "../src/apps/citysim/trip_plan.h"
#include "../src/apps/citysim/scripting/travel_lua.h"
#include "../src/engine/script_assets.h"
#include "../src/engine/scripting/script_vm.h"
#include "../src/hash.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string>

using namespace engine;

namespace {

constexpr Real kStep = 1.0 / 60.0;

double residentMb() {
    std::ifstream f("/proc/self/status");
    std::string key;
    while (f >> key) {
        if (key == "VmRSS:") {
            double kb = 0;
            f >> kb;
            return kb / 1024.0;
        }
        std::getline(f, key);
    }
    return 0;
}


// THE LEVEL (ADR-0670): ci_town unless RT_BRAIN_LEVEL names another; where the player stands (away from the most
// people, so most are far: on ci_town in its wood, out of both towns) and how many bus lines its road file lays (towns' own and the regional pair)
struct BrainLevel { std::string file; engine::Vec2 player; std::size_t busLines; };
BrainLevel brainLevel() {
    const char* lv = std::getenv("RT_BRAIN_LEVEL");
    const std::string f = lv ? std::string(lv) : std::string("ci_town.json");
    if (f == "island_8_nature.json") return {f, engine::Vec2(-4057.9, -439.6), 32u};   // (Saltwood; 30 local + X1, X2)
    return {f, engine::Vec2(-750.0, -550.0), 3u};   // (the wood, ~900 m from the city, 1.8 km from Southby; 1 local + X1, X2)
}

// STAND THE PLAYER THERE: the city's step centres its attention on the player's own body each tick (CityRenderSystem:
// the ControlledBy entity), over any setTierCenter -- so the body is what moves (on the island the level's spawn was
// already in Saltwood, and the difference never showed; ci_town spawns downtown, ADR-0670)
void standPlayerAt(engine::World& world, engine::Vec2 at) {
    world.each<engine::Transform, engine::ControlledBy>([&](engine::Entity, engine::Transform& t, engine::ControlledBy&) {
        t.position.x = at.x;
        t.position.z = at.y;
    });
}

}  // namespace

TEST_CASE(level_city_brain_runs_every_household) {
    const BrainLevel lv = brainLevel();
    if (leveltests::skippedAsHeavy(lv.file)) return;   // a heavy level: nightly only (ADR-0600)
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    crowdtest::LoadedCrowd lc(lv.file, [](CitySimConfig& c) { c.brainPeople = -1; });
    const double loadS = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr && bp->hasResident());
    if (!bp || !bp->hasResident()) return;
    citysim::CityBrain& b = *bp;
    std::printf("    [brain] loaded and built in %.1f s; %d brain people of the sim's %zu agents, %zu cars, %zu markers; %.0f MB\n",
                loadS, b.residentCount(), sim.agents().size(), b.cars().size(), b.markers().size(), residentMb());
    // THE TOWNS' OWN BUS LINES AND THE REGIONAL PAIR (ADR-0574, laid by `lanes_tool buslines <level> --towns --regional`:
    // the level's pin in brainLevel()): held, every leg driven by the fleet's bus
    if (sim.driving()) {
        const driving::Driving& d = *sim.driving();
        const int busClass = d.vehicleClasses().indexOf("bus");
        CHECK(busClass >= 0);
        std::size_t stops = 0;
        for (const engine::ModelBusLine& bl : d.model()->busLines) stops += bl.calls.size();
        const std::vector<std::string> faults = busClass >= 0 ? d.busLineProblems(static_cast<uint32_t>(busClass)) : std::vector<std::string>();
        std::printf("    [brain] bus lines %zu (%zu stops), %zu faults; buses %u\n", d.model()->busLines.size(), stops, faults.size(),
                    sim.drivingHost().counts().buses);
        for (const std::string& f : faults) std::printf("    [brain]   %s\n", f.c_str());
        CHECK(d.model()->busLines.size() == lv.busLines);
        CHECK(faults.empty());
        CHECK(sim.drivingHost().counts().buses > 0u);
    }
    // THE WAYS CHOSEN (ADR-0689): every plan's choice, the last word of its reason, and one reason a car was weighed in
    std::map<std::string, int> chosen;
    std::vector<std::string> carWeighed;
    b.watchPlans([&](engine::Vec2, engine::Vec2, const std::string& why) {
        const std::size_t colon = why.rfind(": ");
        ++chosen[colon == std::string::npos ? std::string("(none)") : why.substr(colon + 2)];

        if (carWeighed.size() < 4 && why.find(", car ") != std::string::npos && why.find("no car") == std::string::npos &&
            why.find("in use") == std::string::npos)
            carWeighed.push_back(why);
    });
    const engine::Vec2 player = lv.player;
    const int ticksPerMinute = static_cast<int>(60.0 / kStep + 0.5);
    // (5 minutes nightly; 1 on push, ADR-0670: the whole sim runs, ~10 min of a push job spared)
    const int minutes = std::getenv("RT_BRAIN_MINUTES") ? std::atoi(std::getenv("RT_BRAIN_MINUTES"))
                                                        : leveltests::skipHeavy() ? 1 : 5;
    double stepMs = 0, stepWorst = 0;
    // THE FAR CAR TIER (ADR-0516..0518), looked at every minute: no car away is drawn but on the clock (ADR-0738), every car away is a far driver's,
    // and no far person on a leg by car has their car on the road
    int awayDrawn = 0, awayNotDriving = 0, farOnRoad = 0, mostOnRoad = 0;
    for (int minute = 1; minute <= minutes; ++minute) {
        for (int t = 0; t < ticksPerMinute; ++t) {
            standPlayerAt(lc.world, player);
            sim.setTierCenter(player);
            const std::chrono::steady_clock::time_point s0 = std::chrono::steady_clock::now();
            lc.city.step(lc.world, kStep);
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count();
            stepMs += ms;
            stepWorst = std::max(stepWorst, ms);
        }
        int away = 0, onRoad = 0;
        lc.world.each<citysim::CityCarKept>([&](engine::Entity e, citysim::CityCarKept& k) {
            const int holder = k.heldBy < static_cast<citysim::brain::AgentId>(b.residentCount()) ? static_cast<int>(k.heldBy) : -1;
            const bool far = holder >= 0 && b.residentFar(holder);
            const std::string st = holder >= 0 ? b.stateName(holder) : std::string();
            const bool carLeg = st == "pulling_out" || st == "driving" || st == "parking";
            if (k.phase == citysim::CityCarPhase::Away) {
                ++away;
                // (drawn only on the clock, along its drive's route, since ADR-0738: this counted those too, and was red
                // at five minutes from then until ADR-0747)
                awayDrawn += lc.world.has<citysim::CityCarPose>(e) && !lc.world.has<citysim::CityCarOnClock>(e) ? 1 : 0;
                awayNotDriving += far && st == "driving" ? 0 : 1;
            }
            onRoad += lc.world.has<citysim::CityCarOnLane>(e) ? 1 : 0;
            farOnRoad += far && carLeg && lc.world.has<citysim::CityCarOnLane>(e) ? 1 : 0;
        });
        mostOnRoad = std::max(mostOnRoad, onRoad);
        const citysim::CityBrainCounts& c = b.counts();
        std::printf("    [brain] %2d min: cars on the road %d, away %d | trips by car %u, far drives %u (stood in their space %u, "
                    "given up %u) | lowered driving %u, raised mid-drive %u (no room yet %u, at the start %u) | away and drawn %d, "
                    "away and not a far driver's %d, a far driver's on the road %d\n",
                    minute, onRoad, away, c.tripsBegun, c.drivenByClock, c.farParked, c.awayLeft, c.loweredDriving,
                    c.raisedOnRoute, c.raiseWaited, c.raisedAtStart, awayDrawn, awayNotDriving, farOnRoad);
        {
            // WHAT THE DRIVING COSTS a tick (ADR-0533): its model, the measurements watching it, the hand-over after it
            const citysim::DrivingHost::Cost& dc = sim.drivingHost().cost();
            const double n = static_cast<double>(std::max<uint64_t>(1, dc.ticks));
            std::printf("    [brain] %2d min: the driving %.3f ms a tick (worst %.3f), watching it %.3f, the hand-over %.3f (worst "
                        "%.3f), over %llu ticks\n",
                        minute, dc.modelMs / n, dc.modelWorstMs, dc.watchMs / n, dc.hostMs / n, dc.hostWorstMs,
                        static_cast<unsigned long long>(dc.ticks));
        }
        std::printf("    [brain] %2d min: %05.2f h | %s | the day: set out %u, arrived %u, nowhere %u, no way %u, at a shut "
                    "place %u, at work %u (%u outside the shift) | brain %.3f ms a tick (worst %.3f), the whole step %.3f ms "
                    "(worst %.3f) | %.0f MB\n",
                    minute, sim.clockHours(), b.attentionText().c_str(), c.daySetOut, c.dayArrivals, c.dayNowhere, c.dayNoWay,
                    c.dayArrivedShut, c.dayToWork, c.dayToWorkOffShift, b.cost().ms / std::max<uint64_t>(1, b.cost().ticks),
                    b.cost().worstMs, stepMs / (static_cast<double>(minute) * ticksPerMinute), stepWorst, residentMb());
        // WHAT SETTING OUT COSTS (ADR-0689: a way chosen by estimate): the choice of place and the plan together
        std::printf("    [brain] %2d min: set-outs %u, %.2f ms each (worst %.2f); planner calls %llu, %.3f ms each\n", minute,
                    c.daySetOut, b.cost().setOutMs / std::max<uint32_t>(1, c.daySetOut), b.cost().worstSetOutMs,
                    static_cast<unsigned long long>(b.cost().plans), b.cost().planMs / std::max<double>(1, static_cast<double>(b.cost().plans)));
        // THE AGENDA'S CHOICES (ADR-0688): firm entries put off an hour, loose ends gone out for
        std::printf("    [brain] %2d min: put off %u, loose ends %u\n", minute, c.dayPutOff, c.dayLooseEnds);
        // CHECK-INS (ADR-0690): who was found running late, by the state they were in, and the changes of way
        {
            const citysim::brain::BrainCounts& mc = b.machine()->counts();
            const citysim::brain::BrainTable& tb = b.machine()->table();
            std::string line;
            for (std::size_t st = 0; st < tb.states.size(); ++st)
                if (mc.lateIn[st] > 0) line += " " + tb.states[st].name + " " + std::to_string(mc.lateIn[st]);
            std::printf("    [brain] %2d min: running late:%s; went on another way %llu\n", minute,
                        line.empty() ? " none" : line.c_str(), static_cast<unsigned long long>(mc.lateWayChanged));
        }
        // THE PLANNING QUEUE (ADR-0529): waiting now, the most, the longest wait, served
        std::printf("    [brain] %2d min: waiting to plan %llu (at most %llu), the longest wait %.1f s, served %llu\n", minute,
                    static_cast<unsigned long long>(b.cost().planQueueNow), static_cast<unsigned long long>(b.cost().planQueueMost),
                    b.cost().planWaitWorstS, static_cast<unsigned long long>(b.cost().planServed));
    }
    {
        {   // WHERE THE PLANS COME FROM (ADR-0529's count): each kind's number, its time in all and its dearest
            const citysim::brain::BrainCounts& mc = b.machine()->counts();
            std::string line;
            for (int k = 0; k < citysim::brain::BrainCounts::kPlanWhyCount; ++k)
                line += std::string(k ? "; " : "") + citysim::brain::planWhyName(k) + " " + std::to_string(mc.planWhy[k].n) + " (" +
                        std::to_string(mc.planWhy[k].ms).substr(0, 7) + " ms, worst " + std::to_string(mc.planWhy[k].worstMs).substr(0, 5) + ")";
            const citysim::CityBrainCost& bc = b.cost();
            std::printf("    [brain] plans by why: %s | far walks' routes %llu (%.1f ms, worst %.2f); raised drivers' cars %llu (%.1f ms, worst %.2f); planner calls %llu (%.1f ms); %llu ticks\n",
                        line.c_str(), static_cast<unsigned long long>(bc.farWalkRoutes.n), bc.farWalkRoutes.ms, bc.farWalkRoutes.worstMs,
                        static_cast<unsigned long long>(bc.raisedCars.n), bc.raisedCars.ms, bc.raisedCars.worstMs,
                        static_cast<unsigned long long>(bc.plans), bc.planMs, static_cast<unsigned long long>(bc.ticks));
            // (the review's P2-6/P2-7, measured: ADR-0747)
            std::printf("    [brain] far drives' routes %llu (%.1f ms, worst %.2f); searches for spaces near %llu (%.1f ms, worst %.2f)\n",
                        static_cast<unsigned long long>(bc.farDriveRoutes.n), bc.farDriveRoutes.ms, bc.farDriveRoutes.worstMs,
                        static_cast<unsigned long long>(bc.spaceSearches.n), bc.spaceSearches.ms, bc.spaceSearches.worstMs);
            // (the review's P3-9/P3-10, measured: ADR-0759)
            const citysim::BusRiders::Counts& rc = sim.buses().counts();
            std::printf("    [brain] household cars' walks: tickCars %llu (%.1f ms, worst %.2f), followCars %llu (%.1f ms, worst %.2f); "
                        "bus riders' ticks %llu (%.1f ms, worst %.2f)\n",
                        static_cast<unsigned long long>(bc.tickCars.n), bc.tickCars.ms, bc.tickCars.worstMs,
                        static_cast<unsigned long long>(bc.followCars.n), bc.followCars.ms, bc.followCars.worstMs,
                        static_cast<unsigned long long>(rc.ticks), rc.tickMs, rc.worstTickMs);
        }
        // WHY THE PEOPLE STANDING OUTSIDE STAND (ADR-0539): by where their day went, near and far
        for (const std::pair<const std::string, std::pair<int, int>>& w : b.standingWhy())
            std::printf("    [%s] standing outside: %d near, %d far: %s\n", "brain", w.second.first, w.second.second, w.first.c_str());
        std::printf("    [brain] park visits with no seat or group of their own: %u given a seat in the park, %u out of sight there\n",
                    b.counts().parkSeated, b.counts().parkOutOfSight);
    }
    const citysim::CityBrainCounts& c = b.counts();
    std::printf("    [brain] the brain's cost: %s\n", b.cost().describe().c_str());
    std::printf("    [brain] the machine's last error: %s\n", b.machine()->lastError());
    std::printf("    [brain] the tick's plans at once (ADR-0560): later events answered after the batch %llu\n",
                static_cast<unsigned long long>(b.machine()->counts().planDeferredEvents));
    std::printf("    [brain] spaces chosen near the end (fluid days step 4): chosen %llu, not the plan's %llu, none free %llu\n",
                static_cast<unsigned long long>(b.machine()->counts().spacesChosenNear),
                static_cast<unsigned long long>(b.machine()->counts().spacesMovedNear),
                static_cast<unsigned long long>(b.machine()->counts().noSpaceNear));
    std::printf("    [brain] places looked at again near the end: %llu, found closed %u, changed for another %llu\n",
                static_cast<unsigned long long>(b.machine()->counts().placesCheckedNear), b.counts().placesClosedNear,
                static_cast<unsigned long long>(b.machine()->counts().placesChangedNear));
    std::printf("    [brain] at the end: arrivals %llu, plans %llu, no plans %llu, errors %llu, refused %llu\n",
                static_cast<unsigned long long>(b.machine()->counts().arrivals),
                static_cast<unsigned long long>(b.machine()->counts().plans),
                static_cast<unsigned long long>(b.machine()->counts().noPlans),
                static_cast<unsigned long long>(b.machine()->counts().errors),
                static_cast<unsigned long long>(b.machine()->counts().refused));
    // BY TRAIN (step 4f): the level's rail (ci_town's loop round the city; the island's between its towns). Whose plan
    // now has a train in it, an example, and the near riders the train riders carried.
    int byTrain = 0;
    std::string example;
    for (int who = 0; who < b.residentCount(); ++who) {
        const std::string plan = b.planText(who);
        if (plan.find("train>") == std::string::npos) continue;
        if (byTrain++ == 0) example = plan + " (" + b.planReason(who) + ")";
    }
    // WITH A CHANGE (ADR-0574): whose plan rides two or more lines (a local bus to the regional one, a bus to a train)
    int changes = 0, byBus = 0;
    std::string changeExample;
    for (int who = 0; who < b.residentCount(); ++who) {
        const std::string plan = b.planText(who);
        int rides = 0;
        for (const char* w : {"bus>", "train>"})
            for (std::size_t at = plan.find(w); at != std::string::npos; at = plan.find(w, at + 1)) ++rides;
        byBus += plan.find("bus>") != std::string::npos ? 1 : 0;
        if (rides >= 2 && changes++ == 0) changeExample = plan;
    }
    std::printf("    [brain] by bus: %d people's plans ride a bus; %d ride two lines or more, e.g. %s\n", byBus, changes,
                changeExample.c_str());
    const citysim::TrainRiders::Counts& tc = sim.trainRiders().counts();
    std::printf("    [brain] trains: %zu lines, %zu stations; %d people's plans go by train, e.g. %s; near riders: %u went "
                "in, %u came out; the riders: boarded %llu, got off %llu, a full train left someone %llu times\n",
                sim.rail().lines().size(), sim.trainRiders().stations().size(), byTrain, example.c_str(), c.trainWaits,
                c.trainRides, static_cast<unsigned long long>(tc.boardings), static_cast<unsigned long long>(tc.alightings),
                static_cast<unsigned long long>(tc.leftFull));
    // THE BUSES AND THEIR RIDERS (ADR-0574)
    {
        const citysim::BusRiders::Counts& rc = sim.buses().counts();
        std::printf("    [brain] buses %u; %llu stops called at; their legs took %.2f times their free-flow time; riders: %llu waits, "
                    "%llu boardings, %llu got off, a full bus left someone %llu times; residents rode %u times (%u waits, %u of them seated)\n",
                    sim.drivingHost().counts().buses, static_cast<unsigned long long>(sim.drivingHost().counts().busCalls),
                    sim.drivingHost().counts().busFreeFlow > 0 ? sim.drivingHost().counts().busDriven / sim.drivingHost().counts().busFreeFlow : 0.0,
                    static_cast<unsigned long long>(rc.waits), static_cast<unsigned long long>(rc.boardings),
                    static_cast<unsigned long long>(rc.alightings), static_cast<unsigned long long>(rc.leftFull), c.busRides, c.busWaits,
                    c.busWaitSeated);
        const citysim::DrivingCounts& dc = sim.drivingHost().counts();
        std::printf("    [brain] the buses' far tier: %u far now; lowered %llu, raised %llu (waited for room %llu); far calls %llu\n",
                    dc.busesFar, static_cast<unsigned long long>(dc.busLowered), static_cast<unsigned long long>(dc.busRaised),
                    static_cast<unsigned long long>(dc.busRaiseWaited), static_cast<unsigned long long>(dc.busFarCalls));
        // (ADR-0575: who is waiting for a bus now, and of them who sits on a seat at their stop)
        int waiting = 0, sitting = 0, walkingToSeat = 0;
        for (int who = 0; who < b.residentCount(); ++who) {
            if (b.stateName(who) != "waiting") continue;
            ++waiting;
            const int ag = b.residentAgent(who);
            if (sim.seatedOn(ag)) ++sitting;
            else if (sim.agents()[static_cast<std::size_t>(ag)].seatPhase == 1) ++walkingToSeat;
        }
        std::printf("    [brain] waiting for a bus now: %d, %d of them seated, %d walking to a seat\n", waiting, sitting, walkingToSeat);
        // (ADR-0576: the spot book -- its groups, the spots the city knows, how many are held now, and how often one is
        // taken a tick)
        const engine::SpotBook& book = sim.spotBook();
        std::printf("    [brain] spot book: %zu groups, %zu city spots, %zu held now; %llu taken in %d ticks (%.2f a tick)\n",
                    book.groups(), sim.spots().size(), book.booked(), static_cast<unsigned long long>(book.books()),
                    minutes * ticksPerMinute, static_cast<double>(book.books()) / std::max(1, minutes * ticksPerMinute));
        if (minutes >= 3) CHECK(sim.drivingHost().counts().busCalls > 0u);   // (a first call takes a few minutes)
    }
    {
        std::string line;
        for (const std::pair<const std::string, int>& e : chosen) line += " " + e.first + " " + std::to_string(e.second);
        std::printf("    [brain] ways chosen:%s\n", line.c_str());
        for (const std::string& w : carWeighed) std::printf("    [brain]   e.g. %s\n", w.c_str());
    }
    b.watchPlans(nullptr);
    CHECK(b.residentCount() > static_cast<int>(sim.agents().size()) * 9 / 10);   // (the brain runs nearly everyone)
    // THE ISLAND DRIVES (ADR-0533): its households have cars in kerb spaces, and the far car tier holds
    std::printf("    [brain] cars: %zu household cars; the most on the road at once %d\n", b.cars().size(), mostOnRoad);
    CHECK(!b.cars().empty());
    // (a plan by car is driven: ci_town's first five minutes may have none worth it -- its one drive, by the routes'
    // pricing, was 411 m, 6.9 min against a 7.4 min walk; by estimate that walk is 6.9 min and walked, ADR-0689)
    if (minutes >= 3 && chosen["car"] > 0) CHECK(c.drivenByClock > 0u);
    CHECK(awayDrawn == 0 && awayNotDriving == 0 && farOnRoad == 0);
    CHECK(c.raisedAtStart == 0u);
    CHECK(b.farCount() > b.residentCount() / 2);                                 // (most of the city is far)
    CHECK(c.dayArrivals > 0u);
    CHECK(c.dayArrivedShut == 0u && c.dayToWorkOffShift == 0u);
    CHECK(b.machine()->counts().errors == 0u && b.machine()->counts().refused == 0u);
}

// A WAY IS CHOSEN BY ESTIMATE (ADR-0689): a leg's straight line times its way's detour at its speed (travel.lua
// `detour`, a road way's `estimate_kmh`). Measured here against the routes themselves, between 400 pairs of the brain's
// markers on ci_town (RT_BRAIN_LEVEL: another level): on foot the walker's route, by car the driving's lane route.
// The table's numbers are the medians this prints; a change to the roads that moves them shows here.
TEST_CASE(level_trip_estimates_fit_the_routes) {
    const BrainLevel lv = brainLevel();
    if (leveltests::skippedAsHeavy(lv.file)) return;
    crowdtest::LoadedCrowd lc(lv.file, [](CitySimConfig& c) { c.brainPeople = -1; });
    CHECK(lc.ok);
    if (!lc.ok) return;
    const citysim::CitySim& sim = lc.city.sim();
    citysim::TravelCatalog travel;
    {
        engine::ScriptVM vm;
        std::string err;
        const std::string code = engine::loadScriptCode("travel.lua", "");
        CHECK(!code.empty() && vm.doString(code, &err) && engine::loadTravelCatalog(vm, travel, &err));
        if (!err.empty()) std::printf("    %s\n", err.c_str());
    }
    const int walk = travel.find("walk"), car = travel.find("car");
    CHECK(walk >= 0 && car >= 0);
    if (walk < 0 || car < 0) return;
    const citysim::TripNetwork net{sim.roads(), &sim.walker(), sim.driving(), &sim.transit(), &sim.walkParts()};
    // (where trips begin and end: the brain's markers, people's stands beside each place)
    const citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr);
    if (!bp) return;
    std::vector<Vec2> at;
    for (const citysim::BrainMarker& m : bp->markers()) at.push_back(m.stand);
    CHECK(at.size() > 100);
    // (the median of `v`)
    const auto median = [](std::vector<Real> v) {
        if (v.empty()) return Real(0);
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
    };
    std::vector<Real> footDetour, carDetour, carKmh, footOff, carOff;
    std::vector<Real> footBand[4], carBand[4];   // (the detours by straight-line distance: under 400 m, 800, 1600, over)
    const auto band = [](Real m) { return m < 400 ? 0 : m < 800 ? 1 : m < 1600 ? 2 : 3; };
    int footNone = 0, carNone = 0, footApart = 0;
    double routedMs = 0, estimatedMs = 0;   // (what pricing a pair costs each way: both ways' legs)
    const auto ms = [](std::chrono::steady_clock::time_point t0) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    };
    for (uint32_t i = 0; i < 400; ++i) {
        const Vec2 a = at[engine::hashPair(i, 1u) % at.size()], b = at[engine::hashPair(i, 2u) % at.size()];
        const Real straight = (b - a).length();
        if (straight < 150) continue;
        {
            const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
            citysim::TripLeg l;
            citysim::planLeg(net, travel, walk, a, b, l);
            citysim::planLeg(net, travel, car, a, b, l);
            routedMs += ms(t0);
            const std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
            const engine::WalkJoin ja = sim.roads()->walkJoinNear(a, sim.walker().open, &sim.walkParts());
            const engine::WalkJoin jb = sim.roads()->walkJoinNear(b, sim.walker().open, &sim.walkParts());
            l = citysim::estimateLeg(travel, ja.part == jb.part ? walk : car, a, b);
            l = citysim::estimateLeg(travel, car, a, b);
            estimatedMs += ms(t1);
        }
        citysim::TripLeg routed;
        if (citysim::planLeg(net, travel, walk, a, b, routed)) {
            footDetour.push_back(routed.metres / straight);
            footBand[band(straight)].push_back(routed.metres / straight);
            footOff.push_back(std::fabs(citysim::estimateLeg(travel, walk, a, b).minutes / routed.minutes - 1));
        } else {
            ++footNone;
            // (a pair the estimate's one check, the parts of the walks, already refuses)
            const engine::WalkJoin ja = sim.roads()->walkJoinNear(a, sim.walker().open, &sim.walkParts());
            const engine::WalkJoin jb = sim.roads()->walkJoinNear(b, sim.walker().open, &sim.walkParts());
            footApart += ja.valid() && jb.valid() && ja.part != jb.part ? 1 : 0;
        }
        if (citysim::planLeg(net, travel, car, a, b, routed)) {
            const citysim::TravelMode& m = travel.modes[static_cast<std::size_t>(car)];
            const Real driving = routed.minutes - m.startMinutes - m.endMinutes;
            if (driving > 0) {
                carDetour.push_back(routed.metres / straight);
                carBand[band(straight)].push_back(routed.metres / straight);
                carKmh.push_back(routed.metres / (driving * 60.0) * 3.6);
                carOff.push_back(std::fabs(citysim::estimateLeg(travel, car, a, b).minutes / routed.minutes - 1));
            }
        } else {
            ++carNone;
        }
    }
    std::printf("    [estimate] on foot: of the %d not routed, %d are between parts no footpath joins\n", footNone, footApart);
    std::printf("    [estimate] on foot %zu routed (%d not): detour %.2f (median; table %.2f), estimate off by %.0f%% (median)\n",
                footDetour.size(), footNone, median(footDetour), travel.modes[static_cast<std::size_t>(walk)].detour,
                100.0 * median(footOff));
    std::printf("    [estimate] by car %zu routed (%d not): detour %.2f (table %.2f), %.1f km/h along the route (table %.1f), "
                "estimate off by %.0f%%\n",
                carDetour.size(), carNone, median(carDetour), travel.modes[static_cast<std::size_t>(car)].detour, median(carKmh),
                travel.modes[static_cast<std::size_t>(car)].estimateSpeed * 3.6, 100.0 * median(carOff));
    std::printf("    [estimate] detour by distance (under 400 m / 800 / 1600 / over): on foot %.2f (%zu) %.2f (%zu) %.2f (%zu) "
                "%.2f (%zu); by car %.2f (%zu) %.2f (%zu) %.2f (%zu) %.2f (%zu)\n",
                median(footBand[0]), footBand[0].size(), median(footBand[1]), footBand[1].size(), median(footBand[2]),
                footBand[2].size(), median(footBand[3]), footBand[3].size(), median(carBand[0]), carBand[0].size(),
                median(carBand[1]), carBand[1].size(), median(carBand[2]), carBand[2].size(), median(carBand[3]), carBand[3].size());
    std::printf("    [estimate] pricing both ways for every pair: routed %.2f ms, by estimate %.2f ms (the parts' look-ups "
                "included)\n", routedMs, estimatedMs);
    CHECK(footDetour.size() > 100 && carDetour.size() > 100);
    CHECK(median(footOff) < 0.15);   // (measured 8%: a way chosen by a minute or two either way is the same choice)
    CHECK(median(carOff) < 0.15);    // (measured 4%)
}

// THE AGENDA'S MORNING (ADR-0688): ci_town opened at 06:30 and run at six times real speed (an hour every ten minutes:
// faster still, every trip takes game hours and the day is not the one played) for RT_AGENDA_HOURS (4). The morning
// goes as the agendas say -- people get to work -- and its two choices are made: some put work off (needs.lua keep),
// some at home go out for a low meter (gap) and most of those get back. ~9 minutes: nightly.
TEST_CASE(level_city_brain_agenda_day) {
    if (leveltests::nightlyOnly("level_city_brain_agenda_day")) return;
    const BrainLevel lv = brainLevel();
    if (leveltests::skippedAsHeavy(lv.file)) return;   // a heavy level: nightly only (ADR-0600)
    crowdtest::LoadedCrowd lc(lv.file, [](CitySimConfig& c) { c.brainPeople = -1; });
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr && bp->hasResident());
    if (!bp || !bp->hasResident()) return;
    const citysim::CityBrain& b = *bp;
    const Real perSecond = 1.0 / 600.0;   // an hour every ten minutes
    lc.city.setWorldClock(6.5, perSecond);
    const int hours = std::getenv("RT_AGENDA_HOURS") ? std::atoi(std::getenv("RT_AGENDA_HOURS")) : 4;
    const int ticksPerHour = static_cast<int>(600.0 / kStep + 0.5);
    const citysim::CityBrainCounts start = b.counts();
    for (int h = 1; h <= hours; ++h) {
        for (int t = 0; t < ticksPerHour; ++t) {
            standPlayerAt(lc.world, lv.player);
            sim.setTierCenter(lv.player);
            lc.city.step(lc.world, kStep);
        }
        const citysim::CityBrainCounts& c = b.counts();
        int atWork = 0, home = 0, out = 0;
        for (const citysim::Agent& a : sim.agents()) {
            if (a.activity == citysim::Activity::AtWork) ++atWork;
            else if (a.activity == citysim::Activity::AtHome) ++home;
            else ++out;
        }
        std::printf("    [agenda] %05.2f h: at work %d, at home %d, out or on the way %d | set out %u, to work %u (%u outside "
                    "the shift) | put off %u, loose ends %u, stops left for work %u\n",
                    sim.clockHours(), atWork, home, out, c.daySetOut - start.daySetOut, c.dayToWork - start.dayToWork,
                    c.dayToWorkOffShift - start.dayToWorkOffShift, c.dayPutOff - start.dayPutOff,
                    c.dayLooseEnds - start.dayLooseEnds, c.dayLeftStopForWork - start.dayLeftStopForWork);
    }
    // where the day has left them: by goal state
    std::map<std::string, int> byState;
    for (const citysim::Agent& a : sim.agents()) {
        const citysim::GoalTable& t = sim.dayTableOf(a);
        ++byState[a.goal >= 0 && a.goal < t.stateCount() ? t.state(a.goal).name : std::string("?")];
    }
    std::string line;
    for (const std::pair<const std::string, int>& e : byState) line += " " + e.first + " " + std::to_string(e.second);
    std::printf("    [agenda] at the end, by state:%s\n", line.c_str());
    const citysim::CityBrainCounts& c = b.counts();
    CHECK(c.dayToWork > start.dayToWork);       // the morning's commute arrives
    CHECK(c.dayPutOff > start.dayPutOff);       // ...a few of them late
    CHECK(c.dayLooseEnds > start.dayLooseEnds);  // someone at home goes out for a need...
    const int needOut = byState["NeedGo"] + byState["NeedStay"] + byState["NeedHome"];
    CHECK(needOut * 2 < static_cast<int>(c.dayLooseEnds - start.dayLooseEnds));   // ...and most of them are back
    CHECK(b.machine()->counts().errors == 0u && b.machine()->counts().refused == 0u);
}

// THE DAY PLAYED FORWARD AT LOAD (fluid days step 5, replacing ADR-0678). Started at 13:10, each role day is played on
// its own clock from 4:00 and begun where it left them: workers at work, some back from an errand or out at lunch, the
// rest at home. Nobody's morning is left over: the first game minute's set-outs are like the minutes after (before
// ADR-0678 the whole backlog left in the first second). (13:10, not 13:00: shifts end on the hour -- 24 of ci_town's
// workers at 13:00 -- so an on-the-hour start has a real peak in its first minute, the agenda's, not a backlog.)
TEST_CASE(level_city_brain_day_played_forward_to_the_start) {
    const BrainLevel lv = brainLevel();
    if (leveltests::skippedAsHeavy(lv.file)) return;
    crowdtest::LoadedCrowd lc(lv.file, [](CitySimConfig& c) {
        c.brainPeople = -1;
        c.startHour = 13.0f + 10.0f / 60.0f;
    });
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr && bp->hasResident());
    if (!bp || !bp->hasResident()) return;
    const citysim::CityBrain& b = *bp;
    const auto census = [&](int& atWork, int& home, int& out) {
        atWork = home = out = 0;
        for (const citysim::Agent& a : sim.agents()) {
            if (a.activity == citysim::Activity::AtWork) ++atWork;
            else if (a.activity == citysim::Activity::AtHome) ++home;
            else ++out;
        }
    };
    int atWork = 0, home = 0, out = 0;
    census(atWork, home, out);
    const citysim::CityBrainCounts begun = b.counts();
    std::printf("    [replay] %05.2f h at load: %u residents, %u begun away from home, %u trips played | at work %d, at home "
                "%d, out %d; setting out at the start %u\n", sim.clockHours(), static_cast<unsigned>(b.residentCount()), begun.warmStarted,
                begun.replayTrips, atWork, home, out, begun.replaySettingOut);
    
    CHECK(std::abs(sim.clockHours() - (13.0 + 10.0 / 60.0)) < 0.01);
    CHECK(begun.replayTrips > 0u && begun.warmStarted > 0u);
    CHECK(atWork > 0 && atWork > out);
    // SET-OUTS A MINUTE: the first against the steady ones after it (minutes 4-8). A day under way has people leaving
    // every minute -- strollers' short loops, lunches ending; the first minute must look like the rest, not a backlog
    std::vector<unsigned> perMinute;
    unsigned before = begun.daySetOut;
    for (int minute = 0; minute < 8; ++minute) {
        for (int t = 0; t < static_cast<int>(60.0 / kStep + 0.5); ++t) {
            standPlayerAt(lc.world, lv.player);
            sim.setTierCenter(lv.player);
            lc.city.step(lc.world, kStep);
        }
        perMinute.push_back(b.counts().daySetOut - before);
        before = b.counts().daySetOut;
    }
    std::string mins;
    for (unsigned m : perMinute) mins += " " + std::to_string(m);
    const double steady = (perMinute[3] + perMinute[4] + perMinute[5] + perMinute[6] + perMinute[7]) / 5.0;
    std::printf("    [replay] set out a minute:%s (steady %.1f)\n", mins.c_str(), steady);
    // No backlog: before ADR-0678 the first second had the whole morning. Measured at 10:40, 13:10 and 15:10: the first
    // minute 47-62 against 16-19 a minute steady, the second already steady. The first minute's excess is the replay's
    // own last minute (those it sent out then set out live: ~30), run by estimated trip times shorter than the live
    // walks, so more strolls an hour than live.
    CHECK(perMinute[0] < 4.0 * steady + 10.0);
    CHECK(perMinute[1] < 2.0 * steady + 10.0);
    CHECK(b.machine()->counts().errors == 0u);
}

// THE FLUID DAYS MEASURES (step 7): ci_town for RT_MEASURE_MINUTES (30) game minutes from 8:00, the attention ring on
// the middle of town (everyone's mean position), so the near people's legs are timed against their plans. Prints the
// measures line (CityBrain::measuresText) every 10 minutes; checks only that the day runs (arrivals, no machine
// errors) -- the numbers are for the ADR, read across commits. ~7 minutes: nightly.
TEST_CASE(level_city_brain_measures) {
    if (leveltests::nightlyOnly("level_city_brain_measures")) return;
    const BrainLevel lv = brainLevel();
    if (leveltests::skippedAsHeavy(lv.file)) return;
    crowdtest::LoadedCrowd lc(lv.file, [](CitySimConfig& c) {
        c.brainPeople = -1;
        c.startHour = 8.0f;
    });
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr && bp->hasResident());
    if (!bp || !bp->hasResident()) return;
    const citysim::CityBrain& b = *bp;
    Vec2 middle(0, 0);
    for (const citysim::Agent& a : sim.agents()) middle += a.pos;
    middle = middle * (Real(1) / static_cast<Real>(std::max<std::size_t>(1, sim.agents().size())));
    const int minutes = std::getenv("RT_MEASURE_MINUTES") ? std::atoi(std::getenv("RT_MEASURE_MINUTES")) : 30;
    const int perMinute = static_cast<int>(60.0 / kStep + 0.5);
    for (int minute = 1; minute <= minutes; ++minute) {
        for (int t = 0; t < perMinute; ++t) {
            standPlayerAt(lc.world, middle);
            sim.setTierCenter(middle);
            lc.city.step(lc.world, kStep);
        }
        if (minute % 10 == 0 || minute == minutes)
            std::printf("    [measures] %05.2f h: %s\n", sim.clockHours(), b.measuresText().c_str());
    }
    CHECK(b.counts().dayArrivals > 0u);
    CHECK(b.machine()->counts().errors == 0u);
}

// THE SIM'S PARALLEL PHASES ARE REPEATABLE (ADR-0560): 1 minute from load (ci_town, or RT_BRAIN_LEVEL's) -- the morning's
// whole planning queue at work -- three times over, on 1 thread, the default cap (8) and 24, with the same state hash.
// (RT_REPEAT_MINUTES sets another length.)
TEST_CASE(level_city_parallel_is_repeatable) {
    if (leveltests::nightlyOnly("level_city_parallel_is_repeatable")) return;   // ~13 min: nightly (ADR-0670)
    const BrainLevel lv = brainLevel();
    if (leveltests::skippedAsHeavy(lv.file)) return;   // a heavy level: nightly only (ADR-0600)
    const int minutes = std::getenv("RT_REPEAT_MINUTES") ? std::atoi(std::getenv("RT_REPEAT_MINUTES")) : 1;
    const auto runOnce = [minutes, &lv](int threads) -> uint64_t {
        engine::sim_phase::setThreads(threads);
        crowdtest::LoadedCrowd lc(lv.file, [](CitySimConfig& c) { c.brainPeople = -1; });
        CHECK(lc.ok);
        if (!lc.ok) return 0;
        citysim::CitySim& sim = lc.city.simMutable();
        citysim::CityBrain* bp = sim.brain();
        CHECK(bp != nullptr);
        if (!bp) return 0;
        // (ADR-0569: no standing car missed by the poses, and the bake's kept prefix as a bake anew would make it)
        sim.poses().setCheckSleepers(true);
        lc.city.setCheckKeptCars(true);
        const engine::Vec2 player = lv.player;
        const int ticksPerMinute = static_cast<int>(60.0 / kStep + 0.5);
        double ms = 0;
        for (int t = 0; t < minutes * ticksPerMinute; ++t) {
            standPlayerAt(lc.world, player);
            sim.setTierCenter(player);
            const std::chrono::steady_clock::time_point s0 = std::chrono::steady_clock::now();
            lc.city.step(lc.world, kStep);
            ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count();
        }
        const uint64_t hash = crowdtest::crowdHash(*bp, sim, lc.world), drawn = crowdtest::drawnHash(lc.world);
        std::printf("    [repeat] standing cars missed by the poses %llu, kept prefixes unlike a bake anew %llu; passes over every car %llu, "
                    "over the cars named %llu (%.1f cars a pass); bakes keeping the prefix %llu, anew %llu\n",
                    static_cast<unsigned long long>(sim.poses().sleepersMissed()), static_cast<unsigned long long>(lc.city.keptMismatches()),
                    static_cast<unsigned long long>(sim.poses().lookCounts().every), static_cast<unsigned long long>(sim.poses().lookCounts().named),
                    static_cast<double>(sim.poses().lookCounts().cars) /
                        static_cast<double>(std::max<uint64_t>(1, sim.poses().lookCounts().every + sim.poses().lookCounts().named)),
                    static_cast<unsigned long long>(lc.city.keptBakes()), static_cast<unsigned long long>(lc.city.anewBakes()));
        CHECK(sim.poses().sleepersMissed() == 0u);
        CHECK(lc.city.keptMismatches() == 0u);
        std::printf("    [repeat] %2d thread(s): %d min, plans %llu (spaces chosen near the end %llu), the brain %.3f ms a tick, planning "
                    "%.3f, the whole step %.3f ms; state hash %016llx, drawn %016llx\n",
                    threads, minutes, static_cast<unsigned long long>(bp->machine()->counts().plans),
                    static_cast<unsigned long long>(bp->machine()->counts().spacesChosenNear),
                    bp->cost().ms / std::max<uint64_t>(1, bp->cost().ticks), bp->cost().planMs / std::max<uint64_t>(1, bp->cost().ticks),
                    ms / (minutes * ticksPerMinute), static_cast<unsigned long long>(hash), static_cast<unsigned long long>(drawn));
        return hash ^ (drawn * 0x9E3779B97F4A7C15ull);   // (the state and what is drawn: ADR-0561's poses and bake)
    };
    const uint64_t one = runOnce(1);
    const uint64_t capped = runOnce(engine::sim_phase::kDefaultSimThreads);
    const uint64_t all = runOnce(24);
    engine::sim_phase::setThreads(0);
    CHECK(one != 0);
    CHECK(capped == one);
    CHECK(all == one);
}
