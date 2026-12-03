// THE BRAIN ON THE ISLAND (ADR-0496; the one-brain plan, step 4): island_8_nature with every household run by the
// agent brain (citysim.brainPeople -1, set here before the city is built), the island's households driving their own
// cars (ADR-0533: the island names river_town's rule set; before, its people only walked and rode, ADR-0494), and the
// player standing in Saltwood (the level's own start), so the brain's attention (ADR-0493) has most of the island far:
// far drives on the clock, their cars away (ADR-0516..0518).
//
// What it measures: how many people, how long the brain takes to start, what a tick costs, how many are far, and
// whether their days go on -- out, to work inside their shift, nobody at a shut place, nothing erring. The island's
// towns are joined by rail and the brain has no trains yet, so a trip to another town finds no way (counted).
//
//   RT_TEST_FILTER=level_island_brain ./build-viewer/level_tests   (RT_ISLAND_MINUTES: how many minutes, default 5)
//
// A HEAVY level case: the island's lots must be baked (rt_bake assets/levels/island_8_nature.json, about 35 GB).

#include "test_framework.h"

#include "crowd_test_rig.h"
#include "level_heavy.h"
#include "../src/sim_phase.h"
#include "../src/apps/citysim/city_car.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

using namespace engine;

namespace {

constexpr Real kStep = 1.0 / 60.0;

double residentMbIsland() {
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

}  // namespace

TEST_CASE(level_island_brain_runs_every_household) {
    if (leveltests::skippedAsHeavy("island_8_nature.json")) return;   // a heavy level: nightly only (ADR-0600)
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    crowdtest::LoadedCrowd lc("island_8_nature.json", [](CitySimConfig& c) { c.brainPeople = -1; });
    const double loadS = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr && bp->hasResident());
    if (!bp || !bp->hasResident()) return;
    citysim::CityBrain& b = *bp;
    std::printf("    [island] loaded and built in %.1f s; %d brain people of the sim's %zu agents, %zu cars, %zu markers; %.0f MB\n",
                loadS, b.residentCount(), sim.agents().size(), b.cars().size(), b.markers().size(), residentMbIsland());
    // THE TOWNS' OWN BUS LINES AND THE ISLAND RING (ADR-0574, laid by `lanes_tool buslines island_8_nature.json --towns
    // --regional`: 30 local, X1 and X2 regional): held, every leg driven by the fleet's bus
    if (sim.drivingV2()) {
        const driving::Driving& d = *sim.drivingV2();
        const int busClass = d.vehicleClasses().indexOf("bus");
        CHECK(busClass >= 0);
        std::size_t stops = 0;
        for (const engine::ModelBusLine& bl : d.model()->busLines) stops += bl.stops.size();
        const std::vector<std::string> faults = busClass >= 0 ? d.busLineProblems(static_cast<uint32_t>(busClass)) : std::vector<std::string>();
        std::printf("    [island] bus lines %zu (%zu stops), %zu faults; buses %u\n", d.model()->busLines.size(), stops, faults.size(),
                    sim.drivingHost().counts().buses);
        for (const std::string& f : faults) std::printf("    [island]   %s\n", f.c_str());
        CHECK(d.model()->busLines.size() == 32u);
        CHECK(faults.empty());
        CHECK(sim.drivingHost().counts().buses > 0u);
    }
    const engine::Vec2 player(-4057.9, -439.6);   // (the level's player start, in Saltwood)
    const int ticksPerMinute = static_cast<int>(60.0 / kStep + 0.5);
    const int minutes = std::getenv("RT_ISLAND_MINUTES") ? std::atoi(std::getenv("RT_ISLAND_MINUTES")) : 5;
    double stepMs = 0, stepWorst = 0;
    // THE FAR CAR TIER (ADR-0516..0518), looked at every minute: no car away is drawn, every car away is a far driver's,
    // and no far person on a leg by car has their car on the road
    int awayDrawn = 0, awayNotDriving = 0, farOnRoad = 0, mostOnRoad = 0;
    for (int minute = 1; minute <= minutes; ++minute) {
        for (int t = 0; t < ticksPerMinute; ++t) {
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
                awayDrawn += lc.world.has<citysim::CityCarPose>(e) ? 1 : 0;
                awayNotDriving += far && st == "driving" ? 0 : 1;
            }
            onRoad += lc.world.has<citysim::CityCarOnLane>(e) ? 1 : 0;
            farOnRoad += far && carLeg && lc.world.has<citysim::CityCarOnLane>(e) ? 1 : 0;
        });
        mostOnRoad = std::max(mostOnRoad, onRoad);
        const citysim::CityBrainCounts& c = b.counts();
        std::printf("    [island] %2d min: cars on the road %d, away %d | trips by car %u, far drives %u (stood in their space %u, "
                    "given up %u) | lowered driving %u, raised mid-drive %u (no room yet %u, at the start %u) | away and drawn %d, "
                    "away and not a far driver's %d, a far driver's on the road %d\n",
                    minute, onRoad, away, c.tripsBegun, c.drivenByClock, c.farParked, c.awayLeft, c.loweredDriving,
                    c.raisedOnRoute, c.raiseWaited, c.raisedAtStart, awayDrawn, awayNotDriving, farOnRoad);
        {
            // WHAT THE DRIVING COSTS a tick (ADR-0533): its model, the measurements watching it, the hand-over after it
            const citysim::DrivingHost::Cost& dc = sim.drivingHost().cost();
            const double n = static_cast<double>(std::max<uint64_t>(1, dc.ticks));
            std::printf("    [island] %2d min: the driving %.3f ms a tick (worst %.3f), watching it %.3f, the hand-over %.3f (worst "
                        "%.3f), over %llu ticks\n",
                        minute, dc.modelMs / n, dc.modelWorstMs, dc.watchMs / n, dc.hostMs / n, dc.hostWorstMs,
                        static_cast<unsigned long long>(dc.ticks));
        }
        std::printf("    [island] %2d min: %05.2f h | %s | the day: set out %u, arrived %u, nowhere %u, no way %u, at a shut "
                    "place %u, at work %u (%u outside the shift) | brain %.3f ms a tick (worst %.3f), the whole step %.3f ms "
                    "(worst %.3f) | %.0f MB\n",
                    minute, sim.clockHours(), b.attentionText().c_str(), c.daySetOut, c.dayArrivals, c.dayNowhere, c.dayNoWay,
                    c.dayArrivedShut, c.dayToWork, c.dayToWorkOffShift, b.cost().ms / std::max<uint64_t>(1, b.cost().ticks),
                    b.cost().worstMs, stepMs / (static_cast<double>(minute) * ticksPerMinute), stepWorst, residentMbIsland());
        // THE PLANNING QUEUE (ADR-0529): waiting now, the most, the longest wait, served
        std::printf("    [island] %2d min: waiting to plan %llu (at most %llu), the longest wait %.1f s, served %llu\n", minute,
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
            std::printf("    [island] plans by why: %s | far walks' routes %llu (%.1f ms, worst %.2f); raised drivers' cars %llu (%.1f ms, worst %.2f); planner calls %llu (%.1f ms); %llu ticks\n",
                        line.c_str(), static_cast<unsigned long long>(bc.farWalkRoutes.n), bc.farWalkRoutes.ms, bc.farWalkRoutes.worstMs,
                        static_cast<unsigned long long>(bc.raisedCars.n), bc.raisedCars.ms, bc.raisedCars.worstMs,
                        static_cast<unsigned long long>(bc.plans), bc.planMs, static_cast<unsigned long long>(bc.ticks));
        }
        // WHY THE PEOPLE STANDING OUTSIDE STAND (ADR-0539): by where their day went, near and far
        for (const std::pair<const std::string, std::pair<int, int>>& w : b.standingWhy())
            std::printf("    [%s] standing outside: %d near, %d far: %s\n", "island", w.second.first, w.second.second, w.first.c_str());
        std::printf("    [island] park visits with no seat or group of their own: %u given a seat in the park, %u out of sight there\n",
                    b.counts().parkSeated, b.counts().parkOutOfSight);
    }
    const citysim::CityBrainCounts& c = b.counts();
    std::printf("    [island] the brain's cost: %s\n", b.cost().describe().c_str());
    std::printf("    [island] the machine's last error: %s\n", b.machine()->lastError());
    std::printf("    [island] the tick's plans at once (ADR-0560): refused in apply %llu, later events answered after the batch %llu\n",
                static_cast<unsigned long long>(b.machine()->counts().planRefused),
                static_cast<unsigned long long>(b.machine()->counts().planDeferredEvents));
    std::printf("    [island] at the end: arrivals %llu, plans %llu, no plans %llu, errors %llu, refused %llu\n",
                static_cast<unsigned long long>(b.machine()->counts().arrivals),
                static_cast<unsigned long long>(b.machine()->counts().plans),
                static_cast<unsigned long long>(b.machine()->counts().noPlans),
                static_cast<unsigned long long>(b.machine()->counts().errors),
                static_cast<unsigned long long>(b.machine()->counts().refused));
    // BY TRAIN (step 4f): the island's towns are joined by rail. Whose plan now has a train in it, an example, and the
    // near riders the train riders carried.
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
    std::printf("    [island] by bus: %d people's plans ride a bus; %d ride two lines or more, e.g. %s\n", byBus, changes,
                changeExample.c_str());
    const citysim::TrainRiders::Counts& tc = sim.trainRiders().counts();
    std::printf("    [island] trains: %zu lines, %zu stations; %d people's plans go by train, e.g. %s; near riders: %u went "
                "in, %u came out; the riders: boarded %llu, got off %llu, a full train left someone %llu times\n",
                sim.rail().lines().size(), sim.trainRiders().stations().size(), byTrain, example.c_str(), c.trainWaits,
                c.trainRides, static_cast<unsigned long long>(tc.boardings), static_cast<unsigned long long>(tc.alightings),
                static_cast<unsigned long long>(tc.leftFull));
    // THE BUSES AND THEIR RIDERS (ADR-0574)
    {
        const citysim::BusRiders::Counts& rc = sim.buses().counts();
        std::printf("    [island] buses %u; %llu stops called at; their legs took %.2f times their free-flow time; riders: %llu waits, "
                    "%llu boardings, %llu got off, a full bus left someone %llu times; residents rode %u times (%u waits, %u of them seated)\n",
                    sim.drivingHost().counts().buses, static_cast<unsigned long long>(sim.drivingHost().counts().busCalls),
                    sim.drivingHost().counts().busFreeFlow > 0 ? sim.drivingHost().counts().busDriven / sim.drivingHost().counts().busFreeFlow : 0.0,
                    static_cast<unsigned long long>(rc.waits), static_cast<unsigned long long>(rc.boardings),
                    static_cast<unsigned long long>(rc.alightings), static_cast<unsigned long long>(rc.leftFull), c.busRides, c.busWaits,
                    c.busWaitSeated);
        const citysim::DrivingCounts& dc = sim.drivingHost().counts();
        std::printf("    [island] the buses' far tier: %u far now; lowered %llu, raised %llu (waited for room %llu); far calls %llu\n",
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
        std::printf("    [island] waiting for a bus now: %d, %d of them seated, %d walking to a seat\n", waiting, sitting, walkingToSeat);
        // (ADR-0576: the spot book -- its groups, the spots the city knows, how many are held now, and how often one is
        // taken a tick)
        const engine::SpotBook& book = sim.spotBook();
        std::printf("    [island] spot book: %zu groups, %zu city spots, %zu held now; %llu taken in %d ticks (%.2f a tick)\n",
                    book.groups(), sim.spots().size(), book.booked(), static_cast<unsigned long long>(book.books()),
                    minutes * ticksPerMinute, static_cast<double>(book.books()) / std::max(1, minutes * ticksPerMinute));
        CHECK(sim.drivingHost().counts().busCalls > 0u);
    }
    CHECK(b.residentCount() > static_cast<int>(sim.agents().size()) * 9 / 10);   // (the brain runs nearly everyone)
    // THE ISLAND DRIVES (ADR-0533): its households have cars in kerb spaces, and the far car tier holds
    std::printf("    [island] cars: %zu household cars; the most on the road at once %d\n", b.cars().size(), mostOnRoad);
    CHECK(!b.cars().empty());
    if (minutes >= 3) CHECK(c.drivenByClock > 0u);   // (the first drives set out in the third minute)
    CHECK(awayDrawn == 0 && awayNotDriving == 0 && farOnRoad == 0);
    CHECK(c.raisedAtStart == 0u);
    CHECK(b.farCount() > b.residentCount() / 2);                                 // (most of the island is far)
    CHECK(c.dayArrivals > 0u);
    CHECK(c.dayArrivedShut == 0u && c.dayToWorkOffShift == 0u);
    CHECK(b.machine()->counts().errors == 0u && b.machine()->counts().refused == 0u);
}

// THE SIM'S PARALLEL PHASES ARE REPEATABLE ON THE ISLAND (ADR-0560): 1 minute from load in Saltwood -- the morning's
// whole planning queue at work -- three times over, on 1 thread, the default cap (8) and 24, with the same state hash.
// (RT_REPEAT_MINUTES sets another length.)
TEST_CASE(level_island_parallel_is_repeatable) {
    if (leveltests::skippedAsHeavy("island_8_nature.json")) return;   // a heavy level: nightly only (ADR-0600)
    const int minutes = std::getenv("RT_REPEAT_MINUTES") ? std::atoi(std::getenv("RT_REPEAT_MINUTES")) : 1;
    const auto runOnce = [minutes](int threads) -> uint64_t {
        engine::sim_phase::setThreads(threads);
        crowdtest::LoadedCrowd lc("island_8_nature.json", [](CitySimConfig& c) { c.brainPeople = -1; });
        CHECK(lc.ok);
        if (!lc.ok) return 0;
        citysim::CitySim& sim = lc.city.simMutable();
        citysim::CityBrain* bp = sim.brain();
        CHECK(bp != nullptr);
        if (!bp) return 0;
        // (ADR-0569: no standing car missed by the poses, and the bake's kept prefix as a bake anew would make it)
        sim.poses().setCheckSleepers(true);
        lc.city.setCheckKeptCars(true);
        const engine::Vec2 player(-4057.9, -439.6);
        const int ticksPerMinute = static_cast<int>(60.0 / kStep + 0.5);
        double ms = 0;
        for (int t = 0; t < minutes * ticksPerMinute; ++t) {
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
        std::printf("    [repeat] %2d thread(s): %d min, plans %llu (refused in apply %llu), the brain %.3f ms a tick, planning "
                    "%.3f, the whole step %.3f ms; state hash %016llx, drawn %016llx\n",
                    threads, minutes, static_cast<unsigned long long>(bp->machine()->counts().plans),
                    static_cast<unsigned long long>(bp->machine()->counts().planRefused),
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
