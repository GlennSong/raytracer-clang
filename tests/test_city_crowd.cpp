// RIVER TOWN ON THE NEW DRIVING (ADR-0457; #306, deleting the old driving, piece B).
//
// Loads assets/levels/tests/ci_town.json (river_town's until ADR-0671) through the real LevelLoader and CityRenderSystem (a NullRenderer underneath): the
// town's roads and lots, and 630 of the people its dwellings were filled with, whole households of them, run by the agent
// brain (ADR-0490, brain_people.h; the level's `citysim.brainPeople`): each at home in their real building, the households'
// cars in kerb spaces near home, a worker's day to their own job and home again. The new driving drives their cars;
// the old driving drives nothing (no v1 cars, buses or cabs). The city is stepped as the viewer steps it, 60 times a
// second, for kRiverMinutes of the day (RT_CROWD_MINUTES for another stretch; the pins then do not apply).
//
//   RT_TEST_FILTER=level_city_crowd_crowd ./build-viewer/level_tests
//
// Every simulated minute it reports: the residents by state, the cars on the road and those waiting, rings of waits,
// trips begun, parked, plans that found no way and walks blocked, the longest a car has stood still on the road (and
// its driver card at the end: why), bodies touching, what a tick cost (the brain, the driving and the whole city step)
// and the process's memory. Held: no ring of waits at any minute, nothing driven by the old driving, the signal heads
// tied to the new driving's lamps, and the counts and state hash of the run (pinned from a run that was looked at).

#include "test_framework.h"

#include "crowd_test_rig.h"
#include "level_heavy.h"
#include "../src/sim_phase.h"
#include "../src/apps/citysim/city_car.h"
#include "../src/apps/driving/measure.h"
#include "../src/apps/driving/wait_graph.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <map>
#include <string>
#include <unordered_map>

using namespace engine;

namespace {

constexpr Real kStep = 1.0 / 60.0;   // the viewer's fixed step, and the sim's tick
constexpr int kRiverMinutes = 30;    // the stretch of the day the test runs: everybody's first trip out and most back
constexpr Real kEveryoneNear = 1.0e6;   // m: a near ring wider than any town

// The process's resident memory, MB (Linux /proc; 0 where there is none).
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

}  // namespace

TEST_CASE(level_city_crowd_crowd_drives_on_the_new_driving) {
    if (leveltests::nightlyOnly("level_city_crowd_crowd_drives_on_the_new_driving")) return;   // too long for push (ADR-0600)
    const double mb0 = residentMb();
    crowdtest::LoadedCrowd lc("ci_town.json");
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    // (the sim is built with nobody driving since ADR-0461: its agents are the people on foot)
    const int walkers = static_cast<int>(sim.agents().size());
    CHECK(sim.driving() != nullptr && sim.drivingHost().active());
    citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr && bp->hasResident());
    if (!sim.driving() || !bp || !bp->hasResident()) return;
    citysim::CityBrain& b = *bp;
    const driving::Driving& d = *sim.driving();
    World& world = lc.world;
    const int minutes = std::getenv("RT_CROWD_MINUTES") ? std::atoi(std::getenv("RT_CROWD_MINUTES")) : kRiverMinutes;
    const double mbLoaded = residentMb();
    // EVERYONE NEAR (ADR-0517): the town's near-driving case, every car driven by the driving. The level's player start
    // is the tier centre; a ring wider than the town keeps everyone in it (far drives are `..._far_people_...`'s)
    sim.pedPromoteRadius = kEveryoneNear;
    sim.pedDemoteRadius = kEveryoneNear;

    // WHAT THE TOWN AND THE CROWD ARE
    int households = 0;
    {
        std::map<std::string, int> houses;
        for (int who = 0; who < b.residentCount(); ++who) ++houses[b.householdName(who)];
        households = static_cast<int>(houses.size());
    }
    int withCar = 0;
    for (int who = 0; who < b.residentCount(); ++who) withCar += b.residentCar(who) >= 0 ? 1 : 0;
    const std::size_t homeMarkers = b.markers().size();   // (at the start: the homes; a day makes more as it goes)
    std::printf("    [river] %d residents in %d households, %zu cars (%d residents in a household with one), %zu markers; the old "
                "sim's agents: %zu (%d walkers); the driving's cars %zu; memory %.0f MB loaded "
                "(%.0f before)\n",
                b.residentCount(), households, b.cars().size(), withCar, b.markers().size(), sim.agents().size(), walkers,
                d.carCount(), mbLoaded, mb0);
    // THE PEOPLE ARE THE CITY'S OWN (ADR-0490): every brain person is the sim agent of a household the city's dwellings
    // were filled with -- the brain's household of the same number -- and that household's home is a home: a dwelling of
    // its building, or a hall's bed
    {
        int notTheirs = 0, notAHome = 0;
        const citysim::HouseholdPlan& plan = sim.households();
        const citysim::PlaceMap& places = lc.city.places();
        for (int who = 0; who < b.residentCount(); ++who) {
            const int agent = b.residentAgent(who);
            const int h = agent >= 0 ? sim.agents()[static_cast<std::size_t>(agent)].household : -1;
            if (h < 0 || b.householdName(who) != "h" + std::to_string(h)) {
                ++notTheirs;
                continue;
            }
            const citysim::Household& hh = plan.households[static_cast<std::size_t>(h)];
            const bool home = hh.place != citysim::kNoPlace && places[hh.place].type == citysim::PlaceType::Home &&
                              (hh.dwelling != citysim::Household::kNoDwelling || hh.type == citysim::Household::kHall);
            notAHome += home ? 0 : 1;
        }
        std::printf("    [river] the brain's people: %d not a household's own agent, %d whose household's home is no dwelling\n",
                    notTheirs, notAHome);
        CHECK(notTheirs == 0);
        CHECK(notAHome == 0);
    }
    // THE ROADS THE NEW DRIVING HAS: the model's junctions and streets, and its lane level's paths
    std::printf("    [river] the road model: %zu junctions, %zu streets, %zu lane-level paths; the sim's walk points %d\n",
                d.model()->junctions.size(), d.model()->streets.size(), d.roads()->paths.size(), sim.walkPoints().nodeCount());

    // THE BUS LINES its road file states (ADR-0481, laid by `lanes_tool buslines`, ADR-0482): held, and every leg can be
    // driven by the fleet's bus
    {
        const int busClass = d.vehicleClasses().indexOf("bus");
        CHECK(busClass >= 0);
        std::size_t stops = 0;
        for (const engine::ModelBusLine& bl : d.model()->busLines) stops += bl.calls.size();
        const std::vector<std::string> faults = busClass >= 0 ? d.busLineProblems(static_cast<uint32_t>(busClass)) : std::vector<std::string>();
        std::printf("    [river] bus lines %zu (%zu stops), %zu faults\n", d.model()->busLines.size(), stops, faults.size());
        for (const std::string& f : faults) std::printf("    [river]   %s\n", f.c_str());
    }
    // THE DAY, minute by minute
    const int ticksPerMinute = static_cast<int>(60.0 / kStep + 0.5);
    int mostOnRoad = 0, mostOnRoadAt = 0, ringsSeen = 0;
    double stepMsSum = 0, stepWorst = 0;
    std::map<uint32_t, int> standingSince;   // car id -> the tick it last stood still from
    int longestStandTicks = 0;
    uint32_t longestStandCar = 0;
    std::string longestStandWhy;
    // ...and THE BUSES' longest stand in the road, not at a stop (its doors shut): which bus, where, and its card
    std::map<uint32_t, engine::Entity> busOf;   // car id -> the bus's entity
    world.each<citysim::CityBusRuns, citysim::CityCarBody>(
        [&](engine::Entity e, citysim::CityBusRuns&, citysim::CityCarBody& body) { busOf[body.id] = e; });
    std::map<uint32_t, int> busStandSince;
    // WHAT A STANDING DRIVER ITSELF SEES IN ITS WAY, however far ahead: with a junction between, it waits at the line, and the
    // thing is past what its card lists (25 m)
    const std::function<std::string(driving::CarId)> stopsFor = [&](driving::CarId id) {
        const driving::ThingAhead* see = d.thingAhead(id);
        if (see == nullptr || !see->found) return std::string("    [river]   nothing in its way\n");
        const bool car = (see->id & driving::kCarThingBit) != 0;
        char line[300];
        std::snprintf(line, sizeof line, "    [river]   it stops for %s %u%s, %.1f m ahead on path %u, %.2f m to its side, %.2f m half across, moving at %.2f m/s\n",
                      see->person ? "someone," : car ? "car" : "thing", see->id & ~driving::kCarThingBit, car ? " that nobody drives" : "", see->distance,
                      see->path.index, see->side, see->halfAcross, see->moves);
        std::string out = line;
        if (car) out += d.describeCar(driving::CarId(see->id & ~driving::kCarThingBit)).substr(0, 1800) + "\n";
        for (std::size_t i = 0; !car && i < sim.agents().size(); ++i)
            if (sim.agents()[i].uid == see->id) out += sim.describeAgent(static_cast<int>(i)).substr(0, 1800) + "\n";
        return out;
    };
    int busStandTicks = 0;
    uint32_t busStandCar = 0;
    std::string busStandWhy;
    for (int minute = 1; minute <= minutes; ++minute) {
        for (int t = 0; t < ticksPerMinute; ++t) {
            const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
            lc.city.step(world, kStep);
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            stepMsSum += ms;
            stepWorst = std::max(stepWorst, ms);
            const int tick = (minute - 1) * ticksPerMinute + t;
            for (const driving::Car& c : d.cars()) {
                if (!driving::isWaiting(c)) {
                    standingSince.erase(c.id.index);
                    busStandSince.erase(c.id.index);
                    continue;
                }
                const std::map<uint32_t, int>::iterator it = standingSince.emplace(c.id.index, tick).first;
                if (tick - it->second > longestStandTicks) {
                    longestStandTicks = tick - it->second;
                    longestStandCar = c.id.index;
                    if (t % 60 == 0) longestStandWhy = d.describeCar(c.id);   // (once a second: the card is long)
                }
                const std::map<uint32_t, engine::Entity>::const_iterator bus = busOf.find(c.id.index);
                if (bus == busOf.end()) continue;
                const citysim::CityBusRuns* runs = world.get<citysim::CityBusRuns>(bus->second);
                if (!runs || runs->standing) {
                    busStandSince.erase(c.id.index);
                    continue;
                }
                const int since = busStandSince.emplace(c.id.index, tick).first->second;
                if (tick - since > busStandTicks) {
                    busStandTicks = tick - since;
                    busStandCar = c.id.index;
                    if (t % 60 == 0) busStandWhy = stopsFor(c.id) + d.describeCar(c.id);
                }
            }
        }
        std::map<std::string, int> byState;
        for (int who = 0; who < b.residentCount(); ++who) ++byState[b.stateName(who)];
        int onRoad = 0;
        world.each<citysim::CityCarOnLane>([&](Entity, citysim::CityCarOnLane& lane) { onRoad += lane.driven ? 1 : 0; });
        if (onRoad > mostOnRoad) {
            mostOnRoad = onRoad;
            mostOnRoadAt = minute;
        }
        const driving::WaitReport wr = d.waitReport();
        ringsSeen += static_cast<int>(wr.loops.size());
        std::string states;
        for (const std::pair<const std::string, int>& s : byState) states += " " + s.first + " " + std::to_string(s.second);
        const citysim::CityBrainCounts& c = b.counts();
        const citysim::brain::BrainCounts& mc = b.machine()->counts();
        {
            // THE DAY (ADR-0491): the clock, and what the role days did so far
            int atWork = 0, out = 0;
            for (int r = 0; r < b.residentCount(); ++r) {
                const citysim::Agent& a = sim.agents()[static_cast<std::size_t>(b.residentAgent(r))];
                atWork += a.activity == citysim::Agent::Activity::AtWork ? 1 : 0;
                out += a.activity != citysim::Agent::Activity::AtHome && a.activity != citysim::Agent::Activity::AtWork ? 1 : 0;
            }
            std::printf("    [river] %2d min: %05.2f h | the day: set out %u, arrived %u, nowhere %u, no way %u, at a shut place %u, at work %u "
                        "(%u outside the shift) | now at work %d, out %d\n",
                        minute, sim.clockHours(), c.daySetOut, c.dayArrivals, c.dayNowhere, c.dayNoWay, c.dayArrivedShut, c.dayToWork,
                        c.dayToWorkOffShift, atWork, out);
        }
        std::printf("    [river] %2d min:%s | %d cars on the road, %u waiting, %zu rings | trips begun %u, parked %u; plans %llu, "
                    "no way %llu, walks blocked %u | longest stand %.1f s (car %u) | touching spells %llu | brain %.3f ms a "
                    "tick (worst %.3f), driving %.3f ms (worst %.3f), the whole step %.3f ms (worst %.3f) | %.0f MB\n",
                    minute, states.c_str(), onRoad, wr.waiting, wr.loops.size(), c.tripsBegun, c.parkedReports,
                    static_cast<unsigned long long>(mc.plans), static_cast<unsigned long long>(mc.noPlans), c.walksBlocked,
                    longestStandTicks * kStep, longestStandCar,
                    static_cast<unsigned long long>(sim.drivingHost().measurements().rows().touches.spells),
                    b.cost().ms / std::max<uint64_t>(1, b.cost().ticks), b.cost().worstMs,
                    sim.drivingHost().cost().modelMs / std::max<uint64_t>(1, sim.drivingHost().cost().ticks),
                    sim.drivingHost().cost().modelWorstMs, stepMsSum / (minute * ticksPerMinute), stepWorst, residentMb());
    }
    {
        {   // WHERE THE PLANS COME FROM (ADR-0529's count): each kind's number, its time in all and its dearest
            const citysim::brain::BrainCounts& mc = b.machine()->counts();
            std::string line;
            for (int k = 0; k < citysim::brain::BrainCounts::kPlanWhyCount; ++k)
                line += std::string(k ? "; " : "") + citysim::brain::planWhyName(k) + " " + std::to_string(mc.planWhy[k].n) + " (" +
                        std::to_string(mc.planWhy[k].ms).substr(0, 7) + " ms, worst " + std::to_string(mc.planWhy[k].worstMs).substr(0, 5) + ")";
            const citysim::CityBrainCost& bc = b.cost();
            std::printf("    [river] plans by why: %s | far walks' routes %llu (%.1f ms, worst %.2f); raised drivers' cars %llu (%.1f ms, worst %.2f); planner calls %llu (%.1f ms); %llu ticks\n",
                        line.c_str(), static_cast<unsigned long long>(bc.farWalkRoutes.n), bc.farWalkRoutes.ms, bc.farWalkRoutes.worstMs,
                        static_cast<unsigned long long>(bc.raisedCars.n), bc.raisedCars.ms, bc.raisedCars.worstMs,
                        static_cast<unsigned long long>(bc.plans), bc.planMs, static_cast<unsigned long long>(bc.ticks));
        }
        // WHY THE PEOPLE STANDING OUTSIDE STAND (ADR-0539): by where their day went, near and far
        for (const std::pair<const std::string, std::pair<int, int>>& w : b.standingWhy())
            std::printf("    [%s] standing outside: %d near, %d far: %s\n", "river", w.second.first, w.second.second, w.first.c_str());
        std::printf("    [river] park visits with no seat or group of their own: %u given a seat in the park, %u out of sight there\n",
                    b.counts().parkSeated, b.counts().parkOutOfSight);
    }
    // THE BUSES ON THEIR LINES (ADR-0483): how many run, and the stops they have called at
    std::printf("    [river] buses %u on %zu lines; %llu stops called at; their legs took %.2f times their free-flow time\n",
                sim.drivingHost().counts().buses, d.model()->busLines.size(),
                static_cast<unsigned long long>(sim.drivingHost().counts().busCalls),
                sim.drivingHost().counts().busFreeFlow > 0 ? sim.drivingHost().counts().busDriven / sim.drivingHost().counts().busFreeFlow : 0.0);
    // THE PEOPLE ON THE BUSES (ADR-0484): the residents' rides and the sim's own walkers' together
    {
        const citysim::BusRiders::Counts& rc = sim.buses().counts();
        std::printf("    [river] riders: %llu waits, %llu boardings, %llu got off, a full bus left someone %llu times; residents rode "
                    "%u times (%u waits)\n",
                    static_cast<unsigned long long>(rc.waits), static_cast<unsigned long long>(rc.boardings),
                    static_cast<unsigned long long>(rc.alightings), static_cast<unsigned long long>(rc.leftFull), b.counts().busRides,
                    b.counts().busWaits);
    }
    const driving::WaitReport end = d.waitReport();
    const uint64_t hash = crowdtest::crowdHash(b, sim, world);
    std::printf("    [river] at the end: %zu rings of waits (%u gridlocks, %u deadlocks); the most cars on the road at once %d "
                "(minute %d); another place of the kind chosen %u times; arrivals %llu; errors %llu, refused %llu; "
                "final state hash %016llx\n",
                end.loops.size(), end.gridlocks, end.deadlocks, mostOnRoad, mostOnRoadAt, b.counts().otherPlaces,
                static_cast<unsigned long long>(b.machine()->counts().arrivals),
                static_cast<unsigned long long>(b.machine()->counts().errors),
                static_cast<unsigned long long>(b.machine()->counts().refused),
                static_cast<unsigned long long>(hash));
    std::printf("    [river] the longest stand, car %u, %.1f s; its card then:\n%s\n", longestStandCar, longestStandTicks * kStep,
                longestStandWhy.c_str());
    if (!busOf.empty())
        std::printf("    [river] the longest a bus stood in the road (not at a stop): bus %u, %.1f s; its card then:\n%s\n", busStandCar,
                    busStandTicks * kStep, busStandWhy.c_str());
    std::printf("    [river] contact: %llu new contacts, %llu crashes, %llu wrecks, %llu cleared\n",
                static_cast<unsigned long long>(d.crashCounts().contacts), static_cast<unsigned long long>(d.crashCounts().crashes),
                static_cast<unsigned long long>(d.crashCounts().wrecks), static_cast<unsigned long long>(d.crashCounts().cleared));
    if (!end.loops.empty()) std::printf("%s", d.describeWaiting(end).c_str());
    // RT_RIVER_WHO=365: every resident whose brain's description names that car, described (who left it where)
    if (const char* who = std::getenv("RT_RIVER_WHO")) {
        const std::string want = std::string("car ") + who;
        for (int r = 0; r < b.residentCount(); ++r) {
            const std::string text = b.describe(static_cast<citysim::brain::AgentId>(r));
            if (text.find(want + ",") != std::string::npos || text.find(want + " ") != std::string::npos ||
                text.find(want + ")") != std::string::npos)
                std::printf("    [river] resident %d:\n%s\n%s\n", r, text.substr(0, 3000).c_str(), b.traceText(r).c_str());
        }
    }
    // RT_RIVER_ROUTE=365: where that car's lane leads, and whether a route is found from it and from what it leads into
    if (const char* which = std::getenv("RT_RIVER_ROUTE")) {
        const driving::CarId id(static_cast<uint32_t>(std::atoi(which)));
        const driving::Car* c = d.car(id);
        const driving::Trip* t = c ? d.trip(d.tripOf(id)) : nullptr;
        if (c && t) {
            const engine::LaneGraph& g = *d.roads();
            const engine::Path& P = g.paths[c->path.index];
            std::printf("    [river] car %u on path %u (kind %d, %.1f m long, section %u) at %.1f; leads into:", id.index, c->path.index,
                        static_cast<int>(P.kind), P.length, P.section.index, c->along);
            for (uint32_t n = P.next.first; n < P.next.end(); ++n) {
                const engine::PathId q = g.nextPaths[n];
                driving::PathPoint from;
                from.path = q;
                from.along = 0;
                const engine::roads::Route r = d.routeBetween(c->vehicleClass, from, t->destination);
                std::printf(" %u (kind %d, %.1f m; route from it %s)", q.index, static_cast<int>(g.paths[q.index].kind),
                            g.paths[q.index].length, r.found ? "found" : "NOT found");
            }
            driving::PathPoint here;
            here.path = c->path;
            here.along = c->along;
            std::printf("; a route from where it is: %s\n", d.routeBetween(c->vehicleClass, here, t->destination).found ? "found" : "NOT found");
        }
    }
    // RT_RIVER_CARDS=365,12: those cars' driver cards at the end (following a chain of waits by hand)
    if (const char* cards = std::getenv("RT_RIVER_CARDS")) {
        std::string list(cards);
        for (std::size_t at = 0; at < list.size();) {
            const std::size_t comma = std::min(list.find(',', at), list.size());
            const int id = std::atoi(list.substr(at, comma - at).c_str());
            if (d.car(driving::CarId(static_cast<uint32_t>(id))))
                std::printf("    [river] card:\n%s\n", d.describeCar(driving::CarId(static_cast<uint32_t>(id))).substr(0, 1800).c_str());
            at = comma + 1;
        }
    }
    // WHY THE CARS STANDING AT THE END STAND: the rule each one's last decision named (its card's "now:" line)
    {
        std::map<std::string, int> why;
        for (const driving::Car& c : d.cars()) {
            if (!driving::isWaiting(c)) continue;
            const std::string card = d.describeCar(c.id);
            const std::size_t at = card.find("by rule \"");
            const std::size_t to = at == std::string::npos ? at : card.find('"', at + 9);
            ++why[at == std::string::npos ? std::string("(no rule named)") : card.substr(at + 9, to - at - 9)];
            static int shown = 0;
            if (card.find("now: the end of its way") != std::string::npos && shown++ < 3)
                std::printf("    [river] standing at the end of its way:\n%s\n", card.substr(0, 1500).c_str());
        }
        for (const std::pair<const std::string, int>& w : why) std::printf("    [river] standing at the end: %d by \"%s\"\n", w.second, w.first.c_str());
    }
    // ...and what is in the longest-standing car's way: the things on the road within reach of its front
    if (const driving::Car* car = d.car(driving::CarId(longestStandCar))) {
        constexpr Real kLookReach = 8.0;
        const driving::CarPose pose = driving::carPose(*d.roads(), d.vehicleClasses(), d.ruleSet(), *car);
        const Vec2 front(pose.front.x, pose.front.z);
        for (const driving::RoadThing& th : d.thingsOnRoad()) {
            if ((th.at - front).length() > kLookReach) continue;
            int agent = -1;
            for (std::size_t i = 0; i < sim.agents().size() && agent < 0; ++i)
                if (sim.agents()[i].uid == th.id) agent = static_cast<int>(i);
            const citysim::CitySim::CrossingAhead x =
                agent >= 0 ? sim.nextCrossing(sim.agents()[static_cast<std::size_t>(agent)]) : citysim::CitySim::CrossingAhead();
            std::printf("    [river]   in its way: thing %u at %.1f %.1f (%.1f m from its front, crosswalk %d; hold why %d; next "
                        "crossing found %d crosswalk %u to hold %.2f; resident %d): %s\n",
                        th.id, th.at.x, th.at.y, (th.at - front).length(),
                        th.crosswalk == engine::kNoIndex ? -1 : static_cast<int>(th.crosswalk),
                        agent >= 0 ? sim.holdWhyOf(agent) : -1, x.found ? 1 : 0, x.crosswalk, x.toHold,
                        agent >= 0 && agent < b.residentCount() ? 1 : 0,
                        agent >= 0 ? sim.describeAgent(agent).substr(260, 300).c_str() : "(not a walker of the sim)");
        }
    }

    // THE SIGNAL HEADS show the new driving's lamps (ADR-0456): every head the loader placed is tied to its junction
    std::size_t tied = 0;
    for (std::size_t k = 0; k < lc.city.signalHeadCount(); ++k) tied += lc.city.signalHeadJunction(k).valid() ? 1 : 0;
    std::printf("    [river] signal heads %zu, tied to the new driving's junctions %zu\n", lc.city.signalHeadCount(), tied);
    CHECK(lc.city.signalHeadCount() > 0u);
    CHECK(tied == lc.city.signalHeadCount());

    // NO RING OF WAITS LEFT STANDING (ADR-0705, ADR-0708): a ring may form for a moment and is broken as soon as it is
    // found (a minute's look can catch one first: `ringsSeen` is reported, not held). Two cars each following the other
    // across a join (#427, a following bug that clears itself in about 20 s) cannot be broken that way: reported
    // (`unbroken`), and none may be left at the end.
    const driving::Driving::RingCounts& rings = d.ringCounts();
    std::printf("    [river] rings of waits: %d seen at the minute looks; the driving's: %llu seen, %llu broken, %llu unbroken looks\n",
                ringsSeen, static_cast<unsigned long long>(rings.seen), static_cast<unsigned long long>(rings.broken),
                static_cast<unsigned long long>(rings.unbroken));
    CHECK(end.loops.empty());
    // EVERY WALK SIGNAL WALKS in some phase (a crosswalk that never shows WALK strands its walkers behind the kerb)
    CHECK(d.rightOfWay().counts.walksNever == 0u);
    CHECK(d.signalProblems().empty());
    CHECK(b.machine()->counts().errors == 0u);
    CHECK(b.machine()->counts().refused == 0u);

    // WHAT WAS MADE AND WHAT HAPPENED, pinned from the run of 2026-11-18 (ADR-0457; looked at: the way to work builds from
    // minute 3, the most on the road 117 at minute 11, back to 55 at minute 19 and 117 again at 30 as the way home and a
    // jam at lane junction 29 build up: 99 of the 117 standing at the end, car 91 behind about 40 residents queued at
    // crosswalk 123's kerb end from minute 5, a known fault not yet diagnosed; 8 residents in no_way all run, planning
    // again each minute, most of the 225 no-plans). Another stretch of the day (RT_CROWD_MINUTES) holds only the rings.
    // RE-PINNED at the S7 re-bake (ADR-0478; the roads of ADR-0470..0473 and 0477, the lots' frontage and walkways of
    // ADR-0474..0476): places in a cut-off part on foot 97 -> 23 (level_walk_join), so nobody is left in no_way (8 -> 0)
    // and no-plans fall 225 -> 9; trips 259 -> 322, parked 141 -> 210, arrivals 621 -> 753, the most on the road 117 ->
    // 135 (still minute 11). Fewer households hold a car: cars 388 -> 364 (with one 415 -> 393), the kerb spaces having
    // moved with the stop lines. Worse, small: walks blocked 7 -> 11, another place 6 -> 9. The known jam is still there,
    // another car: car 237 stands 1540.6 s from minute 5 giving way to people crossing (was car 76, 1480.9 s). Rings still
    // 0, touching spells 0. Hash 0x83b99189cfc16fbd -> 0xc02460bd06f44189.
    // RE-PINNED for ADR-0479 (the pavement layers' rounding slivers and spikes taken off, the sidewalk's necks kept): the
    // lots regrown on the new pavement gaps and the walks laid on the cleaned sidewalk. Better: walks blocked 11 -> 0,
    // another place 9 -> 0, no-plans 9 -> 0, the longest stand 1540.6 s (car 237) -> 734.7 s (car 19). Worse, small:
    // arrivals 753 -> 730, trips 322 -> 318, parked 210 -> 209. Cars 364 -> 383 (with one 393 -> 407), the most on the
    // road 135 -> 139 (still minute 11). Rings 0, touching spells 0. (An opening alone, without keeping the necks, cut
    // sidewalks in two and went the wrong way: arrivals 692, walks blocked 21, no way 42; not kept.)
    // RE-PINNED at the street map's deletion (#306; ADR-0480 W3, W3b and the sweep), whatever the new system gives
    // (Glenn: "kill the old system and replace it ... iron out bugs afterwards"): people walk the road model's walks by
    // the one router (W3), river_town's sliver streets went (s8, s9, s10, s169), the crowd maker holds each home's kerb
    // spaces and puts places only where the walks reach (W3b), and the sim's own walkers rest at walk points, not
    // street-map nodes. Cars 383 -> 391 (with one 407 -> 413); the most on the road 139 at minute 11 -> 98 at minute 10;
    // trips 318 -> 292; parked 209 -> 240; ARRIVALS 730 -> 472 (on the known-bugs list: about 410 of the 630 are
    // walking at any minute from minute 8, and why the walks take longer is not known); the longest stand 734.7 s
    // (car 19) -> 450.2 s (car 20). No plan, blocked, another place, rings, touching spells: 0.
    // (At the sweep's second half: the most on the road 99 at minute 11, trips 290, parked 237, arrivals 475.)
    // RE-PINNED when every walk signal got a phase to walk in (ADR-0480, the sweep's bugs, 1): 14 of the 432 lit
    // crosswalks showed WALK in no phase -- a near turn out of their arm meets no car, so the phase builder's single-turn
    // fill made it green in every phase -- and only jaywalkers crossed them; queues stood behind their kerbs all run
    // (crosswalk 36 at junction 8 held about 15 people). Walkers standing still fell from about 190 at any moment to about
    // 95. ARRIVALS 475 -> 675; trips 290 -> 316; parked 237 -> 245; the most on the road 99 -> 102 (still minute 11).
    // Walking at minute 30 416 -> 369 (most of them on 900 m-plus walks to work: the crowd's days). No plan, blocked,
    // another place, rings, touching spells: still 0. The longest stand is the same, 450.2 s (car 20).
    // RE-PINNED when a drive is priced by the driving's router, kerb lane to kerb lane at the limit each road is driven
    // at (ADR-0480, the sweep's bugs, 4; it was priced along the sidewalks): the most on the road 102 -> 111 (still
    // minute 11); parked 245 -> 229; arrivals 675 -> 663; trips the same, 316. 566 car legs priced, none on the freeway:
    // river_town's trips never pay for its ramps (brain_crowd checks a drive that does).
    // RE-PINNED when the buses drive their lines (ADR-0483): 6 buses on the 3 lines of its road file, each driving to
    // its next stop, standing there 20 s, and on. The most on the road 111 -> 120 (still minute 11: the buses among
    // them); arrivals 663 -> 665; trips and parked the same (316, 229). Nobody rides them yet (step 4).
    // RE-PINNED when the brain took its people from the city's own households (ADR-0490; the one-brain plan's step 1):
    // the crowd generator's 630 invented residents at invented places became 630 people of 343 of the households its
    // dwellings were filled with (drawn in a seeded order; 84 more were passed over, their home with too few kerb spaces
    // for their cars or walked to from nowhere), at home in their real buildings, a worker going to their own job (329 of
    // them) and home, everyone else staying home. Households 582 -> 343, cars 397 -> 180 (a child or a hall student
    // drives none), residents with one 427 -> 263, markers 799 -> 284 (one per real home or job used). The crowd's days
    // sent 94% of people to work at least 900 m away; real jobs are mostly near, so most walk: trips by car 433 -> 92,
    // parked 277 -> 69, the most on the road 206 at minute 10 -> 37 at minute 21, arrivals 597 -> 1282; walks blocked
    // 2 -> 0, another place 1 -> 0, no plan 1 -> 0. Touching spells 2 -> 0 (#327's check passes on this run).
    // A NEW FAILURE, the bus's: a motorcycle (car 118) stands at junction 62's far turn from minute 6 with bus 6 behind
    // it, for the sim's own walkers standing at rest in the carriageway across the turn (#333).
    // RE-PINNED when the brain's people keep their ROLE'S DAY (ADR-0491; the one-brain plan's step 2a): the sim's role
    // table on the sim's clock, going where the sim's own choosers send them (lunch, an outing, an errand, a campus
    // break), in place of people.lua's stand-in round of minutes. The test's clock runs 10:31 to 11:00, so at minute 1
    // every worker is due at work and every day-out role goes out: 288 set out at once (spread over ticks, eight a tick,
    // so the brain's worst tick is 5.6 ms, not 129). The stand-in's draws are gone, so the seeded households are others:
    // households 343 -> 337, cars 180 -> 204, residents with one 263 -> 296; markers at the start 284 -> 115 (only the
    // homes now: a job's or a venue's marker is made when a day first goes there). Trips by car 92 -> 72, parked 69 ->
    // 65, the most on the road 37 at minute 21 -> 63 at minute 5 (the morning's late start, all at once); arrivals 1282
    // -> 392 (the stand-in sent workers back and forth every few minutes; a real day stays at work).
    // RE-PINNED when the brain runs EVERY household (ADR-0493; the one-brain plan, step 4; river_town's brainPeople
    // 630 -> -1): 5115 people of 2686 households, of the sim's 5149 (16 households left out, their home with no street
    // beside its door). No home needs 24 kerb spaces any more (a household has the cars it can park: 899 cars found no
    // free space), a car names its space, and people at home or work are indoors (people.lua intent be_at), sharing a
    // tower's door. Residents 630 -> 5115, households 337 -> 2686, cars 204 -> 824 (with one 296 -> 1212), home markers
    // 115 -> 278; trips by car 72 -> 164, parked 65 -> 151, the most on the road 63 at minute 5 -> 117 at minute 6;
    // arrivals 392 -> 3281. The day: set out 436 -> 3611, arrived 392 -> 3247, at work 218 -> 1767, still nobody at a
    // shut place or outside their shift; nowhere 2 -> 8 and no way 0 -> 62 (places no walk reaches: a day gives up on
    // one and wants to be where it is), plans with no way 0 -> 317 (nine people stay in no_way, their own last place cut
    // off on foot from where they stand).
    // RE-PINNED when a resting day sleeps until its next event, near people with nothing to do are not stepped and
    // trips due at once wait their turn first come first served (ADR-0496): the most on the road 117 -> 120 (still
    // minute 6), trips by car 164 -> 169, parked 151 -> 156, arrivals 3281 -> 3249; set out 3611 -> 3604, arrived 3247
    // -> 3215, at work 1767 the same; no way 62 -> 64, plans with no way 317 -> 332. The brain 0.87 -> 0.37 ms a tick.
    // RE-PINNED when the old sim's people went (ADR-0499; the one-brain plan, step 2b): its goal layer, tiers and sleep
    // queue deleted, the sim's step only moves bodies out on the street. The 34 people the brain does not run (16
    // households whose home has no street beside its door) no longer walk the old sim's days: trips by car 169 -> 170,
    // parked 156 -> 153, arrivals 3249 -> 3259; set out 3604 -> 3600, arrived 3215 -> 3224, at work 1767 -> 1766, no
    // way 64 -> 63, plans with no way 332 -> 318. The whole step 2.9 ms a tick (the brain 0.29).
    // RE-PINNED when a block's and a lot's dice came from their own outlines and the blocks were taken in the order they
    // stand (ADR-0503, #317 step 6a; lots tag 2026-11-25.1): every lot regrown once, so other buildings, dwellings and
    // jobs. Residents 5115 -> 5134, households 2686 -> 2699, cars 824 -> 787, residents with one 1212 -> 1159, home
    // markers 278 -> 291; the most on the road 120 -> 127 (still minute 6); trips by car 170 -> 165, parked 153 -> 155,
    // arrivals 3259 -> 3357; set out 3600 -> 3667, arrived 3224 -> 3317, at work 1766 -> 1782, nowhere 8 -> 4, no way
    // 63 -> 50, plans with no way 318 -> 178. The longest stand 1456.0 s (car 482, waiting to change lanes at the end of
    // its way, #328's kind).
    // RE-PINNED when the lots were grown, cut and written a tile at a time (ADR-0504, #317 step 6b; lots tag
    // 2026-11-25.2): every block's number now 31 bits (so other dice), the blocks' records in tile order. Residents 5134
    // -> 5106, households 2699 -> 2715, cars 787 -> 865, residents with one 1159 -> 1280, home markers 291 -> 280; the
    // most on the road 127 -> 137 (still minute 6); trips by car 165 -> 179, parked 155 -> 163, arrivals 3357 -> 3227;
    // set out 3667 -> 3520, arrived 3317 -> 3200, at work 1782 -> 1759, nowhere 4 the same, no way 50 -> 42, plans with
    // no way 178 -> 238. A NEW FAILURE, the buses' check below: bus 11 stood 192.3 s at junction 50's red light
    // (its far turn), over the 180 s it allows -- not re-pinned, for the driving's owner to judge (#344).
    // RE-PINNED when river_town took the island's trees, grass and ground cover (ADR-0511: recipe trees in its lots, the
    // wild forest round it): trips by car 179 -> 174, parked 163 -> 158, arrivals 3227 -> 3216; set out 3520 -> 3523,
    // arrived 3200 -> 3190, no way 42 -> 41, plans with no way 238 -> 237. The people, homes and cars the same. Bus 11
    // still stands 192.3 s at junction 50 (#344).
    // RE-PINNED when a day's pick of a seat, a track or a group is used again, and a park is visited outside (ADR-0512;
    // at 30 minutes 58 people using a spot, 5 in a group, 231 standing outside): trips by car 174 -> 173, parked 158 ->
    // 157, arrivals 3216 -> 3225; set out 3523 -> 3503, arrived 3190 -> 3199, no way 41 -> 42, plans with no way 237 ->
    // 238; and one resident rode a bus (the riders' checks below).
    // RE-PINNED at the merge of the open lots' prefabs (ADR-0524: playgrounds and outdoor furniture placed by name,
    // lots tag 2026-11-25.3): residents 5106 -> 5107, households 2715 -> 2716, cars 865 -> 851; the most on the road
    // 137 -> 134; trips by car 173 -> 170, parked 157 -> 158, arrivals 3225 -> 3053; set out 3503 -> 3377, arrived 3199 ->
    // 3029, at work 1759 -> 1765, no way 42 -> 32, plans with no way 238 -> 156; bus calls 181 -> 184. The bus's long
    // stand (#344) is gone with this layout.
    // RE-PINNED when the people near the player set out first (ADR-0514): the most on the road 134 -> 135; trips by car
    // 170 -> 178, parked 158 -> 163, arrivals 3053 -> 3066; set out 3377 -> 3364, arrived 3029 -> 3042, at work 1765 ->
    // 1764; bus calls 184 -> 157 and the bus check fails again: bus 6 stands 935.8 s giving way to car 385, whose body is
    // on the crossing point (#344, the driving's to fix).
    // RE-PINNED when a far person's drive moves their car and a car leg ahead no longer keeps anyone near (ADR-0516; the
    // level's player start is the tier centre here, so most of the town's drivers now drive far, on the clock): the most
    // on the road 135 -> 51 (still minute 6); trips by car 178 -> 63, parked 163 -> 58, arrivals 3066 -> 3078; set out
    // 3364 -> 3362, arrived 3042 -> 3054, at work 1764 -> 1767, no way 32 -> 33, plans with no way 156 -> 157; bus calls
    // 157 -> 189, and the bus check passes again (the longest stand 104.1 s, bus 12: fewer cars in its way, #344 not
    // fixed). The brain 0.306 ms a tick.
    // RE-PINNED when this case was made the town's near-driving case again, everyone near (ADR-0517: a near ring wider
    // than the town, kEveryoneNear; far drives are the far case's): the most on the road 51 -> 131 (still minute 6);
    // trips by car 63 -> 166, parked 58 -> 156, arrivals 3078 -> 2947; set out 3362 -> 3289, arrived 3054 -> 2923, at
    // work 1767 -> 1764, no way 33 -> 32, plans with no way 157 -> 156; bus calls 189 -> 178 (the bus check passes:
    // bus 9, 87.2 s); one resident rode a bus (riders' waits, boardings, got off 0 -> 1; the residents' waits and rides
    // 0 -> 1). The brain 0.396 ms a tick (everyone stepped near).
    // RE-PINNED when a park visit goes into the park (ADR-0539: a free seat or lawn spot of the park's, else the visit
    // spent out of sight there; at 30 minutes the town's standing outside 167 -> 9, the 9 at a street corner's walk
    // point, and 80 park visits seated, 616 out of sight): the most on the road 131 -> 128 (still minute 6); trips by
    // car 166 -> 165, parked 156 -> 153, arrivals 2947 -> 2926; set out 3289 -> 3296, arrived 2923 -> 2900, at work
    // 1764 -> 1762, no way 32 -> 36, plans with no way 156 -> 170; bus calls 178 -> 165, the resident's bus ride gone
    // (riders' waits, boardings, got off 1 -> 0; the residents' waits and rides 1 -> 0), and the bus check FAILS again:
    // bus 5 stands 710.7 s giving way to car 385, which waits for room behind car 698, stood 1,459 s waiting to change
    // lanes with no room to (#344, #328: the driving's; car 698 stood as long before this change, with no bus behind it)
    // RE-PINNED when every plan waits its turn in one queue with a budget a tick (ADR-0529: brain.lua plan_budget_ms 2.4
    // at plan_estimate_ms 0.3, 8 turns a tick, near people first): trips by car 165 -> 164, parked 153 -> 154; set out
    // 3296 -> 3295, at work 1762 -> 1763, plans with no way 170 -> 166; bus calls 165 -> 166; the bus check still fails
    // (#344: bus 5, 710.7 s, as before)
    // RE-PINNED when the tick's plans are made at once (ADR-0560: decided together, taken up by agent id; every kerb
    // space given its handle when the town is built, not as first asked): arrivals 2926 -> 2925, arrived 2900 -> 2899;
    // bus calls 166 -> 164; the bus check still fails (#344, bus 5, 710.7 s)
    // RE-PINNED with the road changes (ADR-0565, an off-ramp's lane takes its turns at its terminal; ADR-0568, the kerb
    // returns on one level from the stated junction, lanes tag 2026-11-29.1): the kerb spaces near homes changed, so
    // household cars 851 -> 867 and residents in a household with one 1280 -> 1305; the most on the road 128 -> 132 (at
    // minute 6 still); trips by car 164 -> 175, parked 154 -> 162; arrivals 2925 -> 2917; set out 3295 -> 3298, arrived
    // 2899 -> 2891, at work 1763 -> 1764, plans with no way 166 -> 165; bus calls 164 -> 182; and the bus check passes
    // again (#344: bus 9, 87.2 s)
    // RE-PINNED with the gardens and fountains as prefabs (ADR-0524 parts 3-4, lots tag 2026-11-30.1: the park paths' sidewalk-km 43.0351 -> 43.0331, so one walker fewer, 5164 -> 5163, and the households drawn again) and the marker spots kept on their own sidewalk (ADR-0571): residents 5107 -> 5106, households 2716 -> 2715, household cars 867 -> 881 and residents
    // in a household with one 1305 -> 1301 (a draw of homes, cars and kerb spaces over 2715 households, not 2716); the
    // most on the road 132 -> 131 (at minute 6 still); trips by car 175 -> 165, parked 162 -> 156; arrivals 2917 -> 2921;
    // set out 3298 -> 3286, arrived 2891 -> 2901, at work 1764 -> 1763, no way 36 -> 31, plans with no way 165 -> 143
    // (the merge alone had them 51 and 357: a big block's people stood past their street's end, ADR-0571); bus calls
    // 182 -> 167; three residents waited for a bus and none boarded (riders' waits 0 -> 3, the residents' waits 0 -> 3);
    // and the bus check FAILS again (#344, #361: bus 11 stands 975 s behind car 340's queue)
    // RE-PINNED with cars by kind of home, dealt their kerb spaces with the households (at most three in four of a kerb's
    // spaces, the rest for arrivals; up to 600 m on foot from home), and jobs drawn by kind of work (ADR-0573): 1380 cars
    // drawn, 747 with a space (881 before), residents in a household with one 1301 -> 1115; river_town is one town, so
    // every job is in it, but no longer all 300-900 m away: the most on the road 131 -> 80 (minute 6 -> 8), trips by car
    // 165 -> 140, parked 156 -> 130; arrivals 2921 -> 2968; set out 3286 -> 3302, arrived 2901 -> 2946, at work 1763 ->
    // 1799; the day's no way 31 -> 35, no plan 143 -> 152; bus calls 167 -> 177; two residents waited, none boarded
    // (riders' waits 3 -> 2, the residents' 3 -> 2); and the bus check passes again (bus 12 stood 105.1 s at most)
    // (ADR-0575, the bus stops covered shelters: their walls in the walkers' way, their benches the people waiting's --
    // trips by car 140 -> 138, parked 130 -> 128, arrivals 2968 -> 2962, set out 3302 -> 3304, arrived 2946 -> 2940)
    // (every pinned number on one line, to re-pin from)
    std::printf("    [river] pins: residents %d households %d cars %zu withCar %d homeMarkers %zu mostOnRoad %d at %d trips %u "
                "parked %u arrivals %u setOut %u dayArrivals %u toWork %u nowhere %u noWay %u noPlans %u touches %llu "
                "hash 0x%016llx buses %u busCalls %u waits %u boardings %u alightings %u leftFull %u busWaits %u busRides %u\n",
                b.residentCount(), households, b.cars().size(), withCar, homeMarkers, mostOnRoad, mostOnRoadAt,
                b.counts().tripsBegun, b.counts().parkedReports, b.machine()->counts().arrivals, b.counts().daySetOut,
                b.counts().dayArrivals, b.counts().dayToWork, b.counts().dayNowhere, b.counts().dayNoWay,
                b.machine()->counts().noPlans,
                static_cast<unsigned long long>(sim.drivingHost().measurements().rows().touches.spells),
                static_cast<unsigned long long>(hash), sim.drivingHost().counts().buses, sim.drivingHost().counts().busCalls,
                sim.buses().counts().waits, sim.buses().counts().boardings, sim.buses().counts().alightings,
                sim.buses().counts().leftFull, b.counts().busWaits, b.counts().busRides);
    // RE-PINNED 2026-12-20 (ADR-0751): stale since ADR-0671 moved the case to ci_town (5106 residents then were
    // river_town's); every number below is ci_town's at ADR-0750, the run printed on the "pins" line above.
    if (minutes == kRiverMinutes) {
        // RE-PINNED 2026-12-22 (ADR-0768..0780, the buildings and street trees; lots tag 2026-12-22.1): the homes are laid
        // out differently and the street trees fewer, so the households are drawn again, and a park's lawn now stops at
        // its lot line (groups had stood in the road). Residents 1901 -> 1902, households 1024 -> 1030, with a car 904 ->
        // 905, home markers 300 -> 315, most on the road 68 -> 71 (minute 15 -> 26), trips 37 -> 48, parked 32 -> 42,
        // arrivals 572 -> 616, set out 681 -> 756, at work 155 -> 170, nowhere 1 -> 0
        CHECK(b.residentCount() == 1902);
        CHECK(households == 1030);
        CHECK(b.cars().size() == 643u);
        CHECK(withCar == 905);
        CHECK(homeMarkers == 315u);
        CHECK(mostOnRoad == 71);
        CHECK(mostOnRoadAt == 26);   // (27 -> 15, ADR-0760: the lane drops' joins)
        CHECK(b.counts().tripsBegun == 52u);   // (41 -> 37, ADR-0760; 48 -> 52, ADR-0792)
        CHECK(b.counts().parkedReports == 47u);   // (35 -> 32, ADR-0760; 42 -> 47, ADR-0792)
        CHECK(b.counts().walksBlocked == 0u);
        CHECK(b.counts().otherPlaces == 0u);
        CHECK(b.machine()->counts().arrivals == 622u);   // (616 -> 622, ADR-0792)
        // THE DAY (ADR-0491): nobody arrives at a place that is shut; every worker reaching their job does so inside their
        // shift; 436 trips begun, 392 arrived, 218 at work. Nowhere to go twice (one person's job has no street beside
        // it: their day tries again each quarter hour), no way 0.
        CHECK(b.counts().dayArrivedShut == 0u);
        CHECK(b.counts().dayToWorkOffShift == 0u);
        CHECK(b.counts().daySetOut == 748u);   // (694 -> 681, ADR-0760; 756 -> 748, ADR-0792)
        CHECK(b.counts().dayArrivals == 622u);
        CHECK(b.counts().dayToWork == 171u);   // (154 -> 155, ADR-0760; 170 -> 171, ADR-0792)
        CHECK(b.counts().dayNowhere == 0u);
        CHECK(b.counts().dayNoWay == 0u);
        CHECK(b.machine()->counts().noPlans == 0u);
        // (failing with lane changes on, 2 spells, #327; none since ADR-0490's people)
        // (ci_town, ADR-0751: 1 spell, 4 after the review's renumbering; 0 since ADR-0760, #437: three were at a lane
        // drop with no join record. The touches are printed below when there are any)
        {   // (each touch, for the record: which cars, the kind, where, how long, and each side's path and what held it)
            const driving::TouchRow& t = sim.drivingHost().measurements().rows().touches;
            std::vector<driving::TouchSpell> all = t.kept;
            for (const driving::TouchSpell& o : t.open()) all.push_back(o);
            for (const driving::TouchSpell& sp : all)
                std::printf("    TOUCH cars %u %u kind %s at %.1f %.1f from %.1f s for %.1f s depth %.2f gap %.2f\n",
                            static_cast<unsigned>(sp.a.car.index), static_cast<unsigned>(sp.b.car.index), driving::touchKindKey(sp.kind), sp.x, sp.z, sp.firstSeconds, sp.seconds(),
                            sp.worstDepth, sp.bandGap);
            for (const driving::TouchSpell& sp : all)
                for (const driving::TouchSide* sd : {&sp.a, &sp.b})
                    std::printf("      car %u path %u along %.1f speed %.1f driven %d bigger %d bound %d by car %u\n", static_cast<unsigned>(sd->car.index),
                                static_cast<unsigned>(sd->path.index), sd->along, sd->speed, int(sd->driven), int(sd->drawnBigger),
                                int(sd->binding.by), static_cast<unsigned>(sd->binding.car.index));
        }
        // ONE GRAZE IS KNOWN (#445): lanes 790 and 791 are drawn 0.19 m too close, with no record between them, so a pair
        // side by side there overlaps by 0.12 m for a tick. That kind, that shallow, once; any other touch fails.
        {
            const driving::TouchRow& t = sim.drivingHost().measurements().rows().touches;
            std::vector<driving::TouchSpell> all = t.kept;
            for (const driving::TouchSpell& o : t.open()) all.push_back(o);
            CHECK(t.spells <= 1u);
            for (const driving::TouchSpell& sp : all)
                CHECK(sp.kind == driving::TouchKind::NoRecordClose && sp.worstDepth < 0.15 && sp.seconds() < 0.1);
        }
        // 0x9757add914fdb773 -> 0x4b8f868f3d5e05e0 (ADR-0458): 27 paths' crossings of 5 crosswalks on sloping junctions
        // are each one whole record now, so who gives way to whom there moved; every count above is unchanged
        // 0x4b8f868f3d5e05e0 -> 0xde1f57edbda09ebc (ADR-0460): river_town's old walkers no longer hail cabs that never
        // existed (hailChance 0.25, no cabs: a quarter of the walkers facing 350 m or more stood at the kerb all run);
        // they walk. Put back, the old hash returns exactly. Trips 263 -> 259, parked 145 -> 141, arrivals 623 -> 621.
        // 0xde1f57edbda09ebc -> 0x83b99189cfc16fbd (ADR-0461): the 15 fire engines parked in river_town's fire stations
        // were rows 0-14 of the old sim's vehicle list, and a car entity is numbered past every row (nextCarNumber), so
        // every household car's number is 15 lower now (the longest stand: car 91 -> 76). Every count, every minute,
        // is the same.
        // 0x83b99189cfc16fbd -> 0xc02460bd06f44189 (ADR-0478, the S7 re-bake): the counts above.
        // 0xc02460bd06f44189 -> 0xa15a1ec8afaff85d (ADR-0479, the pavement layers cleaned): the counts above.
        // 0xa15a1ec8afaff85d -> 0x9362ecbc934c82cf (#306, the street map's deletion, its first half): the counts above.
        // 0x9362ecbc934c82cf -> 0xf9c704ff73207220 (#306, its second half): the street furniture planned on the road
        // model -- one signal pole per arriving arm, a sidewalk's width back from its mouth; lamps and kerb life along
        // each kerb -- so the walkers' obstacles (the poles and the furniture) stand elsewhere: the counts above.
        // 0xf9c704ff73207220 -> 0x12277ea4937a87e4 (every crosswalk's walk signal walks in some phase): the counts above.
        // 0x12277ea4937a87e4 -> 0x331264b35e85398b (a drive priced by the driving's router): the counts above.
        // 0x331264b35e85398b -> 0x96738d598af1e6e2 (ADR-0483: the buses drive their lines): the counts above.
        // 0x96738d598af1e6e2 -> 0x84834e8b10e27894 (ADR-0484: people ride the buses, and the fleet is sized by the
        // measured traffic factor): most on the road 120 -> 126, trips 316 -> 312, parked 229 -> 223, arrivals 665 -> 658
        // (a bus trip is a trip the brain counts as one arrival, after a wait and a ride, where a drive was before)
        // 0x84834e8b10e27894 -> 0xf5c3d679818d2ee3 (ADR-0485: a post and a bench at each of the 38 stops, and the
        // street trees within 3 m of one gone, so the walkers' obstacles moved): parked 223 -> 225, arrivals 658 -> 660;
        // the riders' counts are the same
        // 0xf5c3d679818d2ee3 -> 0xd99d3758b0039615 (a walker's crossing state goes with the near tier, city_sim.cpp
        // setTier): a walker that went far kept "on crosswalk N" from its last near step, and the drivers gave way to it
        // for ever -- bus 7 stood 410 s in junction 53 for two children a block past crosswalk 219. The longest a bus
        // stood in the road 410 -> 87 s (a red light); most on the road 126 -> 124 (minute 11 -> 10), trips 312 -> 321,
        // parked 225 -> 245, arrivals 660 -> 672,
        // the buses' calls 154 -> 167, their legs 4.17 -> 3.79 times the free-flow time
        // 0xd99d3758b0039615 -> 0xc5fa9c993e9148d7 (sitting 5: cars pull out of and into kerb spaces on the driving's
        // curve, no drawn 2.5 s slide; the space a driver heads for is held for it): most on the road 124 -> 125 (still
        // minute 10), trips 321 -> 320, parked 245 -> 247, arrivals 672 -> 676, boardings 40 -> 45; rings and touching
        // spells still 0; the longest a bus stood in the road 87 -> 102 s (under the 180 s check); legs 3.79 -> 3.83 times
        // 0xc5fa9c993e9148d7 -> 0xf4b923be54a7b75b (sitting 5: LANE CHANGES ON BY DEFAULT): homes placed where routes
        // reach, so cars 391 -> 397; more drive: trips 320 -> 430, the most on the road 125 -> 200 (minute 10), parked
        // 247 -> 275, arrivals 676 -> 590, the buses' calls 167 -> 152, riders 45 -> 20 boardings. WORSE, and two checks
        // fail: 2 touching spells and bus 7 stood 1150 s (#326: a car left parked in a lane past junction 11; #327)
        // 0xf4b923be54a7b75b -> 0x67a1b7581e4e1dac (sitting 6: junctions by judgement): most on the road 200 -> 201,
        // trips 430 -> 419, parked 275 -> 250, arrivals 590 -> 570, bus calls 152 -> 144, boardings 20 -> 18; rings 0;
        // touching spells 2 -> 1. The same two failures (#326, #327).
        // 0x67a1b7581e4e1dac -> 0x86dd6401bb40c85c (sitting 7: contact and crashes; a car nobody drives standing on a
        // lane is a thing in drivers' way): every count above the same; 1 new contact, no crash rolled.
        // 0x86dd6401bb40c85c -> 0xeb213119d367acfd (#326: a car missing its turn with no way on from its lane is no longer
        // reported "no route" to the host -- its resident got out and left it standing in the lane past junction 11, and
        // the queue behind it, a bus among them, stood for good): most on the road 201 -> 203, trips 419 -> 444, parked
        // 250 -> 303, arrivals 570 -> 612, bus calls 144 -> 166, bus rides 10 -> 19; the longest a bus stood in the road
        // 1150 s -> 99 s (passes). Car 365 still stands at the end of a 20 m lane piece waiting to change lanes with no
        // room to (#328).
        // 0xeb213119d367acfd -> 0x537a4261659664d2 (the alpha review, P1-1): the lane-change safety check read the
        // follower behind a gap by id as if it were a record index (the crowd's ids are sparse) -- now the real one, so
        // more changes wait for a safe gap: most on the road 203 -> 206, trips 444 -> 433, parked 303 -> 277, arrivals
        // 612 -> 597, bus calls 166 -> 165; the longest a bus stood in the road 99 s -> 117 s (passes)
        // 0x537a4261659664d2 -> 0x982f4b5f055d37a8 (#328: as brain_crowd's; buses end at their stops in the kerb lane):
        // every count the same
        // 0x982f4b5f055d37a8 -> 0x0c184c57be58cc6a (ADR-0490: the brain's people are the city's own households): the
        // counts above, and the buses' below
        // 0x0c184c57be58cc6a -> 0x4d453ad8fdb637d9 (ADR-0491: the brain's people keep their role's day): the counts above
        // and the buses' below
        // 0x4d453ad8fdb637d9 -> 0x7ed5a8a9fec97fa4 (ADR-0493: the brain runs every household): the counts above, and
        // the buses' below
        // 0x7ed5a8a9fec97fa4 -> 0x0e41f1185e8239f8 (ADR-0496: resting days sleep, and the rest): the counts above
        // 0x0e41f1185e8239f8 -> 0x5ab02c088a376691 (ADR-0499: the old sim's people gone): the counts above
        // 0x5ab02c088a376691 -> 0xf535cd1ac2925c02 (ADR-0503: every lot regrown once, seeds from outlines): the counts
        // above and the buses' below
        // 0xf535cd1ac2925c02 -> 0xb25113df86e3d71d (ADR-0504: the lots grown a tile at a time): the counts above
        // 0xb25113df86e3d71d -> 0x758473badca5cd6d (ADR-0511: the island's trees and grass): the counts above
        // 0x758473badca5cd6d -> 0x04c8e169c079ad4e (ADR-0512: seats, tracks and groups used): the counts above
        // 0x04c8e169c079ad4e -> 0x30c0a4fc1d5cd66d (ADR-0524: the open lots' prefabs): the counts above
        // 0x30c0a4fc1d5cd66d -> 0x0225f04032f23112 (ADR-0514: the near player's people set out first): the counts above
        // 0xb9992bc45228fc52 -> 0x831b01d985c4d317 (ADR-0539: a park visit goes into the park): the counts above
        // 0x831b01d985c4d317 -> 0xb3765a334dbe7f25 (ADR-0529: plans wait their turn in one queue): the counts above
        // 0xb3765a334dbe7f25 -> 0xfda8de11ad3ca77e (ADR-0560: the tick's plans made at once): the counts above
        // 0xfda8de11ad3ca77e -> 0x8429db675a879476 (ADR-0565 and ADR-0568: the road changes; the counts above)
        // 0x8429db675a879476 -> 0xdd321595a67bc0f3 (ADR-0524's prefabs and ADR-0571's spots: the counts above)
        // 0xdd321595a67bc0f3 -> 0x659b1c876c912b61 (ADR-0573: cars by kind of home, jobs by kind of work; the counts above)
        // 0x659b1c876c912b61 -> 0x2535e5473f25d700 (ADR-0575: the covered shelters; the counts above)
        // 0x2535e5473f25d700 -> 0xadae258bcc254a11 (ADR-0751: re-pinned on ci_town)
        // 0xadae258bcc254a11 -> 0x9ca264bfed921239 (ADR-0752: a manoeuvring car reads the way it moves half its length
        // on, so where it looks for walkers moved; every count the same)
        // 0x9ca264bfed921239 -> 0x12fa09e6398ff906 (ADR-0760: every lane drop has its join record, so cars at a drop
        // take turns; the counts above moved with who reached where)
        // 0x12fa09e6398ff906 -> 0xdb85afe8374a485b (ADR-0768..0780: the homes, the trees and the lawns; the counts above)
        // 0xdb85afe8374a485b -> 0x4c444d586e3c87a1 (ADR-0792: a driver counts the car in front when it looks for room
        // beyond a junction; the counts above)
        CHECK(hash == 0x4c444d586e3c87a1ull);
        // THE BUSES (ADR-0483, ADR-0484): 13 on the 3 lines (the service file's headway over each round trip at the
        // measured traffic factor), calling at 154 stops in the 30 minutes
        CHECK(sim.drivingHost().counts().buses == 4u);   // (13 -> 4, ADR-0751: ci_town's 3 lines)
        // (165 -> 147, ADR-0490: bus 6 stood behind car 118, #333; 147 -> 160, ADR-0491: bus 4 stood there instead)
        // (160 -> 182, ADR-0493: nobody stands in junction 62's turn now that the old sim walks nobody, #333)
        CHECK(sim.drivingHost().counts().busCalls == 37u);   // (39 -> 37, ADR-0760)   // (177 -> 39, ADR-0751: ci_town)   // (167 -> 177, ADR-0573: the cars and the jobs)   // (182 -> 167, ADR-0524/0571: the prefabs, the spots)   // (164 -> 182, ADR-0565/0568: the road changes)   // (166 -> 164, ADR-0560: plans at once)   // (165 -> 166, ADR-0529: the plans' queue)   // (178 -> 165, ADR-0539: park visits in the park)   // (189 -> 178, ADR-0517: everyone near)   // (157 -> 189, ADR-0516: most drivers far)   // (184 -> 157, ADR-0514: bus 6 stood, #344)   // (182 -> 180, ADR-0496; 180 -> 184, ADR-0503; 184 -> 181, ADR-0504)
        // ...and no bus stands in the road, away from a stop, for minutes: a red light and a queue are the most it waits
        // (87 s); a bus held by something that never goes was 410 s
        // (FAILING from ADR-0490 to ADR-0491, the sim's own walkers standing in junction 62's turn, #333; passes since
        // ADR-0493, the old sim walking nobody: bus 9, 87.2 s)
        // (FAILING from ADR-0524/0571's re-pin to ADR-0573: bus 11 stood 975 s in a queue behind cars that stand for good
        // -- a car stopped for "no room beyond" with its body on a crossing point holds it, #361, #344; passes again with
        // ADR-0573: bus 12, 105.1 s)
        CHECK(busStandTicks * kStep < 180.0);
        // THE RIDERS (ADR-0484): residents and the sim's own walkers wait, board and get off; no full bus left anyone
        {
            const citysim::BusRiders::Counts& rc = sim.buses().counts();
            // (ADR-0490: fewer far trips, so fewer by bus: waits 25 -> 11, boardings 20 -> 3, got off 19 -> 2; the
            // residents' waits 21 -> 3, rides 19 -> 2)
            // (ADR-0491: nobody: waits 11 -> 0, boardings 3 -> 0, got off 2 -> 0; the residents' waits 3 -> 0, rides
            // 2 -> 0. The sim's own walkers began 2482 trips, a ride found for each, none beating the walk by
            // kBusBeatsWalk; none of the brain's 218 to work went by bus: #335)
            // (ADR-0512: one resident rode, got off 0 -> 1, rides 0 -> 1 -- with no boarding or wait counted: a ride
            // begun far and ended near counts only its end, #345)
            // (ADR-0514: the rider gone again, got off 1 -> 0, rides 1 -> 0)
            // (ADR-0517, everyone near: one rider, waits, boardings and got off 0 -> 1; the residents' waits and rides 0 -> 1)
            // (ADR-0539, park visits in the park: the rider gone, waits, boardings and got off 1 -> 0; the residents'
            // waits and rides 1 -> 0)
            // (ADR-0524/0571, the prefabs and the spots: three residents waited at a stop, none boarded in the 30 minutes;
            // waits 0 -> 3, the residents' waits 0 -> 3)
            // (ADR-0573, the cars and the jobs: two residents waited, none boarded; waits 3 -> 2, the residents' 3 -> 2)
            // (ADR-0751, ci_town: residents ride -- waits 20, boardings 10, got off 8; the residents' waits 20, rides 8)
            // (ADR-0760, the lane drops' joins: waits 14, boardings 13, got off 10; the residents' waits 14, rides 10)
            // (ADR-0768..0780: waits 20, boardings 16, got off 8; the residents' waits 20, rides 8)
            // (ADR-0792: waits 19, boardings 14, got off 8; the residents' waits 19, rides 8)
            CHECK(rc.waits == 19u && rc.boardings == 14u && rc.alightings == 8u && rc.leftFull == 0u);
            CHECK(b.counts().busWaits == 19u && b.counts().busRides == 8u);
            // (the check that some of the sim's own walkers rode too went with them, ADR-0499: every rider is the brain's)
        }
    }
}

// FAR PEOPLE KEEP THEIR DAY (ADR-0493; the one-brain plan, step 4). With the player standing north of the river by
// junction 62 (the busiest place, test_near_tier's kRiverTownBusy), the brain's people within the level's
// pedPromoteRadius are near and the rest far: no skill moves a far person, the brain's clock ends their legs, and they
// are visited only then. The same day goes on: they set out, arrive, and get to work inside their shift, nobody at a
// shut place; people come near and go far as the attention allows; nothing errs; and the brain costs less a tick.
TEST_CASE(level_city_crowd_far_people_keep_their_day) {
    if (leveltests::nightlyOnly("level_city_crowd_far_people_keep_their_day")) return;   // too long for push (ADR-0600)
    crowdtest::LoadedCrowd lc(std::getenv("RT_FAR_LEVEL") ? std::getenv("RT_FAR_LEVEL") : "ci_town.json");
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr && bp->hasResident());
    if (!bp || !bp->hasResident()) return;
    citysim::CityBrain& b = *bp;
    const engine::Vec2 player(-50, 750);
    const int ticksPerMinute = static_cast<int>(60.0 / kStep + 0.5);
    const int kFarMinutes = std::getenv("RT_FAR_MINUTES") ? std::atoi(std::getenv("RT_FAR_MINUTES")) : 15;
    int mostFar = 0;
    // THE FAR CAR TIER (ADR-0516), looked at every minute: a car away is its far holder's, who is driving, and is drawn
    // only on the clock, along its drive's route (ADR-0738); no far person's car is on the road
    int mostAway = 0, awayDrawn = 0, awayOnClock = 0, awayNotDriving = 0, farOnRoad = 0;
    for (int minute = 1; minute <= kFarMinutes; ++minute) {
        for (int t = 0; t < ticksPerMinute; ++t) {
            sim.setTierCenter(player);
            lc.city.step(lc.world, kStep);
        }
        mostFar = std::max(mostFar, b.farCount());
        int away = 0;
        lc.world.each<citysim::CityCarKept>([&](engine::Entity e, citysim::CityCarKept& k) {
            const int holder = k.heldBy < static_cast<citysim::brain::AgentId>(b.residentCount()) ? static_cast<int>(k.heldBy) : -1;
            const bool far = holder >= 0 && b.residentFar(holder);
            if (k.phase == citysim::CityCarPhase::Away) {
                ++away;
                const bool onClock = lc.world.has<citysim::CityCarOnClock>(e);
                awayOnClock += onClock ? 1 : 0;
                awayDrawn += lc.world.has<citysim::CityCarPose>(e) && !onClock ? 1 : 0;
                awayNotDriving += far && b.stateName(holder) == "driving" ? 0 : 1;
            }
            // (on a leg by car: a far person's wreck waits on the road for the tow, as a near one's does)
            const std::string st = holder >= 0 ? b.stateName(holder) : std::string();
            const bool carLeg = st == "pulling_out" || st == "driving" || st == "parking";
            farOnRoad += far && carLeg && lc.world.has<citysim::CityCarOnLane>(e) ? 1 : 0;
        });
        mostAway = std::max(mostAway, away);
        std::printf("    [far] %2d min: %s\n", minute, b.attentionText().c_str());
        const citysim::CityBrainCounts& c = b.counts();
        std::printf("    [far] %2d min: far %d of %d | lowered %u, raised %u, far visits %llu | the day: set out %u, arrived %u, "
                    "nowhere %u, no way %u, at a shut place %u, at work %u (%u outside the shift) | brain %.3f ms a tick "
                    "(worst %.3f)\n",
                    minute, b.farCount(), b.residentCount(), c.lowered, c.raised, static_cast<unsigned long long>(c.farVisits),
                    c.daySetOut, c.dayArrivals, c.dayNowhere, c.dayNoWay, c.dayArrivedShut, c.dayToWork, c.dayToWorkOffShift,
                    b.cost().ms / std::max<uint64_t>(1, b.cost().ticks), b.cost().worstMs);
        std::printf("    [far] %2d min: cars away %d | far drives set off %u, stood in their space %u, given up %u | lowered "
                    "driving %u (on the road %u) | raised mid-drive %u (no room yet %u) | away and drawn off the clock %d, on the clock %d, away and not a far "
                    "driver's %d, a far driver's on the road %d\n",
                    minute, away, c.drivenByClock, c.farParked, c.awayLeft, c.loweredDriving, c.loweredOnRoad, c.raisedOnRoute,
                    c.raiseWaited, awayDrawn, awayOnClock, awayNotDriving, farOnRoad);
    }
    const citysim::CityBrainCounts& c = b.counts();
    const uint64_t hash = crowdtest::crowdHash(b, sim, lc.world);
    std::printf("    [far] at the end: the most far %d; arrivals %llu, errors %llu, refused %llu; final state hash %016llx\n",
                mostFar, static_cast<unsigned long long>(b.machine()->counts().arrivals),
                static_cast<unsigned long long>(b.machine()->counts().errors),
                static_cast<unsigned long long>(b.machine()->counts().refused), static_cast<unsigned long long>(hash));
    CHECK(c.dayArrivedShut == 0u);
    CHECK(c.dayToWorkOffShift == 0u);
    CHECK(b.machine()->counts().errors == 0u);
    CHECK(b.machine()->counts().refused == 0u);
    CHECK(awayDrawn == 0);
    CHECK(awayOnClock > 0);   // (ADR-0738: far drives are drawn along their routes)
    CHECK(awayNotDriving == 0);
    CHECK(farOnRoad == 0);
    CHECK(c.farParked > 0u);
    CHECK(c.raisedAtStart == 0u);   // (ADR-0518: a driver raised mid-drive has the car put along its route, never at the start)
    std::printf("    [far] the most cars away at once %d\n", mostAway);
    {   // THE BUSES' FAR TIER (ADR-0574): lowered beyond the ring, raised onto the road where the clock has them
        const citysim::DrivingCounts& dc = sim.drivingHost().counts();
        std::printf("    [far] buses %u, %u far now; lowered %llu, raised %llu (waited for room %llu); stops called at %llu (far %llu)\n",
                    dc.buses, dc.busesFar, static_cast<unsigned long long>(dc.busLowered), static_cast<unsigned long long>(dc.busRaised),
                    static_cast<unsigned long long>(dc.busRaiseWaited), static_cast<unsigned long long>(dc.busCalls),
                    static_cast<unsigned long long>(dc.busFarCalls));
        CHECK(dc.busLowered > 0u && dc.busRaised > 0u);
    }
    {   // WHERE THE PLANS COME FROM (ADR-0529's count)
        const citysim::brain::BrainCounts& mc = b.machine()->counts();
        std::string line;
        for (int k = 0; k < citysim::brain::BrainCounts::kPlanWhyCount; ++k)
            line += std::string(k ? "; " : "") + citysim::brain::planWhyName(k) + " " + std::to_string(mc.planWhy[k].n) + " (" +
                    std::to_string(mc.planWhy[k].ms).substr(0, 7) + " ms, worst " + std::to_string(mc.planWhy[k].worstMs).substr(0, 5) + ")";
        const citysim::CityBrainCost& bc = b.cost();
        std::printf("    [far] plans by why: %s | far walks' routes %llu (%.1f ms, worst %.2f); raised drivers' cars %llu (%.1f ms, worst %.2f); planner calls %llu (%.1f ms); %llu ticks\n",
                    line.c_str(), static_cast<unsigned long long>(bc.farWalkRoutes.n), bc.farWalkRoutes.ms, bc.farWalkRoutes.worstMs,
                    static_cast<unsigned long long>(bc.raisedCars.n), bc.raisedCars.ms, bc.raisedCars.worstMs,
                    static_cast<unsigned long long>(bc.plans), bc.planMs, static_cast<unsigned long long>(bc.ticks));
    }
    // PINNED from the run of 2026-11-24 (ADR-0493; the whole town, 5115 people): about half far at any minute (the most
    // 2724; the player stands in the town's busiest, densest part: 1453 to 1836 within the 300 m ring, 736 to 809
    // between the rings, 39 to 135 near for a car); 3062 times lowered, 558 raised, 2906 far visits; 2823 set out, 2296
    // arrived, 1528 at work; nowhere 4, no way 30; the brain 0.98 ms a tick (worst 6.7).
    // RE-PINNED when far walkers are drawn by the GPU crowd along their route (ADR-0495): one lowered part-way along a
    // walk goes on from where they were (not the straight line between the leg's ends), and one raised is put where the
    // crowd had them. The most far 2724 -> 2718; lowered 3062 -> 3070, raised 558 -> 568, far visits 2906 -> 2889; set
    // out 2823 -> 2820, arrived 2296 -> 2293, at work 1528 -> 1521; 0x17ca8289b402619b -> 0xd898a2ec3bb6bbe9.
    // RE-PINNED when resting days sleep, far people are visited from compact arrays in two passes (the distance share,
    // then the scan) and trips due at once wait their turn first come first served (ADR-0496): the most far 2718 ->
    // 2719; lowered 3070 the same, raised 568 -> 569, far visits 2889 -> 2887; set out 2820, arrived 2293 -> 2292, at
    // work 1521 -> 1520; 0xd898a2ec3bb6bbe9 -> 0xe2c8701064b9badc. The brain 1.05 -> 0.53 ms a tick.
    // (ADR-0499, the old sim's people gone: lowered 3070 -> 3068, raised 569 -> 571, far visits 2887 -> 2878; set out
    // 2820 -> 2812, arrived 2292 -> 2283, at work 1520 -> 1519; 0xe2c8701064b9badc -> 0xba9eaef6e5933eb5)
    // (ADR-0503/0504, every lot regrown from its own outline and per tile, so the town's homes and people moved: the most
    // far 2719 -> 2967; lowered 3068 -> 3234, raised 571 -> 684, far visits 2878 -> 3040; set out 2812 -> 2819, arrived
    // 2283 -> 2321, at work 1519 -> 1523; 0xba9eaef6e5933eb5 -> 0x13aced87fe819df6)
    // (ADR-0511, the island's trees and grass on river_town: lowered 3234 -> 3233, raised 684 -> 685; arrived 2321 ->
    // 2320, at work 1523 -> 1521; 0x13aced87fe819df6 -> 0xa55a761262714a70)
    // (ADR-0512, seats, tracks and groups used: raised 685 -> 691, far visits 3040 -> 3038; arrived 2320 -> 2316, at work
    // 1521 -> 1520; 0xa55a761262714a70 -> 0xee640d430795683d)
    // (ADR-0524, the open lots' prefabs: the most far 2967 -> 2980; lowered 3233 -> 3225, raised 691 -> 667, far visits
    // 3038 -> 2829; set out 2819 -> 2707, arrived 2316 -> 2230, at work 1520 -> 1536; 0xee640d430795683d ->
    // 0x7ee7745aadfd10fa)
    // (ADR-0514, the near player's people set out first: the most far 2980 -> 2974; lowered 3225 -> 3362, raised 667 ->
    // 821, far visits 2829 -> 2793; set out 2707 -> 2698, arrived 2230 -> 2241; 0x7ee7745aadfd10fa -> 0xed5196eb8d59851e)
    // (ADR-0516, a far drive moves the household car, and a person with a car leg ahead is no longer kept near: 100 far
    // drives set off, all 100 stood in their space, at most 35 cars away at once. The most far 2974 -> 3079; lowered 3362
    // -> 3368, raised 821 -> 800, far visits 2793 -> 3183; set out 2698 -> 2701, arrived 2241 -> 2266, at work 1536 ->
    // 1553; 0xed5196eb8d59851e -> 0xc4e98d0fb2c1609d. The brain 0.477 -> 0.382 ms a tick.)
    // (ADR-0517, a near driver is lowered like anyone, the car taken off the road: 23 lowered at the wheel, all 23 on the
    // road. Lowered 3368 -> 3382, raised 800 -> 804, far visits 3183 -> 3214; arrived 2266 -> 2270, at work 1553 ->
    // 1557; far drives 100 -> 123 and stood in their space 100 -> 123 (the 23 lowered among them);
    // 0xc4e98d0fb2c1609d -> 0x25af8cabba676dcc.)
    // (ADR-0518, a far driver raised mid-drive has the car put that far along its route, instead of staying far to the
    // end of the drive: 144 raised mid-drive, 1 waited a turn for room; so more drives are lowered again, 23 -> 83 (all
    // on the road), far drives 123 -> 183, and fewer end far, stood in their space 123 -> 39. Lowered 3382 -> 3442,
    // raised 804 -> 879, far visits 3214 -> 3089; set out 2701 -> 2699, arrived 2270 -> 2260, at work 1557 -> 1549;
    // 0x25af8cabba676dcc -> 0xb54199b8eacdfecb.)
    // (ADR-0539, a park visit goes into the park -- a seat or lawn spot of the park's, else out of sight there -- so
    // fewer stand out on the street to be raised: the most far 3079 -> 3078; lowered 3442 -> 3307, raised 879 -> 711, far
    // visits 3089 -> 3130; set out 2699 -> 2693, arrived 2260 -> 2242, at work 1549 -> 1548; far drives 183 -> 179, stood
    // in their space 39 -> 47; lowered at the wheel 83 -> 76 (all on the road); raised mid-drive 144 -> 131, waited a turn
    // for room 1 -> 0; 0xb54199b8eacdfecb -> 0xe42073a976819fcd.)
    // (ADR-0529, every plan waits its turn in one queue with a budget a tick, near people first: the most far 3078 ->
    // 3079; lowered 3307 -> 3315, raised 711 -> 725, far visits 3130 -> 3201; set out 2693 -> 2706, arrived 2242 -> 2241,
    // at work 1548 -> 1555; far drives 179 -> 166, stood in their space 47 -> 42; lowered at the wheel 76 -> 68; raised
    // mid-drive 131 -> 124, waited a turn for room 0 -> 2; 0xe42073a976819fcd -> 0x4ca7375112aa25bc.)
    // (ADR-0560, the tick's plans made at once, every kerb space's handle given at build: lowered 3315 -> 3311, raised
    // 725 -> 719, far visits 3201 -> 3204; set out 2706 -> 2705, arrived 2244 -> 2245, at work 1558 -> 1557; far
    // drives 166 -> 162, stood in their space 42 -> 41; lowered at the wheel 68 -> 65; raised mid-drive 124 -> 120;
    // 0x4ca7375112aa25bc -> 0xcf7eb8d12ee956be.)
    // (ADR-0565 and ADR-0568, the road changes -- an off-ramp's turns at its terminal, the kerb returns on one level;
    // household cars 851 -> 867: the most far 3079 -> 3082; lowered 3311 -> 3303, raised 719 -> 723, far visits 3204 ->
    // 3214; set out 2705 -> 2709, arrived 2245 the same, at work 1557 -> 1556; far drives 162 -> 156, stood in their
    // space 41 -> 42; lowered at the wheel 65 -> 55; raised mid-drive 120 -> 113, waited a turn for room 2 -> 6;
    // 0xcf7eb8d12ee956be -> 0xdf93e9879938af6a.)
    // (ADR-0524's gardens and fountains as prefabs, one walker fewer and the households drawn again, and ADR-0571's
    // marker spots on their own sidewalk: the most far 3082 -> 3078; lowered 3303 the same, raised 723 -> 744, far
    // visits 3214 -> 3095; set out 2709 -> 2703, arrived 2245 -> 2219, at work 1556 -> 1538; far drives 156 -> 159,
    // stood in their space 42 -> 29; lowered at the wheel 55 -> 69 (all on the road); raised mid-drive 113 -> 129, waited
    // a turn for room 6 -> 0; 0xdf93e9879938af6a -> 0x1f960864ce5b31a4. The day's no way 17, as before the merge.)
    // (ADR-0573, cars by kind of home dealt their kerb spaces with the households, and jobs by kind of work -- household
    // cars 881 -> 747: the most far 3078 -> 3072; lowered 3303 -> 3311, raised 744 -> 656, far visits 3095 -> 3197; set
    // out 2703 -> 2726, arrived 2219 -> 2268, at work 1538 -> 1603; far drives 159 -> 164, stood in their space 29 -> 40;
    // lowered at the wheel 69 -> 84 (all on the road); raised mid-drive 129 -> 123; 0x1f960864ce5b31a4 ->
    // 0xdb36a85492e85242)
    // (ADR-0574, the buses' far tier: 10 of the 13 buses far at the end, 19 lowered, 9 raised, 51 of the 75 stops called
    // at on the clock; every count above the same; 0xdb36a85492e85242 -> 0xadeed443bd0891b7)
    // (ADR-0574 step 3, a far bus where the clock has it along its leg's route, not on the straight line between its
    // stops: raised at other times, 21 lowered and 11 raised; every count above the same; 0xadeed443bd0891b7 ->
    // 0x014955f42a37a81f)
    // (ADR-0575, the covered shelters, their walls in the walkers' way and their benches the waiting riders': every count
    // the same; 0x014955f42a37a81f -> 0x278ccbe4ae19822c)
    std::printf("    [far] pins: mostFar %d lowered %u raised %u farVisits %u setOut %u dayArrivals %u toWork %u drivenByClock %u "
                "farParked %u awayLeft %u loweredDriving %u loweredOnRoad %u raisedOnRoute %u raiseWaited %u hash 0x%016llx\n",
                mostFar, c.lowered, c.raised, c.farVisits, c.daySetOut, c.dayArrivals, c.dayToWork, c.drivenByClock,
                c.farParked, c.awayLeft, c.loweredDriving, c.loweredOnRoad, c.raisedOnRoute, c.raiseWaited,
                static_cast<unsigned long long>(hash));
    if (kFarMinutes == 15) {
        // RE-PINNED on ci_town (ADR-0751; the numbers above were river_town's): 0x278ccbe4ae19822c -> 0x3ec2a9fa1ee13fd9
        // (ADR-0768..0780, the homes, the trees and the lawns: every count below)
        CHECK(mostFar == 240);   // (243 -> 244, ADR-0760)
        CHECK(c.lowered == 319u && c.raised == 79u && c.farVisits == 137u);   // (lowered 270 -> 271, ADR-0760)
        // (ADR-0529's follow-up, a day takes someone for arrived once the machine has answered their intent: arrived 2241 ->
        // 2244, at work 1555 -> 1558)
        CHECK(c.daySetOut == 377u && c.dayArrivals == 261u && c.dayToWork == 112u);   // (351/258 -> 350/257, ADR-0760)
        CHECK(c.drivenByClock == 10u && c.farParked == 6u && c.awayLeft == 0u);
        CHECK(c.loweredDriving == 2u && c.loweredOnRoad == 2u);
        CHECK(c.raisedOnRoute == 3u && c.raiseWaited == 0u);
        // 0x3ec2a9fa1ee13fd9 -> 0xbf7f65d04dd579cf (ADR-0753..0757: most likely the car raised mid-drive, now put along
        // its route as its own class rather than the first household car's; every count above the same)
        // 0xbf7f65d04dd579cf -> 0x2963a8b721666747 (ADR-0760: the lane drops' joins)
        // 0x2963a8b721666747 -> 0xe5889b808c31eb2c (ADR-0768..0780)
        // 0xe5889b808c31eb2c -> 0xbd4127e800e1a235 (ADR-0792; every count above the same)
        CHECK(hash == 0xbd4127e800e1a235ull);
    }
}


// WITH NO DRIVING (ADR-0494): the same town with its rule set taken away, as the island and every level the new driving
// does not drive yet are. The brain runs every household all the same: they walk (and would ride), nobody has a car,
// and their role's day goes on -- out, to work inside their shift, home.
TEST_CASE(level_city_crowd_without_the_driving_the_brain_still_runs_everyone) {
    if (leveltests::nightlyOnly("level_city_crowd_without_the_driving_the_brain_still_runs_everyone")) return;   // too long for push (ADR-0600)
    crowdtest::LoadedCrowd lc("ci_town.json", [](engine::CitySimConfig& c) { c.drivingRules.clear(); });
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    CHECK(!sim.drivingHost().active());
    citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr && bp->hasResident());
    if (!bp || !bp->hasResident()) return;
    citysim::CityBrain& b = *bp;
    const int ticksPerMinute = static_cast<int>(60.0 / kStep + 0.5);
    constexpr int kMinutes = 10;
    for (int minute = 1; minute <= kMinutes; ++minute) {
        for (int t = 0; t < ticksPerMinute; ++t) lc.city.step(lc.world, kStep);
        const citysim::CityBrainCounts& c = b.counts();
        std::printf("    [no-driving] %2d min: the day: set out %u, arrived %u, nowhere %u, no way %u, at a shut place %u, at "
                    "work %u (%u outside the shift) | brain %.3f ms a tick (worst %.3f)\n",
                    minute, c.daySetOut, c.dayArrivals, c.dayNowhere, c.dayNoWay, c.dayArrivedShut, c.dayToWork,
                    c.dayToWorkOffShift, b.cost().ms / std::max<uint64_t>(1, b.cost().ticks), b.cost().worstMs);
    }
    const citysim::CityBrainCounts& c = b.counts();
    std::printf("    [no-driving] the machine's last error: %s\n", b.machine()->lastError());
    std::printf("    [no-driving] %d people, %zu cars; arrivals %llu, errors %llu, refused %llu\n", b.residentCount(), b.cars().size(),
                static_cast<unsigned long long>(b.machine()->counts().arrivals),
                static_cast<unsigned long long>(b.machine()->counts().errors),
                static_cast<unsigned long long>(b.machine()->counts().refused));
    // WHO IS INSIDE EACH PLACE (ADR-0508): the brain's answer the interiors draw from. Staff at their posts: people at
    // their own work place, at work, indoors there.
    std::unordered_map<citysim::PlaceId, citysim::PlaceInside> inside;
    b.insidePlaces(inside);
    int insidePeople = 0, insideStaff = 0, placesStaffed = 0;
    for (const std::pair<const citysim::PlaceId, citysim::PlaceInside>& q : inside) {
        insidePeople += q.second.people;
        insideStaff += q.second.staff;
        placesStaffed += q.second.staff > 0 ? 1 : 0;
    }
    std::printf("    [no-driving] inside: %d people in %zu places; %d staff at work in %d places\n", insidePeople, inside.size(),
                insideStaff, placesStaffed);
    CHECK(insidePeople > 1000);
    CHECK(insideStaff > 500 && placesStaffed > 50);
    // ON A SEAT, A TRACK OR IN A GROUP (ADR-0512): the day's picks that held one are used -- walked onto, sat on, run
    // round, played in -- and some are at it at the end
    int resting = 0, playing = 0, onTheWay = 0;
    for (std::size_t i = 0; i < sim.agents().size(); ++i) {
        const citysim::Agent& ag = sim.agents()[i];
        citysim::CitySim::RestPose rp;
        if (sim.restPose(static_cast<int>(i), rp)) ++resting;
        if (ag.session >= 0 && ag.seatPhase == 2) ++playing;
        if (ag.seatPhase == 1) ++onTheWay;
    }
    std::printf("    [no-driving] spots: %u arrivals onto one; now %d sitting or lying, %d in a group, %d walking onto one; %zu "
                "groups\n", c.daySpots, resting, playing, onTheWay, sim.sessions().size());
    CHECK(c.daySpots > 50u);
    CHECK(resting + playing > 10);
    CHECK(b.residentCount() > 1500);   // (ci_town's 1901: ADR-0751; > 5000 was river_town's)
    CHECK(b.cars().empty());
    CHECK(c.tripsBegun == 0u);
    CHECK(c.dayArrivals > 100u && c.dayToWork > 50u);   // (ci_town: 166 and 74 in the ten minutes)
    CHECK(c.dayArrivedShut == 0u && c.dayToWorkOffShift == 0u);
    CHECK(b.machine()->counts().errors == 0u && b.machine()->counts().refused == 0u);
    // PINNED from the run of 2026-11-24 (ADR-0494): 2568 set out, 2087 arrived, 1419 at work in ten minutes; 2104
    // arrivals in all; the brain 0.84 ms a tick (worst 3.2). RE-PINNED when a resting day sleeps until its next event
    // (ADR-0496; its time in the state caught up in one sum on waking, not tick by tick, so a stay ends a tick either
    // way): 2569 set out, 2100 arrived, 1433 at work, 2117 arrivals; the brain 0.84 -> 0.41 ms a tick.
    // (ADR-0499, the old sim's people gone: set out 2569 -> 2567, arrived 2100 -> 2095, arrivals 2117 -> 2112)
    // (ADR-0503/0504, every lot regrown: set out 2567 -> 2584, arrived 2095 -> 2040, at work 1433 -> 1369, arrivals
    // 2112 -> 2053)
    // (ADR-0512, a day's pick of a seat, a track or a group used again: set out 2584 -> 2581, arrived 2040 -> 2038,
    // arrivals 2053 -> 2051)
    // (ADR-0524, the open lots' prefabs: set out 2581 -> 2506, arrived 2038 -> 1981, at work 1369 -> 1373, arrivals
    // 2051 -> 1993)
    // (ADR-0514, the near player's people set out first: set out 2506 -> 2494, arrived 1981 -> 1958, at work 1373 ->
    // 1374, arrivals 1993 -> 1970)
    // (ADR-0529, the plans' queue: set out 2494 -> 2487, at work 1374 -> 1373, arrivals 1970 -> 1973)
    // (ADR-0529's follow-up, a day takes someone for arrived once the machine has answered their intent: arrived 1958 ->
    // 1961, at work 1373 -> 1376)
    // (ADR-0565 and ADR-0568, the road changes -- the kerb returns on one level took five corner walks, #358: set out
    // 2487 -> 2488, arrived 1961 -> 1966, at work 1376 -> 1381, arrivals 1973 -> 1978)
    // (ADR-0524's prefabs and ADR-0571's spots, one walker fewer and the households drawn again: set out 2488 -> 2501,
    // arrived 1966 the same, at work 1381 -> 1383, arrivals 1978 -> 1977)
    // (ADR-0573, jobs drawn by kind of work, no longer all 300-900 m from home: set out 2501 -> 2527, arrived 1966 ->
    // 2040, at work 1383 -> 1467, arrivals 1977 -> 2052)
    std::printf("    [no-driving] pins: residents %d setOut %u dayArrivals %u toWork %u arrivals %u\n", b.residentCount(),
                c.daySetOut, c.dayArrivals, c.dayToWork, b.machine()->counts().arrivals);
    // (ADR-0751, re-pinned on ci_town, where the case has run since ADR-0671)
    // (ADR-0768..0780, the homes, the trees and the lawns: 246/166/74 -> 288/187/76)
    CHECK(c.daySetOut == 288u && c.dayArrivals == 187u && c.dayToWork == 76u);
    CHECK(b.machine()->counts().arrivals == 187u);
}

// THE SIM'S PARALLEL PHASES ARE REPEATABLE (ADR-0560): the far case's town (the player by junction 62, people near and
// far), 3 minutes from load, run three times over -- its phases on 1 thread, on the default cap (8) and on 24 -- with
// the same state hash every time. Any parallel phase that writes shared state outside its apply, or lets thread timing
// pick an order, shows here. (RT_REPEAT_MINUTES sets another length.)
TEST_CASE(level_city_crowd_parallel_is_repeatable) {
    if (leveltests::nightlyOnly("level_city_crowd_parallel_is_repeatable")) return;   // too long for push (ADR-0600)
    const int minutes = std::getenv("RT_REPEAT_MINUTES") ? std::atoi(std::getenv("RT_REPEAT_MINUTES")) : 3;
    const auto runOnce = [minutes](int threads) -> uint64_t {
        engine::sim_phase::setThreads(threads);
        crowdtest::LoadedCrowd lc("ci_town.json");
        CHECK(lc.ok);
        if (!lc.ok) return 0;
        citysim::CitySim& sim = lc.city.simMutable();
        citysim::CityBrain* bp = sim.brain();
        CHECK(bp != nullptr);
        if (!bp) return 0;
        // (ADR-0569: no standing car missed by the poses, and the bake's kept prefix as a bake anew would make it)
        sim.poses().setCheckSleepers(true);
        lc.city.setCheckKeptCars(true);
        const engine::Vec2 player(-50, 750);
        const int ticksPerMinute = static_cast<int>(60.0 / kStep + 0.5);
        for (int t = 0; t < minutes * ticksPerMinute; ++t) {
            sim.setTierCenter(player);
            lc.city.step(lc.world, kStep);
        }
        const uint64_t hash = crowdtest::crowdHash(*bp, sim, lc.world), drawn = crowdtest::drawnHash(lc.world);
        std::printf("    [repeat] standing cars missed by the poses %llu, kept prefixes unlike a bake anew %llu; passes over every car %llu, "
                    "over the cars named %llu (%.1f cars a pass); bakes keeping the prefix %llu (patched %llu), anew %llu\n",
                    static_cast<unsigned long long>(sim.poses().sleepersMissed()), static_cast<unsigned long long>(lc.city.keptMismatches()),
                    static_cast<unsigned long long>(sim.poses().lookCounts().every), static_cast<unsigned long long>(sim.poses().lookCounts().named),
                    static_cast<double>(sim.poses().lookCounts().cars) /
                        static_cast<double>(std::max<uint64_t>(1, sim.poses().lookCounts().every + sim.poses().lookCounts().named)),
                    static_cast<unsigned long long>(lc.city.keptBakes()), static_cast<unsigned long long>(lc.city.patchedBakes()),
                    static_cast<unsigned long long>(lc.city.anewBakes()));
        CHECK(sim.poses().sleepersMissed() == 0u);
        CHECK(lc.city.keptMismatches() == 0u);
        // (#364: cars that park or pull out are patched in. ADR-0689: priced by estimate, ci_town's first three minutes
        // may have no drive at all -- its one drive by the routes' prices was a 411 m trip a hair quicker than walking)
        if (bp->counts().tripsBegun > 0u) CHECK(lc.city.patchedBakes() > 0u);
        std::printf("    [repeat] %d thread(s): %d min, plans %llu (spaces chosen near the end %llu), state hash %016llx, drawn %016llx\n",
                    threads, minutes, static_cast<unsigned long long>(bp->machine()->counts().plans),
                    static_cast<unsigned long long>(bp->machine()->counts().spacesChosenNear), static_cast<unsigned long long>(hash),
                    static_cast<unsigned long long>(drawn));
        return hash ^ (drawn * 0x9E3779B97F4A7C15ull);   // (the state and what is drawn: ADR-0561's poses and bake)
    };
    // (RT_REPEAT_THREADS=1,1,8: other thread counts, each against the first)
    std::vector<int> counts = {1, engine::sim_phase::kDefaultSimThreads, 24};
    if (const char* e = std::getenv("RT_REPEAT_THREADS")) {
        counts.clear();
        for (const char* c = e; *c;) {
            counts.push_back(std::atoi(c));
            while (*c && *c != ',') ++c;
            if (*c == ',') ++c;
        }
    }
    const uint64_t one = runOnce(counts.front());
    CHECK(one != 0);
    for (std::size_t k = 1; k < counts.size(); ++k) CHECK(runOnce(counts[k]) == one);
    engine::sim_phase::setThreads(0);
}
