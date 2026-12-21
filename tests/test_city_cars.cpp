// THE HOUSEHOLDS' CARS BETWEEN THE BRAIN AND THE DRIVING (ADR-0742..): ci_town with every household run by the brain,
// everyone near, so every drive is the driving's and every park, turn-in and back-out is watched. Each tick, every
// household car is read from its entity (city_car.h) and held to the rules a car keeps whatever it is doing:
//
//   - A CAR OFF THE ROAD DOES NOT JUMP. Standing, it does not move at all; turning into or backing out of a driveway,
//     it moves no faster than a manoeuvre does. (Before ADR-0742 the end of the parking state put every parked car
//     where a car in its space stands -- a pop -- and a car part-way up a car park's or a garage's way was put in its
//     stall at once.)
//   - A CAR WITH A TRIP WANTED AND ITS DRIVER ABOARD SETS OFF: it is never left standing with the trip wanted
//     (ADR-0743).
//   - A STRANDED CAR IS NOBODY'S OUTING, and it is put back in a space (ADR-0744).
//
// And a bus rider raised mid-ride is put on the bus they are with, not the first bus of the line (ADR-0745).
//
//   RT_TEST_FILTER=level_city_cars ./build-viewer/level_tests   (RT_CARS_MINUTES: how many minutes, default 6)

#include "test_framework.h"

#include "crowd_test_rig.h"
#include "../src/apps/citysim/city_buses.h"
#include "../src/apps/citysim/city_car.h"
#include "../src/apps/citysim/city_driving.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

using namespace engine;

namespace {

constexpr Real kStep = 1.0 / 60.0;
constexpr Real kEveryoneNear = 1.0e6;
// The fastest a car off the road moves on its own (people.lua manoeuvre turn_in_speed 2.5 m/s, backing 1.6), with room
constexpr Real kManoeuvreMostPerSecond = 3.0;
constexpr Real kStoodStill = 0.001;   // m: a standing car that moved less than this did not move

int minutesToRun(int otherwise) {
    const char* e = std::getenv("RT_CARS_MINUTES");
    return e ? std::max(1, std::atoi(e)) : otherwise;
}

struct Seen {
    bool valid = false;
    Vec2 pos;
    citysim::CityCarPhase phase = citysim::CityCarPhase::Standing;
    bool onLane = false, onClock = false;
};

Seen seeOf(World& world, engine::Entity e) {
    Seen s;
    const engine::Transform* t = world.get<engine::Transform>(e);
    const citysim::CityCarKept* k = world.get<citysim::CityCarKept>(e);
    if (!t || !k) return s;
    s.valid = true;
    s.pos = citysim::carPosition(*t);
    s.phase = k->phase;
    s.onLane = world.has<citysim::CityCarOnLane>(e);
    s.onClock = world.has<citysim::CityCarOnClock>(e);
    return s;
}

bool offRoad(const Seen& s) { return s.valid && !s.onLane && !s.onClock && s.phase != citysim::CityCarPhase::Away; }
bool manoeuvring(citysim::CityCarPhase p) {
    return p == citysim::CityCarPhase::TurningIn || p == citysim::CityCarPhase::BackingOut;
}

struct Town {
    crowdtest::LoadedCrowd lc{"ci_town.json", [](CitySimConfig& c) { c.brainPeople = -1; }};
    citysim::CitySim* sim = nullptr;
    citysim::CityBrain* b = nullptr;
    Town() {
        if (!lc.ok) return;
        sim = &lc.city.simMutable();
        sim->pedPromoteRadius = kEveryoneNear;
        sim->pedDemoteRadius = kEveryoneNear;
        b = sim->brain();
        if (b && !b->hasResident()) b = nullptr;
    }
    void step() { lc.city.step(lc.world, kStep); }
};

}  // namespace

// THE CARS KEEP THEIR RULES while the town drives (P1-1, P1-2, P1-3 of the 2026-12-20 review)
TEST_CASE(level_city_cars_keep_their_rules) {
    Town town;
    CHECK(town.b != nullptr);
    if (!town.b) return;
    citysim::CityBrain& b = *town.b;
    World& world = town.lc.world;
    const std::vector<int> cars = b.cars();
    std::vector<Seen> before(cars.size());
    for (std::size_t i = 0; i < cars.size(); ++i) before[i] = seeOf(world, b.carEntity(cars[i]));

    int standingMoved = 0, manoeuvreJumped = 0, tripLeftStanding = 0, strandedOuting = 0;
    Real worstStandingMove = 0, worstManoeuvreStep = 0;
    // THE TRIP WANTED OF A CAR TURNING IN (P1-2): the first car seen just starting to back out is turned round as a car
    // whose trip was called off is (CityBrain::Impl::backIn: TurningIn, all of its way still to go back in), its trip still
    // wanted -- as a driver who claims a car while it turns in leaves it. It must set off all the same.
    int turnedRound = -1;
    uint64_t turnedRoundAt = 0;
    bool turnedRoundSetOff = false;
    // ...and a stranded car (P1-3): the first household car seen standing free in a space is stranded there, as a car
    // given up with no space near is, on its household's first member's outing. It must be put back in a space, and be
    // nobody's outing meanwhile.
    int stranded = -1;
    uint64_t strandedAt = 0;
    bool strandedBack = false, strandedBackFree = false;

    const int minutes = minutesToRun(6);
    const uint64_t ticks = static_cast<uint64_t>(minutes) * 3600u;
    uint32_t turnedInBefore = b.counts().turnedIn;
    uint64_t lastTick = 0;
    int unsound = 0;
    for (uint64_t t = 1; t <= ticks; ++t) {
        town.step();
        // (the sim ticks at its own period, every step or every few: cars move only then, by the time banked since)
        if (!town.sim->tickedLastStep()) continue;
        const Real elapsed = static_cast<Real>(t - lastTick) * kStep;
        lastTick = t;
        // WHERE THEY STAND IS ONE TRUTH (ADR-0746): each second, the spaces' cars and the cars' spaces agree
        if (t % 60 == 0) {
            std::string why;
            if (!b.carsSound(&why)) {
                if (unsound == 0) std::printf("    [cars] t=%.2f s unsound: %s\n", static_cast<double>(t) * kStep, why.c_str());
                ++unsound;
            }
        }
        for (std::size_t i = 0; i < cars.size(); ++i) {
            const engine::Entity e = b.carEntity(cars[i]);
            const Seen now = seeOf(world, e);
            const Seen& was = before[i];
            citysim::CityCarKept* k = world.get<citysim::CityCarKept>(e);
            const citysim::CityCarLink* link = world.get<citysim::CityCarLink>(e);
            if (now.valid && was.valid && offRoad(now) && offRoad(was) && static_cast<int>(i) != turnedRound &&
                static_cast<int>(i) != stranded) {
                const Real moved = (now.pos - was.pos).length();
                if (now.phase == citysim::CityCarPhase::Standing && was.phase == citysim::CityCarPhase::Standing &&
                    moved > kStoodStill) {
                    ++standingMoved;
                    worstStandingMove = std::max(worstStandingMove, moved);
                    if (standingMoved <= 3)
                        std::printf("    [cars] t=%.2f s car %d stood and moved %.3f m: %s\n", static_cast<double>(t) * kStep, cars[i],
                                    moved, b.describeCar(cars[i]).c_str());
                }
                if ((manoeuvring(was.phase) || manoeuvring(now.phase)) && moved > kManoeuvreMostPerSecond * elapsed + kStoodStill) {
                    ++manoeuvreJumped;
                    worstManoeuvreStep = std::max(worstManoeuvreStep, moved);
                    if (manoeuvreJumped <= 3)
                        std::printf("    [cars] t=%.2f s car %d jumped %.2f m in a tick (%d -> %d): %s\n", static_cast<double>(t) * kStep,
                                    cars[i], moved, static_cast<int>(was.phase), static_cast<int>(now.phase),
                                    b.describeCar(cars[i]).c_str());
                }
            }
            if (k && link && k->tripWanted && k->phase == citysim::CityCarPhase::Standing && link->driver >= 0) ++tripLeftStanding;
            if (k && k->stranded && k->outingOf != citysim::brain::kNoAgent && static_cast<int>(i) != stranded) ++strandedOuting;
            // (the injections)
            if (k && turnedRound < 0 && k->phase == citysim::CityCarPhase::BackingOut && k->manoeuvred < 0.5 && k->tripWanted) {
                turnedRound = static_cast<int>(i);
                turnedRoundAt = t;
                k->phase = citysim::CityCarPhase::TurningIn;
                k->manoeuvred = 1.0e3;   // (all of its way back in done next tick: it stands in its stall again)
                std::printf("    [cars] t=%.2f s car %d turned round as it began to back out, its trip still wanted\n",
                            static_cast<double>(t) * kStep, cars[i]);
            }
            if (static_cast<int>(i) == turnedRound && now.onLane) turnedRoundSetOff = true;
            if (k && link && stranded < 0 && t > 600 && k->phase == citysim::CityCarPhase::Standing && !now.onLane &&
                k->heldBy == citysim::brain::kNoAgent && link->driver < 0 && !k->stranded) {
                const std::vector<int> members = b.membersOfCar(cars[i]);
                if (!members.empty()) {
                    stranded = static_cast<int>(i);
                    strandedAt = t;
                    k->stranded = true;
                    k->outingOf = static_cast<citysim::brain::AgentId>(members.front());
                    std::printf("    [cars] t=%.2f s car %d stranded where it stood, on resident %d's outing\n",
                                static_cast<double>(t) * kStep, cars[i], members.front());
                }
            }
            if (static_cast<int>(i) == stranded && k && !k->stranded && !strandedBack) {
                strandedBack = true;
                strandedBackFree = k->outingOf == citysim::brain::kNoAgent;
                std::printf("    [cars] t=%.2f s the stranded car %d stands again: %s\n", static_cast<double>(t) * kStep, cars[i],
                            b.describeCar(cars[i]).c_str());
            }
            before[i] = now;
        }
    }
    const citysim::CityBrainCounts& c = b.counts();
    std::printf("    [cars] %d min, %zu cars: turned in %u, backed out %u, parked in a space %u; standing cars that moved %d (worst %.3f m), "
                "manoeuvres that jumped %d (worst %.2f m a tick), trips left standing %d car-ticks, stranded on an outing %d car-ticks; "
                "the turned-round car %d set off %s, the stranded car %d back in a space %s\n",
                minutes, cars.size(), c.turnedIn - turnedInBefore, c.backedOut, c.parkedInSpace, standingMoved, worstStandingMove,
                manoeuvreJumped, worstManoeuvreStep, tripLeftStanding, strandedOuting, turnedRound >= 0 ? cars[static_cast<std::size_t>(turnedRound)] : -1,
                turnedRoundSetOff ? "yes" : "no", stranded >= 0 ? cars[static_cast<std::size_t>(stranded)] : -1, strandedBack ? "yes" : "no");
    (void)turnedRoundAt;
    (void)strandedAt;
    {   // (what the searches for spaces cost with everyone near: the review's P2-6, measured, ADR-0747)
        const citysim::CityBrainCost& bc = b.cost();
        std::printf("    [cars] searches for spaces near %llu (%.1f ms, worst %.2f ms, %.3f ms each); far drives' routes %llu (%.1f ms)\n",
                    static_cast<unsigned long long>(bc.spaceSearches.n), bc.spaceSearches.ms, bc.spaceSearches.worstMs,
                    bc.spaceSearches.n ? bc.spaceSearches.ms / static_cast<double>(bc.spaceSearches.n) : 0.0,
                    static_cast<unsigned long long>(bc.farDriveRoutes.n), bc.farDriveRoutes.ms);
    }
    CHECK(c.parkedInSpace > 0u);   // (the town parked: the rules below were exercised)
    CHECK(unsound == 0);
    {   // EACH PERSON'S STATES ARE KEPT BOUNDED (ADR-0748): the most anyone has, and the bound
        std::size_t most = 0;
        for (int who = 0; who < b.residentCount(); ++who) most = std::max(most, b.trace(who).size());
        std::printf("    [cars] the longest state history kept: %zu (kept at most 48)\n", most);
        CHECK(most <= 48u);
    }
    CHECK(standingMoved == 0);
    CHECK(manoeuvreJumped == 0);
    CHECK(turnedRound >= 0);
    CHECK(turnedRoundSetOff);
    CHECK(tripLeftStanding < 60);   // (a tick or two while it is turned round to back out again; never for good)
    CHECK(stranded >= 0);
    CHECK(strandedBack && strandedBackFree);
    CHECK(strandedOuting == 0);
    CHECK(c.strandedRecovered >= 1u);
}

// A RIDER RAISED PART-WAY THROUGH A BUS RIDE IS ON THE BUS NEAREST WHERE THE CLOCK HAS THEM (P1-4 of the 2026-12-20
// review, ADR-0745). Once a line has two buses in the world, a resident is put aboard "a bus of the line" beside the
// line's higher-numbered bus, as the ride skill does for someone raised mid-ride. Their bus is that one -- before, it
// was whichever bus of the line the riders' tick looked at first (the lowest numbered), wherever it was.
TEST_CASE(level_city_cars_a_rider_raised_mid_ride_is_on_the_bus_beside_them) {
    Town town;
    CHECK(town.b != nullptr);
    if (!town.b) return;
    World& world = town.lc.world;
    citysim::CitySim& sim = *town.sim;
    // THE LINE WITH TWO BUSES: looked for each second, up to RT_CARS_MINUTES (default 6)
    uint32_t line = 0;
    engine::Entity chosen{}, other{};
    const int minutes = minutesToRun(6);
    for (int s = 0; s < minutes * 60 && !chosen.valid(); ++s) {
        for (int i = 0; i < 60; ++i) town.step();
        std::map<uint32_t, std::vector<std::pair<uint32_t, engine::Entity>>> byLine;
        world.each<citysim::CityBusRuns, citysim::CityCarBody>([&](engine::Entity e, citysim::CityBusRuns& runs, citysim::CityCarBody& body) {
            byLine[runs.line].push_back({body.id, e});
        });
        for (std::pair<const uint32_t, std::vector<std::pair<uint32_t, engine::Entity>>>& l : byLine) {
            if (l.second.size() < 2) continue;
            std::sort(l.second.begin(), l.second.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
            const Vec2 lo = citysim::carPosition(*world.get<engine::Transform>(l.second.front().second));
            const Vec2 hi = citysim::carPosition(*world.get<engine::Transform>(l.second.back().second));
            if ((lo - hi).length() < 50.0) continue;   // (two buses side by side tell nothing)
            line = l.first;
            chosen = l.second.back().second;
            other = l.second.front().second;
            break;
        }
    }
    std::printf("    [cars] a line with two buses apart: %s (line %u)\n", chosen.valid() ? "yes" : "no", line);
    CHECK(chosen.valid());
    if (!chosen.valid()) return;
    const int agent = town.b->residentAgent(0);
    const Vec2 beside = citysim::carPosition(*world.get<engine::Transform>(chosen));
    citysim::BusRiders& riders = sim.busesMutable();
    const uint32_t alight = 0;
    CHECK(riders.aboard(agent, line, alight, beside));
    town.step();
    town.step();
    const engine::Entity theirs = riders.busOf(agent);
    std::printf("    [cars] aboard bus %s (the one beside them: %s; the line's lowest numbered: %s)\n",
                theirs == chosen ? "beside them" : theirs == other ? "lowest numbered" : "another",
                theirs == chosen ? "yes" : "no", theirs == other ? "yes" : "no");
    CHECK(theirs == chosen);
    // AND EVERY BUS'S DRIVER IS NOBODY THE BRAIN RUNS (ADR-0749): a person numbered apart from the residents
    int busTrips = 0, residentsNumbered = 0;
    world.each<citysim::CityBusRuns, citysim::CityCarBody>([&](engine::Entity, citysim::CityBusRuns&, citysim::CityCarBody& body) {
        const driving::Driving& d = *sim.driving();
        const driving::TripId trip = d.tripOf(driving::CarId(body.id));
        const driving::Trip* t = trip.valid() ? d.trip(trip) : nullptr;
        if (!t) return;
        ++busTrips;
        residentsNumbered += t->person < static_cast<driving::PersonId>(town.b->residentCount()) ? 1 : 0;
    });
    std::printf("    [cars] buses on trips %d, their drivers numbered as residents %d\n", busTrips, residentsNumbered);
    CHECK(busTrips > 0);
    CHECK(residentsNumbered == 0);
}

// TWO CARS ON ONE CAR PARK'S WAY (ADR-0752; ADR-0736 said two cars on one ramp passed through each other): two of the
// town's free cars are sent into two free stalls of the same car park at once, from the same mouth. The second waits
// behind the first; neither body is ever inside the other's; both end in their stalls.
TEST_CASE(level_city_cars_two_cars_on_one_way_keep_apart) {
    Town town;
    CHECK(town.b != nullptr);
    if (!town.b) return;
    citysim::CityBrain& b = *town.b;
    World& world = town.lc.world;
    const engine::RoadModel* model = town.sim->roads();
    CHECK(model != nullptr);
    if (!model) return;
    // the car park with the most stalls, two of them (far apart along its way: the second car follows the first's path)
    std::map<std::pair<Real, Real>, std::vector<int>> parks;
    for (std::size_t i = 0; i < model->driveways.size(); ++i)
        if (model->driveways[i].shared) parks[{model->driveways[i].site.x, model->driveways[i].site.y}].push_back(static_cast<int>(i));
    std::vector<int> stalls;
    for (const std::pair<const std::pair<Real, Real>, std::vector<int>>& p : parks)
        if (p.second.size() > stalls.size()) stalls = p.second;
    std::printf("    [cars] car parks %zu, the biggest %zu stalls\n", parks.size(), stalls.size());
    CHECK(stalls.size() >= 2u);
    if (stalls.size() < 2u) return;
    // two free cars, standing, into the two stalls whose ways are longest (deep in the car park: the most way shared)
    std::sort(stalls.begin(), stalls.end(), [&](int a, int c) {
        const engine::ModelDriveway& da = model->driveways[static_cast<std::size_t>(a)];
        const engine::ModelDriveway& dc = model->driveways[static_cast<std::size_t>(c)];
        return (da.stall - da.mouth).length() > (dc.stall - dc.mouth).length();
    });
    // the first sent in; once it is a little way along, the second behind it (as a car the driving hands over next)
    std::vector<int> sent, into;
    const auto sendOne = [&]() {
        for (const int car : b.cars()) {
            if (std::find(sent.begin(), sent.end(), car) != sent.end()) continue;
            for (const int dw : stalls) {
                if (std::find(into.begin(), into.end(), dw) != into.end()) continue;
                // (the second through the first's mouth: the same way in)
                if (!into.empty() && (model->driveways[static_cast<std::size_t>(dw)].mouth -
                                      model->driveways[static_cast<std::size_t>(into[0])].mouth).length() > 0.1)
                    continue;
                if (b.turnInForTest(car, dw)) {
                    sent.push_back(car);
                    into.push_back(dw);
                    return;
                }
            }
        }
    };
    sendOne();
    CHECK(sent.size() == 1u);
    if (sent.size() != 1u) return;
    const Vec2 firstFrom = seeOf(world, b.carEntity(sent[0])).pos;
    for (int t = 0; t < 600 && (seeOf(world, b.carEntity(sent[0])).pos - firstFrom).length() < 1.0; ++t) town.step();
    sendOne();
    CHECK(sent.size() == 2u);
    if (sent.size() != 2u) return;
    // THE RULE: the two never both move while their middles are nearer than a car's length (one inside the other,
    // along the way). Before ADR-0752 the second drove on through the first.
    constexpr Real kOneInOther = 4.0;
    int closedIn = 0;
    Real closest = 1.0e9;
    bool bothIn = false;
    Seen was[2];
    for (int i = 0; i < 2; ++i) was[i] = seeOf(world, b.carEntity(sent[static_cast<std::size_t>(i)]));
    for (int t = 0; t < 3600 * 3 && !bothIn; ++t) {
        town.step();
        Seen s[2];
        for (int i = 0; i < 2; ++i) s[i] = seeOf(world, b.carEntity(sent[static_cast<std::size_t>(i)]));
        if (manoeuvring(s[0].phase) && manoeuvring(s[1].phase)) {
            const Real apart = (s[0].pos - s[1].pos).length();
            closest = std::min(closest, apart);
            const bool bothMoved = (s[0].pos - was[0].pos).length() > kStoodStill && (s[1].pos - was[1].pos).length() > kStoodStill;
            if (apart < kOneInOther && bothMoved) {
                if (closedIn < 3)
                    std::printf("    [cars] t=%d both moved %.2f m apart (moved %.3f and %.3f m)\n", t, static_cast<double>(apart),
                                static_cast<double>((s[0].pos - was[0].pos).length()),
                                static_cast<double>((s[1].pos - was[1].pos).length()));
                ++closedIn;
            }
        }
        was[0] = s[0];
        was[1] = s[1];
        bothIn = s[0].phase == citysim::CityCarPhase::Standing && s[1].phase == citysim::CityCarPhase::Standing;
    }
    std::printf("    [cars] two cars into car park stalls %d and %d: closest %.2f m, ticks both moving one in the other %d, both in "
                "%s, held for a car %u ticks\n", into[0], into[1], static_cast<double>(closest), closedIn, bothIn ? "yes" : "no",
                b.counts().heldForCar);
    CHECK(closedIn == 0);
    CHECK(bothIn);
}
