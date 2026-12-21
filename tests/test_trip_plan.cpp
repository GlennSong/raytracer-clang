// THE TRIP PLANNER (ADR-0415, src/apps/citysim/trip_plan.h): every way of travelling priced as a whole trip, leg by
// leg, and the fewest weighted minutes chosen -- BY ESTIMATE (ADR-0689): each leg's straight line times its way's detour
// at its speed; nothing is routed until a leg begins, and only two towns no footpath joins refuse a walk. On a straight
// 2 km street (a road file built as a level's roads are, model_scene.h). How near the estimates come to the routes is
// measured on a real level (test_city_brain.cpp level_trip_estimates_fit_the_routes). The shipped travel.lua is read in test_agent_goals.cpp (it needs the
// scripting build); these build their table here.
#include "test_framework.h"

#include "model_scene.h"
#include "trip_driving.h"
#include "../src/apps/citysim/trip_plan.h"
#include "../src/engine/procgen/city/road_network.h"
#include "../src/engine/procgen/city/roads/route.h"

#include <cmath>
#include <cstdio>

using namespace citysim;
using engine::Vec2;

namespace {

// The street, and the walker on its walks, the network every leg is routed on.
struct Street {
    const citytest::ModelScene* scene = nullptr;
    engine::roads::RouteWalker walker;
    std::shared_ptr<driving::Driving> driving;   // its router routes the drives (planLeg)
    engine::ReachableParts walkParts;            // the walks' parts: a walk between two is refused
    TripNetwork net() const { return TripNetwork{scene->model.get(), &walker, driving.get(), nullptr, &walkParts}; }
};
Street street(const citytest::ModelScene& s) {
    Street out;
    out.scene = &s;
    out.walker = engine::roads::bindWalker(*s.model, "walker", 1.4);
    out.driving = citytest::tripDriving(*s.model);
    out.walkParts = engine::reachableWalks(s.model->laneLevel, out.walker.open);
    return out;
}
const Street& longStreet() {
    static const Street s = street(citytest::straightScene(2000.0));
    return s;
}

TravelCatalog walkAndCar() {
    TravelCatalog c;
    TravelMode walk;
    walk.name = "walk";
    walk.speed = 5.0 / 3.6;
    walk.detour = 1.2;
    TravelMode car;
    car.name = "car";
    car.roads = true;
    car.speed = 0;
    car.detour = 1.2;
    car.estimateSpeed = 10.0;   // (36 km/h)
    car.startMinutes = 1.0;
    car.endMinutes = 1.5;
    car.ownVehicle = true;
    car.access = 0;
    c.modes = {walk, car};
    RoadKind streets, freeway, ramps;
    streets.name = "streets";
    streets.classes = {engine::RoadClass::Arterial, engine::RoadClass::Collector, engine::RoadClass::Local};
    freeway.name = "freeway";
    freeway.classes = {engine::RoadClass::Freeway};
    ramps.name = "ramps";
    ramps.one = "ramp";
    ramps.count = true;
    ramps.classes = {engine::RoadClass::Ramp};
    c.roadKinds = {streets, freeway, ramps};
    return c;
}

TripRequest goTo(Real x) {
    TripRequest r;
    r.from = Vec2(20, -6);
    r.to = Vec2(x, -6);
    r.vehicles.push_back(OwnedVehicle{1, Vec2(40, -3), Vec2(x - 20, -3)});
    return r;
}

bool near(Real a, Real b, Real tol) { return std::fabs(a - b) <= tol; }

}  // namespace

TEST_CASE(trip_plan_walks_a_short_trip_and_drives_a_long_one) {
    const TripNetwork nav = longStreet().net();
    const TravelCatalog cat = walkAndCar();
    // 200 m: walking is about 2.5 min; the car's fixed 2.5 minutes alone lose
    const TripPlan shortTrip = planTrip(nav, cat, goTo(220));
    CHECK(shortTrip.valid());
    CHECK(shortTrip.options.size() == 2);
    CHECK(shortTrip.choice()->mode == 0);
    const TripLeg& walkShort = shortTrip.options[0].legs[0];
    CHECK(near(walkShort.metres, 200.0 * 1.2, 1e-6));   // the straight line times the detour
    CHECK(near(shortTrip.options[0].minutes, walkShort.metres / (5.0 / 3.6) / 60.0, 1e-9));
    // 1500 m: the car two short walks and a drive along the street at its estimate speed, and its 2.5 fixed minutes
    const TripPlan longTrip = planTrip(nav, cat, goTo(1520));
    CHECK(longTrip.choice()->mode == 1);
    const TripOption& car = longTrip.options[1];
    CHECK(car.possible && car.legs.size() == 3);
    if (car.legs.size() != 3) return;
    CHECK(car.legs[0].mode == 0 && car.legs[1].mode == 1 && car.legs[2].mode == 0);
    CHECK(near(car.legs[1].metres, 1460.0 * 1.2, 1e-6));   // (the car's space to where it is left, 1460 m)
    CHECK(near(car.legs[1].minutes, car.legs[1].metres / 10.0 / 60.0 + 2.5, 1e-6));
    CHECK(describeRoads(cat, car.legs[1]).empty());   // (an estimate has no roads to tell apart)
    CHECK(near(car.minutes, car.legs[0].minutes + car.legs[1].minutes + car.legs[2].minutes, 1e-9));
    CHECK(car.minutes < longTrip.options[0].minutes);
    std::printf("    %s\n    %s\n", shortTrip.reason.c_str(), longTrip.reason.c_str());
    // the reason names both, the legs of the car, and the choice last
    CHECK(longTrip.reason.find("walk ") == 0 && longTrip.reason.find(", car ") != std::string::npos);
    CHECK(longTrip.reason.find(" walk + ") != std::string::npos && longTrip.reason.find(" car + ") != std::string::npos);
    CHECK(longTrip.reason.size() > 5 && longTrip.reason.compare(longTrip.reason.size() - 5, 5, ": car") == 0);
}

TEST_CASE(trip_plan_legs_follow_the_way_s_network_end_to_end) {
    const TripNetwork nav = longStreet().net();
    const TravelCatalog cat = walkAndCar();
    const TripPlan p = planTrip(nav, cat, goTo(1520));
    const TripOption& car = p.options[1];
    CHECK(car.legs.size() == 3);
    if (car.legs.size() != 3) return;
    // each leg starts where the last one ended: the person -> the car -> where it is left -> the door
    CHECK(near((car.legs[0].from - p.from).length(), 0, 1e-9));
    CHECK(near((car.legs[0].to - car.legs[1].from).length(), 0, 1e-9));
    CHECK(near((car.legs[1].to - car.legs[2].from).length(), 0, 1e-9));
    CHECK(near((car.legs[2].to - p.to).length(), 0, 1e-9));
    // NOTHING IS ROUTED to choose (ADR-0689): each leg is its estimate; its route is found when it begins
    for (const TripLeg& l : car.legs) {
        CHECK(!l.route.found);
        CHECK(near(l.minutes, estimateLeg(cat, l.mode, l.from, l.to).minutes, 1e-9));
    }
    // ...and the routed leg (planLeg, what a leg begins with) exists: on this straight street a little shorter than the
    // estimate's detour says
    TripLeg routed;
    CHECK(planLeg(nav, cat, 1, car.legs[1].from, car.legs[1].to, routed));
    CHECK(routed.metres > 1400.0 && routed.metres < car.legs[1].metres);
}

TEST_CASE(trip_plan_without_a_car_walks_and_says_why) {
    const TripNetwork nav = longStreet().net();
    const TravelCatalog cat = walkAndCar();
    TripRequest r = goTo(1520);
    r.vehicles.clear();
    const TripPlan p = planTrip(nav, cat, r);
    CHECK(p.choice()->mode == 0);
    CHECK(!p.options[1].possible && p.options[1].legs.empty());
    CHECK(p.reason.find("walk ") == 0);
    CHECK(p.reason.find(", car -- no car: walk") != std::string::npos);
}

TEST_CASE(trip_plan_weight_counts_a_minute_the_person_minds) {
    const TripNetwork nav = longStreet().net();
    TravelCatalog cat = walkAndCar();
    cat.modes[1].weight = 6.0;   // someone who hates driving: the car's ~6 min count as ~33
    const TripPlan p = planTrip(nav, cat, goTo(1520));
    CHECK(p.choice()->mode == 0);
    CHECK(p.options[1].weighted > p.options[0].weighted);
    CHECK(near(p.options[1].weighted, p.options[1].legs[0].minutes + 6.0 * p.options[1].legs[1].minutes +
                                          p.options[1].legs[2].minutes, 1e-9));
}

TEST_CASE(trip_plan_ties_go_to_the_earlier_row) {
    const TripNetwork nav = longStreet().net();
    TravelCatalog cat = walkAndCar();
    TravelMode stroll = cat.modes[0];
    stroll.name = "stroll";
    cat.modes.insert(cat.modes.begin(), stroll);   // the same way twice, "stroll" first
    cat.modes[2].access = 1;
    const TripPlan p = planTrip(nav, cat, goTo(220));
    CHECK(p.options[0].weighted == p.options[1].weighted);
    CHECK(p.chosen == 0);
}

TEST_CASE(trip_plan_a_way_ruled_out_is_not_taken) {
    // a caller re-plans without a way whose leg could not be done
    const TripNetwork nav = longStreet().net();
    const TravelCatalog cat = walkAndCar();
    TripRequest r = goTo(1520);
    r.ruledOut = {1};
    const TripPlan p = planTrip(nav, cat, r);
    CHECK(p.choice()->mode == 0);
    CHECK(!p.options[1].possible);
}

// THE CAR COMES HOME (people.lua brain.outing; Glenn, 2026-12-15: "if they did drive to work, they have to drive home"):
// a car on an outing with them is the trip's way even where walking would win; it is not, where it is not free.
TEST_CASE(trip_plan_a_car_on_an_outing_is_the_way_even_where_a_walk_wins) {
    const TripNetwork nav = longStreet().net();
    const TravelCatalog cat = walkAndCar();
    TripRequest r = goTo(220);   // (200 m: walking wins, as above)
    CHECK(planTrip(nav, cat, r).choice()->mode == 0);
    r.vehicles[0].mustTake = true;
    const TripPlan p = planTrip(nav, cat, r);
    CHECK(p.valid() && p.choice()->mode == 1);
    CHECK(!p.options[0].possible && p.options[0].why.find("it comes home") != std::string::npos);
    std::printf("    %s\n", p.reason.c_str());
    r.vehicles[0].free = false;   // (someone else has it: any way)
    CHECK(planTrip(nav, cat, r).choice()->mode == 0);
}

TEST_CASE(trip_plan_a_walk_no_footpath_joins_is_no_option) {
    // two streets with nothing between them (each a T, as a road file with a junction gets a lane level): a
    // destination on the other one is no walk -- the walks' parts say so without routing (ADR-0689). A drive is still
    // priced by estimate: which roads a car can get between is the brain's (the kerb spaces in the car's own part,
    // ADR-0563), and a drive that cannot be made is found when it begins.
    engine::RoadGraph g;
    for (int s = 0; s < 2; ++s) {
        const int base = static_cast<int>(g.nodes.size());
        const Real x0 = 5000.0 * s;
        g.nodes.push_back({Vec2(x0, 0)});
        g.nodes.push_back({Vec2(x0 + 200, 0)});
        g.nodes.push_back({Vec2(x0 + 200, -30)});
        g.nodes.push_back({Vec2(x0 + 200, 30)});
        for (int k = 1; k <= 3; ++k)
            g.edges.push_back(engine::RoadEdge{k == 1 ? base : base + 1, base + k, 8, engine::RoadClass::Local, 0});
    }
    static const Street two = street(citytest::graphScene("trip_two_streets", g));
    const TripNetwork nav = two.net();
    const TravelCatalog cat = walkAndCar();
    TripRequest r;
    r.from = Vec2(20, -6);
    r.to = Vec2(5100, -6);
    r.vehicles.push_back(OwnedVehicle{1, Vec2(30, -3), Vec2(5090, -3)});
    const TripPlan p = planTrip(nav, cat, r);
    CHECK(!p.options[0].possible);
    CHECK(p.options[0].why == "no way on foot (no footpath joins the two)");
    // the car: the walk to it and from where it is left are each within one street, so it is priced
    CHECK(p.options[1].possible && p.chosen == 1);
    // with no car, nothing
    r.vehicles.clear();
    const TripPlan none = planTrip(nav, cat, r);
    CHECK(!none.valid());
    CHECK(none.reason.find(": no way there") != std::string::npos);
}

// (trip_plan_drive_minutes_are_the_router_s_road_class_times went with the street map, #306: it priced a drive up a
// ramp and along a freeway over the street map's links. A drive is now priced over the road model's walks, each walk
// at its street's class speed (trip_plan.h), so a freeway, which has no sidewalk, is not priced: on the known-bugs list
// until a drive is priced by the driving's own lane router.)

// WHAT THE AGENT BRAIN NEEDED OF THE PLANNER (ADR-0440; agent-brain-design.md section 12): a way priced only for people
// who have what it requires and only for a leg it suits; a vehicle reached and left by the cheapest way on foot the
// person has, unless the table fixes one; and a household's car not priced while someone else has it.
TEST_CASE(trip_plan_traits_longest_leg_cheapest_way_to_the_car_and_a_car_in_use) {
    const TripNetwork nav = longStreet().net();
    TravelCatalog cat = walkAndCar();
    cat.modes[1].access = -1;   // the car fixes no way to it
    cat.traits = {"has_board"};
    TravelMode board;
    board.name = "skateboard";
    board.speed = 10.0 / 3.6;
    board.needs = "has_board";
    board.needsTrait = 0;
    board.longestLegMinutes = 6.0;   // 1000 m
    board.weight = 1.2;
    cat.modes.push_back(board);
    auto ask = [](Real x, uint32_t traits) {
        TripRequest r;
        r.from = Vec2(20, -6);
        r.to = Vec2(x, -6);
        r.traits = traits;
        r.vehicles.push_back(OwnedVehicle{1, Vec2(120, -3), Vec2(x - 200, -3)});
        return r;
    };
    // NO BOARD: the row is not theirs. It is not priced, and the reason does not mention it.
    const TripPlan without = planTrip(nav, cat, ask(520, 0));
    CHECK(without.options.size() == 3 && !without.options[2].offered && !without.options[2].possible);
    CHECK(without.options[2].why == "needs has_board");
    CHECK(without.reason.find("skateboard") == std::string::npos);
    CHECK(without.choice()->mode == 0);
    // WITH ONE, ~500 m: about 3 minutes on the board, minded as 1.2 times that, against about 6 on foot
    const TripPlan with = planTrip(nav, cat, ask(520, 1));
    CHECK(with.choice()->mode == 2 && with.choice()->legs.size() == 1);
    CHECK(near(with.options[2].weighted, 1.2 * with.options[2].minutes, 1e-9));
    CHECK(with.options[2].minutes > 2.9 && with.options[2].minutes < 3.3);
    // ITS LONGEST LEG: ~900 m is allowed (under 6 minutes); ~1500 m is not
    CHECK(planTrip(nav, cat, ask(920, 1)).options[2].possible);
    TripRequest far = ask(1520, 1);
    far.vehicles.clear();
    const TripPlan tooFar = planTrip(nav, cat, far);
    CHECK(!tooFar.options[2].possible && tooFar.options[2].offered);
    CHECK(tooFar.options[2].why.find("too far for skateboard (") == 0 &&
          tooFar.options[2].why.find(" min, at most 6.0)") != std::string::npos);
    CHECK(tooFar.choice()->mode == 0);
    // THE CAR IS REACHED AND LEFT BY THE CHEAPEST WAY ON FOOT THEY HAVE: on the board for someone with one, on foot
    // for someone without
    const TripPlan drives = planTrip(nav, cat, ask(1520, 1));
    CHECK(drives.choice()->mode == 1);
    const TripOption& car = drives.options[1];
    CHECK(car.legs.size() == 3 && car.legs[0].mode == 2 && car.legs[1].mode == 1 && car.legs[2].mode == 2);
    if (car.legs.size() == 3) {
        CHECK(car.legs[0].end == LegEnd::Vehicle && car.legs[1].end == LegEnd::VehicleLeft && car.legs[2].end == LegEnd::Door);
        CHECK(near(car.legs[0].minutes, car.legs[0].metres / (10.0 / 3.6) / 60.0, 1e-9));
    }
    const TripPlan drivesOnFoot = planTrip(nav, cat, ask(1520, 0));
    CHECK(drivesOnFoot.options[1].legs.size() == 3 && drivesOnFoot.options[1].legs[0].mode == 0 &&
          drivesOnFoot.options[1].legs[2].mode == 0);
    // ...unless the table fixes the way (`access`): then that way, board or no board
    TravelCatalog fixed = cat;
    fixed.modes[1].access = 0;
    const TripPlan fixedWay = planTrip(nav, fixed, ask(1520, 1));
    CHECK(fixedWay.options[1].legs.size() == 3 && fixedWay.options[1].legs[0].mode == 0 && fixedWay.options[1].legs[2].mode == 0);
    // ...and a way on foot that is ruled out is not how the car is reached
    TripRequest boardBroken = ask(1520, 1);
    boardBroken.ruledOut = {2};
    const TripPlan broken = planTrip(nav, cat, boardBroken);
    CHECK(!broken.options[1].legs.empty() && broken.options[1].legs[0].mode == 0);
    // THE HOUSEHOLD'S CAR IN USE: said by the caller at plan time; the car is not priced
    TripRequest inUse = ask(1520, 0);
    inUse.vehicles[0].free = false;
    const TripPlan walks = planTrip(nav, cat, inUse);
    CHECK(!walks.options[1].possible && walks.options[1].why == "the car is in use");
    CHECK(walks.choice()->mode == 0);
    CHECK(walks.reason.find(", car -- the car is in use: walk") != std::string::npos);
}

// BY BUS (ADR-0484): a bus row prices a trip as on foot to a stop, the wait (its start minutes), the ride round the line
// by the timetable, and on foot from a stop; the stops near both ends are found by straight-line estimate
TEST_CASE(trip_plan_prices_a_bus_trip_by_the_timetable) {
    const Street& s = longStreet();
    TransitTimetable tt;
    TransitTimetable::Line line;
    line.network = "bus";
    line.source = 0;
    line.headwaySeconds = 480;   // (a bus every 8 minutes: the mean wait 4)
    for (const Real x : {200.0, 800.0, 1400.0, 1900.0}) line.stops.push_back(TransitTimetable::Stop{Vec2(x, -6), x == 1900.0 ? 300.0 : 100.0, 0});
    tt.lines = {line};
    TripNetwork nav = s.net();
    nav.transit = &tt;
    TravelCatalog cat = walkAndCar();
    TravelMode bus;
    bus.name = "bus";
    bus.transit = "bus";
    bus.speed = 0;
    cat.modes.push_back(bus);
    // FAR: home at 100 m, the door at 1500 m, no car: the bus from 200 m to 1400 m beats a 1400 m walk
    TripRequest far;
    far.from = Vec2(100, -6);
    far.to = Vec2(1500, -6);
    const TripPlan p = planTrip(nav, cat, far);
    std::printf("    %s\n", p.reason.c_str());
    CHECK(p.valid() && p.choice()->mode == 2);
    const TripOption& byBus = p.options[2];
    CHECK(byBus.legs.size() == 3u);
    if (byBus.legs.size() == 3u) {
        CHECK(byBus.legs[0].end == LegEnd::Stop && byBus.legs[0].line == 0 && byBus.legs[0].toStop == 0);
        CHECK(byBus.legs[1].mode == 2 && byBus.legs[1].fromStop == 0 && byBus.legs[1].toStop == 2);
        CHECK(near(byBus.legs[1].minutes, 4.0 + 200.0 / 60.0, 1e-9));   // the wait, and two legs of the timetable
        CHECK(byBus.legs[2].end == LegEnd::Door);
        FixedLegs fixed;
        std::string err;
        CHECK(fixedLegs(cat, byBus, fixed, &err) && fixed.legs[1].line == 0 && fixed.legs[1].stop == 2 && fixed.legs[0].stop == 0);
    }
    // NEAR: 300 m along the street: walking wins (the wait alone is 4 minutes)
    TripRequest shortTrip = far;
    shortTrip.to = Vec2(400, -6);
    const TripPlan q = planTrip(nav, cat, shortTrip);
    CHECK(q.valid() && q.choice()->mode == 0);
    // NO STOP NEAR ONE END: no bus
    TripRequest offLine = far;
    offLine.to = Vec2(-900, -6);
    cat.modes[2].stopReach = 300;   // (the way's reach, travel.lua stop_reach_m)
    const TripPlan r = planTrip(nav, cat, offLine);
    CHECK(!r.options[2].possible && r.options[2].why == "no stop near both ends");
    // NO LINE AT ALL: the bus is not weighed, and the reason does not name it
    tt.lines.clear();
    const TripPlan none = planTrip(nav, cat, far);
    CHECK(!none.options[2].offered && none.reason.find("bus") == std::string::npos);
}

// A CHANGE OF LINE (ADR-0574): two lines that share no stop near both ends but meet at one place (stops 50 m apart)
// are ridden one after the other -- on to the first, off at the meeting place, a walk to the second, its mean wait,
// on to the door; with only one ride allowed there is no journey; and the single-ride answer is bestRide's.
TEST_CASE(trip_plan_bus_journey_changes_lines_where_two_meet) {
    TransitTimetable tt;
    TransitTimetable::Line a, b;
    a.network = b.network = "bus";
    a.source = 0;
    b.source = 1;
    a.headwaySeconds = 480;
    b.headwaySeconds = 1200;
    // line A along the x axis, 0 -> 3000 m; line B up from where A ends, (3050, 0) -> (3050, 3000)
    for (const Real x : {0.0, 1000.0, 2000.0, 3000.0}) a.stops.push_back(TransitTimetable::Stop{Vec2(x, 0), 120.0, 0});
    for (const Real y : {0.0, 1000.0, 2000.0, 3000.0}) b.stops.push_back(TransitTimetable::Stop{Vec2(3050, y), 120.0, 0});
    tt.lines = {a, b};
    tt.linkTransfers(300);
    CHECK(tt.transfers.size() == 2u && tt.transfers[0][3].size() == 1u && tt.transfers[0][3][0].line == 1u);
    const std::vector<std::pair<std::string, Real>> nets{{"bus", 800}};
    const TransitJourney j = bestJourney(tt, nets, Vec2(0, 100), Vec2(3050, 2900), 1.4, 3);
    CHECK(j.rides.size() == 2u);
    if (j.rides.size() == 2u) {
        CHECK(j.rides[0].line == 0 && j.rides[0].board == 0 && j.rides[0].alight == 3);
        CHECK(j.rides[1].line == 1 && j.rides[1].board == 0 && j.rides[1].alight == 3);
        // the first ride: A's mean wait (240 s) and three legs (360 s); the second: B's mean wait (600 s) and three
        CHECK(std::fabs(j.rides[0].seconds - 600.0) < 1e-6 && std::fabs(j.rides[1].seconds - 960.0) < 1e-6);
        // the estimate: the walks (100 m, the 50 m change, 100 m) at 1.4 m/s and both rides
        CHECK(std::fabs(j.estimate - (250.0 / 1.4 + 600.0 + 960.0)) < 1e-6);
    }
    CHECK(!bestJourney(tt, nets, Vec2(0, 100), Vec2(3050, 2900), 1.4, 1).found());
    // one ride: as bestRide
    const TransitJourney one = bestJourney(tt, nets, Vec2(0, 100), Vec2(2000, 100), 1.4, 3);
    const TransitRide r = bestRide(tt, "bus", Vec2(0, 100), Vec2(2000, 100), 1.4, 800);
    CHECK(one.rides.size() == 1u && r.found());
    if (one.rides.size() == 1u && r.found()) {
        CHECK(one.rides[0].line == r.line && one.rides[0].board == r.board && one.rides[0].alight == r.alight);
        CHECK(std::fabs(one.rides[0].seconds - r.rideSeconds) < 1e-6 && std::fabs(one.estimate - r.estimate) < 1e-6);
    }
}

// IN THE RAIN AND THE COLD (ADR-0611): the same trip in fair weather walks and in rain takes the bus -- a minute on foot
// minded more per mm an hour of rain and per degree it feels under 12 C, a minute of the ride a little less (travel.lua's
// `rain` and `cold`), the walk to the stop walking's; and a cold dry morning sends it too, and a light shower alone does
// not.
TEST_CASE(trip_plan_rain_and_cold_send_a_walk_onto_the_bus) {
    const Street& s = longStreet();
    TransitTimetable tt;
    TransitTimetable::Line line;
    line.network = "bus";
    line.source = 0;
    line.headwaySeconds = 480;
    for (const Real x : {200.0, 800.0, 1400.0, 1900.0}) line.stops.push_back(TransitTimetable::Stop{Vec2(x, -6), 100.0, 0});
    tt.lines = {line};
    TripNetwork nav = s.net();
    nav.transit = &tt;
    TravelCatalog cat = walkAndCar();
    cat.modes[0].detour = 1.0;        // (one straight street: the walk along it is its straight line)
    cat.modes[0].rainPerMmH = 0.15;   // walking, in the rain...
    cat.modes[0].rainMost = 2.5;
    cat.modes[0].coldBelowC = 12;     // ...and in the cold
    cat.modes[0].coldPerDegree = 0.03;
    cat.modes[0].coldMost = 1.6;
    TravelMode bus;
    bus.name = "bus";
    bus.transit = "bus";
    bus.speed = 0;
    bus.rainPerMmH = -0.01;
    bus.rainMost = 0.95;
    cat.modes.push_back(bus);
    // at the stop at 200 m, to a door at 700 m: walk 500 m (6 min); or wait 4, ride to 800 m, walk back 100 m
    TripRequest r;
    r.from = Vec2(200, -6);
    r.to = Vec2(700, -6);
    const TripPlan fair = planTrip(nav, cat, r);
    CHECK(fair.valid() && fair.choice()->mode == 0);
    r.rainMmH = 4;   // moderate rain: walking minded 1.6 times
    const TripPlan rain = planTrip(nav, cat, r);
    std::printf("    fair: %s\n    rain: %s\n", fair.reason.c_str(), rain.reason.c_str());
    CHECK(rain.valid() && rain.choice()->mode == 2);
    CHECK(near(rain.options[0].weighted, 1.6 * rain.options[0].minutes, 1e-9));
    r.rainMmH = 0.5;   // a light shower: walking minded 1.075 times, not enough
    CHECK(planTrip(nav, cat, r).choice()->mode == 0);
    r.rainMmH = 0;
    r.feelsLikeC = -8;   // a bitter morning: 20 degrees under 12, minded 1.6 times (the most)
    const TripPlan cold = planTrip(nav, cat, r);
    CHECK(cold.choice()->mode == 2 && near(cold.options[0].weighted, 1.6 * cold.options[0].minutes, 1e-9));
}

// CARRYING (ADR-0733): the same trip with nothing walks and with two loads of shopping takes the bus -- a minute on foot
// minded 40% more a load (travel.lua `carrying`), a minute on the bus 10% -- and half a load alone does not.
TEST_CASE(trip_plan_a_load_of_shopping_sends_a_walk_onto_the_bus) {
    const Street& s = longStreet();
    TransitTimetable tt;
    TransitTimetable::Line line;
    line.network = "bus";
    line.source = 0;
    line.headwaySeconds = 480;
    for (const Real x : {200.0, 800.0, 1400.0, 1900.0}) line.stops.push_back(TransitTimetable::Stop{Vec2(x, -6), 100.0, 0});
    tt.lines = {line};
    TripNetwork nav = s.net();
    nav.transit = &tt;
    TravelCatalog cat = walkAndCar();
    cat.modes[0].detour = 1.0;
    cat.modes[0].carryPerLoad = 0.4;
    cat.modes[0].carryMost = 2.2;
    TravelMode bus;
    bus.name = "bus";
    bus.transit = "bus";
    bus.speed = 0;
    bus.carryPerLoad = 0.1;
    bus.carryMost = 1.3;
    cat.modes.push_back(bus);
    TripRequest r;
    r.from = Vec2(200, -6);
    r.to = Vec2(700, -6);
    CHECK(planTrip(nav, cat, r).choice()->mode == 0);
    r.loads = 2;   // the week's shop: walking minded 1.8 times, the bus 1.2
    const TripPlan laden = planTrip(nav, cat, r);
    std::printf("    laden: %s\n", laden.reason.c_str());
    CHECK(laden.valid() && laden.choice()->mode == 2);
    CHECK(near(laden.options[0].weighted, 1.8 * laden.options[0].minutes, 1e-9));
    r.loads = 0.5;   // a small bag: 1.2 times, not enough
    CHECK(planTrip(nav, cat, r).choice()->mode == 0);
    r.loads = 9;     // never more than `most`
    CHECK(near(planTrip(nav, cat, r).options[0].weighted, 2.2 * planTrip(nav, cat, r).options[0].minutes, 1e-9));
}
