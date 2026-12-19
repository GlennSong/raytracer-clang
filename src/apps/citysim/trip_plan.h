#ifndef RAYTRACER_APPS_CITYSIM_TRIP_PLAN_H
#define RAYTRACER_APPS_CITYSIM_TRIP_PLAN_H

// THE TRIP PLANNER (ADR-0415; Glenn: "The agent should decide where to go and how to get there ... Bike, car, walk
// etc. plan the trip"). A person somewhere wants to be at a door. Every way of travelling they could use becomes an
// OPTION: a list of LEGS (walk to the car, drive, walk to the door), each with its route, metres and minutes. The
// option with the fewest WEIGHTED minutes is chosen -- a minute of a way the person minds counts for more -- ties
// going to the earlier way in the table.
//
// The ways of travelling are DATA (assets/scripts/travel.lua, one row each): adding one is a row, plus, where it
// moves the person differently, its execution (the agent brain's skills, city_brain.h). This module names no way of
// travelling.
//
// Pure: the road model, the walker and the table in, the plan out. No sim, no world, no Lua (the reader is
// scripting/travel_lua.h), so it is unit-tested headless.
//
// THE NETWORK (#306, the street map's deletion): every leg is routed over the road model's walks by the one router
// (findWalkRoute). A leg on the roads is the driving's own lane route (Driving::routeBetween), timed at each lane's
// posted limit (the rule set's, capped by the class's top speed) -- the same time the car's route was chosen by; a leg
// on foot is at the way's speed.

#include <algorithm>
#include "../../engine/procgen/city/road_network.h"   // RoadClass
#include "../../engine/procgen/city/roads/route.h"     // findWalkRoute, WalkRoute, RouteWalker

#include <cstdint>
#include <string>
#include <vector>

namespace driving {
class Driving;
}

namespace citysim {

using engine::Real;
using engine::Vec2;

// THE MOST LEGS A PLAN HOLDS (agent-brain-design.md section 12): a way of making the trip that would need more is
// refused and the next cheapest is taken, so a plan can never grow without end.
constexpr int kMaxPlanLegs = 8;
// A TRIP BY TRANSIT RIDES AT MOST THIS MANY LINES (ADR-0574): two changes -- a local bus to the regional one and on to
// another town's local, or to a train (its walk, rides, changes and last walk fit kMaxPlanLegs: 2 * 3 + 1)
constexpr int kMostRides = 3;
// THE MOST TRAITS a person can be dealt (TravelCatalog::traits): one bit each of a byte in a person's record.
constexpr int kMaxTraits = 8;

// ONE WAY OF TRAVELLING (a row of travel.lua).
struct TravelMode {
    std::string name;            // "walk", "car"
    bool roads = false;          // its network: the roads (a vehicle's routing) or the footpaths (a walker's)...
    // ...or a TRANSIT network's lines: "bus" (the road file's bus lines, ADR-0484) or "rail" (the trains, the one-brain
    // plan step 4f): walked to a stop, waited for, ridden along the line. Empty: not a transit way.
    std::string transit;
    // A TRANSIT WAY'S REACH (travel.lua `stop_reach_m`): a stop is considered only this far, in a straight line, from
    // where a trip begins or ends
    Real stopReach = 800;
    bool isTransit() const { return !transit.empty(); }
    // WHO HAS IT (travel.lua `requires`): the trait a person must have for this row to be priced for them
    // ("has_board"), and its place in TravelCatalog::traits. Empty and -1: anyone.
    std::string needs;
    int needsTrait = -1;
    // THE LONGEST LEG IT SUITS, in minutes (travel.lua `longest_leg_minutes`): a leg of it that would take longer is
    // not made this way. 0: no limit.
    Real longestLegMinutes = 0;
    // What a person is doing when a leg of it begins (travel.lua `begins_in`: a state of brain.lua). The planner does
    // not read it; the agent brain does (brain/brain_table.h).
    std::string beginsIn;
    // m/s, door to door, on the FOOTPATHS (the table says km/h). A way on the roads has none: its minutes are the
    // driving router's own time for the route (Driving::routeBetween: each lane and turn at its free-flow speed), the
    // time it chose the route by.
    Real speed = 1.4;
    // THE ESTIMATE A WAY IS CHOSEN BY (ADR-0689; travel.lua `detour`, `estimate_kmh`): a leg of it is its straight line
    // times `detour` -- the route's metres over the straight line's, measured on the levels -- at its speed: on the
    // footpaths the way's own, on the roads `estimate_kmh` (the lane router's time over the route's metres, measured).
    // Not used by a transit way (its walks are walking's, its rides the timetable's).
    Real detour = 1;
    Real estimateSpeed = 0;      // m/s (the table says km/h); the roads only
    Real startMinutes = 0;       // fixed minutes at the start of a leg of it (unlocking, pulling out)
    Real endMinutes = 0;         // ...and at its end (finding the space, parking, locking)
    // THE LONGEST A LEG OF IT WAITS TO SET OFF, in minutes (travel.lua `set_off_wait_minutes`): a car ready to leave
    // its space waits for the lane beside it to be clear; after this long it is given up as blocked and the person
    // plans again. The planner does not read it; the agent brain does. 0: it waits for as long as it takes.
    Real setOffWaitMinutes = 0;
    bool ownVehicle = false;     // needs a vehicle the person owns, standing somewhere
    // The way of travelling to and from that vehicle, WHEN THE TABLE FIXES ONE (a row index). -1, the usual: it is
    // reached and left by the cheapest way on foot the person has (walking, or a board for someone who has one).
    int access = -1;
    Real weight = 1.0;           // how much the person minds a minute of it (1 = a plain minute)
    // ...and by the weather it sets out in (ADR-0611; travel.lua `rain` and `cold`): the weight times (1 + rainPerMmH x
    // the rain's mm an hour), going no further from 1 than rainMost; and times (1 + coldPerDegree x the degrees it feels
    // below coldBelowC), no further than coldMost. (A negative rate and a `most` under 1: a way minded less in the rain.)
    // Left out: 1 in any weather.
    Real rainPerMmH = 0, rainMost = 1, coldBelowC = 0, coldPerDegree = 0, coldMost = 1;
    // ...and HEAT (ADR-0727; travel.lua `heat`): times (1 + heatPerDegree x the degrees it feels above heatAboveC),
    // no further than heatMost, where full sun adds sunAddsC to how warm it feels (sun: 0 none .. 1 clear, high sun).
    Real heatAboveC = 99, heatPerDegree = 0, heatMost = 1, sunAddsC = 0;
    // ...and A LOAD (ADR-0733; travel.lua `carrying`): times (1 + carryPerLoad x the loads carried), no further than
    // carryMost -- bags of shopping are a weight on foot, less of one on a bus, none in a car's boot
    Real carryPerLoad = 0, carryMost = 1;
    // A PERSON'S OWN WAY (ADR-0727; travel.lua `paced`): its speed is times the person's pace (age, gait), and a
    // minute of it is minded as much as the person minds walking. Walking is.
    bool paced = false;
    static Real towardMost(Real f, Real most) { return std::clamp(f, std::min(Real(1), most), std::max(Real(1), most)); }
    Real weightIn(Real rainMmH, Real feelsLikeC, Real sun = 0, Real mindsWalking = 1, Real loads = 0) const {
        const Real rain = towardMost(1 + rainPerMmH * std::max(Real(0), rainMmH), rainMost);
        const Real cold = towardMost(1 + coldPerDegree * std::max(Real(0), coldBelowC - feelsLikeC), coldMost);
        const Real heat = towardMost(1 + heatPerDegree * std::max(Real(0), feelsLikeC + sunAddsC * sun - heatAboveC), heatMost);
        const Real carry = towardMost(1 + carryPerLoad * std::max(Real(0), loads), carryMost);
        return weight * rain * cold * heat * carry * (paced ? mindsWalking : Real(1));
    }
    // ...and SLOWER IN THE HEAT (ADR-0728; travel.lua `heat_pace`): times (1 - heatPacePerDegree x the degrees it feels
    // above heatPaceAboveC), no slower than heatPaceLeast
    Real heatPaceAboveC = 99, heatPacePerDegree = 0, heatPaceLeast = 1;
    Real heatPace(Real feelsLikeC) const {
        return std::max(heatPaceLeast, 1 - heatPacePerDegree * std::max(Real(0), feelsLikeC - heatPaceAboveC));
    }
    Real speedFor(Real pace, Real feelsLikeC = 15) const { return paced ? speed * pace * heatPace(feelsLikeC) : speed; }
    engine::Vec3 colour{1, 1, 1};   // its colour when a plan is drawn
};

// A KIND OF ROAD a drive is told apart by (travel.lua `road_kinds`): the road classes it covers, what the plan calls
// it ("freeway"), and the colour its part of the drawn line takes (none: the way's own). A kind counted rather than
// measured (`count`: ramps) is said as how many separate stretches of it there are ("2 ramps").
struct RoadKind {
    std::string name, one;                  // "ramps", and one of them: "ramp"
    std::vector<engine::RoadClass> classes;
    bool hasColour = false;
    engine::Vec3 colour{1, 1, 1};
    bool count = false;
};

// The whole table: the ways, in order (the order breaks ties), the kinds of road, and the distance bands a person
// picks a destination from when told "somewhere near" / "somewhere far" (straight-line metres).
struct TravelCatalog {
    std::vector<TravelMode> modes;
    // THE TRAITS a way can require (travel.lua `traits`), in the table's order: a person's traits are one bit each, bit
    // i for traits[i] (TripRequest::traits). At most kMaxTraits.
    std::vector<std::string> traits;
    int trait(const std::string& name) const;   // its place in `traits`; -1 when it is not listed
    std::vector<RoadKind> roadKinds;
    int roadKindOf(engine::RoadClass k) const;   // the kind a class belongs to; -1 when none lists it
    Real nearMin = 150, nearMax = 600;
    Real farMin = 900, farMax = 4000;
    int find(const std::string& name) const;   // a row by name; -1 when there is none
};

// WHAT A LEG ENDS AT, so a reader that keeps places as handles (the agent brain) knows which handle each leg's end is
// without comparing points: the door the trip is for, the vehicle where it stands, or where the vehicle is left.
enum class LegEnd : uint8_t { Door, Vehicle, VehicleLeft, Stop };   // Stop: a transit stop (its line and index on the leg)

// One leg: a single way of travelling from one point to another.
struct TripLeg {
    int mode = -1;               // row in the catalog
    LegEnd end = LegEnd::Door;
    Vec2 from, to;
    engine::roads::WalkRoute route;   // the walks of a leg on foot (not found when from and to join the walks at one
                                      // point, nor for a leg on the roads)
    Real metres = 0;             // the route (on foot, plus the bits off the walks at each end)
    // On foot: metres at the way's speed. On the roads: the driving router's time for the route, kerb lane to kerb lane
    // (into and out of a space is the way's start and end minutes). Plus the way's start and end minutes either way.
    Real minutes = 0;
    // ON THE ROADS: metres on each of the catalog's road kinds (roadKinds' order), and how many separate stretches of
    // each
    std::vector<Real> kindMetres;
    std::vector<int> kindStretches;
    // A LEG THAT ENDS AT A TRANSIT STOP (LegEnd::Stop; ADR-0484): the line (of the transit timetable: a bus line or a
    // rail line) and the stop's index in it. A ride leg also names the stop it is boarded at (`fromStop`).
    int line = -1, toStop = -1, fromStop = -1;
};

// One way of making the whole trip.
struct TripOption {
    int mode = -1;               // the row this option is for
    bool possible = false;
    // False: the person does not have what this way requires (a board), so it was never priced for them and the
    // plan's reason leaves it out.
    bool offered = true;
    std::string why;             // why not, when it is not possible ("no car", "no route by road")
    std::vector<TripLeg> legs;
    Real minutes = 0;            // the legs' minutes
    Real weighted = 0;           // ...each times its way's weight: what the choice compares
};

struct TripPlan {
    Vec2 from, to;
    std::vector<TripOption> options;   // one per row of the catalog, in its order
    int chosen = -1;                   // index into options; -1: nothing possible
    std::string reason;                // one line: "walk 14.0 min, car 6.0 min (2.0 walk + 3.0 car + 1.0 walk): car"
    bool valid() const { return chosen >= 0; }
    const TripOption* choice() const { return chosen >= 0 ? &options[static_cast<std::size_t>(chosen)] : nullptr; }
};

// A vehicle the person owns: which way of travelling it is for, where it stands now, and where it would be left at
// the far end (a free space near the destination: the caller knows the parking; the planner does not).
// A HOUSEHOLD'S CAR is shared, and whoever reaches it first takes it (agent-brain-design.md section 12): the caller says
// where it stands NOW and whether it is `free` at this moment. A vehicle that is not free is not priced.
// A VEHICLE IN HAND (`inHand`, ADR-0442): the person is in it now, on the road at `at` (a driver told to be somewhere
// else). Then the trip is made in it and no other way is priced: nobody leaves a car in a lane to walk. Its option has
// no leg to reach it: drive from `at` to `leaveAt`, then on foot to the door. The drive's minutes still count the
// way's start minutes (a known over-count: the record does not say a leg began part-way).
struct OwnedVehicle {
    int mode = -1;
    Vec2 at;
    Vec2 leaveAt;
    bool free = true;
    bool inHand = false;
    uint32_t vehicleClass = 0;   // the driving's class it is driven as (its route is found for that class)
    // IN HAND ON THE ROAD: where it is on its lane (its drive is priced from there, not from the kerb lane beside `at`)
    bool onLane = false;
    engine::PathPoint lane;
    // ON AN OUTING IN IT (people.lua brain.outing): they left home in it, and this trip is no hop on foot from where it
    // stands, so the trip is made in it (the walk to it and from where it is left, as any drive) and no other way is
    // priced: the car comes home.
    bool mustTake = false;
};

struct TripRequest {
    Vec2 from, to;
    std::vector<OwnedVehicle> vehicles;
    std::vector<int> ruledOut;   // rows not to use this time (a leg of it could not be done: the caller re-plans)
    uint32_t traits = 0;         // what the person has: bit i for TravelCatalog::traits[i]
    // the weather it sets out in (ADR-0611): the rain falling there, mm an hour, and how cold it feels, C
    Real rainMmH = 0, feelsLikeC = 15;
    Real sun = 0;                // how much sun is on them (0 none .. 1 a clear sky, the sun high: ADR-0727)
    // THE PERSON (ADR-0727): their walking pace against an adult's 1 (age, gait) and how much they mind a minute on
    // foot (1 plain; more, they would rather ride)
    Real walkPace = 1, mindsWalking = 1;
    // WHAT THEY CARRY on it (ADR-0733): loads of shopping (activities.lua `carries`), going to buy it or bringing it home
    Real loads = 0;
    int maxLegs = kMaxPlanLegs;  // a way needing more legs than this is refused (never more than kMaxPlanLegs)
};

// A PLAN IN FIXED FORM, for a reader that stores it per person with no heap (the agent brain's record): each leg's way,
// what it ends at and its planned whole seconds; no route (a route is found when its leg begins and belongs to whatever
// carries the leg out).
struct FixedLeg {
    uint8_t way = 0;             // row in the catalog
    LegEnd end = LegEnd::Door;
    uint16_t seconds = 0;        // the leg's minutes, in whole seconds
    uint8_t line = 0;            // LegEnd::Stop: the transit line ...
    uint16_t stop = 0;           // ... and the stop the leg ends at
};
struct FixedLegs {
    FixedLeg legs[kMaxPlanLegs];
    uint8_t count = 0;
};
// The longest leg the fixed form holds, in seconds (its 16 bits: a little over 18 hours).
constexpr long kMaxLegSeconds = 65535;
// `o` in fixed form. Refused (false, `err` says why, naming the way's row of travel.lua) when `o` is not possible, has
// more than kMaxPlanLegs legs, or holds a leg longer than kMaxLegSeconds.
bool fixedLegs(const TravelCatalog& cat, const TripOption& o, FixedLegs& out, std::string* err);

// THE TRANSIT LINES AS THE PLANNER PRICES THEM (ADR-0484; trains: the one-brain plan step 4f). Every line of every
// transit network, the buses' and the trains', in one list: for each stop, where a rider waits for it on the walks (a
// bus stop's waiting place, RoadModel::busStopWalk; a station's way in from the street) and the seconds on to the next
// stop (driving or running time, and the wait there). Made by the host from the bus service and the rail lines.
struct TransitTimetable {
    struct Stop {
        Vec2 wait;
        Real toNextSeconds = 0;
        // from the street to where the vehicle is boarded (a station's footway and stairs) -- and back, getting off
        Real accessSeconds = 0;
    };
    struct Line {
        std::string network;       // "bus", "rail": the travel.lua row that rides it has this `network`
        int source = -1;           // its index in its own network (the road model's bus line, the rail sim's line)
        bool loop = true;          // round and round (a bus line, a rail loop); else end to end, one way
        Real headwaySeconds = 0;   // how often one comes: the mean wait is half of it
        std::vector<Stop> stops;
    };
    std::vector<Line> lines;
    // the first line of `network` (-1: none), and whether there is any
    int firstOf(const std::string& network) const;
    bool any(const std::string& network) const { return firstOf(network) >= 0; }
    // WHERE A RIDER CAN CHANGE (ADR-0574): for each line's each stop, the stops of the other lines whose waiting places
    // lie within a short walk of it (linkTransfers, made once with the timetable: the planner reads it from many threads)
    struct Transfer {
        uint32_t line = 0, stop = 0;
        Real metres = 0;
    };
    std::vector<std::vector<std::vector<Transfer>>> transfers;   // [line][stop]
    void linkTransfers(Real walkMetres);
};

// THE BEST RIDE between two points on `network`'s lines (ADR-0484): the line and the two stops (each within `reach` of
// its end, in a straight line) whose estimate is least -- the two walks in a straight line at `walkPace`, the mean wait
// (half the headway), the way in and out, and the ride along the line by the timetable from the first stop to the
// second. What the trip planner chooses a ride by. Not found: no line has a stop near both ends.
struct TransitRide {
    int line = -1, board = -1, alight = -1;
    Real rideSeconds = 0;   // the timetable's, from `board` to `alight`: the mean wait, the way in and out, the ride
    Real estimate = 0;      // the two walks and the ride
    bool found() const { return line >= 0; }
};
TransitRide bestRide(const TransitTimetable& tt, const std::string& network, Vec2 from, Vec2 to, Real walkPace, Real reach);

// THE BEST JOURNEY WITH CHANGES (ADR-0574): as bestRide, but up to `mostRides` rides, a change between two lines where
// one's stop lies within the timetable's transfer walk of the other's (linkTransfers) -- the walk between them in a
// straight line, the new line's mean wait and its ways in and out. Lines of every network named in `networks` (each
// with its own reach from the trip's ends) may be ridden: a local bus to the regional one, the regional to a train.
// Found by a least-cost search over (line, stop, rides so far). One ride is exactly bestRide's choice of the networks'.
struct TransitJourney {
    struct Ride {
        int line = -1, board = -1, alight = -1;
        Real seconds = 0;   // the mean wait, the way in and out, and the ride, as bestRide's rideSeconds
    };
    std::vector<Ride> rides;
    Real estimate = 0;   // the walks in straight lines (to, between and from the stops) and the rides
    bool found() const { return !rides.empty(); }
};
TransitJourney bestJourney(const TransitTimetable& tt, const std::vector<std::pair<std::string, Real>>& networks, Vec2 from, Vec2 to,
                           Real walkPace, int mostRides);

// The network a plan is routed on: the road model, the walker on its walks (route.h bindWalker), the driving, whose
// router prices a leg on the roads (none: no leg on the roads can be made), and the transit timetable (none: no bus,
// no train). THE PARTS OF THE WALKS (ADR-0689): which walks a walker can get between (reachableWalks over the walker's
// open walks): a leg on foot whose ends join different parts is no leg (none: not checked) -- the one thing about a walk
// the estimate cannot see, two towns no footpath joins.
struct TripNetwork {
    const engine::RoadModel* model = nullptr;
    const engine::roads::RouteWalker* walker = nullptr;
    const driving::Driving* driving = nullptr;
    const TransitTimetable* transit = nullptr;
    const engine::ReachableParts* walkParts = nullptr;
    bool valid() const;
};

// One leg by `mode` from `from` to `to`, ROUTED (what a leg's estimate is measured against: the level test
// level_trip_estimates_fit_the_routes). ON FOOT: each end joined to the walks by position (RoadModel::walkJoinNear),
// routed between them by the walker. ON THE ROADS: each end at the kerb lane beside it (frontageAt, kerbLaneBeside),
// routed between them by the driving's router for a car of `vehicleClass` (Driving::routeBetween): its lanes, its
// turns and its free-flow time, freeways included; a car already on the road from where it is (`fromLane`). False (leg
// untouched) when an end joins nothing or no route leads there.
bool planLeg(const TripNetwork& net, const TravelCatalog& cat, int mode, Vec2 from, Vec2 to, TripLeg& out,
             uint32_t vehicleClass = 0, const engine::PathPoint* fromLane = nullptr);

// ONE LEG BY ESTIMATE (ADR-0689): `mode` from `from` to `to` without routing -- the straight line times the way's
// detour at its speed (on the roads its estimate_kmh), plus its start and end minutes. What a way is chosen by; the
// leg's real route is found when the leg begins, by whatever carries it out. No route, no road kinds.
// `roadSlowdown`: how much slower than empty the roads are now (Driving::trafficSlowdown, ADR-0722): a way on the
// roads is priced at its estimate speed over it -- what the person expects, traffic included.
TripLeg estimateLeg(const TravelCatalog& cat, int mode, Vec2 from, Vec2 to, Real roadSlowdown = 1, Real walkPace = 1,
                    Real feelsLikeC = 15);

// Every option, PRICED BY ESTIMATE (estimateLeg; a ride by the timetable and straight walks), and the choice. Nothing is
// routed: a person sets out choosing only a way, and each leg is routed as it begins (ADR-0689).
TripPlan planTrip(const TripNetwork& net, const TravelCatalog& cat, const TripRequest& req);

// "car 6.0 min (2.0 walk + 3.0 car + 1.0 walk)", or "car -- no car" when it is not possible.
std::string describeOption(const TravelCatalog& cat, const TripOption& o);

// A road leg's roads: "420 m streets, 1,350 m freeway, 2 ramps" (empty for a leg on foot, or with no kinds listed).
std::string describeRoads(const TravelCatalog& cat, const TripLeg& leg);
// Metres on the road kind named `name` in a leg (0 when the catalog has no such kind).
Real kindMetres(const TravelCatalog& cat, const TripLeg& leg, const std::string& name);
// Whole metres with the thousands marked: "1,350 m".
std::string metresText(Real m);

}  // namespace citysim

#endif
