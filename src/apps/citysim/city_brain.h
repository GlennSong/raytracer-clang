#ifndef RAYTRACER_APPS_CITYSIM_CITY_BRAIN_H
#define RAYTRACER_APPS_CITYSIM_CITY_BRAIN_H

// THE RESIDENTS WITH THE AGENT BRAIN (docs/agent-brain-design.md sections 7, 9 and 12; ADR-0441, ADR-0443): the city
// sim's side of the brain library (brain/). On a level that states MARKERS (named points beside streets, components.h
// CityMarker) and RESIDENTS (CityResident), each is driven by the brain's machine: they want to be at a marker, plan the trip with
// the trip planner (walk, car, bus, train, skateboard, scooter: travel.lua's rows, as their traits allow), and carry it out with the
// sim's own walking and the new driving.
//
// Words: a PLACE is a handle the brain stores and hands back: here a marker, a kerb parking space of the road model,
// or a plan point where a car was left in a lane. A SKILL moves a body and reports by an event. The KERB LANE is the
// lane nearest the kerb; a car leaves its space into it and stops in it beside the space it is going to. A GUEST of
// the driving hand-over (city_driving.h) is a car the hand-over copies into its agent but does not send anywhere.
//
// WHAT IS HERE, each over something that already exists:
//   the world   the clock (the sim's seconds, in whole milliseconds); places (a marker is where the road model says
//               a person stands beside it: RoadModel::frontageOn or frontageAt, then sidewalkBeside); the kerb spaces
//               near a marker, nearest first on foot (kerbSpacesNear); THE ONE TABLE OF WHICH CAR IS IN WHICH SPACE,
//               who has the car, and which space is HELD for which driver (from the moment a plan chooses it until
//               they park there or drop the plan).
//   walking     the sim's own: the person is sent along the pavements (CitySim::sendAgentTo) and takes the last steps
//               off them straight (stepAgentToward, by the walk skill's stepsOffThePaths), at the way's speed and on
//               its board where the way is one (Agent::directedPace, directedRide). Reports `arrived`, or the walking
//               state's own failure event when there is no way on foot.
//   driving     the brain's LaneDrivingSkill over driving::Driving, with the parts a real car needs round it: the person
//               gets in (Agent::inCar: they are in the car, not drawn on foot); when the kerb lane beside the space is
//               clear the car is placed in it and drawn easing out of the space, then the trip begins; when the driving
//               reports "parked" and the space is taken, the car leaves the driving and is drawn easing into the
//               space; the person gets out on the kerb side.
//   the cars    EACH HOUSEHOLD CAR IS ONE ENTITY of the engine's World (ADR-0444; city_car.h): its pose, its body,
//               its household and driver, and while the driving has it a CityCarOnLane. It is no row of the sim's
//               vehicles. The hand-over (city_driving.h) copies the driving's pose into it after each tick; the city
//               bake draws it in the instanced car groups.
//
//               Told to be somewhere else at the wheel, the trip is given a new end (Driving::changeDestination) or,
//               when the car has not left its space yet, sets off for the new end. A car that has waited for a clear
//               lane longer than its way's limit is given up (the brain's `blocked`), and stays in its space.
//
// THE RESIDENT IS THE BRAIN'S (ADR-0442): their sim agent is marked `brainOwned`, and the sim's day table never places
// them (CitySim::placeFromSchedule). Nothing here repairs where they are.
//
// THEIR DAY (ADR-0491). A resident of the city's own households keeps their ROLE's day (CityResident::roleDay): the
// sim's table for their role, held on their agent (Agent::goal), run here on the sim's clock with the sim's own reading
// of it (CitySim::restEvents) and the sim's own choosers (CitySim::choosePickedNode). A trip is a marker they want to be
// at: their home's, their job's place's, a pick's venue's, or the frontage nearest a picked point; a place's marker is
// made the first time anyone goes there. A level's hand-written resident goes round the markers its day states.
//
// SEVERAL RESIDENTS, HOUSEHOLDS AND CARS (ADR-0443; design sections 7 and 12). The level states a list of residents
// (each: a name, a home marker, traits, a day) and a list of households (each: its members and the cars they share).
// Nobody is assigned a car: a plan prices a car of the household only if it is free at that moment, from where it
// stands at that moment; whoever reaches it first takes it, and the others are told `vehicle_gone` at the kerb and
// plan again without it. A car stays where its last driver left it. Each person has a spot of their own at every
// marker (kStandApart along the sidewalk from the next person's), so two people at one marker do not stand in each
// other.
//
// SOMEBODY ELSE AND THE HOUSEHOLD'S CAR (ADR-0443). An OUTSIDER is anyone the brain does not own: the player, or a
// walker a director has taken over. An outsider gets into a household's car and out of it through this class (board,
// alight: what the possession channel calls); the player taking a car (CitySim::playerTakesCar, the one way: the key,
// which makes the same entity a physical Vehicle, ADR-0445, or a car of the near tier) is takenByPlayer, and giving it
// back (CitySim::playerLeftCar) is carLeftAt. While an outsider has a car it is not free and stands nowhere a resident
// could take it from. Its driver, if it had one, is stood on the kerb side and told `vehicle_gone`. Left again, it
// stands where it was left:
// in a kerb space when it is in one, otherwise at a point, put into the kerb lane beside that point so it can be
// driven away. A DIRECTOR HOLDING ONE OF THE BRAIN'S PEOPLE (the possession channel) is the brain's `possessed` state.
//
// INTERIM, said plainly: a car turns into and backs out of its space along a drawn path (CityCarPhase TurningIn,
// BackingOut: tickManoeuvres), holding for a walker in its way and for another car on the same way (ADR-0752) but
// seeing nothing else (a wall, a car of the driving's); a car the player leaves at a point is drawn where it was left and
// driven from the kerb lane beside it; a household's car has no physics body of its own until the player takes it
// (only the kinematic box every drawn car instance gets, city_physics.cpp); nothing here is saved.
//
// WHAT THE BRAIN KNOWS ABOUT A CAR IS ON THE CAR (ADR-0455): its CityCarKept component (city_car.h), beside its
// CityCarLink (household, driver, away). The brain holds only the cars' entities in the order they were made.
//
// Same result every run: nothing reads the wall clock, and the machine answers events in a fixed order.

#include "brain/brain.h"
#include "brain/brain_planner.h"
#include "../../engine/world.h"   // engine::Entity: a household's car (ADR-0444)
#include "../../engine/procgen/city/polygon.h"
#include "../../engine/procgen/city/roads/road_model.h"
#include "../../rt_math.h"
#include "places.h"   // PlaceId

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace engine {
struct CityMarker;
struct CityResident;
struct CityHousehold;
}  // namespace engine

namespace citysim {

class CitySim;
class PlaceMap;
using engine::Real;
using engine::Vec2;

// HOW THE GLUE BEHAVES (metres, seconds), named once. (The room a car needs in the lane to pull or back out into it,
// and how it manoeuvres off the lanes, are people.lua's brain.parking.manoeuvre: ADR-0752.)
// A car's front is put no nearer than this to the end of a lane path, so a car standing beside a space has no part in
// a junction (the hand-over's own margin for a place a trip may end, city_driving.h kPlaceMargin).
constexpr Real kKerbLaneEndMargin = 2.0;
// A car the driving has standing this near its space's offset beside the kerb lane (m) drove into the space: it stays
// where it came to rest (the driving settles a pull-in to the offset exactly; a car that ended in the lane is metres off).
constexpr Real kInSpaceWithin = 0.05;
// THE KERB SPACES OFFERED FOR A PLACE whose frontage is `f`: of the `lookedAt` nearest it on foot within `reach` m
// (RoadModel::kerbSpacesNear; both people.lua `people.brain.parking`, ADR-0573), nearest first with how far, those `keep`
// keeps (the caller's word that a car can stand there and be driven away). The one list both sides use: the brain
// offers a car its spaces from it (spacesFor; a household's car at the start takes the first free one), and
// brainPeopleFromHouseholds holds a household's cars' spaces in it as it takes the home, so it never deals a household
// the brain must refuse.
std::vector<engine::KerbSpaceNear> kerbSpacesOffered(const engine::RoadModel& model, const engine::RoadFrontage& f, Real reach,
                                                     std::size_t lookedAt, const std::function<bool(const engine::KerbSpace&)>& keep);
// Where a person stands to get into a car or after getting out: this far out from the car's side, on the kerb side.
constexpr Real kDoorStandOff = 0.6;
// A SEAT WHILE WAITING FOR A BUS (ADR-0575): a free sit spot this near where the rider waits (the stop's bench) is
// taken, metres. [~] An estimate: the shelter's bench is 2-3 m from the stop's waiting place.
constexpr Real kStopSeatReach = 8.0;
// A walk has arrived when the person is within this of where it ends.
constexpr Real kWalkArrivedWithin = 0.3;
// A MARKER IS DRAWN AS A RING AND A POST BESIDE IT. The ring, this wide, is round the spot where a person at the marker
// stands. The post stands kMarkerPostOffset from that spot, half-way between "away from the road" and "along the
// street": a debug line is drawn over everything, so a post in line with the camera and the person is drawn through
// them, and the two views the follow camera takes most (behind a person facing the road; behind a person walking along
// the sidewalk) both have a post on that diagonal well to one side.
constexpr Real kMarkerRingRadius = 0.7;
constexpr Real kMarkerPostOffset = 2.0;
// EACH PERSON'S OWN SPOT AT A MARKER (ADR-0443): this far along the sidewalk from the next person's (a little over a
// pair of shoulders), to one side and the other in turn: the first resident on the marker's own spot, the second
// kStandApart one way along the street, the third as far the other way, and so on.
constexpr Real kStandApart = 0.9;
// ...and a marker has this many spots, one person each: no more people than this use one marker.
constexpr std::size_t kMarkerSpots = 256;
// A CAR SOMEBODY ELSE LEFT IS "IN" A KERB SPACE when its middle is within this of where a car in that space stands
// (half a space's width: its body is then mostly inside the painted bay).
constexpr Real kLeftInSpaceWithin = 1.25;
// ...and is ON THE ROAD, to be driven away from the kerb lane beside it, when its middle is no farther than this
// beyond the kerb line (a wheel on the kerb still counts; a car in a field does not).
constexpr Real kLeftOnRoadWithin = 1.0;

// ONE MARKER, resolved against the road model.
struct BrainMarker {
    std::string name;
    std::string kind;                // engine::CityMarker::kind (empty: of no kind)
    engine::RoadFrontage frontage;   // its street, station and kerb
    Vec2 stand;                      // where a person at it stands: the middle of the sidewalk beside it
    Vec2 post;                       // where its post is drawn: kMarkerPostOffset from `stand`, beside the ring
    bool stated = false;             // by street, station and kerb (false: looked up from a plan point)
    PlaceId place = kNoPlace;        // the place it is the marker of (placeMarkerName), else none
};

// WHO IS INSIDE A PLACE NOW (ADR-0508): the people at its marker in a state out of sight (brain.lua `seen = false`),
// and of them the staff, at their own work place at work. What the interiors draw behind the counters and at the tables.
struct PlaceInside {
    int people = 0;
    int staff = 0;
};

// WHAT HAS HAPPENED SO FAR, for a test and for `brain?`.
struct CityBrainCounts {
    uint32_t boarded = 0;          // times the person got into the car
    uint32_t pulledOut = 0;        // times the car was placed in the kerb lane from a space
    uint32_t waitedForRoom = 0;    // ticks a car waited in its space for the kerb lane to be clear
    uint32_t heldForWalker = 0;    // ticks a car turning in or backing out held for someone on foot in its way
    uint32_t heldForCar = 0;       // ...for another car on its way, or a car park's way not open to it (ADR-0752)
    uint32_t tripsBegun = 0;
    uint32_t parkedReports = 0;    // the driving's "parked" events for the resident's car
    uint32_t parkedInSpace = 0;    // times the car left the driving, standing in its space
    uint32_t towed = 0;            // wrecks cleared and towed to a kerb space near home (sitting 7; 2026-12-14)
    uint32_t stranded = 0;         // cars left with no free space anywhere they could be driven from (ADR-0744)
    uint32_t strandedRecovered = 0;   // ...towed to a space near home later (tickCars)
    uint32_t crashToHospital = 0;  // drivers begun again at a hospital as their wreck was cleared
    uint32_t crashToHome = 0;      // ... at home
    uint32_t turnedIn = 0, backedOut = 0;   // cars into and out of their driveways (ADR-0731)
    uint32_t backOutRefused = 0;   // ...backed out to the lane's end and refused a place there (ADR-0750; should be none)
    uint32_t refusedInSpace = 0;   // trips refused as the car was placed to pull out: it went back into its space
    // The farthest (m) a car moved as it was handed between its kerb space and the driving: placed to pull out (where
    // the driving puts it against where it stood: millimetres), or put in its space when it did not drive in.
    Real worstKerbHandOver = 0;
    uint32_t putInSpace = 0;       // ...of them, cars not driven into the space (ended in the lane): put there, a jump
    uint32_t alighted = 0;
    uint32_t walksBegun = 0, walksArrived = 0, walksBlocked = 0;
    uint32_t nextSpaces = 0;       // times the next free space was asked for (a taken space; a space chosen near the end)
    uint32_t spacesFurtherOut = 0; // ...found only further out than the parking reach (people.lua parking.further)
    uint32_t noSpaceAnywhere = 0;  // ...none free in any ring
    uint32_t leftInLane = 0;       // cars a driver got out of and left standing on the road (should be none)
    uint32_t placesClosedNear = 0; // places of a kind found closed on nearing them (fluid days step 4)
    uint32_t redirected = 0;       // times a trip under way (or about to set off) was given a new end
    uint32_t otherPlaces = 0;      // times a person with no way to a place chose another of its kind (ADR-0446)
    // ADR-0443: somebody the brain does not own and a household's car
    uint32_t takenStanding = 0;    // times an outsider got into a household's car that stood empty
    uint32_t takenDriven = 0;      // times the player took one with its driver in it
    uint32_t leftAgain = 0;        // times an outsider left one somewhere
    uint32_t putOut = 0;           // drivers stood on the kerb side because their car was taken
    uint32_t held = 0, letGo = 0;  // times a director took one of the brain's people over, and let them go
    uint32_t busWaits = 0;         // times someone near began waiting at a bus stop (ADR-0484)
    uint32_t busRides = 0;         // ...and got off a bus at their stop
    uint32_t busWaitSeated = 0;    // ...of the waits, those that took a seat at the stop (ADR-0575)
    uint32_t trainWaits = 0;       // times someone near went in at a station for a train (step 4f)
    uint32_t trainRides = 0;       // ...and came out at the far station
    // ADR-0491: their role's day
    uint32_t daySetOut = 0;        // trips the day began (a GoTo state given a marker)
    uint32_t warmStarted = 0;      // ...of them, begun at the level's start away from home, where their day left them (step 5)
    uint32_t replaySettingOut = 0; // ...of them, on a trip at the start too early in it to be put at its end (step 5)
    uint32_t replayTrips = 0;      // trips their days made, played forward at load to the start hour (step 5)
    uint32_t dayArrivals = 0;      // ...that arrived
    uint32_t dayNowhere = 0;       // GoTo states with nowhere to go: no place picked, or no street beside it (NoRoute)
    uint32_t dayNoWay = 0;         // trips the brain found no way for (NoRoute)
    uint32_t daySpots = 0;         // arrivals onto the pick's seat, track or group (ADR-0512)
    uint32_t dayArrivedShut = 0;   // arrivals at a venue not open at that hour
    uint32_t dayToWork = 0;        // arrivals at their job's place
    uint32_t dayToWorkOffShift = 0;   // ...outside their work window (late, or after it)
    // ADR-0688: the agenda's two choices
    uint32_t dayPutOff = 0;        // firm entries put off an hour (needs.lua keep)
    uint32_t dayLooseEnds = 0;     // loose ends at home gone out for (needs.lua gap)
    // left a loose end's stop for work, the commute timed from the stop (further than home: left the earlier, ADR-0690)
    uint32_t dayLeftStopForWork = 0;
    // ADR-0493: the attention they get
    uint32_t lowered = 0, raised = 0;   // times a person went far, and came near again
    uint64_t farVisits = 0;             // far people visited because their clock was due
    uint32_t staleWalks = 0;            // walks that finished after their walker had stopped walking (logged, not reported)
    // ADR-0516: the far car tier
    uint32_t drivenByClock = 0;   // times a far driver set off and their car went away (CityCarPhase::Away)
    uint32_t farParked = 0;       // ...and stood again in the space the drive ended at
    uint32_t awayLeft = 0;        // ...or the drive was given up and it stood in the free space nearest the driver
    // ADR-0517: a near driver lowered (driving, or waiting to set off): the car went away, of them on the road
    uint32_t loweredDriving = 0, loweredOnRoad = 0;
    // ADR-0518: a far driver raised mid-drive: their car put part-way along its route, or no room there (they stay far)
    uint32_t raisedOnRoute = 0, raiseWaited = 0;
    uint32_t raisedAtStart = 0;   // ...of them put within kAtStartWithin of the space the drive began from (should be none)
    // ADR-0539: park visits with no seat or group of their own: given a seat in the park, or spent out of sight there
    uint32_t parkSeated = 0, parkOutOfSight = 0;
};

// WHAT ITS TICKS COST on the wall clock (reporting only; nothing reads it back): how many, their sum and the worst.
// (the brain's first ticks take everyone up at load: the worst past them is its running worst, ADR-0529)
constexpr uint64_t kSettledTicks = 60;
struct CityBrainCost {
    uint64_t ticks = 0;
    double ms = 0, worstMs = 0;
    // ...by part (ms in all): the walks stepped, the machine (events answered, people stepped), the days (each person's
    // role day and stated day), the rest (cars, rides, trace)
    double walksMs = 0, machineMs = 0, daysMs = 0;
    // ...and inside them: trips planned (the machine's) and set out by a day (the days'; the place chosen), in all
    double planMs = 0, setOutMs = 0;
    double worstPlanMs = 0, worstSetOutMs = 0;   // ...and the dearest one of each
    // the choices weighed by needs.lua `score` (ADR-0680): how many, and the time in Lua
    uint64_t choices = 0;
    double chooseMs = 0;
    uint64_t plans = 0;
    // ...and how many people's days were read (past their gate), of them on their way to a place, and rests read for
    // their next event (CitySim::restEvents), in all
    uint64_t dayReads = 0, goToReads = 0, restReads = 0;
    // ...and the routes the brain finds outside the machine's plans (ADR-0529's count): a far walk's route for the GPU
    // crowd, and a car put part-way along its route when its driver is raised mid-drive
    struct Timed { uint64_t n = 0; double ms = 0, worstMs = 0; void add(double t) { ++n; ms += t; worstMs = worstMs > t ? worstMs : t; } };
    Timed farWalkRoutes, raisedCars;
    // ...a far drive's route, to draw it on the clock (one a leg: tickFarCars), and the searches for spaces near a door
    // or a point (spacesFor: each walks every street, kerbSpacesNear) -- measured for the review's P2-6/P2-7 (ADR-0747)
    Timed farDriveRoutes, spaceSearches;
    // ...and the walks over every household car each tick (tickCars, followCars; the review's P3-9, measured: ADR-0759)
    Timed tickCars, followCars;
    uint64_t worstTick = 0;       // the tick the worst was (ADR-0529)
    double worstSettledMs = 0;    // ...and the worst past the first kSettledTicks (the load's first ticks left out)
    // THE PLANNING QUEUE (ADR-0529; brain.lua plan_budget_ms): waiting now, the most at once, the longest anyone waited
    // (sim s), and how many were served from it
    uint64_t planQueueNow = 0, planQueueMost = 0, planServed = 0;
    double planWaitWorstS = 0, planWaitWorstNearS = 0;
    std::string describe() const;
};

// WHO HAS A HOUSEHOLD'S CAR, for a test and for the screen.
enum class CarHolder : uint8_t {
    Nobody,     // free: it stands where it was left
    Resident,   // one of the brain's people
    Outsider,   // the player, or a walker a director took over
};

// One leg of the plan, for drawing.
struct BrainPlanLeg {
    Vec2 from, to;
    engine::Vec3 colour;
    std::string way;
    bool underWay = false, done = false;
};

class CityBrain {
public:
    explicit CityBrain(CitySim& sim);
    ~CityBrain();
    CityBrain(const CityBrain&) = delete;
    CityBrain& operator=(const CityBrain&) = delete;

    // Reads travel.lua and brain.lua, resolves the markers, makes the residents and their households' cars, each car
    // an entity of `world` (city_car.h; the cars of a brain made before on that world are destroyed first). False,
    // with the reason in `report`: nothing is left behind. On success `report` says what was set up.
    // `drivableSpacesOnly` (ADR-0446; citysim.drivableSpacesOnly): offer only kerb spaces a car can drive away from
    // and back to (the kerb lane beside them in the largest part of the road its class drives).
    // `agentOf` (ADR-0490): resident r is the sim's agent agentOf[r] (the city's own households, brain_people.h);
    // empty, each is the next of the sim's walkers in order (a level's hand-written residents, test data).
    // THE CITY'S PLACES (places.h), for a role's day to go to (ADR-0491): given before start, kept by the caller.
    void setPlaces(const PlaceMap* places);
    bool start(engine::World& world, const std::vector<engine::CityMarker>& markers,
               const std::vector<engine::CityResident>& residents, const std::vector<engine::CityHousehold>& households,
               const std::vector<int>& agentOf, const std::vector<int>& classOfSlot, std::string* report,
               bool drivableSpacesOnly = false);
    // One tick, after the driving's: reports in, skills stepped, the machine ticked, the day tables.
    void tick(Real dt);

    const std::vector<BrainMarker>& markers() const;
    int markerNamed(const std::string& name) const;   // -1: none

    // THE RESIDENTS, numbered in the order the level lists them (`who`; the first is 0, which is what every call
    // below means when it is given none).
    int residentCount() const;
    bool hasResident() const { return residentCount() > 0; }
    // A resident by name, or by number written as text ("2"). -1: none.
    int residentNamed(const std::string& nameOrNumber) const;
    std::string residentName(int who) const;
    std::string householdName(int who) const;
    // The members of `who`'s household, themselves included, in the order the level lists them.
    std::vector<int> householdOf(int who) const;
    int residentAgent(int who = 0) const;     // the sim's agent index (-1: none)
    int residentOfAgent(int agent) const;     // which resident a sim agent is (-1: none of them)
    // THE WATCHED RESIDENT (ADR-0724): the one the camera follows, run near wherever they are (-1: none), so a followed
    // person's drive is a car on the road, never the clock's.
    void setWatched(int who);
    // THE HOUSEHOLDS' CARS (ADR-0444): each is one entity (city_car.h), named here by its number (CityCarBody::id,
    // which is also its car id in the driving).
    // The number of the car `who` would plan with now: one of their household's (-1: it has none).
    int residentCar(int who = 0) const;
    // Every household car's number, in the order they were made.
    std::vector<int> cars() const;
    // The car's entity (not valid: no such car).
    engine::Entity carEntity(int car) const;
    // Where the car is and the way it points, on the plan. False: no such car, or the player has it as their own.
    bool carPose(int car, Vec2& pos, Vec2& heading) const;
    // Whose household a car is (the members), who has it now, and one line about it for the screen.
    std::vector<int> membersOfCar(int car) const;
    CarHolder carHolder(int car) const;
    std::string describeCar(int car) const;
    // Whether a resident sits in a household's car (Agent::inCar). Where they are is their agent's place either way:
    // in a car it follows the car's every tick (ADR-0445, #296).
    bool inCar(int who) const;

    // `brain? <who>`: the machine's line for a resident, with each place it names said in words.
    std::string describe(int who = 0) const;
    // A WATCH ON THE PLANNER (a study: the bus ridership one): every plan as it is made, in order -- where from, where
    // to, the planner's reason (each way's minutes or why not, then the choice). Null: none.
    using PlanWatch = std::function<void(engine::Vec2 from, engine::Vec2 to, const std::string& reason)>;
    void watchPlans(PlanWatch watch);
    // A resident's plan as "walk>space s75 along 3, car>space s223 against 2, walk>work", and the name of the state
    // they are in.
    std::string planText(int who = 0) const;
    std::string stateName(int who = 0) const;
    // What they are said to be doing, on screen: the state's display name from the data (brain.lua `label`).
    std::string stateLabel(int who = 0) const;
    // The name of the marker they stand at (within kWalkArrivedWithin of their own spot at it); empty: none, or they
    // are in a car.
    std::string standingAt(int who = 0) const;
    // The marker they want to be at, as its place in markers() (-1: none).
    int wantedMarker(int who = 0) const;
    // What the marker's place is, in words ("Mele Coffee, a cafe on Dogwood St"); empty for a marker of no place.
    std::string markerTitle(int marker) const;
    // Where `who` stands when they are at marker `marker`: their own spot (kStandApart).
    Vec2 standSpot(int who, int marker) const;
    // Why their last plan was chosen ("walk 9.3 min, car 7.2 min (...): car"), or why there was none ("no way there
    // (...)"). Empty: they have not planned yet.
    std::string planReason(int who = 0) const;
    // The states a resident entered -- their last 32 at least (ADR-0748) -- as "indoors@0 walking@1500 ..." (milliseconds).
    std::string traceText(int who = 0) const;
    const std::vector<brain::Transition>& trace(int who = 0) const;
    const brain::Machine* machine() const;
    const CityBrainCounts& counts() const;
    const CityBrainCost& cost() const;
    // THE CARS THE BRAIN CHANGED off the road since the list was last taken (ADR-0569): placed, a driver in or out, away
    // or back, its kept phase set. CityPoses takes them each step (a standing car is looked at only when named). False:
    // the list ran over and was dropped, so every car is to be looked at.
    bool takeTouchedCars(std::vector<engine::Entity>& out);
    // How many people are far now (ADR-0493).
    int farCount() const;
    // Whether resident `who` is far now (the clock runs their day; ADR-0493).
    bool residentFar(int who) const;
    // WHY THE PEOPLE STANDING OUTSIDE STAND THERE (ADR-0539): the brain's people in `standing`, by the place their day
    // went to (its kind, or "no place" for a walk point) and their day's state, near and far apart
    std::map<std::string, std::pair<int, int>> standingWhy() const;
    // Who is inside each place now, by place (ADR-0508): the brain's own answer, one scan of its people.
    void insidePlaces(std::unordered_map<PlaceId, PlaceInside>& out) const;
    // Who is far, and why each near person is near (`brain? attention`).
    std::string attentionText() const;
    // THE FLUID DAYS MEASURES (step 7), one line: people moving, waiting to set out or plan, and staying, near and far;
    // trips set out and arrived; near legs against their plan's time; changes of way or place on the way; the brain's
    // ms a tick. Logged with the stats (RT_DUMP_STATS) and printed by the measuring test.
    std::string measuresText() const;
    // EVERYONE'S METERS (needs?, ADR-0679): each meter's mean and how many are low, each trait's mean and range
    std::string needsText() const;
    brain::BrainTime now() const;
    std::vector<BrainPlanLeg> planLegs(int who = 0) const;

    // `goto <who> <marker>`: the resident wants to be there from now. It stops their day table (setDay starts it again).
    bool goTo(int who, const std::string& marker, std::string* why);
    bool goTo(const std::string& marker, std::string* why) { return goTo(0, marker, why); }
    // `brain trait <who> <name> on|off`: give or take a travel.lua trait (a board). It is used from their next plan,
    // and a person standing with no way there plans again at once.
    bool setTrait(int who, const std::string& name, bool on, std::string* why);
    bool setTrait(const std::string& name, bool on, std::string* why) { return setTrait(0, name, on, why); }
    // The day tables: everybody's, or one person's.
    void setDay(bool on);
    void setDay(int who, bool on);
    bool dayOn(int who = 0) const;

    // The kerb space the car `who` would plan with stands in (not valid: it is on the road, left at a point, or an
    // outsider has it), and its name.
    engine::KerbSpace carSpace(int who = 0) const;
    std::string carSpaceName(int who = 0) const;
    // Whose outing the car `who` would plan with is on (people.lua brain.outing): the resident who left it away from
    // their home and has not brought it back (-1: nobody's; it is home)
    int carOuting(int who = 0) const;
    // How many of the households' cars are on an outing now (left away from home by someone not yet back with them)
    int carsOnOutings() const;
    std::size_t carsOnClock() const;   // away with a far driver and drawn along their route this tick (ADR-0738)
    std::size_t carsInDriveways() const;   // standing in a driveway, or turning in or backing out of one (ADR-0731)
    // GARAGE DOORS (ADR-0731): a driveway in a garage wants its door up while its car is getting ready to back out, is
    // turning in or backing out, or is on the road within reach of it (coming home, or just gone); whoever moves the
    // doors says when one is up. A car goes through the doorway only with its door up.
    std::size_t drivewayCount() const;
    bool garageDoorAt(int driveway, Vec2& at) const;   // false: an open stall, no garage
    bool garageDoorWanted(int driveway) const;
    void setGarageDoorUp(int driveway, bool up);
    bool garageDoorIsUp(int driveway) const;
    // driveways?: each driveway, its garage and door, and the car that stands in it (what it is doing, who holds it)
    std::string drivewaysLine() const;
    // The space held for a resident (not valid: none). Held only from when the car nears it (fluid days step 4).
    engine::KerbSpace heldSpace(int who = 0) const;
    // The space a resident's plan drives to: the end of its first car leg from the one under way (not valid: none). An
    // estimate until the car nears it, then the space chosen there.
    engine::KerbSpace drivingTo(int who = 0) const;
    // ARE THE HOLDS SOUND (ADR-0443)? No two people hold one space; nobody holds a space another car stands in; a
    // person with no vehicle leg left in their plan holds none. False, with the fault in `why`.
    bool holdsSound(std::string* why) const;
    // IS WHERE THE CARS STAND ONE TRUTH (ADR-0746)? Every space's car stands in that space, off the road and not away;
    // every car off the road and not away whose standing place is a space is that space's car; no drive still to come
    // ends in another household's driveway (ADR-0748). False, with the fault.
    bool carsSound(std::string* why) const;
    // TEST SUPPORT: another car is put in `space` (as far as the table of spaces knows; nothing is drawn).
    void occupyForTest(const engine::KerbSpace& space);
    // TEST SUPPORT (ADR-0752): household car `car`, standing and nobody's, is set turning into the road model's
    // driveway `driveway` (a car park's stall, free) from that stall's mouth, as a car the driving just handed over.
    bool turnInForTest(int car, int driveway);

    // SOMEBODY THE BRAIN DOES NOT OWN AND A HOUSEHOLD'S CAR (ADR-0443, ADR-0444).
    // The household car nobody is in nearest `p`, within `radius` (-1: none): what a director means by "that one".
    int nearestFreeCar(Vec2 p, Real radius) const;
    // The sim agent `agent` (on foot; one of the brain's own people only while a director has them) gets into `car`,
    // which nobody is in: an outsider has it from now (the possession channel's `board`). False: they cannot.
    bool board(int agent, int car);
    // ...and gets out again, on the kerb side, leaving it where it stands, free (`alight`). False: they are in no
    // household's car an outsider has.
    bool alight(int agent);
    // THE PLAYER TAKES THE CAR, with whoever is at its wheel put out on the kerb side and told `vehicle_gone`: it is
    // the player's as a car of their own from now, not drawn here (CityCarLink::away). The brain's half of the one way a
    // car is taken, CitySim::playerTakesCar (the key, CityVehicleSystem::promote, ADR-0445; the near tier; ADR-0455),
    // called before the same entity gains its Vehicle. False: no such car, or an outsider has it already.
    bool takenByPlayer(int car);
    // The player's household car is handed back: the car stands at `pos`, pointing along `heading`, free. The brain's
    // half of CitySim::playerLeftCar (#293). False: `car` is no household car an outsider has, or it is still a
    // physical Vehicle (the near tier retires it first).
    bool carLeftAt(int car, Vec2 pos, Vec2 heading);
    // A director takes the sim agent `agent` over, or lets them go. False: the brain does not own that agent.
    bool directorHolds(int agent, bool on);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    friend struct Impl;
};

}  // namespace citysim

#endif
