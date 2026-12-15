#ifndef RAYTRACER_APPS_DRIVING_DRIVING_H
#define RAYTRACER_APPS_DRIVING_DRIVING_H

// THE DRIVING MODEL'S FRONT DOOR (driving-model-design.md 3 and 3.1, issue #234): the one class a host (the city sim,
// the lab, a test) talks to. It is given the road (a lane graph it reads and never owns), steps the traffic one tick at
// a time, takes trips in ("this person drives this car to that place"), lets the host steer a trip (a new destination,
// a hold, an early end) and hands events back after each tick.
//
// Cars are placed on the road and removed (traffic_state.h holds a car's record and the per-path lists); a trip is
// recorded for a placed car, can be asked about, steered and ended. Once the host has handed over the rules (useRules),
// each tick runs the three steps of design 7.1 over the driven cars (issue #253):
//   1. PLAN: first, when the host registered the junction step (give_way.h registerJunctionFacts), every driven car
//      notes what its own state says about the lines ahead (came to rest, committed, arrived) and ANNOUNCES itself on
//      the board for the crossing points of the junctions within its look-ahead time (announce.h), from the state at
//      the start of the tick; the board is then sorted. Then each driver whose turn it is notices its facts along its
//      way ahead, decides by the rules, and HOLDS the answers (a place to stop by, as an odometer reading; a top speed;
//      the way ahead). Before noticing, it brings its plans for the junctions on its way ahead up to date
//      (junction_plan.h) and judges, from this tick's board, whether it must give way at them (give_way.h). A driver
//      whose `arrived` fact is yes ends its trip instead: a Parked event, and the car stays where it is, placed and
//      undriven. Every decision reads the cars as they stood at the start of the tick and this tick's board; the
//      answers are applied only once all are made, so the order cars are visited in changes nothing.
//   2. SETTLE CLAIMS: with the room step (room.h registerRoomFacts), the room beyond each junction that drivers asked
//      for this tick is granted or refused, one car at a time in one fixed order (room.h RoomLedger), and grants held
//      are kept or let go. Lane changes will bring claims of their own (task E1).
//   3. MOVE: every driven car works out its speed from its held answers and a fresh look at the car ahead (act.h),
//      moves along its held way, carrying over onto the next paths as many times as it must, and records what held it
//      back. Every car reads the state as it was at the start of the step and writes a second copy; the copies then
//      swap and every path's list is rebuilt.
// Without the rules the tick only advances its clock.
//
// The boundary (design 3): this library links engine_core only and includes nothing from the city sim, the renderer,
// the entity world, the physics wrapper or Lua. The arrow goes one way: citysim may include this, never the reverse.
// tests/test_driving.cpp checks the includes of every file in src/apps/driving.
//
// Same result every run: nothing here iterates an unordered container, events come out sorted by car, and
// stateHash() folds everything held in a fixed order.
//
// Units: metres, seconds.

#include "engine/procgen/city/roads/lane_graph.h"
#include "apps/driving/announce.h"        // the board: who will be on which crossing point, and when
#include "apps/driving/conflict.h"        // who goes first where two cars' paths meet: the questions
#include "apps/driving/contact.h"         // body against body: contacts and crashes (sitting 7)
#include "apps/driving/decide.h"
#include "apps/driving/give_way.h"        // judging the gaps a driver gives way by
#include "apps/driving/junction_plan.h"   // each driver's plan for the junctions ahead
#include "apps/driving/notice.h"
#include "apps/driving/right_of_way.h"    // who gives way to whom, worked out at load
#include "apps/driving/room.h"            // room beyond a junction, granted one car at a time
#include "apps/driving/things.h"          // what is in a driver's way, whatever it is (ADR-0451)
#include "apps/driving/lane_change.h"     // lane changes (sitting 5)
#include "apps/driving/signal_programme.h"   // the traffic lights' clock: a pure function of the time
#include "apps/driving/road_rules.h"
#include "apps/driving/route.h"
#include "apps/driving/rule_set.h"
#include "apps/driving/trace.h"           // each driven car's recent decisions, and the driver card
#include "apps/driving/traffic_state.h"   // CarId, PathPoint, Car, Hold, the per-path lists
#include "apps/driving/vehicle_class.h"
#include "apps/driving/wait_graph.h"      // who is waiting for whom
#include "slot_map.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace driving {

using engine::Real;

class Measurements;   // measure.h: the measurements table, which watches the tick

// (PersonId, who is at the wheel, is in rule_set.h, beside personalValue which reads a person's habits from it. A
// Hold and its HoldName are in traffic_state.h, so the facts can see them.)

// ONE TRIP: this person is driving this car to that place (design 3.1), and the way there (route.h). The mode and
// remembered facts join it in later tasks.
struct Trip {
    CarId car;
    PersonId person = 0;
    PathPoint destination;
    std::vector<Hold> holds;     // sorted by name
    uint64_t beganAtTick = 0;    // the tick count when the host began it
    // What it was planned as when begun: its route's length and free-flow time (for the delay a trip met, measured;
    // routed again later, these stay what it set out to do).
    Real plannedMetres = 0, plannedSeconds = 0;
    Route route;                 // from where the car was when it was last routed, to the destination
    // How far along the route the car has got: the first leg its front can be on (route.h's `fromLeg`). Moved on at
    // each decision; back to 0 whenever the trip is routed again.
    uint32_t legReached = 0;
    // ANOTHER WAY (issue #284; ADR-0708): the tick its driver last asked for another way, refused room at a junction
    // where the wait can never end (0: never), and the turn it asked to avoid -- asked once a turn, not every decision.
    uint64_t askedAnotherWayTick = 0;
    engine::PathId anotherWayFor;
    // LOOKED THIS STOP (ADR-0712): come to rest, its driver has weighed its way against the traffic it sees (once a stop)
    bool lookedThisStop = false;
    Real restSince = -1;     // ...when it came to rest (-1: moving)
    Real weighedCost = 0;    // ...what its way cost when it last weighed it: it weighs again once that has grown
    std::vector<engine::PathId> gaveUp;   // ...the turns it gave up on this stop, sorted: not taken again until it moves
    // A MISSED TURN (sitting 5): the lane it last passed its last chance to change lanes in, with no gap; routed again
    // from there, the other lanes of that stretch closed to the route (asked once from a lane, not again).
    engine::PathId missedOn;
    // ...asked once a lane UNDER ONE ROUTE: every new route counts up `routeSerial`, and the ask is spent only while the
    // route is the one it chose (`missedRoute`). Another way taken since -- round a ring, round a full junction, past a
    // jam -- may want a move across again, and the driver may ask again (ci_town's car 65 stood at its lane's end for
    // good, its rescue spent on an older route: ADR-0712)
    uint32_t routeSerial = 0;
    uint32_t missedRoute = 0;
    // ...and nothing led on from that lane: the driver waits in it for a gap (LaneChangeView::mustWait) until it moves
    // across or is routed again.
    bool waitToChange = false;
    // DRIVING ON (dynamic driving, step 1; ADR-0700): it missed its turn and no way on keeps its lane, so it follows
    // its lane through the junction to this lane -- the one past it with the best way on -- and is routed again once
    // its front is on it. A route is a guide: a driver in the wrong lane carries on and finds another way, it never stands.
    engine::PathId driveOnTo;
    // PULLING IN AT THE END (sitting 5): the trip ends in a kerb space beside its destination's lane, its middle this
    // far from the lane's line (+ toward the kerb; 0: it ends in the lane). The car moves across on the lane change's
    // curve, laid so that its front reaches the space's line a body length before the destination and its rear is on it
    // by then too: it stands straight in the space. Begun once (pullInBegun); a trip that began too near its end for the
    // curve to fit ends in the lane instead (pullInMissed, counted: KerbMoveCounts::stoppedInLane).
    Real pullInOffset = 0;
    // ITS OWN LANE AT THE END: the trip ends in the destination's own lane, not level with it in any lane of its stretch
    // (RouteClass::anyLaneAtEnd off; the arrived fact asks the lane too). Set by the host (a bus at its stop), and always
    // for a trip that pulls into a kerb space.
    bool exactLane = false;
    bool pullInBegun = false;
    bool pullInMissed = false;
    // THE WAY AHEAD as of the driver's last decision (route.h wayAhead): the paths the car moves along until it decides
    // again, its path at that moment first. The move step never takes the car past the end of the last of them.
    WayAhead way;
    uint32_t wayAt = 0;          // which of `way.paths` the car's front is on now
    // The way stops short of where the driver looked: its last path leads nowhere on the route (a lane that ends, or
    // the destination's). Then its end is a place to come to rest at; otherwise it is only where the driver stopped
    // looking, a limit it never comes near.
    bool wayEnds = false;
    // THE JUNCTIONS AHEAD, as the driver plans for them (junction_plan.h): made when a junction's connector comes onto
    // the way ahead, kept until the car is through, dropped at once when the trip is routed again. They hold what the
    // car remembers of each line and what its driver decided there (issue #262), which what it does reads, so stateHash
    // folds them; planHash folds them too, with the plan counts.
    JunctionPlans junctions;
    // WHAT THE DRIVER DECIDED RECENTLY (trace.h), and the reasons behind what it holds now. Written only while
    // DrivingSettings::trace is on; never read by the tick, and left out of stateHash (traceHash folds it).
    CarTrace trace;
};

// HOW THE TICK RUNS, set by the host (or a test). These numbers move to the rule set's `detail` table (design 7.2) in
// a later task; until then they live here, each a named default.
struct DrivingSettings {
    // HOW OFTEN A DRIVER DECIDES, IN SECONDS (ADR-0439): the time between one driver's decisions. The default is the
    // design's "near" rate, 10 decisions a second (design 7.2). Stated in seconds so that a level ticking 30 times a
    // second and one ticking 60 times decide equally often; it was a count of ticks (6, "at 60 a second") before.
    static constexpr Real kDefaultDecideInterval = 0.1;
    Real decideInterval = kDefaultDecideInterval;
    // THE DECIDE INTERVAL AS A WHOLE NUMBER OF TICKS of `step` seconds each: the nearest whole number (a half goes
    // up), and never fewer than one, since a driver cannot decide more often than the tick runs. The tick works in
    // these: car `id` decides on the ticks where tick count mod N equals id mod N, so the drivers are spread evenly
    // over the ticks (and every driver decides on its first tick of a trip, whatever its turn). It is worked out from
    // the length of the tick under way, every tick. No step yet, or an interval of zero or less: 1.
    uint32_t decideEveryTicks(Real step) const {
        if (!(step > 0) || !(decideInterval > 0)) return 1;
        const long ticks = std::lround(decideInterval / step);
        return ticks < 1 ? 1u : static_cast<uint32_t>(ticks);
    }
    // THE TIME BETWEEN A DRIVER'S DECISIONS AS THE TICK REALLY RUNS IT: that whole number of ticks, in seconds. Equal
    // to `decideInterval` wherever the interval is a whole number of ticks (0.1 s at 60, 30, 20 or 10 ticks a second).
    // THE DRIVER'S REACTION TIME is this (design 7.2: "the could-I-stop-in-time speed limit takes the decide interval as
    // the driver's reaction time"): what a driver is told now it acts on at its next decision. It is not stated a
    // second time, so the two cannot disagree.
    Real decideIntervalAt(Real step) const { return static_cast<Real>(decideEveryTicks(step)) * step; }
    // Keep each driven car's trace (trace.h). It only records: switching it off changes nothing a car does, and the
    // state hash is the same either way.
    bool trace = true;
    // Routes may change lanes (RouteClass::laneChanges). The tick cannot change lanes yet (task E1), so a car given a
    // route that needs one stops at the end of its lane for good; a host whose cars must finish their trips turns this
    // off until lane changes exist. Takes effect for routes found from then on.
    bool laneChanges = true;
};

// WHEN A FIXED CAP CUT SOMETHING SHORT, counted so it is never silent (both are covered by the state hash). Each
// count is per car per time it happened: a tick for a tail, a decision for a look-ahead.
struct CapCounts {
    // A moving car's body lay on more paths behind its front than kMaxTrail: the oldest were dropped from its trail,
    // and its listing on the oldest path kept reaches back past that path's start by the rest of its body, so
    // followers keep at least the true gap (traffic_state.h). The count, and the last car it happened to.
    uint64_t tailsOffTrail = 0;
    CarId lastTailOffTrail;
    // A driver's way ahead stopped at kMaxFollowedPaths paths, short of how far it looks, so it searched no further
    // for the car ahead or anything else. The end of that way is still a wall the car never passes.
    uint64_t lookAheadsCut = 0;
    CarId lastLookAheadCut;
    // A driver had more junctions in view than kMaxJunctionPlans: the farthest wait to be planned for until a nearer one
    // is cleared. Counted per decision. (Like the plans themselves, these two are not in stateHash; planHash folds them.)
    uint64_t junctionPlansCut = 0;
    CarId lastJunctionPlanCut;
    // A new plan's connector had more places to wait than kMaxWaitingPoints: the plan keeps the first ones, so its car
    // commits later than it might. Counted per plan made.
    uint64_t waitingPointsCut = 0;
    CarId lastWaitingPointCut;
};

// HOW THE DRIVERS' JUNCTION PLANS WENT since this object was made (junction_plan.h).
struct JunctionPlanCounts {
    uint64_t made = 0;
    uint64_t cleared = 0;        // dropped: the car was through
    uint64_t wayChanged = 0;     // dropped: its way no longer went through the connector
    uint64_t routeChanged = 0;   // dropped: the trip was routed again
    uint32_t mostCrossings = 0;  // the most crossing points along one plan's connector
    engine::PathId mostCrossingsConnector;
    uint32_t mostAtOnce = 0;     // the most junctions one driver had planned for at once
    // WHAT DRIVERS DECIDED at junctions (issue #262), counted per change of decision on a plan.
    uint64_t decidedGo = 0;          // decided to go (from undecided, or after giving way)
    uint64_t decidedGiveWay = 0;     // decided to give way
    uint64_t wentAfterGivingWay = 0; // ... of the go decisions, after giving way on the same approach (a gap taken)
    uint64_t changedMindTwice = 0;   // plans whose driver switched between go and give way more than once
    // ... not counting waits INSIDE the junction (issue #263): a driver past its line, or too fast to stop at it, that
    // stopped inside for a car the resolver put first. Counted here, each stop once.
    uint64_t waitedInside = 0;
    // ... nor switches made while held at the line for room beyond (issue #264): it cannot go whatever it judges, and
    // announces that it is not going.
    uint64_t switchedWhileHeldForRoom = 0;
    // Decisions to stop at a crossing point on a LANE, giving way to a car the resolver put first there (issue #284).
    uint64_t gaveWayOnALane = 0;
    // ANOTHER WAY (issue #284): drivers refused room at a junction for longer than room_refused_another_way that asked
    // the router for a way avoiding that turn, and of them, those given one (the rest keep their way and wait on).
    uint64_t askedAnotherWay = 0;
    uint64_t tookAnotherWay = 0;
    // The gaps taken after giving way: the smallest and largest gap had, and the smallest gap needed (seconds).
    Real smallestGapTaken = 0, largestGapTaken = 0, smallestGapNeeded = 0;
};

// THE HOST'S HANDLE TO A TRIP. Trips are begun and ended, and their slots reused, so the handle carries a generation:
// a handle to an ended trip is refused, never mistaken for whichever trip took its slot.
struct TripTag {};
using TripId = engine::Handle<TripTag>;

// WHAT THE LIBRARY TELLS THE HOST (design 3.1's table), the fixed vocabulary of the events list.
enum class EventKind : uint8_t {
    Parked,        // the car is parked at its destination: the person gets out
    NoRoute,       // there is no way from where the car is to the destination
    CannotPark,    // the car reached its destination and found nowhere to leave it
    MissedTurn,    // the car missed a turn and was routed again (for the driver card; the host need not act)
    Crashed,       // the car hit something: its trip is over, and it stands where it is as a wreck
    EndedEarly,    // the host ended the trip before it arrived (endTrip)
    WreckCleared,  // a wreck's time is up: the driving has taken it off the road (the host puts the car back somewhere)
};
constexpr uint8_t kEventKindCount = 7;

struct Event {
    EventKind kind = EventKind::Parked;
    CarId car;
    TripId trip;
    PersonId person = 0;
    uint64_t tick = 0;   // the tick count when it happened
};

// The order events come out in: by car, then kind, then trip, then tick -- whole, so the list never depends on the
// order things were stored or done in.
bool eventBefore(const Event& a, const Event& b);

// WHAT A DRIVER WANTS (design section 7, ADR-0447), worked out each tick by the same formulas whoever carries it out: a
// lane car moves by it at once; a car carried by physics (Driving::carry) hands it to the host's controller.
struct CarIntent {
    Real speed = 0;           // the speed it wants at the end of the tick, m/s
    Real acceleration = 0;    // ... and the acceleration that gets it there, m/s2
    // WHERE IT MEANS TO BE AT REST, when it does: its front `restIn` metres on, at a stop it holds, behind a car
    // standing ahead (less the standstill gap), or at the end of a way that ends there.
    bool hasRest = false;
    Real restIn = 0;
    Binding binding;          // what held it back
};
// How far from the centre line of its way a carried car's front may be and still be on it (m): a lane's width.
constexpr Real kCarriedReach = 4.0;

class Driving {
public:
    // Given the road it drives on: the road model (ADR-0436), which must outlive this object (it is read, never
    // owned). Its lane level is where the cars can be; what the road is there -- each junction's control, each path's
    // posted limit and road class, each connector's turn, each stated merge -- is asked of the model. Null is an empty
    // world: it ticks, and every trip is refused, since there is nowhere to go. (The vehicle classes come in through
    // setVehicleClasses, the rules through useRules.)
    explicit Driving(const engine::RoadModel* model = nullptr);

    const engine::RoadModel* model() const { return model_; }
    // The model's lane level (null with no model).
    const engine::LaneGraph* roads() const { return roads_; }

    // THE RULES, already loaded and checked by the host (the Lua readers in scripting/, then buildRoadRules with a
    // registry that has the built-in facts and the move step's needs: registerBuiltInFacts, registerMoveNeeds). Copied
    // in; this library loads nothing. Refused (false, the reason in `why`) when the registry has no `arrived` fact or
    // the rule set lacks a number or setting the move step reads (buildRoadRules names those first). Until rules are
    // given, a tick moves nothing. Taking them, it works out who gives way to whom at every junction (rightOfWay()), and
    // every driver plans its junctions afresh at its next decision.
    bool useRules(RuleSet ruleSet, FactRegistry facts, AnswerVocabulary vocabulary, CompiledRules rules,
                  RoadRules roadRules, std::string* why = nullptr);
    bool hasRules() const { return hasRules_; }
    const RuleSet& ruleSet() const { return ruleSet_; }
    const FactRegistry& facts() const { return facts_; }
    const CompiledRules& rules() const { return rules_; }

    // How often a fixed cap cut something short since this object was made (CapCounts).
    const CapCounts& capCounts() const { return capCounts_; }

    // ---- Junctions (issue #260) ----
    // WHO GIVES WAY TO WHOM at every junction, worked out by useRules from the road, the rule set and the binding.
    const RightOfWay& rightOfWay() const { return rightOfWay_; }
    // One junction's table as text (right_of_way.h describeJunctionRules).
    std::string describeJunction(engine::JunctionId junction) const;
    // The car's plans for the junctions ahead, or null when it is on no trip.
    const JunctionPlans* junctionPlans(CarId car) const;
    const JunctionPlanCounts& junctionPlanCounts() const { return planCounts_; }
    // THE TRAFFIC LIGHTS (issue #261): whether they run a programme (the host registered the light clock,
    // signal_programme.h), its numbers, and what a connector's lamp shows now -- the same pure function of the clock the
    // drivers read, for anything that draws or reports the lights (Dark where none runs).
    bool lightsRun() const { return lightsRun_; }
    const LightTiming& lightTiming() const { return lightTiming_; }
    // THE SAFETY CHECK ON THE PROGRAMMES, made by useRules once they are timed (signal_programme.h
    // checkSignalProgrammes; issue #284): each stage where two movements whose paths meet would let traffic in together
    // without the rule set allowing it, in plain words. Empty when sound, or when no light runs. Also among the right-of-way
    // table's notes (describeRightOfWay prints them), so a host that reports the table reports these.
    const std::vector<std::string>& signalProblems() const { return signalProblems_; }
    Lamp lamp(engine::PathId connector) const {
        return lightsRun_ && roads_ ? lampAt(*roads_, rightOfWay_, connector, clockSeconds_) : Lamp::Dark;
    }
    // THE JUNCTION STEP (issue #262): on when the rules came with a registry that has it (registerJunctionFacts). This
    // tick's board of announcements (announce.h), as it was when the drivers decided.
    bool junctionStep() const { return junctionsOn_; }
    const JunctionNumbers& junctionNumbers() const { return junctionNumbers_; }
    const AnnouncementBoard& board() const { return board_; }
    // WHO GOES FIRST (issue #263): this tick's conflicts, settled by the one conflict resolver (conflict.h) from the
    // board, and its counts summed over every tick so far.
    const ConflictResolver& resolver() const { return resolver_; }
    const ConflictCounts& conflictCounts() const { return conflictTotals_; }
    // ROOM BEYOND (issue #264): on when the rules came with a registry that has the room step (room.h registerRoomFacts,
    // after the junction step); its numbers; how the room went (asks, grants, refusals); the grants outstanding after the
    // last tick; and the road-data report: stretches some vehicle classes cannot stop in, and where they can never pass
    // (worked out when asked, from the road, the rules and the vehicle classes).
    bool roomStep() const { return roomOn_; }
    const RoomNumbers& roomNumbers() const { return roomNumbers_; }
    const RoomCounts& roomCounts() const { return room_.counts(); }
    const std::vector<RoomGrant>& roomGrants() const { return room_.grants(); }
    RoomRoadReport roomRoadReport() const;
    // ONE NUMBER OVER EVERY DRIVER'S JUNCTION PLANS (in car order) and the plan counts and caps, kept apart from
    // stateHash, which leaves them out while nothing a car does reads them.
    uint64_t planHash() const;

    // HOW THE TICK RUNS (how often drivers decide). Takes effect from the next tick.
    void setSettings(const DrivingSettings& settings) {
        settings_ = settings;
        refreshClassParts();
    }
    // The parts class `vehicleClass` can go round, by its own moves (made up front: null for a class it does not have)
    const engine::ReachableParts* classParts(uint32_t vehicleClass) const {
        return vehicleClass < classParts_.size() && classParts_[vehicleClass].made ? &classParts_[vehicleClass].parts : nullptr;
    }
    const DrivingSettings& settings() const { return settings_; }

    // THE KINDS OF VEHICLE on the road (vehicle_class.h, #248), copied in by the host from its vehicle data. A car is
    // placed as one of them, and its length says how far back its body reaches. Setting them rebuilds the per-path
    // lists (a car whose class index is no longer in the table drops out of them).
    void setVehicleClasses(VehicleClasses classes);
    const VehicleClasses& vehicleClasses() const { return vehicleClasses_; }

    // PLACE A CAR on the road (moving or parked; nobody drives it until a trip begins): `car` of class `vehicleClass`
    // (an index into vehicleClasses()), its front bumper at `front`, and `trail` the earlier paths its body reaches
    // back over, nearest first (each leading into the one before it; paths the body does not reach are dropped).
    // Refused (false, and the reason in `why` when given) when the car is already placed, the class or the path is
    // unknown, the distance is off the path, a trail path is unknown or does not lead on, the trail is longer than
    // kMaxTrail, or the body does not fit on the path and the trail.
    bool placeCar(CarId car, uint32_t vehicleClass, const PathPoint& front,
                  const std::vector<engine::PathId>& trail = {}, std::string* why = nullptr);
    // PLACE A CAR STANDING IN A KERB SPACE beside its lane, ready to pull out (sitting 5): as placeCar, its front level
    // with `front` and its middle `offset` metres from the lane's line (+ toward the kerb). Its move out onto the line
    // is laid at once, on the lane change's curve at the tightest its turning circle allows, and is driven as the car
    // moves off (laid by distance: it never steps sideways at rest). Listed in the lane from now: the host places it when
    // the lane has room for it to come out into.
    bool placeCarInSpace(CarId car, uint32_t vehicleClass, const PathPoint& front, Real offset,
                         std::string* why = nullptr);
    // HOW FAR `point` IS TO THE SIDE OF THE LANE'S LINE at `at` (m), as a car's offset reads (Car::offset: + toward the
    // kerb side of the way the lane runs): for a host to say where a kerb space lies beside its lane.
    Real offsetBeside(const PathPoint& at, engine::Vec2 point) const;
    // AT THE KERB: the car is pulling out of a kerb space, stands beside its lane, or its trip ends by pulling into a
    // space no more than `within` metres on along its way. A host carrying cars itself (the near tier's physics) leaves
    // these to the driving: the move across is the driving's curve, which a car following its lane's line cannot drive.
    bool atTheKerb(CarId car, Real within) const;
    // REMOVE A CAR from the road. Refused (false, with the reason) when it is not placed or is on a trip (end the trip
    // first).
    bool removeCar(CarId car, std::string* why = nullptr);
    // The car's record, or null when it is not placed.
    const Car* car(CarId id) const;
    std::size_t carCount() const { return cars_.size(); }
    // Every car's record, in car-id order, and every path's cars (rebuilt whenever a car is placed or removed), for
    // the questions in traffic_state.h.
    const std::vector<Car>& cars() const { return cars_; }
    const PathLists& pathLists() const { return pathLists_; }

    // ONE STEP of `dt` seconds: plan, settle claims, move (design 7.1), then the clock moves on.
    void tick(Real dt);
    uint64_t tickCount() const { return tickCount_; }
    double clockSeconds() const { return clockSeconds_; }
    // WHAT EACH PART OF THE TICKS COST, wall-clock milliseconds summed since the start: the profile's split of a tick
    // (lists rebuilt, junctions announced, the things drivers see laid out, who is due, their decisions on the job pool,
    // the decisions carried out, claims settled, the move, crashes). Nothing the tick does reads it; not in the hash.
    struct TickParts {
        double lists = 0, announce = 0, things = 0, due = 0, decide = 0, apply = 0, settle = 0, move = 0, crash = 0;
        double thingsIndex = 0, thingsLists = 0;   // ...of `things`: the grid's cells, and the lists (ThingGrid::build)
        uint64_t ticks = 0, decided = 0;   // ticks timed; drivers who decided over them
        uint64_t thingsSeen = 0;           // things on the road over them (the host's, and cars nobody drives)
    };
    const TickParts& tickParts() const { return tickParts_; }

    // ---- A CAR CARRIED OUT BY PHYSICS (design section 7; ADR-0447) ----
    // Its driver perceives and decides as every driver does, and what it decides is kept as its INTENT (intent()); but
    // the move step does not move it. The host's physics does, and the host writes where the car really is into its
    // record each tick, before the tick (carriedAt): physics is the truth for it, and every other driver sees it there.
    // `lag`: the seconds the host's controller answers later than a lane car would, added to the reaction its hard
    // limit counts (stepSpeed), so a carried car keeps room enough to stop behind a braking car. Not carried any more,
    // the car moves on from the record as a lane car. Refused (false) when the car is not placed.
    bool carry(CarId car, bool carried, Real lag = 0);
    bool carried(CarId car) const { return carried_.count(car) > 0; }
    // WHERE A CARRIED CAR REALLY IS: `front`, its front bumper's plan point, is projected onto the centre line of its
    // path and of the paths after it on its way (the nearest within kCarriedReach), and written into its record: the
    // path, how far along it, how far off its centre (`offset`, + toward the kerb side), `speed` (m/s along it); its
    // odometer is moved on by the distance along, the way passed by is left behind, and its body laid back from there.
    // False, and nothing written, when it is not carried, not on a trip, or no centre line of its way lies within
    // kCarriedReach of `front` (it is off the road). The lists other drivers read are rebuilt before the next tick.
    bool carriedAt(CarId car, const engine::Vec2& front, Real speed);
    // WHAT A DRIVEN CAR'S DRIVER WANTS, as of the last tick (null: not driven, or not decided yet).
    const CarIntent* intent(CarId car) const;
    // THE LINE A CAR FOLLOWS: the paths of its way from the one its front is on (empty: not on a trip).
    std::vector<engine::PathId> wayFromFront(CarId car) const;

    // ---- WHAT IS IN A DRIVER'S WAY (things.h; ADR-0451), when the registry has the thing step ----
    // THE THINGS ON THE ROAD this tick, as the world writes them (people on foot, the player, anything set down): a
    // lane car looks for them along its way. Replaced whole; written before the tick.
    void setThingsOnRoad(std::vector<RoadThing> things) { things_ = std::move(things); }
    const std::vector<RoadThing>& thingsOnRoad() const { return things_; }
    // ...and everything the drivers looked for this tick: those, and the undriven cars standing on lanes (plan)
    const std::vector<RoadThing>& seenThings() const { return seenThings_; }
    // WHAT A CARRIED CAR SEES IN ITS WAY this tick, as the host's physics found it (not found: nothing). Written before
    // the tick, read by the car's next decision; a carried car with nothing written sees nothing.
    void seeAhead(CarId car, const ThingAhead& seen) { seen_[car] = seen; }
    // What a car last saw in its way (its last decision), or null.
    const ThingAhead* thingAhead(CarId car) const;
    // THE SIDEWAYS OFFSET a car's driver means to drive at, going round something (+ toward the kerb side; 0: on its
    // line): a lane car is moved toward it (DrivingSettings), a carried car's host steers to it.
    Real passOffset(CarId car) const;
    // THE CARS WHOSE DRIVERS SOUNDED THE HORN in the last tick (each once for each thing they honk at), in car order.
    const std::vector<CarId>& hornsLastTick() const { return horns_; }
    struct ThingCounts {
        uint64_t seen = 0;         // decisions with something in the way
        // ...of them, giving way in a junction: standing for something on the junction's connectors or at its line
        // (people on a crosswalk a turning car crosses, ADR-0452)
        uint64_t atJunctions = 0;
        // TIMES A DRIVER BEGAN TO GIVE WAY AT A CROSSWALK to someone on it or about to step on it (ADR-0452), by the
        // crosswalk's control (engine::CrosswalkControl: lights, signs, none)
        std::array<uint64_t, engine::kCrosswalkControlCount> crosswalkGiveWays{};
        // DECISIONS STANDING FOR SOMEONE ONLY WAITING AT A CROSSWALK'S KERB: both hesitating, until the person sees the
        // car stand and goes (or grows bolder)
        uint64_t crosswalkStandOffs = 0;
        uint64_t horns = 0;        // horns sounded
        uint64_t swerves = 0;      // times a driver began to go round something
        uint64_t anotherWays = 0;  // ways found round something that stood (and asked: wanted)
        uint64_t anotherWaysWanted = 0;
    };
    const ThingCounts& thingCounts() const { return thingCounts_; }
    // LANE CHANGES (lane_change.h; sitting 5): moves begun and finished, and last chances missed (the car carried on in
    // its lane and was routed again from there).
    struct LaneChangeCounts {
        uint64_t wanted = 0;     // decisions whose route needed another lane
        uint64_t begun = 0;      // moves across begun
        uint64_t finished = 0;   // ...and done
        uint64_t missed = 0;     // last chances passed without a gap: routed again from the lane it was in
        uint64_t missedNoRoute = 0;   // ...of which no way on at all from its lane (a lane that ends: it waits for a gap)
        uint64_t crawled = 0;    // ...moved across from rest in what room was left, past where a moving move fits
        uint64_t droveOn = 0;    // missed turns with no route keeping its lane: it drove on in it to plan again later
        uint64_t squeezed = 0;   // ...through a turn closed to its class: the only way on from its lane (#419)
        uint64_t backedOff = 0;  // changes given up at the last moment: a car before it in the tick's order took the gap
        uint64_t letIn = 0;      // times a driver began to let an indicating car in ahead of it
        uint64_t droppedBack = 0;   // times a driver began to drop back behind the car closing its gap
        uint64_t passWanted = 0;    // decisions that found the lane beside better (ADR-0715: passing)
        uint64_t passed = 0;        // ...moves across begun for it
        uint64_t passNoRoute = 0;   // ...not begun: no route from the lane beside that keeps to it here
    };
    const LaneChangeCounts& laneChangeCounts() const { return laneChangeCounts_; }
    // PULLING OUT OF AND INTO KERB SPACES (sitting 5).
    struct KerbMoveCounts {
        uint64_t pulledOut = 0;       // cars placed in a space that drove out of it onto their lane's line
        uint64_t pulledIn = 0;        // trips that ended standing in their space
        uint64_t stoppedInLane = 0;   // trips meant to end in a space that began too near it to pull in: ended in the lane
    };
    const KerbMoveCounts& kerbMoveCounts() const { return kerbMoveCounts_; }
    // CONTACT AND CRASHES (two-drivers-meeting-design.md section 8, sitting 7), in the middle tier: every tick the bodies
    // of the cars on the road are tested against each other (contact.h). A new contact -- two bodies that were apart last
    // tick, one of them driven -- is counted, then a seeded roll (the pair and the tick) against the rule set's
    // crash_chance says whether it is a crash. A crash ends each driven car's trip (a Crashed event for its person) and
    // leaves it standing where it is as a WRECK: an undriven car in the road, which drivers behind see as a thing in
    // their way (things.h) and follow to a stop, go round, or find another way past. After the rule set's wreck_seconds
    // it is cleared: taken off the road, a WreckCleared event for the host. Off when the rule set lacks the numbers.
    struct CrashCounts {
        uint64_t contacts = 0;   // new contacts between two bodies (one of them driven)
        uint64_t crashes = 0;    // ...of which rolled a crash
        uint64_t wrecks = 0;     // cars left as wrecks
        uint64_t cleared = 0;    // wrecks cleared
    };
    const CrashCounts& crashCounts() const { return crashCounts_; }
    // RINGS OF WAITS (dynamic driving step 2, ADR-0705): looked for once a second; one that has stood kRingBreakSeconds is
    // broken -- of its cars waiting for room beyond a junction, the one that asked first is let in.
    struct RingCounts {
        uint64_t seen = 0;       // rings seen (each once, however long it stood)
        uint64_t broken = 0;     // ... broken
        uint64_t unbroken = 0;   // looks at a ring old enough to break with no car in it waiting for room (a bug to look at)
        uint64_t wentAround = 0; // cars in a ring, or queued into one, that took another way round it (ADR-0712)
        uint64_t waved = 0;      // rings of give-ways broken by waving one car through (ADR-0712)
    };
    const RingCounts& ringCounts() const { return ringCounts_; }
    // CHOOSING A WAY BY THE TRAFFIC (ADR-0712): drivers come to rest who weighed their way against the live traffic, and
    // those who took a quicker one
    struct WayChoiceCounts {
        uint64_t looked = 0;
        uint64_t switched = 0;
        // the last few who took a quicker way: which car, when (sim seconds), and the seconds it expects to save
        struct Switch {
            CarId car;
            Real at = 0, saved = 0;
            std::vector<engine::Vec2> before, after;   // the way it had and the way it took, from its front (plan positions)
        };
        std::vector<Switch> recent;   // newest last, at most 8
    };
    const WayChoiceCounts& wayChoiceCounts() const { return wayChoiceCounts_; }
    // The live traffic picture: seconds to drive each section now (0: nobody on it, free flow), refreshed once a second
    const SectionSeconds& liveSectionSeconds() const { return liveSeconds_; }
    // ...the slowest sections in it, in words: its time, the cars' running mean, and the car on it longest
    std::string slowestSections(std::size_t count) const;
    bool isWreck(CarId car) const { return wrecks_.count(car) != 0; }
    bool crashStep() const { return crashesOn_; }
    // TRIPS ARRIVED, and the time they took against their routes' free-flow time when begun (a measure that compares two
    // runs sending cars on different trips: arrivals alone do not).
    struct TripTimes {
        uint64_t arrived = 0;
        double seconds = 0;          // summed, begun to arrived
        double freeFlowSeconds = 0;  // summed, as planned when begun
        double metres = 0;           // summed, as planned when begun
    };
    const TripTimes& tripTimes() const { return tripTimes_; }
    // THE SIDE A CAR SIGNALS (its indicator, sitting 5): -1 its driver's left, +1 its right, 0 none. On while it
    // indicates into the lane beside (it wants it and has no gap yet) and while its front moves across.
    int signalSide(CarId car) const;
    bool laneChangeStep() const { return laneChangesOn_; }
    // Lane changes under way: the step is there AND routes plan them (DrivingSettings::laneChanges). Everything lane
    // changes alter -- the moves, the way's end, a line's speed, what the state hash folds -- waits on this, so a level
    // whose routes do not plan them drives exactly as before them.
    bool changingLanes() const { return laneChangesOn_ && settings_.laneChanges; }
    // THE CROSSWALK A DRIVER GAVE WAY AT in its last decision (the road model's id; kNoIndex: none), ADR-0452.
    uint32_t crosswalkGivingWayAt(CarId car) const {
        const std::map<CarId, uint32_t>::const_iterator it = crosswalkOf_.find(car);
        return it == crosswalkOf_.end() ? engine::kNoIndex : it->second;
    }
    bool thingStep() const { return thingsOn_; }
    Real thingStandOff() const { return thingStandOff_; }
    Real passClearance() const { return passClearance_; }

    // BEGIN A TRIP: `person` drives `car` to `destination`, by the route found from where the car's front is now.
    // Refused (a null handle) when the car has not been placed, is already on a trip, or the destination is not a
    // place on the road (an unknown path, or a distance off its ends). Refused too when the destination is on the road
    // but there is no route there for the car's class: then a NoRoute event is queued for the car (with a null trip).
    // `pullInOffset`: the trip ends in the kerb space that far beside the destination (Trip::pullInOffset; 0: in the lane).
    // `exactLane`: it ends in the destination's own lane (Trip::exactLane; a pull-in always does), not level with it in any
    // lane of its stretch.
    TripId beginTrip(CarId car, PersonId person, const PathPoint& destination, Real pullInOffset = 0, bool exactLane = false);
    // The trip, or null when the handle is null or stale (its trip has ended).
    const Trip* trip(TripId id) const;
    std::size_t tripCount() const { return trips_.size(); }
    // The trip's route (read-only), or null for a null or stale handle.
    const Route* route(TripId id) const;
    // What binding the vehicle classes to the road had to say (a class tag the road does not know), one line each.
    const std::vector<std::string>& routeNotes() const { return routeNotes_; }
    // THE CLASS AS ROUTES FOR IT ARE FOUND (route.h): bound to the road, lane changes as the settings say, and with the
    // room step the turns it could never (or too seldom) be granted room through closed to it (room.h
    // turnsClosedForRoom). A host that
    // finds places to send cars uses the same, so it never picks a place only a closed turn reaches.
    RouteClass routeClass(uint32_t vehicleClass) const;
    // ...for a trip: ending in any lane of its destination's stretch unless it must end in that lane (Trip::exactLane)
    RouteClass routeClass(uint32_t vehicleClass, bool exactLane) const;
    // LANE CHANGES (lane_change.h; sitting 5)
    Real followAcceleration(const Car& who, Real gap, Real speedAhead) const;
    bool sameSection(engine::PathId a, engine::PathId b) const;
    // How far short of its last chance (beyond its stopping distance, m) a car gives up looking for a gap and is
    // routed again from its lane: [~] about the room a car pulls up in, so it never stands in a through lane to wait.
    static constexpr Real kLastChanceMargin = 2.0;
    // A ROUTE FOR A CAR OF `vehicleClass` from `from` to `to` (routeClass: as its trips are routed), with no car on the
    // road: what a trip planner prices a drive by before the car sets off.
    Route routeBetween(uint32_t vehicleClass, const PathPoint& from, const PathPoint& to) const;
    // THE BUS LINES THE ROAD MODEL HOLDS, CHECKED FOR A CLASS (the buses plan, step 1): each stop has a kerb lane for its
    // bus to pull into and a walk for its people to wait on, and every leg -- each stop to the next, and the last round
    // to the first -- routes for a car of `vehicleClass`. Each fault in words, naming
    // the line and the stops (a leg needing a U-turn nothing states, or a turn too tight for the class, has no route).
    // Empty: every line can be driven.
    std::vector<std::string> busLineProblems(uint32_t vehicleClass) const;
    // THE CLASS'S VEHICLE TAGS on the road (route.h RouteClass::tags): which crossing points concern its cars
    // (CrossingPoint::concerns, ADR-0412). Every record concerns a class the road has not bound.
    engine::TagMask tagsOf(uint32_t vehicleClass) const {
        return vehicleClass < routeClasses_.size() ? routeClasses_[vehicleClass].tags : engine::kEveryVehicle;
    }

    // STEER A TRIP (design 3.1: the host steers trips, never cars). Each is refused (false) for a stale handle or a
    // place not on the road.
    // A new destination (a cab given a new fare, a bus's next stop), routed from where the car is now. When there is
    // no route there, the trip keeps its old destination and route, a NoRoute event is queued, and the answer is false.
    bool changeDestination(TripId id, const PathPoint& destination, Real pullInOffset = 0, bool exactLane = false);
    // ROUTE AGAIN from where the car is now to the same destination (after a missed turn). When there is no route, the
    // old one is kept, a NoRoute event is queued, and the answer is false.
    bool reroute(TripId id);
    // Place hold `name` at `at`; a hold of that name already on the trip moves there.
    bool placeHold(TripId id, HoldName name, const PathPoint& at);
    // Release hold `name`; false when the trip has no such hold.
    bool releaseHold(TripId id, HoldName name);
    // End the trip before it arrives. The handle goes stale, and an EndedEarly event is queued. The car stays placed
    // where it is, undriven and at rest (the host has taken it over).
    bool endTrip(TripId id);
    // AT THE END OF A ROAD THAT JUST ENDS (a lane with no path after it, such as the open edge of a map): the car is
    // on a trip, at rest, with its front no further than kArrivedWithin from the end of a path that leads nowhere.
    // Nothing in the model will ever move it on; what happens next is the host's choice. False for a car not placed.
    bool atRoadEnd(CarId car) const;

    // THE EVENTS since the last drain, sorted (eventBefore). The list is empty afterwards.
    std::vector<Event> drainEvents();

    // ONE NUMBER OVER EVERYTHING HELD (the clock, every car's record in car-id order, every trip, the queued events),
    // folded in a fixed order: the same start and the same calls give the same number at every tick.
    uint64_t stateHash() const;

    // ---- Seeing why (trace.h, wait_graph.h; issue #256). All read-only: none of it changes what a car does. ----
    // The car's trip, or a null handle when it is on none.
    TripId tripOf(CarId car) const;
    // The car's trace, or null when it is on no trip (the ring goes with the trip).
    const CarTrace* trace(CarId car) const;
    // ONE NUMBER OVER EVERY TRACE, in car order (kept apart from stateHash, which leaves the traces out).
    uint64_t traceHash() const;
    // THE DRIVER CARD of a car, as plain text (trace.h describeCar).
    std::string describeCar(CarId car) const { return driving::describeCar(*this, car); }
    // WHO IS WAITING FOR WHOM, from the cars as they stand now (wait_graph.h), and the same as plain text with the
    // rules named.
    WaitReport waitReport() const;
    // WHETHER THE REASON A WAITING CAR NAMES STILL APPLIES to it now (issue #284: before, a car at rest always named
    // something, so "waiting for no reason" could hardly be found): the car it is behind is on the road and on its way
    // ahead; the car it gives way to is announced on a crossing point ahead of it; the car whose tail bounds its room is
    // the one its refused claim names; the place it stops by is still held and not behind it; a plain stop at a line
    // whose lights run is not one whose lamp has shown green since before the driver's last decision; the end of its
    // way is the end. False (with what failed, when `why` is given) is waiting for no reason: waitReport lists the car so.
    bool waitReasonHolds(const Car& c, std::string* why = nullptr) const;
    // A WAIT THAT CAN NEVER END (issue #284): the car stands refused room beyond the nearest junction it waits at for a
    // reason that cannot change -- its body fits nowhere within room_through_junctions, everyone stops first at the next
    // junction, or the turns its claim passes through are a way on the lights never let it through (route.h
    // ClosedChains::never), or a turn closed to its class whole. The router avoids all of these, so a car found here was
    // put down or routed past them some other way (a host's placement, a stale route); the measurements report it.
    bool waitCanNeverEnd(const Car& c, std::string* why = nullptr) const;
    std::string describeWaiting(const WaitReport& report) const;
    // The regulations along each path bound to the rule set's devices (useRules), for code that reads facts the way a
    // driver does (measure.h).
    const RoadRules& roadRules() const { return roadRules_; }

    // ---- The measurements table (measure.h; issue #257). It only watches: nothing it holds is read by the tick, and
    // the state hash is the same with it attached or not. ----
    // Attach `m` (it must outlive the attachment; null detaches). After each tick it is shown the world read-only. When
    // it has not yet begun, it first remembers where every car is now.
    void attachMeasurements(Measurements* m);
    Measurements* measurements() const { return measurements_; }

private:
    // The three steps of a tick, in order (design 7.1).
    void plan();            // each driver due works out what it wants; reads last tick's state, writes nothing shared
    // The start of the plan step: every driven car notes the lines ahead and announces itself (announce.h).
    void announce();
    void settleClaims();    // two cars that wanted the same thing: granted in a fixed order (nothing to settle yet)
    void move(Real dt);     // each driven car moves; then the copies swap and the lists are rebuilt

    bool onRoad(const PathPoint& p) const;
    Car* findPlaced(CarId id);
    // The route for a placed car from its front to `to`, for its class.
    Route routeFor(const Car& c, const PathPoint& to, bool exactLane) const;
    Route routeFromWhereItIs(const Car& c, RouteClass cls, const PathPoint& to, const SectionSeconds* live = nullptr) const;
    // THE LIVE TRAFFIC PICTURE and the drivers who weigh their way against it (ADR-0712), once a second
    void seeTraffic();
    void weighWays();
    Real secondsLeft(const Car& c, const Trip& t) const;
    std::vector<engine::Vec2> routeLine(const Car& c, const Route& r, uint32_t fromLeg) const;   // for drawing it   // the rest of its route, priced by the live picture
    void queueEvent(EventKind kind, CarId car, TripId trip, PersonId person);
    // Each record's trip (a null handle for a car not on one), by its place in cars_: walks cars_ and tripOfCar_
    // side by side, both in car-id order.
    void findTripsOfRecords();
    // A car whose trip has ended (arrived, or ended by the host): undriven, at rest where it is, nothing held.
    static void leaveParked(Car& c);
    void layPullOut(const Car& c);
    // What the driver of car record `record` on trip `t` decided this tick, before it is applied.
    struct Planned {
        std::size_t record = 0;
        TripId trip;
        bool arrived = false;     // its `arrived` fact was yes: the trip ends here
        HeldAnswers held;
        WayAhead way;
        bool wayEnds = false;
        uint32_t legReached = 0;
        TracedReason stopWhy;       // the reasons behind `held`, kept only while tracing
        TracedReason topSpeedWhy;
        JunctionPlans junctions;    // the plans for the junctions on `way`, updated before the driver noticed
        PlanUpdate planUpdate;      // what updating them did
        GiveWayVerdict verdict;     // what it judged about giving way at them (the junction step only)
        std::array<Real, kMaxJunctionPlans> lineIn{};   // ... and when the board had it reaching each one's line
        // ROOM BEYOND (the room step only): the plan it asks room at (kMaxJunctionPlans: none), whether to wait inside,
        // and where it waits if refused (what its facts read).
        std::size_t roomAsk = kMaxJunctionPlans;
        bool roomAskInside = false;
        RoomStop roomStop;
        // WHAT WAS IN ITS WAY and what it decided about it (the thing step only)
        ThingAhead thing;
        bool horn = false, pass = false, anotherWay = false;
        // ITS LANE (the lane change step only): what it saw, and whether it decided to move over now
        bool laneSeen = false;
        LaneChangeView lane;
        bool changeLane = false;
        bool letIn = false;
        bool dropBack = false;
    };
    // Counts and traces what one update of a car's plans did.
    void changeLanes(Car& c, Trip& t, const Planned& p);
    // DRIVING ON IN ITS LANE (Trip::driveOnTo): a route along the car's lane, past the end of its stretch, to the lane
    // beyond the junction with the cheapest way on to the trip's destination (any, if none has one). `*onTo`: that lane.
    // Not found: its lane leads nowhere past the stretch.
    Route driveOnRoute(const Car& c, const Trip& t, engine::PathId* onTo);
    // SQUEEZING (#419): the car's route class with every turn open to it, however tight or whoever it was left to -- the
    // last resort of a car whose lane has no way on it may drive. A car on such a turn may clip its kerb.
    RouteClass squeezeClass(uint32_t vehicleClass, bool exactLane) const;
    // ...and once its front is on that lane: routed again to the destination, or on again if there is still no way.
    void droveOnArrived(Car& c, Trip& t);
    bool landsInAMeeting(const Car& c, const LaneGap& gap, Real length) const;
    void notePlanUpdate(const PlanUpdate& u, CarId car, Trip& t, const JunctionPlans& plans);
    // Records on the trip's plans what the driver decided (give_way.h), counting and tracing each change, and fixes the
    // arrival at each line it judged for the first time (`lineIn`, by plan).
    void applyVerdict(const GiveWayVerdict& v, const std::array<Real, kMaxJunctionPlans>& lineIn, const Car& car,
                      Trip& t);

    // ONE CAR'S NEAREST LINE, as the announcing step works it out (working memory, rebuilt every tick).
    struct LineWork {
        bool has = false;
        uint8_t plan = 0;             // which of its plans
        double toLine = 0;            // metres from its front
        Real ownIn = 0;               // seconds to reach it, by its own estimate
        Real in = 0;                  // ... and no earlier than the car ahead queued for the same line
        bool notGoing = false;        // stopping short of the line for another reason, or queued behind such a car
        bool stopsShort = false;      // it holds a stop at or short of the line (not a full stop first there)
        bool neverClear = false;      // queued for the line behind a car that stops short of it (or behind such a car)
        double frontLimit = kNever;   // the odometer reading its front cannot pass (a stopped car beyond the line)
        engine::PathId fromLane;      // the lane the connector leaves: cars queued for one line share it
        Real through = 0;             // the speed it will hold through that junction
    };
    // When the board has a car reaching the line of each of its plans, by connector (kNever: not announced).
    using LineTimes = std::array<std::pair<engine::PathId, Real>, kMaxJunctionPlans>;
    // The trip was routed again: its plans go at once (each noted).
    void dropPlansForNewRoute(Trip& t);
    // ANOTHER WAY (issue #284; design 9.6 point 2): a driver refused room at the nearest junction it waits at, having asked
    // there for longer than room_refused_another_way (and not asked for another way that long), asks the router for a
    // way from where it is that does not take that turn. Found, the trip takes it (its plans dropped, as any new route);
    // not found, it keeps its way and waits on. Never a push through: the car only ever changes where it means to go.
    void askAnotherWay(Car& c, Trip& t);
    // A way from where it is that does not take `turn` (closed for this one search), taken if there is one: true. Once a
    // turn (Trip::anotherWayFor). The shared tail of every "another way".
    bool takeWayAvoiding(Car& c, Trip& t, engine::PathId turn);
    // The turn a car is about to take: its first junction plan it has not passed the line of (none: invalid).
    engine::PathId nextTurn(const Car& c, const Trip& t) const;
    // Closes to each class's routes the turns it could never (or too seldom) be granted room through (room.h
    // turnsClosedForRoom; none without the room step). Run when the rules or the vehicle classes are handed over.
    void closeTurnsForRoom();

    const engine::RoadModel* model_ = nullptr;
    const engine::LaneGraph* roads_ = nullptr;   // the model's lane level (&model_->laneLevel), or null
    VehicleClasses vehicleClasses_;
    RouteBounds routeBounds_;                 // studyRoads(*model_), measured once
    // THE PARTS EACH CLASS CAN GO ROUND (lane_graph.h reachableParts, by the class's own moves), worked out up front:
    // when the classes, the rules or the settings change (refreshClassParts), never when first asked -- routes and plans
    // are priced at once on several threads (ADR-0560). A trip ending in any lane of its destination's stretch ends only
    // in one of the destination lane's part (RouteClass::partOf). The one table: the brain's kerb spaces read it too
    // (classParts).
    struct ClassParts {
        bool made = false;
        bool laneChanges = false;
        Real laneChangeLeast = 0;
        engine::ReachableParts parts;
    };
    std::vector<ClassParts> classParts_;
    void refreshClassParts();
    std::vector<RouteClass> routeClasses_;    // each vehicle class bound to the road, by class index
    std::vector<std::string> routeNotes_;
    std::vector<Car> cars_;     // every placed car, in car-id order
    PathLists pathLists_;       // rebuilt from cars_ whenever a car is placed or removed, and after every move
    uint64_t tickCount_ = 0;
    double clockSeconds_ = 0;
    TickParts tickParts_;
    engine::SlotMap<Trip, TripTag> trips_;
    std::map<CarId, TripId> tripOfCar_;   // each car's trip, in car order (the hash walks the trips by it)
    std::vector<Event> events_;           // queued since the last drain, in the order they happened
    DrivingSettings settings_;
    CapCounts capCounts_;
    Measurements* measurements_ = nullptr;   // watches after each tick; never read by the tick, not in the hash

    // The rules (useRules).
    bool hasRules_ = false;
    RuleSet ruleSet_;
    FactRegistry facts_;
    AnswerVocabulary vocabulary_;
    CompiledRules rules_;
    RoadRules roadRules_;
    RightOfWay rightOfWay_;               // built from the road and the rules by useRules
    JunctionPlanCounts planCounts_;
    std::vector<FactSlot> wanted_;       // the facts worked out for each driver: the rules' own, and `arrived`
    FactSlot arrivedSlot_ = kNoFact;
    PersonalSetting gapKept_;             // the setting gap_kept, and its name's hash (personalValue)
    uint32_t gapKeptHash_ = 0;
    Real standstillGap_ = 0;
    Real anticipation_ = 0;                // the rule set's anticipation (act.h), seconds
    // THE CARS PHYSICS CARRIES (carry): each one's lag, and what its driver wants. Kept apart from the records, so the
    // state hash of a world without them is what it was.
    struct Carried {
        Real lag = 0;
    };
    std::map<CarId, Carried> carried_;
    // THE THING STEP (things.h): the things on the road, what each carried car saw, and each driver's watch on the thing
    // in its way (which it is, since when it has stood, whether it was honked at, the offset it goes round at). Kept apart
    // from the records: a world with no things hashes as before.
    bool thingsOn_ = false;
    Real thingStandOff_ = 0, passClearance_ = 0;
    Real crosswalkStandOff_ = 0, crosswalkDecel_ = 0;   // people on crosswalks (ADR-0452)
    CrosswalkPeople crosswalkPeople_;                    // ...who is on or at each crosswalk this tick
    std::map<CarId, uint32_t> crosswalkOf_;              // ...the crosswalk each driver last gave way at (counting)
    std::vector<RoadThing> things_;
    std::map<CarId, ThingAhead> seen_;
    struct ThingWatch {
        ThingAhead last;
        uint32_t id = 0;
        bool still = false;
        uint64_t stillSince = 0;   // tick
        bool waiting = false;
        uint64_t waitingSince = 0; // tick: I came to rest behind it
        bool honked = false;
        Real passOffset = 0;
        bool passing = false;
        double passEnd = 0;        // the odometer reading at which it is past the thing and back on its line
        uint64_t askedAnotherWayTick = 0;
    };
    std::map<CarId, ThingWatch> watch_;
    std::vector<CarId> horns_;
    ThingCounts thingCounts_;
    bool laneChangesOn_ = false;
    Real laneChangeBrake_ = 0, laneChangeSeconds_ = 0;
    TripTimes tripTimes_;
    IntentionKindId laneKind_ = kNoIntentionKind;
    // PASSING (ADR-0715): on when the rule set has its three numbers
    bool passingOn_ = false;
    Real passPoliteness_ = 0, passThreshold_ = 0, keepKerbBias_ = 0;
    IntentionKindId letInKind_ = kNoIntentionKind;
    IntentionKindId gapKind_ = kNoIntentionKind;
    // DROPPING BACK (sitting 5): a driver -> the car in the lane beside that closes its gap, and where its own front is
    // in that lane's terms (front there = along + shift): it keeps behind that car's rear there, or below its speed while
    // that car is level or behind, until it has passed.
    struct DropBack {
        CarId behind;
        engine::PathId into;
        Real shift = 0;
    };
    std::map<CarId, DropBack> droppingBack_;
    // INDICATING (sitting 5): a driver that wants the lane beside and has no safe gap -- it must wait for one, or its last
    // chance nears -- shows it; `shift` puts its front in that lane's terms (front there = along + shift).
    struct Indicating {
        engine::PathId into;
        Real shift = 0;
        bool towardKerb = false;
        bool merging = false;   // waiting to merge where its lane joins another (no side to signal: the road's shape shows it)
    };
    std::map<CarId, Indicating> indicating_;
    // LETTING IN: a driver -> the indicating car it keeps behind (as if already ahead in its lane), until that one is across.
    std::map<CarId, CarId> lettingIn_;
    // Where car `who` would be in lane `into` if it is indicating into it: its front's and rear's distance along it.
    bool indicatedInto(CarId who, engine::PathId into, Real* front, Real* rear) const;
    Indicating mergeWait(const Car& c) const;
    LaneChangeCounts laneChangeCounts_;
    KerbMoveCounts kerbMoveCounts_;
    // CONTACT AND CRASHES (sitting 7)
    struct Wreck {
        uint64_t clearAtTick = 0;
        PersonId person = 0;
    };
    void crash();                                    // the step, after the move
    void wreck(Car& c);                              // a driven car in a crash: its trip over, a wreck where it stands
    bool crashesOn_ = false;
    Real crashChance_ = 0, wreckSeconds_ = 0;
    CrashCounts crashCounts_;
    std::map<CarId, Wreck> wrecks_;
    void breakRings();
    RingCounts ringCounts_;
    WayChoiceCounts wayChoiceCounts_;
    std::set<CarId> waved_;   // waved through a ring of give-ways, until it moves off (ADR-0712)
    SectionSeconds liveSeconds_;
    // (the live picture's measuring: each section's running mean of the seconds cars took to get through it, and when
    // the last one left; and per car, the section it is on and since when)
    struct SectionClock {
        Real mean = 0;
        Real lastExit = -1e9;
    };
    struct OnSection {
        uint32_t section = 0xFFFFFFFFu;   // (none)
        Real entered = 0;
        bool wholeOfIt = false;   // it came onto the section at its start, so its time there is the section's
        bool seenBefore = false;
    };
    std::vector<SectionClock> sectionClock_;
    std::map<uint32_t, OnSection> carOnSection_;
    std::map<std::vector<uint32_t>, uint64_t> ringsSeen_;   // each ring standing, by its car ids sorted: first seen (tick)
    std::set<std::pair<uint32_t, uint32_t>> touching_;   // the pairs of bodies touching last tick
    std::vector<PlanBody> crashBodies_;
    std::vector<std::size_t> crashBodyRecord_, crashSweep_;
    std::vector<BodyContact> crashContacts_;
    std::vector<RoadThing> seenThings_;              // the host's things and the undriven cars standing on the roads
    ThingGrid seenThingGrid_;                        // ...by where they are (ADR-0534)
    std::vector<engine::Vec2> driversAt_;            // ...the lane drivers' fronts, the lists made near them (ADR-0677)
    // m: how far round a driver the things' lists are made (ThingGrid::build `around`). Past it a driver looks along a
    // path the old way and finds the same, so this is a cost, never an answer: it covers a look-ahead at speed.
    static constexpr Real kThingListsAround = 300.0;
    // the cars moving across into the lane beside, or out of or into a kerb space, and each one's move
    std::map<CarId, LaneMove> laneMoves_;
    std::set<CarId> inSpace_;   // the undriven cars whose last trip ended in a kerb space (they drive out of it first)
    std::vector<std::vector<engine::PathId>> pathsBefore_;   // per path, the paths leading into it (lane changes look back)
    std::vector<CarId> decideNext_;          // cars that decide again on the next tick whatever their turn (moved lanes)
    IntentionKindId passKind_ = kNoIntentionKind, wayKind_ = kNoIntentionKind;
    ActionId hornAction_ = kNoAction;
    void askAnotherWayRound(Car& c, Trip& t, const ThingAhead& thing);
    std::vector<CarIntent> intents_;       // by record (as cars_), after the last move step
    std::vector<uint8_t> intentSet_;       // ... 1 where the car was driven and decided
    bool listsStale_ = false;              // a carried car was written: the lists are rebuilt before the next tick
    bool junctionsOn_ = false;            // the junction step (give_way.h hasJunctionStep)
    bool lightsRun_ = false;              // the lights run a programme (road_rules.h RoadRules::lightsRun)
    LightTiming lightTiming_;             // ... by these numbers (signal_programme.h)
    std::vector<std::string> signalProblems_;   // ... and what checkSignalProgrammes found at load
    Real step_ = 0;                       // the step of the tick under way, seconds (the decide interval is a number of them)
    JunctionNumbers junctionNumbers_;
    AnnouncementBoard board_;             // rewritten at the start of every plan step
    ConflictResolver resolver_;           // ... and its conflicts settled from it, once a tick
    std::vector<std::pair<uint64_t, uint64_t>> behind_;   // ... with each car held behind the car ahead (working memory)
    ConflictCounts conflictTotals_;       // the resolver's counts over every tick (not read by the tick)
    bool roomOn_ = false;                 // the room step (room.h hasRoomStep)
    RoomNumbers roomNumbers_;             // ... its numbers
    RoomRoads roomRoads_;                 // ... the road as it reads it (built by useRules)
    RoomLedger room_;                     // ... the grants, settled once a tick
    std::vector<RoomSeat> roomSeats_;     // ... every driven car as the settle step sees it (working memory)

    // Working memory reused from tick to tick (never part of the state).
    std::vector<Car> carsNext_;           // the second copy of the cars the move step writes
    std::vector<TripId> tripOfRecord_;    // findTripsOfRecords
    std::vector<Planned> planned_;
    // THE TICK'S DECISIONS ON THE JOB POOL (ADR-0566): the records due to decide, and each one's slot -- its plan, its
    // counts, its own map entries (made before the phase) and what it would write to the maps other drivers read,
    // carried out after them all in car order (applyDecisions). (The facts' and the decision's working memory is each
    // thread's own, driving.cpp DecideScratch: was one, here, reused driver by driver.)
    struct DecideSlot {
        enum class Write : uint8_t { None, Set, Erase };
        Planned p;
        bool used = false;
        ThingWatch* watch = nullptr;       // watch_[its id]
        uint32_t* crosswalkWas = nullptr;  // crosswalkOf_[its id]
        uint64_t lookAheadsCut = 0;
        ThingCounts things;
        LaneChangeCounts lanes;
        Write indicate = Write::None, letIn = Write::None, dropBack = Write::None;
        Indicating indicating;
        CarId lettingIn;
        DropBack droppingBack;
    };
    std::vector<std::size_t> dueToDecide_;
    std::vector<DecideSlot> decideSlots_;
    void decideCar(std::size_t record, DecideSlot& ds) const;
    void applyDecisions();
    std::vector<engine::PathId> pathsAfter_;
    std::vector<LineWork> lines_;         // the announcing step's, per record
    std::vector<uint32_t> lineOrder_;     // ... the records with a line, nearest the line first
    std::vector<LineTimes> lineTimes_;    // ... per record
};

}  // namespace driving

#endif
