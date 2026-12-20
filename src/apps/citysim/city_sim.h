#ifndef RAYTRACER_APPS_CITYSIM_CITY_SIM_H
#define RAYTRACER_APPS_CITYSIM_CITY_SIM_H

#include <algorithm>
#include "../../proc_rng.h"
#include "../../engine/ai/agent_memory.h"
#include "../../engine/procgen/city/roads/route.h"   // the one router: a walker's route over the walks (W3)
#include "city_walk_points.h"   // the sim's walk points: places on the road model's walks (the street map's nodes were)
#include "agent_grid.h"
#include "agent_id.h"
#include "../../engine/sky/wetness.h"   // PersonWetRules, personWetAfter (ADR-0616)
#include "activities.h"
#include "city_goals.h"
#include "city_roles.h"   // every resident's day comes from its role (RoleCatalog, buildDayTable)
#include "city_rail_riders.h"
#include "places.h"
#include "place_kinds.h"   // what kind each place is, and its tags (places.lua)
#include "households.h"     // ages, life stages and households (people.lua)
#include "relationships.h"
#include "../driving/driving.h"   // the driving (#234; a level that names citysim.drivingRules)
#include "city_driving.h"         // ...and the city sim's side of it: the drivers handed over (#255)
#include "city_buses.h"           // the people on the buses (ADR-0484)
#include "city_poses.h"           // where the city's bodies are each fixed step (ADR-0454)
#include "../../engine/spot_book.h"  // who is using which spot: the city's people and the player (ADR-0576)
#include "../../engine/weather_cycle.h"   // AirTemperature (ADR-0611)
#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <queue>
#include <map>
#include <unordered_map>
#include <vector>

namespace engine {
struct CityMarker;     // components.h: a named point beside a street (ADR-0441)
struct CityResident;   // ...a resident with the agent brain
struct CityHousehold;  // ...and the residents who share a household's cars (ADR-0443)
class World;           // world.h: the entities, the households' cars among them (ADR-0444)
}  // namespace engine

namespace engine { class WeatherSim; }   // (the weather's field the trips read, ADR-0611)

namespace citysim {

class CityBrain;      // city_brain.h: the resident with the agent brain (ADR-0441)

using engine::Real;   // the engine's scalar (double); used throughout the sim

// The agent-based city simulation (ADR-0060). An Agent is a person on foot: it walks the road model's walks (the cars are the
// driving's car entities, city_car.h; a person in one is `inCar`, ADR-0444). The player is modelled as an agent too
// (playerControlled = its brain is host input). This is the deterministic core (kinematic motion along the road model's walks).
// (The old driving's agents in their own cars went with ADR-0461..0463.)

struct Agent {
    // The GOAL layer's outward label (ADR-0064): what the agent's day currently
    // reads as. The value comes from the agent's goal STATE in the archetype's
    // GoalTable (city_goals.h) — kept as a field so tests/renderers keep their
    // historical `Agent::Activity` reads while the table drives the behaviour.
    using Activity = citysim::Activity;
    // Reactive behaviour state (ADR-0061): what the agent is doing right now,
    // decided from what it can SEE this step. Rendered by the debug widgets. The
    // first four are shared / pedestrian; the rest are the driver FSM (Cruising →
    // Following → Yielding → Turning, with Waiting for a held red). `Count` sizes
    // the render-side per-state arrays — keep it last.
    enum class State : uint8_t {
        Resting, Walking, Avoiding, Waiting,   // ped + shared
        Cruising, Following, Yielding, Turning, // driver FSM
        Count
    };


    // Stable identity (Living City, ADR-0066 Phase 1). Assigned once at build in
    // agent order and never reused for a different agent this run, so relationship
    // tables / per-agent memory / job assignment key on THIS, not the array slot.
    // Distinct from the array index by design (indices churn on rebuild/recycle).
    AgentId uid = kNoAgent;

    // WHETHER THEY ARE OUT ON THE STREET is read of every agent every tick (CitySim::stepTick, pedVisible): these three
    // stand together at the record's head, so the scan reads one stretch of each record (ADR-0537).
    // MOVING: on a route the sim steps them along.
    bool moving = false;
    // INDOORS (Glenn, 2026-09-19: "agents who are at work or home should ...
    // go inside the building"). Resting at a door -- home, work, a shop, a
    // cafe -- means inside: not drawn, not a body on the pavement. Cleared the
    // moment a trip starts. Resting OUTSIDE (a bus stop, a park, a pause on a
    // walk) keeps this false and the walker stands where it is.
    bool indoors = false;
    // IN A HOUSEHOLD'S CAR (ADR-0444; city_car.h): the number of the brain's car this person sits in (-1: none). Such a
    // car is an entity, so this person stays a walker who is not drawn on foot (pedVisible). The car is the authority on
    // where they are: `pos` and `heading` follow its pose every tick, one way (CityBrain, ADR-0445), so a reader of `pos`
    // need not know about `inCar`.
    int inCar = -1;

    // What KIND of life this agent leads (Living City, ADR-0066 Phase 4). A role
    // is not new machinery — it just flavours the existing home↔work schedule:
    // a Commuter keeps office hours; a Shopkeeper opens their shop before it opens
    // and closes it after; a Stroller has no job and spends the day at a park.
    // Assigned in assignPlaces from the agent's workplace + its own brain bits.
    // A Student (campus milestone 4) lives in the university's residence hall and
    // spends the day between classes in the teaching hall and breaks on campus.
    // Its id in the role catalog (city_roles.h RoleId): a built-in, or a staff role assignStaff gave it.
    RoleId role = 0;
    // WHO THEY ARE (households.h, people.lua): their household in the sim's plan (-1: none -- a bus or cab driver, or
    // more people than the housing holds), their age and their life stage (an index into the people catalog's
    // stages; -1 with no household). Set in assignPlaces; time is frozen, so never again.
    int32_t household = -1;
    uint8_t age = 0;
    int8_t stage = -1;
    // AN EVENING JOB (roles.lua side_job; plan step 6): the venue they work at on shift nights (-1: none) and the
    // shift's hours. Set by assignSideJobs; a shift night is their evening (eveningPlan).
    int32_t sideVenue = -1;
    float sideStart = 0, sideEnd = 0;

    State state = State::Resting;
    // the sim second a far walker's crowd route began (farWalk, below)
    Real vLastTick = 0;
    // A FAR BRAIN WALKER DRAWN BY THE GPU CROWD (ADR-0495): `route` from where they were when their walk began far, at
    // `speed` from `vLastTick` (sim seconds), moved by the crowd shader alone -- the sim does not move them (not
    // `moving`), and their own body is not drawn (`indoors`).
    bool farWalk = false;
    // RUN FAR BY THE BRAIN (ADR-0702): its level, for the walker bodies to follow -- the brain lowers a person only
    // beyond pedDemoteRadius and raises them only inside pedPromoteRadius, so between the two only it knows which
    bool brainFar = false;
    bool playerControlled = false;
    // DIRECTED (ADR-0091): a director owns this agent's plan — the possession
    // channel now, a model later. The goal layer leaves it entirely alone (no
    // schedule, no chained trip on arrival) while the stepper keeps moving it
    // along whatever route the director gave. This is NOT `released`, which
    // stops the agent being stepped at all, nor `playerControlled`, which hands
    // the body to the host: a directed agent is still the sim's to move.
    // (Where on the last leg an errand ended, `stopAtDist`, went with the street map's routes in W3: a walk route ends
    // at the point on the walks the destination joins, RoadModel::walkJoinNear.)
    bool directed = false;   // brain = host input; the sim won't auto-drive it
    // A DIRECTOR'S PACE ON FOOT (ADR-0441: the agent brain's walk skill, city_brain.h): while above 0, this walker moves
    // at that many times the walking speed and is drawn on `directedRide` (a board, a scooter, or nothing), whatever
    // activity its trip is for. 0: the trip's own (CitySim::ridePace, rideOf).
    float directedPace = 0;
    Ride directedRide = Ride::None;
    // OWNED BY THE AGENT BRAIN (ADR-0442; city_brain.h): where this person is, on foot or in a car, is the brain's to
    // say and nobody else's. The sim's day table never places them: CitySim::placeFromSchedule, the one function every
    // placing pass goes through (the seeding at build and at a clock jump, a dormant person's next event, a wake),
    // leaves them as they are. It goes with `directed` (the goal layer leaves their plan alone), which by itself still
    // lets a city with a day schedule place the person again.
    bool brainOwned = false;
    bool released = false;           // released (ADR-0062): the sim stops stepping this agent

    // Where this agent lives and works (Living City, ADR-0066 Phase 3): the
    // PlaceMap UIDs assigned at build, or kNoPlace when the city authored none.
    // `home`/`work` NODES below are derived from these places' entrances, so the
    // existing commute machinery routes the agent to REAL buildings.
    Vec2 shopDoor;
    PlaceId homePlace = kNoPlace;
    PlaceId workPlace = kNoPlace;
    PlaceId shopPlace = kNoPlace;
    // The assigned places' DOORSTEPS (entrance nudged toward the building), set
    // by assignPlaces alongside the place ids. A resting walker stands here —
    // semantically indoors — instead of at the road-corner idle pose, which
    // could sit inside the traffic corridor and freeze every car that sensed it.
    engine::Vec2 homeDoor, workDoor;

    // Daily schedule (hours, 0..24), per-agent jittered.
    int home = 0, work = 0;
    // An errand stop near home (GoalTarget::Shop). -1 = this agent has none,
    // in which case the shopping leg fails NoRoute straight to ReturnHome.
    int shop = -1;
    // departWork is the TARGET ARRIVAL at work (Glenn, 2026-09-17: "the agent
    // would have to leave home earlier to get to work at 8"). The actual
    // departure is derived: arrival minus the trip, via departWorkHour().
    float departWork = 8.0f, departHome = 17.0f;
    // What this agent's own commute COSTS, in seconds. Rate-free on purpose:
    // assignPlaces runs before the clock rate is set, and the sky changes the
    // rate at runtime, so an hour baked at assignment would be wrong twice.
    float commuteSeconds = 0;
    // ...and from where they are, while out on a loose end (ADR-0690: a stop further from work than home is left
    // earlier, so the errand does not make them late). 0: at home, or not out on one; the commute from home holds.
    float awayCommuteSeconds = 0;
    Activity activity = Activity::AtHome;
    // Goal layer (ADR-0064): the agent's current state in its archetype's
    // GoalTable, plus the in-world hours spent resting in it (feeds the
    // table's optional DwellDone event). `activity` mirrors the state's label.
    int goal = 0;
    Real goalHours = 0;
    int restNode = -1;     // the node this agent last arrived at (wander departs from it)
    // This rest's own length in in-world hours, when the stop sets it (a
    // coffee outlasts a look in a shop window); 0 = the goal state's dwell.
    float restDwell = 0;
    // The venue (CitySim::venues_) this trip is heading for, -1 for none.
    int tripVenue = -1;
    // A SEAT this trip is for (CitySim::seats_, reserved by this agent), -1 for none; and where the agent is in
    // using it: 0 not, 1 walking from the path to it, 2 sitting, 3 walking back to `seatBack` (the path).
    int tripSeat = -1;
    // HOW WET THEY ARE (ADR-0616, #377 step 6): 0 dry .. 1 soaked through, the one value every way of drawing them reads.
    // Out in the rain it rises, under cover (indoors, riding, a shelter's bench, a roof the rain map sees over their
    // head near the camera) it falls (CitySim::stepWetness, serially after each tick). No plan reads it (yet).
    float wet = 0.0f;
    uint8_t seatPhase = 0;
    engine::Vec2 seatBack{0, 0};
    float loopS = 0;   // running a loop (a Jog spot): how far round it (m)
    // ON AND OFF THE WALKS (Glenn, 2026-12-18, a driver jumped 36 m from a car park stall to the pavement): a walk
    // that sets out from where it stands off the walks -- beside a car just left, a bench -- eases onto its route over
    // its first `leadInLen` metres from `leadFrom`; one going to a point off the walks -- a car's door -- eases off it
    // over its last `leadOutLen` to `leadTo` (CitySim::routePoint). 0: on and off at the route's own ends.
    engine::Vec2 leadFrom{0, 0}, leadTo{0, 0};
    float leadInLen = 0, leadOutLen = 0;
    int tripActivity = -1;   // the catalog activity this trip is for (CitySim::catalog_), -1 none
    int atActivity = -1;     // ...and the one it arrived for, while it stays (telemetry: `activities?`)
    int session = -1;        // the group activity session it is in (CitySim::sessions_), -1 none
    int sessionRole = -1;    // its role in it (the definition's roles)
    engine::Vec2 roamTarget{0, 0};   // where it is running to on the area
    // Where the current outing/lunch trip is going, kept until arrival: a trip resumed part-way (a train journey's
    // street leg) resumes to the same place, not a newly picked one.
    int outingTo = -1;
    // Where the agent stood when the current sim tick began: its body is DRAWN
    // interpolated from here to `pos` across the tick (one tick behind the
    // sim), not extrapolated past it. Reset wherever the sim PLACES an agent
    // rather than moving it, so a placement is never drawn as a slide.
    engine::Vec2 tickFromPos{0, 0};
    engine::Vec2 tickFromHeading{0, 1};

    // Think cadence (ADR-0062): agents DECIDE on a slow clock and COMMIT — the
    // reactive scan (what do I see, which way do I lean) runs only when
    // thinkTimer expires (staggered per agent), and the committed decision
    // (`leanTarget`, the FSM state) holds between thinks while every tick still
    // INTEGRATES toward it. Per-tick re-deciding is what made walkers oscillate:
    // a new answer every 100 ms reads as wigging out, a held answer as intent.
    Real thinkTimer = 0;
    Real leanTarget = 0;   // committed sideways lean (m); lateralOffset chases it

    // THE TRIP ON FOOT (#306 piece 6, W3; ADR-0480): a route over the road model's walks from the one router
    // (roads/route.h findWalkRoute). `leg` is the step of it being walked (WalkRoute::steps), `distOnLeg` the metres
    // walked from that step's start: along its walk, then across the gap to the next step's start (a joined walk end
    // a few metres off, as the router measured it). Past the last step: arrived.
    engine::roads::WalkRoute route;
    int leg = 0;
    int tripGoal = -1;   // the node the trip is really for
    int trips = 0;   // trips started so far — the ADR-0062 bridge rebuilds its
                     // pursuit path when this changes (a new route = a new path)
    Real distOnLeg = 0, speed = 0, elevation = 0;
    // WHICH SIDE THE ROAD IS on the step being walked: +1 on the walker's right (rightOf its heading), -1 its left, 0
    // none (a corner, a crossing, a walkway). A lean toward the road is limited on this side...
    int8_t roadSide = 0;
    // ...to this many metres (#314, at its cause): from where it walks on the walk to the walk's kerb edge, less half a
    // body (refreshPose: half the walk's width plus its file's offset away from the road, less kWalkerHalfAcross).
    float kerbRoom = 0;
    // Carriageway grade (dY/m of travel) on the current link — the render
    // pitches an ELEVATED car from this, since it cannot sample the deck the
    // way it samples the ground (device: "adhere ... with all 4 wheels").
    float grade = 0;
    // Absolute deck height (corridor decks/ramps): when set (> -1e29) the
    // render places the car at deckY directly instead of ground+elevation —
    // ground varies BETWEEN chain nodes on hilly terrain, which made deck
    // traffic hover/sink by the difference (device: "still hovering").
    float deckY = -1e30;
    // Tether (ADR-0062): while set, this planner ghost may not LEAD `tetherAnchor`
    // (its physical body) by more than `tetherLead` metres — it waits instead. The
    // host feeds the body's real position each step, so the plan can never outrun
    // the physics.
    bool tethered = false;
    engine::Vec2 tetherAnchor;
    float tetherLead = 10.0;
    // AT A CROSSWALK (ADR-0452): the road model's crosswalk this walker waits at the kerb end of (`onCrosswalk` false) or
    // is crossing (true), as of its last step; -1: neither. `crossWaited`: seconds it has waited there to cross.
    // `crossingKind`: how the crossing it is on began (CrossingKind), for the counts.
    int crosswalkAt = -1;
    bool onCrosswalk = false;
    bool aboutToCross = false;   // waiting at a kerb with no lights, plainly about to cross (drivers give way)
    int8_t crossFromEnd = 0;     // the kerb end of `crosswalkAt` they step off from
    uint8_t crossingKind = 0;
    Real crossWaited = 0;
    // Continuous sideways lean off the path (ADR-0061), rate-limited, so a walker
    // steers smoothly around what it sees instead of popping. Decays back to 0.
    Real lateralOffset = 0;
    // ...moved smoothly (#406, Glenn 2026-12-11: "People move out of the way of the obstacle and it would all flow
    // smoothly as they walk"): its sideways speed, eased toward what the lean needs with a bounded acceleration; and
    // how far its body is turned off its path (radians), turned toward its motion at a bounded rate and never far
    float lateralSpeed = 0;
    float faceOff = 0;
    // the right of the path the lean was last measured from: at a corner the lean is measured afresh from the new path
    // and the body stays where it was (a 1 m lean to the old right, kept as a lean to the new right, jumped 1.4 m)
    engine::Vec2 leanRight{0, 0};
    // the way its body faced last tick: it turns from there toward its motion at a bounded rate (a corner taken over a
    // few tenths of a second, not in one frame)
    engine::Vec2 faceDir{0, 0};
    // Where the CROWD has put it off its path (the overlap floor's push, KEPT): re-applied each tick, so a packed
    // doorway is spaced out once and stays spaced, rather than snapped back onto the path line and shoved apart
    // afresh every tick (1.5-3 m hops at 13 m/s, the speed watchdog's "avoiding" walkers). Eases back to the path.
    engine::Vec2 crowdOffset{0, 0};

    // `brain` is the agent's FIXED identity bits (pace, schedule, job, park, pose): read, never drawn from (ADR-0265).
    // (The old driving's cars' perception faults and their stream went with ADR-0463.)
    uint32_t brain = 1;
    // This agent's own stream for TRIP decisions (wander goal, a seat, a stay). Per-agent so a decision depends only
    // on how many decisions THIS agent has made — the property that lets an
    // agent be advanced out of turn (waking from its schedule) without shifting
    // everybody else's choices. Seeded from `brain` at build.
    engine::ProcRng tripRng{1};
    // Working memory (ADR-0063: sense -> REMEMBER -> predict -> decide -> act).
    // Sightings become tracks with velocity estimates; a body that leaves the
    // cone persists a few seconds, extrapolated along where it was heading
    // (object permanence), so the agent acts on a continuous world instead of a
    // per-tick snapshot — and can anticipate a crossing before it happens.
    engine::AgentMemory memory;
    // Personality (ADR-0062): this agent's personal pace as a fraction of the
    // nominal speed — a timid driver holds ~0.85x the limit, a pushy one ~1.15x,
    // and walkers stroll or stride. Derived from `brain`'s bits at build (no rng
    // draw, so seeded scenarios are unchanged); traffic stops moving in lockstep.
    float speedFactor = 1.0;

    // Cached world pose (XZ + a height for bridges); what a renderer reads.
    engine::Vec2 pos;
    engine::Vec2 heading{1, 0};
};

// The kind of body a vehicle wears (ADR-0061 Phase 4: one composable vehicle,
// varied by a Body component). Dimensions come from the shared fleet table below,
// so the sim (following distance, colliders) and the renderer (mesh, lift) agree.
// FireEngine: a fire station's (2026-10-13), stationed in its bays -- never dealt to ordinary traffic, like the bus.
enum class VehicleType : uint8_t { Sedan, Hatchback, SUV, Pickup, Van, BoxTruck, Bus, FireEngine, Taxi };
// A SERVICE body is never dealt to ambient traffic or a kerb bay: the fire engine is its station's; the bus and the
// taxi are the services' (their old driving went with ADR-0460; the bodies stay in the fleet for the new driving's)
inline bool serviceVehicle(VehicleType t) {
    return t == VehicleType::Bus || t == VehicleType::FireEngine || t == VehicleType::Taxi;
}

// A body's physical dimensions (metres) + its type. `length` is the travel axis;
// car-following keeps cars a bumper apart from THIS, so a longer truck naturally
// holds (and is held at) a larger gap.
struct VehicleBody {
    Real length = 4.2, width = 1.8, height = 1.3;
    VehicleType type = VehicleType::Sedan;
    bool company = false;   // a business's vehicle (vehicles.lua slot owner = "company", ADR-0741): no household's car
};

// The BUILT-IN fleet: a fixed, deterministic set of body slots. A car takes
// slot (its number % size), so its body is stable and the renderer can mirror
// it.
//
// This is the FALLBACK, not the source of truth. The catalogue lives in
// vehicle_classes.lua and reaches the sim through CitySim::setFleet — one set of
// numbers per vehicle, shared by the drawn body, the follow gaps and the physics
// chassis. These values are what a build with no scripting (or a level with no
// vehicle recipes) falls back to; they are deliberately close to, but not
// authoritative for, the shipped classes.
int vehicleFleetSize();
const VehicleBody& vehicleFleetBody(int slot);   // slot wraps into [0, size)
// The built-in fleet as the new driving model's classes (#248), one per slot ("fleet_slot_<n>"): length and width from
// the body; it has no wheels, so the wheelbase and steering are vehicle_class.h's kUnknown* and the rest its defaults.
driving::VehicleClasses builtInDrivingClasses();

// How close you have to be to open a car door (possession's `board`, a trip's getting in). Measured rather than
// guessed: a walker sent to a parked car stops on the PAVEMENT, and the car is parked on the far side of the
// carriageway — 8.3 m off the street's centreline one way, the footway the other, about 20 m apart on a metro street
// with nothing wrong. Reaching a car you can see across the road is a person crossing it, so the reach is a street's
// width. Getting to the STREET is still the director's problem, which is the part that matters.
constexpr Real kBoardReach = 25.0;
// A walker's speed (m/s) before its own pace and what it rides on (Agent::speedFactor, CitySim::ridePace).
constexpr Real kWalkSpeed = 1.4;
// A WALKER TAKES THE BUS (ADR-0484) only when the ride, its walks and the mean wait come under this share of the walk:
// a clear win, not a coin toss. [~] An estimate.
constexpr Real kBusBeatsWalk = 0.8;
// A comfortable speed to come to rest in `dist` metres at `decel`: v = sqrt(2 decel dist), capped to `maxSpeed`; zero
// at or under the stop point. (A walker easing to a stop at a crosswalk's kerb end.)
double approachStop(double dist, double decel, double maxSpeed);

// A body some agent might sense this step (ADR-0063): its plan position, its
// elevation (bridges — the 2.5D sensor gates on height), and a STABLE id so an
// observer's memory can track it across steps. Sim agents use their agent index;
// host-injected external obstacles use -(1+k) for the k-th injected point.
struct SensedGhost {
    engine::Vec2 pos;
    Real elevation = 0;
    int id = -1;
};

// WHO WEIGHS A CHOICE (ADR-0680): for one person, each catalog row's weight (0 or less: not this). The brain's weighs
// by the person's meters through needs.lua `score`; CitySim::chooseActivity asks it once per choice.
class ActivityScorer {
public:
    virtual ~ActivityScorer() = default;
    virtual void score(const Agent& a, const std::string& want, const std::vector<int>& rows, std::vector<double>& weights) const = 0;
    // ...whether it weighs at all (false: the plain weighing, the rows' own refills; still asked the question below)
    virtual bool weighs() const { return true; }
    // ...and whether this person can get to a place in another part of the walks (ADR-0696): a part is a set of walks a
    // walker can get round (city_walk_points.h); someone who cannot leave theirs chooses only places in it
    virtual bool leavesPart(const Agent& a) const { (void)a; return true; }
    // ...and whether they left this place too lately to choose it again (ADR-0725; the visit history's)
    virtual bool leftLately(const Agent& a, PlaceId place) const { (void)a; (void)place; return false; }
};

class CitySim {
public:
    // THE PEOPLE ON THE BUSES (ADR-0484)
    const BusRiders& buses() const { return buses_; }
    BusRiders& busesMutable() { return buses_; }   // (a test putting someone aboard: test_city_cars.cpp)

    // `pedCount` agents on foot over the walk points of the road model handed in (setRoads first: city_walk_points.h), seeded by
    // `seed`. Deterministic (ADR-0002). Nobody is built driving: the cars are the driving's car entities (city_car.h;
    // ADR-0461, ADR-0462). No road model, or one with no walks: no spots, nobody.
    void build(int pedCount, uint32_t seed);

    // Adopt a fleet catalogue (vehicle_classes.lua, via the level's vehicle
    // recipes). Call BEFORE build(): drivers take their body at build time, so a
    // later call would leave the cars already on the road at the old sizes. An
    // empty table restores the built-in one. Slots wrap exactly as the built-in
    // table's do.
    void setFleet(std::vector<VehicleBody> fleet) { fleet_ = std::move(fleet); }
    int fleetSize() const {
        return fleet_.empty() ? vehicleFleetSize()
                              : static_cast<int>(fleet_.size());
    }
    // AMBIENT traffic and kerbside parking skip TRANSIT bodies. A bus is 11.4 m
    // and belongs to a route, not to a parking bay -- the moment it entered the
    // ordinary rotation it broke 692 parking-band checks, because one car in
    // thirteen became a bus and no bay is that long. The sim and the renderer
    // both go through this, so a body and its mesh can never disagree.
    // A test lab can put the bus in the ambient rotation (citysim.ambientBus) to drive it over every
    // road with the rest -- a wandering driver never parks, so the bay problem above does not arise.
    bool ambientBus = false;
    // UNDER A ROOF (ADR-0740): `tallest` > 0, the car is kept where only that much clears it (a garage deck): the deal
    // skips bodies taller -- a household that keeps its car in a garage has one that fits (Glenn, 2026-12-19: "meant
    // for cars and pickups, suvs and not small trucks"). None fits: the deal without the roof.
    // A HOUSEHOLD'S CAR (`household`, ADR-0741): never a company's vehicle (the step van, the box truck).
    int ambientSlotFor(int i, Real tallest = 0, bool household = false) const {
        const int n = fleetSize();
        if (n <= 0) return 0;
        if (ambientBus) return ((i % n) + n) % n;
        const auto usable = [&](int s2) {
            return !serviceVehicle(fleetBody(s2).type) && (tallest <= 0 || fleetBody(s2).height <= tallest) &&
                   !(household && fleetBody(s2).company);
        };
        int count = 0;
        for (int s2 = 0; s2 < n; ++s2)
            if (usable(s2)) ++count;
        if (count <= 0) return tallest > 0 || household ? ambientSlotFor(i) : ((i % n) + n) % n;   // (a fleet of only buses)
        int want = ((i % count) + count) % count;
        for (int s2 = 0; s2 < n; ++s2) {
            if (!usable(s2)) continue;
            if (want-- == 0) return s2;
        }
        return 0;
    }
    const VehicleBody& fleetBody(int slot) const {
        if (fleet_.empty()) return vehicleFleetBody(slot);
        const int n = static_cast<int>(fleet_.size());
        return fleet_[((slot % n) + n) % n];
    }

    // Advance by `dt` seconds; `hoursPerSecond` maps real time to the wrapping
    // in-world clock. Signals advance with it.
    void step(Real dt, Real hoursPerSecond = 1.0 / 3600.0);   // (real time by default: DayNightCycle::dayMinutes)

    // Median home->work travel time in SIM-SECONDS, measured over a sample in
    // assignPlaces. Multiply by the host's hoursPerSecond to get what a commute
    // costs in in-world HOURS — the number that says whether a day is livable
    // at this world's scale. 0 before assignPlaces runs.
    Real commuteSecondsMedian() const { return commuteSecondsMedian_; }
    // The same, on foot: a kilometre-scale walk is hours of world time. 0 when nobody has a routable commute.
    Real commuteSecondsWalk() const { return commuteSecondsWalk_; }
    // WHO IS ON SHIFT (storefronts stage 3, the OPEN signs): per place (by PlaceId), how many of the people who work
    // there are at work now -- a simulated agent by its own state, a dormant one by its schedule. `out` is resized to
    // `placeCount`. `only` (by PlaceId, non-zero = wanted) limits the count to those places: a dormant worker's
    // schedule costs a snapshot, and the island's few hundred thousand of them took ~180 ms a call.
    // Is this worker at work now? A simulated agent by its own state, a dormant one by its schedule (a snapshot,
    // ~0.75 us): the one test staffOnShift makes, for callers that spread it over frames.
    bool atWorkNow(const Agent& a) const { return a.activity == Agent::Activity::AtWork; }   // (the brain keeps `activity`)
    void staffOnShift(std::vector<uint16_t>& out, int placeCount, std::vector<uint16_t>* hired = nullptr,
                      const std::vector<uint8_t>* only = nullptr, PlaceId watch = kNoPlace,
                      std::vector<int>* watchers = nullptr) const;   // + who works at `watch` (opensigns? telemetry)

    // Tell the sim how fast its clock runs, BEFORE seeding it.
    //
    // step() supplies this per call, but seedFromSchedule happens before any
    // step, and scheduleSnapshot needs the rate to turn "how long a commute
    // takes in seconds" into "how much of the day it eats". Seeding without it
    // used the header default (0.05) against a level authored at 0.004, which
    // made the travel window 12.5x too wide and launched roughly three quarters
    // of the population onto the road at load.
    void setHoursPerSecond(Real h) { hoursPerSecond_ = h; }
    // THE WEATHER the city's trips set out in (ADR-0610, ADR-0611): the sim's own copy -- the sky's state, the hour's air
    // and the simulation's last field (its rain, cloud, wind and ground by place). Set between ticks -- the city's step
    // copies the sky's in (WeatherNow, WeatherField) unless a test holds its own -- and only read during one, so a plan
    // made in a tick reads one weather, whatever the threads. With no field (no simulation: the tests) it is the same
    // everywhere: `rainMmH` and `windMs` as given, the air's own temperature.
    struct Weather {
        int kind = 1;                     // engine::WeatherKind: 0 clear, 1 fair, 2 overcast, 3 storm
        engine::AirTemperature air;       // the hour's (a fair default: 15 C, no swing)
        std::shared_ptr<const engine::WeatherSim> field;
        float rainMmH = 0.0f, windMs = 0.0f;
        float sunY = 0.0f;                // the sun's height: its direction's up part (the sky's, ADR-0727)
        float humidity = 0.6f;            // relative humidity, 0..1, where there is no field (ADR-0728)
    };
    struct WeatherHere {
        float rainMmH = 0.0f, feelsLikeC = 15.0f;
        float sun = 0.0f;   // how much sun is on them: the sun's height (0 down .. 1 overhead) times the clear sky (ADR-0727)
        float humidity = 0.6f;   // relative humidity, 0..1 (ADR-0728; feelsLikeC has it in already)
    };
    void setWeather(Weather w) { weather_ = std::move(w); }
    // hold the weather as set (a test's): the sky's is not copied in
    void holdWeather(Weather w) { weather_ = std::move(w); weatherHeld_ = true; }
    bool weatherHeld() const { return weatherHeld_; }
    const Weather& weather() const { return weather_; }
    // the rain falling and how cold it feels at `at` (the wind chilling cold air)
    WeatherHere weatherAt(engine::Vec2 at) const;
    // PEOPLE GETTING WET (ADR-0616): how fast a person soaks and dries (wetness.lua `people`, handed in by the city's step)
    using PersonWetRules = engine::PersonWetRules;   // (sky/wetness.h: the one rule, the player's too)
    void setPersonWetRules(const PersonWetRules& r) { personWet_ = r; }
    const PersonWetRules& personWetRules() const { return personWet_; }
    // WHO IS UNDER COVER near the camera (the rain map's answer at their heads, read back from the GPU: CityRenderSystem):
    // set between ticks -- like the weather -- by agent id, and read by each tick's wetness until the next answers
    // replace it (or an empty one clears it). The input depends on where the camera is, as the near tier does; without
    // it (headless, no GPU) nobody is.
    void setCovered(std::vector<AgentId> covered) {
        covered_ = std::move(covered);
        std::sort(covered_.begin(), covered_.end());
    }
    // is it raining anywhere the sim's people are (the weather's rate, or any cell of its field)
    bool rainingAnywhere() const;
    double wetnessMs() const { return wetnessMs_; }   // stepWetness's time so far, ms (RT_DUMP_STATS, ADR-0617)
    std::size_t wetPeopleCount() const { return wetPeople_.size(); }
    // The clock's hour now (the level's start hour, at load).
    void setClock(Real hours) {
        clockHours_ = std::fmod(hours, Real(24));
        if (clockHours_ < 0) clockHours_ += 24;
    }
    Real hoursPerSecond() const { return hoursPerSecond_; }
    // A resting agent with nothing ahead of it in its day (hoursUntilRestEvent): never wakes by the clock.
    static constexpr Real kNoRestEvent = 1e9;


    // The hour this agent must LEAVE to arrive at departWork, at the current
    // clock rate. Wraps midnight: a long commute on a fast clock departs the
    // previous evening.
    // A NIGHT OUT (Glenn, 2026-10-06: "we would want restaurants and clubs and such for a night life"): whether
    // tonight -- noon to noon -- is one of this agent's nights out, and its evening if so: out between 18:30 and 21:00,
    // home two to five and a half hours later (by 02:30 at the latest). Its own bits and the night's number: a
    // different crowd every night, the same one for the same night. The share is the role's (ResidentRole::nightOutShare).
    bool eveningPlan(const Agent& a, Real& start, Real& end) const;
    // Whether tonight (noon to noon) is one of agent a's evening shifts (its role's side_job `nights`), and the shift's
    // hours if so.
    bool sideShiftTonight(const Agent& a, Real& start, Real& end) const;
    int sideJobs() const { return sideJobs_; }   // agents holding an evening job
    // ON A BOARD (activities.lua `ride`: a child skating round the block): what walker i rides on the trip it is on --
    // Ride::None on foot -- and the pace it rides at, times its walking speed (1 on foot).
    Ride rideOf(int agentIndex) const;
    Real ridePace(const Agent& a) const;
    Real departWorkHour(const Agent& a) const {
        const Real travel = (a.awayCommuteSeconds > 0 ? a.awayCommuteSeconds : a.commuteSeconds) *
                            (hoursPerSecond_ > 0 ? hoursPerSecond_ : 0.0);
        Real h = std::fmod(a.departWork - travel, 24.0);
        if (h < 0) h += 24.0;
        return h;
    }
    // PHASE TIMINGS (print-only, 2026-09-17). Where the milliseconds actually
    // go per step. Capping the sensing radius query changed nothing at 50k,
    // which killed two successive guesses about the hot path -- so measure it
    // rather than read the code and conclude. Microseconds, accumulated since
    // the last resetPhaseTimes().
    struct PhaseTimes {
        double rehash = 0, activeList = 0, goals = 0,
               sensedBuild = 0, gaps = 0, advance = 0, total = 0;
        // advance split five ways: the movement loop, the car pair check,
        // the two WHOLE-POPULATION loops, the 6-pass overlap relaxation,
        // and the tail.
        double advMove = 0, advPairs = 0, advPop = 0, advSolver = 0;
        int steps = 0;
        // ...and what the relaxation had to do, summed over the steps: the walkers it ran over, of them held waiting
        // (at a kerb for a signal, or for a gap), and the neighbours gathered for them (RT_DUMP_STATS)
        uint64_t solverWalkers = 0, solverWaiting = 0, solverNeighbours = 0, solverPasses = 0;
    };
    const PhaseTimes& phaseTimes() const { return phase_; }
    void resetPhaseTimes() { phase_ = PhaseTimes{}; }

    Real timeOfDay() const { return clockHours_; }
    Real seconds() const { return simSeconds_; }   // monotonic sim clock (memory time base)
    const std::vector<Agent>& agents() const { return agents_; }
    // THE PEOPLE OUT ON THE STREET as of the last tick (walking, or standing outside), ascending: what a drawer walks
    // instead of agents() (ADR-0499; it was the K tier)
    const std::vector<int>& streetAgents() const { return street_; }
    // THE GPU CROWD'S FEED: the agents whose far trip may have changed since the last take (a tier change, a far
    // tick, a wake) -- a drawer re-reads just those. `all` set: re-read everyone (the list overflowed, untaken).
    void takeCrowdChanges(std::vector<int>& out, bool& all) {
        out.swap(crowdDirty_);
        crowdDirty_.clear();
        all = crowdDirtyAll_;
        crowdDirtyAll_ = false;
    }
    int walkerFile(const Agent& a) const;       // which file across the pavement a walker keeps (0 = by the kerb)
    engine::Real walkerVerge(const Agent& a) const;   // ...as its distance in from the kerb
    const WalkPointMap& walkPoints() const { return walkPoints_; }
    // The walk point of place `id` (assignPlaces gives each place's door its own); -1 none.
    int placePoint(PlaceId id) const {
        return id < placePoint_.size() ? placePoint_[static_cast<std::size_t>(id)] : -1;
    }
    // RT_TRAFFIC_DEBUG: why a walker last stood still (1 kerb gap, 2 signal line, 3 a car body, 4 its leader) and
    // its follow gap -- the "spawn point" heaps. A CAR's (#218, the lab's mid-turn freezes): 10 a crash hold, 11 a red,
    // 12 a crossing car in the box, 13 oncoming (a turn), 14 no exit room, 15 its lane leader, 16 a body in the wedge,
    // 17 a person seen, 18 its tether, 19 a speed cap (bend, junction pace)
    int holdWhyOf(int i) const { return i >= 0 && i < static_cast<int>(holdWhy_.size()) ? holdWhy_[static_cast<std::size_t>(i)] : 0; }
    // (the walker's own entry: advance runs for many walkers at once, the list sized before them, ADR-0567)
    void holdWhy(const Agent& a, uint8_t why) const {
        const std::size_t i = static_cast<std::size_t>(&a - agents_.data());
        if (i < holdWhy_.size()) holdWhy_[i] = why;
    }
    mutable std::vector<uint8_t> holdWhy_;
    std::vector<int> solverFrom_, solverNbr_;   // the overlap solver's neighbours, gathered once a tick (advance), by slot
    // ...and the slots (ADR-0530): the agent of each, each agent's (-1: none this tick), and their points in the passes
    std::vector<int> relaxIds_, relaxSlotOf_;
    std::vector<Vec2> relaxPos_;
    std::vector<uint32_t> relaxMoved_, relaxLooked_;   // each slot's last move, each pair's last look (the move count)

    // THE BRAIN'S NEAR RING (ADR-0493): its people are near inside pedPromoteRadius of the player, far beyond
    // pedDemoteRadius (the level's own numbers; they were the old K tier's ring)
    Real pedPromoteRadius = 280.0;
    Real pedDemoteRadius = 350.0;

    // THE PLAYER'S PLACE, fed by the host each fixed step: the centre of the brain's near ring. None: headless.
    // TICK CADENCE (P8.2e). The sim owns how often it advances — the caller
    // only hands it elapsed time. `seconds` 0 = every call (historical, and
    // what every existing level/test relies on); 1/30 = tick at 30 Hz,
    // advancing by everything banked since the last tick. This used to live in
    // the render bridge, which meant a system's cadence was decided one layer
    // above the state it governs; the V tier's own bucket phase then quietly
    // disagreed with it (see docs/piedmont-p8-report.md).
    void setTickPeriod(Real seconds) { tickPeriodSeconds_ = seconds; }
    // The drawn junction MOUTH sits at the widest arm's half-width PLUS the
    // sidewalk band (the road mesher trims every street body there and paints
    // the zebra just past it). Set before build(); 0 keeps the carriageway-only
    // box (headless sims with no drawn roads).
    void setJunctionPad(Real metres) { junctionPad_ = metres < 0 ? 0 : metres; }
    Real tickPeriod() const { return tickPeriodSeconds_; }
    // Sim seconds banked since the last tick — what a renderer extrapolates
    // poses by so traffic stays smooth at rates below the frame rate.
    Real secondsSinceTick() const { return sinceTick_; }
    // Whether the last step() ticked (its cadence came due): the walker entities' plans moved only then (ADR-0526)
    bool tickedLastStep() const { return tickedLastStep_; }
    // The sim's time of day. Two runs can only be compared at the SAME sim
    // hour: the workload (who is commuting, who is parked, and therefore who
    // sits in the player's bubble) swings enormously across the day, and a
    // slower run reaches a given hour later in wall time.
    Real clockHours() const { return clockHours_; }

    void setTierCenter(engine::Vec2 c) { tierCenter_ = c; haveTierCenter_ = true; }
    void clearTierCenter() { haveTierCenter_ = false; }
    // The bubble centre the render bridge also distance-culls scenery against.
    engine::Vec2 tierCenter() const { return tierCenter_; }
    bool hasTierCenter() const { return haveTierCenter_; }


    // Agent indices whose grid cell falls within `radius` of `pos`: a SUPERSET
    // by cell coverage, sorted ascending — callers apply exact predicates (the
    // physics bridge's possess ring uses this instead of a full agent scan).
    // Positions are exact for V agents and at most a step's drift stale for K.
    void queryAgentsNear(engine::Vec2 pos, Real radius,
                         std::vector<int>& out) const {
        grid_.query(pos, radius, out);
    }


    // GO INSIDE (ADR-0091). A place is somewhere people are hidden from the
    // street while they are in it — pedVisible() is false for a still agent
    // that is indoors, so its body is reaped and it is simply "in there" until
    // it comes out. The director decides it has arrived; the engine has no
    // opinion about doors.
    void setAgentIndoors(int agentIndex, bool inside) {
        if (agentIndex < 0 || agentIndex >= static_cast<int>(agents_.size()))
            return;
        Agent& a = agents_[static_cast<std::size_t>(agentIndex)];
        a.indoors = inside;
        if (inside) {
            a.moving = false;
            a.speed = 0;
            a.route = engine::roads::WalkRoute{};
            a.leg = 0;
            a.distOnLeg = 0;
            a.state = Agent::State::Resting;
            a.tethered = false;
        }
    }

    // A FEW STEPS OFF THE PATHS (ADR-0415 as built: the trip lab's person from their front door to their car, from
    // the car to a door beside it). A walker at rest, not under way, is moved straight toward `to` at `speed` for
    // `dt` seconds, facing the way it goes; true once it is there. The paths are a walker's only way about otherwise:
    // a walk of twenty metres along its own pavement to a car behind it was routed across the street, along the far
    // pavement and back. The caller keeps it short (within kBoardReach) and clear of the carriageway.
    bool stepAgentToward(int agentIndex, engine::Vec2 to, Real speed, Real dt) {
        if (agentIndex < 0 || agentIndex >= static_cast<int>(agents_.size())) return false;
        Agent& a = agents_[static_cast<std::size_t>(agentIndex)];
        if (a.moving) return false;
        a.indoors = false;
        a.state = Agent::State::Walking;
        const engine::Vec2 d = to - a.pos;
        const Real L = d.length(), step = speed * dt;
        if (L <= step) {
            a.pos = to;
            a.speed = 0;
            a.state = Agent::State::Resting;
        } else {
            a.heading = d * (1.0 / L);
            a.pos = a.pos + a.heading * step;
            a.speed = speed;
        }
        grid_.place(agentIndex, a.pos);
        return L <= step;
    }

    // Hand an agent's PLAN to a director (ADR-0091). Idempotent; -1 or an
    // out-of-range index is a no-op. Turning it off returns the agent to its
    // schedule from wherever it is standing.
    // (a brain resident stays directed: the brain is their director, and the goal table must never wake on them when
    // a possession lets go)
    void setAgentDirected(int agentIndex, bool on) {
        if (agentIndex < 0 || agentIndex >= static_cast<int>(agents_.size())) return;
        Agent& a = agents_[static_cast<std::size_t>(agentIndex)];
        a.directed = on || a.brainOwned;
    }
    bool agentDirected(int agentIndex) const {
        return agentIndex >= 0 && agentIndex < static_cast<int>(agents_.size()) &&
               agents_[static_cast<std::size_t>(agentIndex)].directed;
    }

    // Mark an agent as host-driven (the player): the sim won't run its AI brain.
    void setPlayerControlled(int agentIndex, bool on) {
        if (agentIndex >= 0 && agentIndex < static_cast<int>(agents_.size()))
            agents_[agentIndex].playerControlled = on;
    }

    // Tether a planner ghost to its physical car (ADR-0062): the ghost holds
    // whenever it is more than `maxLead` metres from `anchor` (the car's real
    // position, re-fed each step). Determinism holds for an identical call
    // sequence — the host owns whatever nondeterminism it feeds in.
    Real rememberSeconds = 600.0;   // how long someone near you stays exact once you have gone (0: off)
    void setAgentTether(int agentIndex, engine::Vec2 anchor, Real maxLead) {
        if (agentIndex < 0 || agentIndex >= static_cast<int>(agents_.size())) return;
        Agent& a = agents_[agentIndex];
        a.tethered = true;
        a.tetherAnchor = anchor;
        a.tetherLead = maxLead;
    }
    void clearAgentTether(int agentIndex) {
        if (agentIndex < 0 || agentIndex >= static_cast<int>(agents_.size())) return;
        agents_[agentIndex].tethered = false;
    }

    // (The street map's look-ups a walk started and ended by -- walkStartNode, kerbSideLink, kerbLinkNear -- went with
    // the street map's walking in #306 piece 6 W3: a walk starts and ends where the road model joins a point to its walks,
    // RoadModel::walkJoinNear, ADR-0468.)

    // SEND AN AGENT TO A WORLD POSITION (possession, ADR-0079; the agent brain's walks, ADR-0441): a walk route over the
    // road model's walks (findWalkRoute, ADR-0467) from where the walker is to `dest`, each end joined to the walks from
    // its point (walkJoinNear: a director's destination states nothing; the brain's are its places' stands, themselves
    // put on their sidewalks from their stated frontage). Under way, it starts from the point on its route it stands at
    // (the errand changes the plan, never the pose). False when out of range, when either end joins no walk or no route
    // leads there: the agent keeps its current plan (nothing is changed before the route is found).
    // `fromAt` / `toAt`: where the walk's start / end states it joins the walks (a car park stall's aisle path,
    // ModelDriveway::walkAt); null or stating nothing, joined by position (walkJoin).
    bool sendAgentTo(int agentIndex, engine::Vec2 dest, const engine::StatedFrontage* fromAt = nullptr,
                     const engine::StatedFrontage* toAt = nullptr);
    // The `k` spots nearest `p`, nearest first. Linear scan + partial sort: a director's command, not a per-frame path.
    std::vector<int> nearestNodesTo(engine::Vec2 p, int k) const { return walkPoints_.nearestNodes(p, k); }
    // THE WALK FROM SPOT `from` TO SPOT `to` (the one router, findWalkRoute, between their points on the walks): not
    // found when either is out of range or no route leads there.
    engine::roads::WalkRoute pointRoute(int from, int to) const;

    // Sample agent `agentIndex`'s current route as a polyline, ~`step` metres apart, from the start of its route to its
    // end, each point where refreshPose would put it (its file across the walk included). Empty when it has none.
    std::vector<engine::Vec2> lanePath(int agentIndex, Real step = 3.0) const;
    // THE WAY AN AGENT WILL BE POSED (ADR-0415, the trip lab's line): a copy of agent `agentIndex` moved along its
    // route `step` metres at a time, from where it is to where the route ends, each copy placed by refreshPose, the one
    // rule that places a walker on its walk. `visit` sees each copy in turn (the first where it is). Nothing changes.
    void walkPoses(int agentIndex, Real step, const std::function<void(const Agent&)>& visit) const;

    // THE WALK ROUTE'S GEOMETRY (W3). A step's length: along its walk, then across the gap to the next step's start.
    Real legLength(const Agent& a, int leg) const;
    // Metres of the route still to walk from where the agent is.
    Real routeLeft(const Agent& a) const;
    // Is `a` on a crossing at `d` metres into its step, or stepping on or off one?
    bool onCrossingNow(const Agent& a, Real d) const;
    // `p` eased round any car whose body lies on it, for a walker going `dir` (a walker crossing past a car standing over
    // the way goes round its end, one walking along it round its side).
    engine::Vec2 roundCars(engine::Vec2 p, engine::Vec2 dir) const;
    // Drops a route's corner stubs: short corner pieces off the line between their neighbours (a walker cuts across).
    void dropCornerStubs(engine::roads::WalkRoute& route) const;
    // One walk step at `d` metres along it (clamped), in the walker's own file across it, and its heading.
    engine::Vec2 stepPoint(const Agent& a, int leg, Real d, engine::Vec2* dir) const;
    // The walker's file on a step at `d` metres along it: metres off the walk's line, + away from the road (0 off a
    // street's stretch), eased in and out where the step meets a crossing or the other side.
    Real fileAt(const Agent& a, int leg, Real d) const;
    // The side of the road step `leg` is a street stretch on, as walked (0: a corner, a crossing, out of the route).
    int8_t stretchSide(const Agent& a, int leg) const;
    // How many metres of a step's end (or start) a walker eases over onto the next one (a metre at most on a crossing).
    Real handoverEase(const Agent& a, int leg) const;
    // Where a step of `a`'s route is at `d` metres from its start (along its walk, then across the gap to the next
    // step's start), and which way it runs there (on the walk's line: no file across it). Round a handover between
    // steps whose ends do not meet it eases from the one line onto the next (no loop at a corner).
    engine::Vec2 routePoint(const Agent& a, int leg, Real d, engine::Vec2* dir = nullptr) const;
    engine::Vec2 routeLinePoint(const Agent& a, int leg, Real d, engine::Vec2* dir) const;   // (on the walks: no lead in or out)
    static constexpr Real kLeadMost = 15.0;   // the farthest a walk eases on or off the walks (m)
    // Moves the agent `metres` on along its route (no rule applied: the far tier's glide, a pose preview); true once
    // past its end, `stopShort` holding it that many metres before the end instead.
    bool glideAlong(Agent& a, Real metres, Real stopShort = -1) const;
    // Is the agent on a route with steps left (moving, leg in range)?
    static bool onRoute(const Agent& a) {
        return a.moving && a.route.found && a.leg >= 0 && a.leg < static_cast<int>(a.route.steps.size());
    }
    // WHERE A POINT JOINS THE WALKS for a walker (RoadModel::walkJoinNear over the walker's open walks): false when the
    // sim holds no road model, or the point joins none. `part`, when asked: the part of the walks a walker can get round
    // (reachableWalks) that the walk joined is in: a walk from there reaches only its own part (an island's towns are a
    // part each). The brain's people are counted by it (brainPeopleFromHouseholds, ADR-0563).
    bool walkJoin(engine::Vec2 p, engine::WalkPoint& out, uint32_t* part = nullptr) const;


    // NO DAY SCHEDULE (citysim.schedule = false; the trip lab, ADR-0415): everyone is seeded at home -- a car owner's
    // car parked outside, the person indoors -- and held there for a director (`directed`), going only where they are
    // sent. Set before seedFromSchedule.
    void setDaySchedule(bool on) { daySchedule_ = on; }
    bool daySchedule() const { return daySchedule_; }
    // THE DRIVING (#234; a level that names citysim.drivingRules): on, the sim holds a driving::Driving and ticks it once
    // per sim tick. Until startDrivingV2 begins it, it ticks an empty world. Off drops it.
    void useDrivingV2(bool on) { if (on) drivingV2_.emplace(); else drivingV2_.reset(); }
    // ...and the kinds of vehicle it knows (#248: one class per fleet class, read with the fleet). No-op under v1.
    void setDrivingVehicleClasses(driving::VehicleClasses c) { if (drivingV2_) drivingV2_->setVehicleClasses(std::move(c)); }
    // THE LEVEL'S ROAD MODEL (ADR-0480): its built model (engine::LevelRoadModel::builtCity; its lane level holds the
    // walks people walk by and the lanes the cars drive), handed over on EVERY level with a lane-built city, whether or not
    // the level drives, and held here for as long as the sim and the driving read it, with the one line that says what it
    // holds and where it came from (the load's log, `lanegraph?`). Where the level drives, the driving is made again on
    // it, keeping its vehicle classes; it has no cars yet, so nothing else is lost. Null: the level has no built model.
    void setRoads(std::shared_ptr<const engine::RoadModel> roads, std::string report);
    const engine::RoadModel* roads() const { return roads_.get(); }
    const engine::roads::RouteWalker& walker() const { return walker_; }   // (people on foot, as the router sees them)
    const engine::ReachableParts& walkParts() const { return walkParts_; }   // (...and the parts of the walks they can get round)
    const std::string& roadsReport() const { return roadsReport_; }
    // The new model, read-only; null when the level drives v1.
    const driving::Driving* drivingV2() const { return drivingV2_ ? &*drivingV2_ : nullptr; }
    // ...and to place, send and carry cars of its own in (the near tier, city_near.h; ADR-0447). Null under v1.
    driving::Driving* drivingV2Mutable() { return drivingV2_ ? &*drivingV2_ : nullptr; }
    // WRITTEN BEFORE EACH TICK OF THE NEW MODEL (ADR-0447): where each car physics carries really is (the near tier's
    // Driving::carriedAt). Empty: nothing. One hook; a second setter replaces the first.
    void setBeforeDriving(std::function<void(driving::Driving&)> hook) { beforeDriving_ = std::move(hook); }
    // THE NEW MODEL BEGINS (#255, ADR-0453; city_driving.h): reads the rule set `rulesFile` and gives it to the model,
    // then makes `cars` cars that drive round for ever (the level's citysim.cars; city_car.h CityCarRoams), entities of
    // `world` with nobody in them, each numbered by nextCarNumber, drawn as the fleet slot the sim deals that number
    // (ambientSlotFor) and driven as that slot's driving class (`classOfSlot`: per slot, an index into the model's
    // vehicle classes, or -1 for the first); and the hand-over puts them down and sends them on trips from then on.
    // False, with the reason in `report`, when there is no new model or the rule set is refused; then nothing is made.
    // On success `report` says what was done. Call once, after build.
    bool startDrivingV2(engine::World& world, const std::string& rulesFile, int cars, const std::vector<int>& classOfSlot,
                        std::string* report);
    // THE NEXT FREE CAR NUMBER: past every row of the vehicle list and every car entity of `world` (city_car.h).
    uint32_t nextCarNumber(engine::World& world) const;
    // The hand-over's side of it: counts, costs, the measurements (`driving?`).
    const DrivingHost& drivingHost() const { return drivingHost_; }
    // WHERE THE CITY'S BODIES ARE EACH FIXED STEP (city_poses.h, ADR-0454): the car entities' CityCarPose, the walkers'
    // poses, and the ground and the drawn models' body facts they stand on and are fitted with.
    CityPoses& poses() { return poses_; }
    const CityPoses& poses() const { return poses_; }
    // THE ONE WAY THE PLAYER TAKES A CAR ENTITY (city_car.h; ADR-0455), with the key or by sitting in a car of the near
    // tier: whoever's it is, a lane car or a Jolt car. A household's car is told to the brain (CityBrain::takenByPlayer:
    // off the driving's road, its driver put out on the kerb side, the household told); one that drives round for ever
    // is told to the hand-over (DrivingHost::takenByPlayer: its trip ended, off the road, never sent again). Either way
    // CityCarLink::away says from then that the player has it. False: no such car, the player has it already, it is
    // nobody's to take (a test bed's car), or its owner refused (an outsider is in it). Defined in city_car.cpp.
    bool playerTakesCar(engine::World& world, engine::Entity car);
    // ...AND THE ONE WAY IT IS GIVEN BACK (#293), once it is no Jolt car any more (the near tier retires it when the
    // player has left it and it has stopped): the household has it again where it stands (CityBrain::carLeftAt). False:
    // the player does not have it, or it is not a household's (a car that drove round for ever is not given back yet).
    bool playerLeftCar(engine::World& world, engine::Entity car);
    // THE RESIDENTS WITH THE AGENT BRAIN (ADR-0441, ADR-0443; city_brain.h, where these are defined): the level's
    // markers, its residents and the households whose cars they share, driven by the brain library over this sim's
    // walking and the new driving. Call once, after startDrivingV2 has succeeded. False, with the reason in `report`,
    // when it cannot be set up; then the level has no such residents. `classOfSlot` as startDrivingV2's. The
    // households' cars are entities of `world` (ADR-0444; city_car.h). brain(): null when there is none.
    bool startBrain(engine::World& world, const std::vector<engine::CityMarker>& markers,
                    const std::vector<engine::CityResident>& residents, const std::vector<engine::CityHousehold>& households,
                    const std::vector<int>& agentOf, const std::vector<int>& classOfSlot, std::string* report,
                    bool drivableSpacesOnly = false, const PlaceMap* places = nullptr);
    CityBrain* brain() const { return brain_.get(); }
    // A DIRECTOR TAKES ONE OF THE BRAIN'S PEOPLE OVER, OR LETS THEM GO (ADR-0443; the possession channel,
    // city_possess.cpp): the brain's `possessed` state holds them (their intent kept, nothing moving them on) until
    // `on` is false, when they plan again from where they stand. Nothing happens for an agent the brain does not own.
    void brainNoteHeld(int agent, bool on);
    // Does this agent drive one trip straight into the next (a roaming role's day)?
    bool roams(const Agent& a) const { return a.role < roles_.roles.size() && roles_.roles[a.role].day.roam; }


    // Why is this agent standing still? The question splits in two: advance()
    // was never called (a guard above the call site), or it ran and something
    // inside clamped the motion to zero. These three answer it.
    // How many agents the ADR-0062 leash held this tick, across the whole city.
    // A city where this sits above zero for minutes has people stranded in it —
    // the ghost cannot advance and the body cannot catch up — and that is the
    // one number that says so without possessing anybody.
    int tetherHeld() const { return tetherHeld_; }

    bool steppedLastTick(int i) const {
        return i >= 0 && i < static_cast<int>(advancedLast_.size()) &&
               advancedLast_[static_cast<std::size_t>(i)] != 0;
    }
    Real gapOf(int i) const {
        return i >= 0 && i < static_cast<int>(gaps_.size())
                   ? gaps_[static_cast<std::size_t>(i)] : Real(-1);
    }
    Real minGapOf(int i) const {
        return i >= 0 && i < static_cast<int>(minGaps_.size())
                   ? minGaps_[static_cast<std::size_t>(i)] : Real(-1);
    }

    // THE TRAINS (rail_sim.h; the one-brain plan step 4f): the level's service on its tracks, run by the city -- headless
    // and far from the player as well as near -- and drawn by the train system. Set by the host before build; kept across
    // a rebuild (the stations are re-pinned to the new streets).
    void setRail(const std::vector<engine::RailTrack>& tracks);
    const RailSim& rail() const { return rail_; }
    // WHO RIDES THEM (city_rail_riders.h): the brain's people, carried between two stations' ways in
    const TrainRiders& trainRiders() const { return trainRiders_; }
    // THE TRANSIT TIMETABLE the brain plans rides by: the bus lines (city_buses.h), then the rail lines. A line's
    // `source` is its index in its own network.
    const TransitTimetable& transit() const { return transit_; }
    // Is this pedestrian ON THE STREET to be drawn (and given a body)? A
    // walker, someone pausing outside -- not someone indoors, in a car, or far. The walker system and the renderer both ask.
    bool pedVisible(int i) const;
    // THE ROLES (city_roles.h): every resident's day is its role's, built by buildDayTable from the catalog
    // (roles.lua at level load; defaultRoleCatalog otherwise). Re-seats every agent on its new table.
    void setRoleCatalog(RoleCatalog c);
    const RoleCatalog& roles() const { return roles_; }
    // THE PLACE KINDS (place_kinds.h): places.lua at level load, defaultPlaceKindCatalog otherwise. The PlaceMap's kind
    // indexes and tag bits are this catalog's: set it before the places are given their kinds.
    void setPlaceKinds(PlaceKindCatalog c) { placeKinds_ = std::move(c); }
    const PlaceKindCatalog& placeKinds() const { return placeKinds_; }
    // WHO LIVES HERE (people.lua): ages, life stages and household types; assignPlaces fills the dwellings with them.
    void setPeople(PeopleCatalog c) { people_ = std::move(c); }
    const PeopleCatalog& people() const { return people_; }
    // HOW TALL agent i is drawn against a grown adult (people.lua band heights, by age): 1 for anyone the plan did
    // not make (a bus or cab driver)
    Real bodyScale(int agentIndex) const {
        if (agentIndex < 0 || agentIndex >= static_cast<int>(agents_.size())) return 1.0;
        const Agent& a = agents_[static_cast<std::size_t>(agentIndex)];
        return a.stage < 0 ? 1.0 : static_cast<Real>(people_.heightAt(a.age));
    }
    // The households assignPlaces housed the agents in (Agent::household indexes it), and what it came to.
    const HouseholdPlan& households() const { return households_; }
    std::string populationLine() const { return describePlan(people_, households_); }
    // THE COMMUTES (ADR-0573), in words: the cars drawn and those with a space, and the workers -- in their own town or
    // another, of those in another town how many have no car and their median commute (minutes), and how many could
    // go only by car
    std::string commuteLine() const;
    // Agents assignPlaces could give no household (more people than the housing holds, an authored count), drivers
    // of buses and cabs aside: they take a home by floor area, as everyone did before households.
    int unhousedCount() const { return unhoused_; }
    // One role's table replaced outright (a level script's own day for it); false when the role is unknown.
    bool setRoleTable(const std::string& role, GoalTable t);
    // Places people go out to (everything but homes), for outings and lunch.
    struct Venue {
        PlaceType type = PlaceType::Shop;
        int node = -1;
        engine::Vec2 door;
        Real openHour = 0, closeHour = 24;
        int16_t kind = -1;    // Place::kind (placeKinds()), and its tags
        uint32_t tags = 0;
        PlaceId place = kNoPlace;
        // THE HOURS SOMEBODY WORKS THERE (bit h: someone hired there is at work at h:30; indexVenueStaffing). A shop,
        // cafe, restaurant, bar, club or supermarket nobody is on shift at is CLOSED to customers, whatever its hours
        // say (Glenn's OPEN signs, made true). All bits set: not gated (a park, a civic hall, a place nobody was hired at).
        uint32_t staffed = 0xFFFFFFu;
        bool openAt(Real h) const {
            const int hr = static_cast<int>(std::floor(std::fmod(h + 24.0, 24.0))) % 24;
            if (!(staffed >> hr & 1u)) return false;
            if (openHour == closeHour) return true;
            if (openHour < closeHour) return h >= openHour && h < closeHour;
            return h >= openHour || h < closeHour;
        }
    };
    const std::vector<Venue>& venues() const { return venues_; }
    // How many agents assignPlaces made students (0 without a campus with a residence and a teaching hall).
    int studentCount() const { return students_; }
    // Does this agent's role spend the day OUT, not at work (its roles.lua agenda goes nowhere near work: a child,
    // someone at home, the retired)?
    bool daysOut(const Agent& a) const {
        return a.role < roles_.roles.size() && !roles_.roles[a.role].day.goesToWork();
    }
    // A student: a resident of a hall's beds (people.lua's stage with beds) with a class to go to.
    bool isStudent(const Agent& a) const {
        return a.stage >= 0 && people_.stages[static_cast<std::size_t>(a.stage)].beds && a.workPlace != kNoPlace;
    }
    void setActivityCatalog(ActivityCatalog c) { catalog_ = std::move(c); }
    const ActivityCatalog& activityCatalog() const { return catalog_; }
    // THE ONE CHOOSER (ADR-0680): the catalog's rows this person may take (the row's `only_for` / `not_for` roles) that serve
    // `want` -- a meter's name: the rows that refill it; an activity's name: that row; "any": every row that refills
    // something -- with a site open to them now (tryActivity's rules: hours, distance, who). A `first` row with a site
    // is taken outright; else each row is weighed (`scorer`; none: the sum of its refills) -- once, however many sites it has --
    // and one drawn by weight. Its site is booked (tripVenue / tripSeat / a session) and its node returned;
    // -1: nothing.
    // `why`, when given: the choice told in a line -- each row with a site, its weight and sites, and the one drawn.
    int chooseActivity(Agent& a, int origin, const std::string& want, const ActivityScorer* scorer, std::string* why = nullptr);
    // May this agent's role take this row (`only_for` / `not_for`)?
    bool rowFor(const Agent& a, const ActivityDef& d) const;
    const std::string& roleName(const Agent& a) const;
    // Debug: agent i's follow gap and its minimum (computeGaps), +inf with no leader.
    Real debugGap(int i) const { return i >= 0 && i < static_cast<int>(gaps_.size()) ? gaps_[static_cast<std::size_t>(i)] : -1; }
    Real debugMinGap(int i) const { return i >= 0 && i < static_cast<int>(minGaps_.size()) ? minGaps_[static_cast<std::size_t>(i)] : -1; }
    // ACTIVITY SPOTS (activities.h; the seats were the first kind -- the furniture library, M5; Glenn: benches you can
    // sit on, and so can everyone else): one per place a body does something, its point, the way it faces, its
    // height (a seat's hip), the path node it is reached from (setSpots finds it), what it is (kind), where it is
    // (tags: campus, park, sports -- set once the places are known) and who holds it.
    struct ActivitySpot {
        engine::Vec2 pos, face{0, 1};
        Real hip = 0.45;
        int node = -1;
        // which spot it is in the world's spot book (ADR-0576): a prefab copy's seat or a furniture piece's spot, as the
        // load or the build named it; a spot of the city's own (a rim, a loop's start) is numbered in this list
        engine::SpotKey key;
        uint32_t slot = 0;   // ...and its slot there (SpotBook::slotOf), set by setSpots
        SpotKind kind = SpotKind::Sit;
        uint32_t tags = 0;
        int loop = -1;     // a Jog spot: the loop it runs (setLoops) and where on it the run starts (m)
        Real loopS = 0;
    };
    // LOOPS to run (a track): closed polylines. A Jog spot names one; a jogger runs it from the spot's place.
    void setLoops(std::vector<std::vector<engine::Vec2>> loops);
    int loopCount() const { return static_cast<int>(loops_.size()); }
    Real loopLength(int loop) const;
    engine::Vec2 loopPoint(int loop, Real s, engine::Vec2* tangent = nullptr) const;
    // The spot agent i is USING right now (phase 2: sitting, standing, running its loop), else nullptr.
    const ActivitySpot* usingSpot(int agentIndex) const;
    // AREAS a group activity happens on (a pitch): kind, tags, centre, long axis (unit), half length and width, and
    // the node it is reached from (setAreas finds it, within 150 m).
    struct ActivityArea {
        std::string kind;
        uint32_t tags = 0;
        engine::Vec2 center, axis{1, 0};
        Real halfL = 0, halfW = 0;
        int node = -1;
    };
    void setAreas(std::vector<ActivityArea> areas);
    const std::vector<ActivityArea>& areas() const { return areas_; }
    // A SESSION: one group activity running on an area -- gathering its players, then running (zones swapped at
    // half time), then ending (its players walk off). Dead once its last player has gone.
    struct Session {
        enum class State : uint8_t { Gathering, Running, Ending, Dead };
        int def = -1, area = -1;
        State state = State::Gathering;
        double gatherUntil = 0, startedAt = 0, endAt = 0;   // clockTotalHours_
        bool swapped = false;
        std::vector<int> members, roles;   // agent index, its role
        // where on its area it is (a ring's middle, a pair's midpoint; the area's centre for a roaming game) and its
        // own axis (the pair's line)
        engine::Vec2 center{0, 0}, axis{1, 0};
        Formation formation = Formation::Roam;   // the definition's
        int roleCount(int role) const;
    };
    const std::vector<Session>& sessions() const { return sessions_; }
    using SeatSpot = ActivitySpot;   // the name the seats grew up with
    void setSpots(std::vector<ActivitySpot> spots);
    void setSeats(std::vector<SeatSpot> seats) { setSpots(std::move(seats)); }
    const std::vector<ActivitySpot>& spots() const { return seats_; }
    // WHO IS ON A SPOT (ADR-0576): the world's spot book, shared with the player (and the prefabs' and furniture's
    // offers); the sim has one of its own until the city's build hands it the world's
    void setSpotBook(std::shared_ptr<engine::SpotBook> book) { if (book) book_ = std::move(book); }
    // ...and a bus's seats, for its riders to book (ADR-0577; the drawing's models have them)
    void setBusSeats(std::function<const SeatPlan*(engine::Entity bus)> plan) { buses_.setSeats(book_, std::move(plan)); }
    // ...and a train's coaches' (the train system's meshes have them)
    void setTrainSeats(std::function<const SeatPlan*(int train)> plan) { trainRiders_.setSeats(book_, std::move(plan)); }
    engine::SpotBook& spotBook() const { return *book_; }
    bool spotFree(int spot) const { return spotHolder(spot) == engine::SpotBook::kFree; }
    int spotHolder(int spot) const {
        return spot >= 0 && spot < static_cast<int>(seats_.size()) ? book_->holderAt(seats_[static_cast<std::size_t>(spot)].slot)
                                                                     : engine::SpotBook::kFree;
    }
    const std::vector<SeatSpot>& seats() const { return seats_; }
    // A free spot answering `q` from `here`, reserved for agent `a`; -1 none. The one picker every goal goes through.
    int pickSpot(Agent& a, engine::Vec2 here, const ActivityQuery& q);
    // ...for agent `agentIndex` (a test standing in for one of the city's people arriving): -1 none
    int pickSpotFor(int agentIndex, engine::Vec2 here, const ActivityQuery& q) {
        return agentIndex >= 0 && agentIndex < static_cast<int>(agents_.size()) ? pickSpot(agents_[static_cast<std::size_t>(agentIndex)], here, q) : -1;
    }
    // The agent's seat while it is SITTING on it (seatPhase 2 on a Sit or Lie spot), else nullptr: the renderer and
    // the walker system draw a seated body there. A jogger is not seated: it is drawn on the move where it runs.
    const SeatSpot* seatedOn(int agentIndex) const;
    // HOW A RESTING BODY IS HELD, for whoever draws it: on a seat (a bench, a chair, a fountain's rim: `hip` is world
    // Y), or in its place in a group on the grass -- sitting on the ground or lying there (`hip` 0: the drawer puts
    // it on the ground under `pos`). False for a body on its feet (walking, standing, running about).
    struct RestPose {
        enum class Kind : uint8_t { Seat, SitGround, Lie };
        Kind kind = Kind::Seat;
        engine::Vec2 pos, face{0, 1};
        Real hip = 0;
        bool raised = false;   // Lie on furniture (a sun lounger): `hip` is its bed's height, not the ground
    };
    bool restPose(int agentIndex, RestPose& out) const;
    // The idle loops a body plays while it stands held in its group's place (its role's `idle`, activities.lua), or
    // nullptr: walking there, not in a group, in a group that runs about, or one whose role has none.
    // The goal table an agent's day runs on (its role's: roles.lua agenda, buildDayTable).
    const GoalTable& dayTableOf(const Agent& a) const { return tableFor(a); }
    const std::vector<std::string>* idleOf(int agentIndex) const;
    // EVERYTHING ABOUT ONE AGENT, on one line (the `who?` and `speeders?` debug commands): tier, where, how fast,
    // what it is doing (trip, seat, activity, session), its route leg and link, its rest, its leash.
    std::string describeAgent(int agentIndex) const;
    // THE CENSUS (Glenn: "Ridership feels sparse ... more people outside"): who is out right now, whatever their tier
    // -- walkers outside (moving, or standing out of doors) and moving, people on a train journey
    // past the street (`waiting`) -- in all and by role. O(agents): ask it now and then, not every frame.
    struct Census {
        int agents = 0, walkers = 0;
        int walkersOutside = 0, walkersMoving = 0, waiting = 0;
        static constexpr int kRoles = 16;   // by role id (roles().roles)
        int byRole[kRoles] = {}, outsideByRole[kRoles] = {};
        int atWorkByRole[kRoles] = {};   // resting in a state wearing AtWork (on shift, in class)
        int outing = 0;                   // wearing Outing: at or on the way to a stop, by day or by night
        // THE CARS WITH NOBODY IN THEM (city_car.h CityCarRoams; ADR-0453): no person stands for them, so they are
        // outside every count above: how many there are, how many the driving has on its road, and of those on a trip
        int emptyCars = 0, emptyCarsOnRoad = 0, emptyCarsDriven = 0;
    };
    // ...with the cars of `world` counted too (null: the people alone).
    Census census(engine::World* world = nullptr) const;
    // EVERY PERSON ON FOOT OUTDOORS, as a thing for the new driving's drivers to look for along their way (ADR-0451):
    // where they are, how wide (kWalkerHalfAcross) and how they move. A driver finds the ones in its way by itself, so
    // the pavement needs no telling apart from the road here. Then the things the host wrote (setExternalThings).
    void thingsForDriving(std::vector<driving::RoadThing>& out) const;
    // CROSSWALKS (ADR-0452; from the route since #306 piece 6 W3). The crosswalks are the road model's (road_model.h
    // ModelCrosswalk), and which a walker crosses is its route's (WalkRoute::crossings: the router steps onto a crossing
    // walk only where it means to cross there). A person on foot WAITS AT THE START OF THE CROSSING STEP (the crosswalk's
    // kerb end) until they go: under lights, on WALK (a rare few, by a seeded trait, on DON'T WALK when the gap is a
    // jaywalker's); elsewhere, when no car that is not already slowing or stopped would reach the crosswalk inside the
    // gap they accept (a seeded trait: people.lua `crossing`); where the level does not drive, at once. Once started they
    // cross. Nobody arbitrates: a driver gives way by its own rule to people on the crosswalk and waiting at it
    // (driving/things.h). (The finder that worked out which crosswalk a walk round a junction crossed, crossingAhead,
    // went with the street map's walking.)
    enum class CrossingKind : uint8_t { Lights, Signs, Marked, Unmarked, AgainstTheLights };
    static constexpr uint8_t kCrossingKindCount = 5;
    static const char* crossingKindWord(CrossingKind k);
    // THE NEXT CROSSING ON A WALKER'S ROUTE, read off it (found: false: none left within kCrossingLookAhead metres).
    struct CrossingAhead {
        bool found = false;
        uint32_t crosswalk = 0;
        int fromEnd = 0;
        Real toHold = 0;   // route metres to where they wait: the crossing step's start (negative: past it, crossing)
        Real toFar = 0;    // ...to where they are across: the crossing step's end
    };
    CrossingAhead nextCrossing(const Agent& a) const;
    // How far ahead along its route a walker looks for its next crossing (m): far enough to ease to a stop before it.
    static constexpr Real kCrossingLookAhead = 40.0;
    // Whether a person at crosswalk `crosswalk` would step off now (the gap they accept, against the cars they see),
    // `bigger`: a jaywalker's gap; `waited`: how long they have waited (a longer wait makes them bolder).
    // `why` (optional, out): what holds them, in words (empty when they go).
    bool gapToCross(const Agent& a, uint32_t crosswalk, Real waited, bool bigger, std::string* why = nullptr) const;
    // One of the rare few who cross against the lights (people.lua crossing.jaywalk_share, a hash of who they are).
    bool jaywalks(const Agent& a) const;
    // THE COUNTS: agent-ticks waiting at kerbs; crossings begun, by kind. (Both hesitating -- a driver standing for a
    // person who waits at the kerb -- is the driving's count: Driving::ThingCounts::crosswalkStandOffs.)
    struct WalkStats {
        uint64_t waitingTicks = 0;
        std::array<uint64_t, kCrossingKindCount> crossings{};
    };
    // A walker held this near (m of route) the place they wait at a crosswalk is waiting at its kerb.
    static constexpr Real kCrossingAtKerb = 3.0;
    // ...and, slower than this (m/s), stands at the crosswalk's kerb end (ModelCrosswalk::kerbWait).
    static constexpr Real kCrossingStanding = 0.05;
    // How far behind a crosswalk's kerb end, on the pavement, a person waits (m): a step.
    static constexpr Real kCrossingKerbStep = 0.6;
    // The most (m) a waiting walker steps aside from its route's line to stand at the kerb end (a safety bound: it is a
    // few metres where the route passes the crosswalk).
    static constexpr Real kCrossingStepAside = 10.0;
    const WalkStats& walkStats() const { return walkStats_; }
    // People waiting at a kerb right now, and crossing right now.
    int walkersWaitingAtKerbs() const;
    int walkersOnCrosswalks() const;
    static constexpr Real kWalkerHalfAcross = 0.3;   // m: half a person's shoulders
    // A group member's place in its session (formations other than Roam) and the way it faces there.
    engine::Vec2 memberPlace(const Session& s, int agentIndex, engine::Vec2* face) const;

    // Make agents LIVE in the city (ADR-0066 Phase 3). Assign each agent a home
    // (a Home place) and a job (a routable Shop/Office/Civic place), pin its
    // home/work commute NODES to those places' sidewalk entrances, and seed the
    // surface-level relationship table (same workplace → coworker, same home →
    // neighbor). Deterministic (draws from each agent's `brain`, not the rng, so
    // the build stream is unchanged). Call AFTER build()/setWander; each place's door is given a spot of its own
    // (WalkPointMap::add, where it joins the walks). A no-op when `places` has no homes.
    void assignPlaces(const PlaceMap& places);
    // The university's students (campus milestone 4): walkers moved into the residence hall, with class
    // in the teaching hall and the library for study. Part of assignPlaces (and so of its cache).
    void assignStudents(const PlaceMap& places);
    // THE POPULATION CACHE (Glenn: "could we assign the job and home for each agent offline and save/load
    // that information?"). What assignPlaces decides for each agent -- home, job, errand stop, role, hours,
    // commute, starting pose -- plus its commute statistics, written to `<dir>/<key>.pop` keyed by a hash
    // of EVERYTHING it reads (the nav graph, the places, each agent's state before assignment, the shares, the
    // format). A later load with the same inputs reads it instead of deciding
    // again. "" (the default) = no cache. RT_POPULATION_VERIFY=1 decides anyway and reports any field that
    // differs from the cache.
    void setPopulationCacheDir(std::string dir) { populationCacheDir_ = std::move(dir); }
    struct PopulationCacheReport { bool used = false, hit = false, saved = false; uint64_t key = 0; int mismatches = -1; };
    const PopulationCacheReport& populationCache() const { return popCache_; }
    const RelationshipTable& relationships() const { return relationships_; }

    // How often an agent re-DECIDES its reactive behaviour (seconds). Between
    // thinks it commits to the last decision and just acts on it. Default 0.35 s.
    void setThinkPeriod(Real seconds) { thinkPeriod_ = seconds > 0.05 ? seconds : 0.05; }
    Real thinkPeriod() const { return thinkPeriod_; }

    // World-space (XZ) points that cars must yield to in addition to the sim's own
    // pedestrians — chiefly the live player (on foot or in a car), injected by the
    // host each step so AI cars brake for and hold short of the player.
    // `halfLengths` (parallel, optional): > 0 marks a VEHICLE that long (half, m) -- the player's car, a taken car.
    // A car is not a person: it is seen down the lane far enough to stop from speed, and held short of by both
    // bodies' lengths, not by a person's clearance measured to its centre (Glenn, 2026-10-02: "If my car stops the
    // car behind me just rams me").
    // THE THINGS ON THE ROAD THE WORLD OUTSIDE THE SIM KNOWS (ADR-0451): the player on foot, a car the player has, a
    // body set down -- written each step by the host; the new driving's drivers look for them along their way, with
    // the sim's own people on foot (walkersOnRoad).
    void setExternalThings(std::vector<driving::RoadThing> things) { externalThings_ = std::move(things); }
    void setExternalObstacles(std::vector<engine::Vec2> obstacles, std::vector<Real> halfLengths = {}) {
        externalObstacles_ = std::move(obstacles);
        externalHalf_ = std::move(halfLengths);
        externalHalf_.resize(externalObstacles_.size(), Real(0));
    }

    // World-space (XZ) static obstacles pedestrians steer around and never stand
    // inside — chiefly the signal poles on the sidewalks (injected once by the host
    // from the render bridge). Cars ignore these (poles sit off the carriageway).
    // STATIC OBSTACLES a walker steers round and is never inside: the signal poles (setStaticObstacles), and the
    // street's furniture -- a bus stop's pole and bench, a cafe's tables, a bench (Glenn: "the npcs probably need to
    // recognize vehicles and furniture as obstacles to avoid"), each with its own clearance (addStaticObstacles).
    // Indexed by 8 m cell: a walker reads only the cells round it.
    void setStaticObstacles(std::vector<engine::Vec2> poles);
    void addStaticObstacles(const std::vector<engine::Vec2>& at, Real clearance);
    std::size_t staticObstacleCount() const { return staticObstacles_.size(); }

private:
    // fromRest: the trip starts from a PARKED pose (not chained mid-motion) —
    // a rest departure whose origin is a junction skips past the box so the car
    // never materializes among crossing traffic.
    // Goal layer (ADR-0064). goalThink is step()'s pass 1 for one agent: run
    // the agent's current goal state — retry a GoTo departure, or (Rest) emit
    // this tick's events and take the first table row that fires.
    int indexOf(const Agent& a) const {
        return static_cast<int>(&a - agents_.data());
    }
    // The node a chosen GoTo goes to (an outing, lunch, a campus break, a night out, the errand: chooseActivity with
    // the state's want), its venue, seat or session held; -1: the state's target is fixed, or nothing was found. Shared
    // with the brain's day (ADR-0491); `scorer` weighs the rows for this person (the brain's: needs.lua `score`).
    int choosePickedNode(Agent& a, int origin, const GoalState& s, const ActivityScorer* scorer = nullptr, std::string* why = nullptr);
    // A resting agent's events this tick in the order they are tried; how many (shared with the brain's day).
    static constexpr int kRestEvents = 4;
    // Is the clock inside the agent's work window [the hour it leaves for work, departHome)?
    bool inWorkWindow(const Agent& a) const;
    // How long until a resting agent has something to decide (hours; kNoRestEvent: never). Shared with the brain.
    // (`noon`: false leaves out the noon wake -- the next night's plan -- for the hours a loose end has free)
    Real hoursUntilRestEvent(const Agent& a, const GoalState& s, bool noon = true) const;
    int restEvents(const Agent& a, const GoalState& s, GoalEvent (&out)[kRestEvents]) const;
    // How long a visit lasts (hours): the activity's minutes, else its kind of site's; drawn from the agent's stream.
    Real visitHours(Agent& a);
    Real jitterHours(Agent& a, Real lo, Real hi);
    void applyTaxiFraction();
    // WHAT AN AGENT'S DAY IS: its ROLE's table (setRoleCatalog), which the brain runs (ADR-0491)
    const GoalTable& tableFor(const Agent& a) const { return roleTables_[static_cast<std::size_t>(dayRoleOf(a))]; }
    GoalTable& tableFor(const Agent& a) { return const_cast<GoalTable&>(static_cast<const CitySim&>(*this).tableFor(a)); }
    // The role whose day an agent runs: its own -- except a day out with none to take (one who drives, or a city
    // with nowhere to go), whose park is its "work": the catch-all job's day (the historical park-as-destination).
    int dayRoleOf(const Agent& a) const {
        const int r = static_cast<int>(a.role);
        if (r < 0 || r >= static_cast<int>(roleTables_.size())) return catchAllRole_;
        if (daysOut(a) && venues_.empty()) return catchAllRole_;
        return r;
    }
    bool outingStroller(const Agent& a) const { return daysOut(a) && dayRoleOf(a) == static_cast<int>(a.role); }
    // Free seats near the campus (quad benches, bleachers): the seats within reach of a quad or field venue.
    int pickCampusSeat(Agent& a, engine::Vec2 here);
    // Tags each spot by where it stands, once the places are known (assignPlaces): campus (near a quad or a
    // field), sports (near a field).
    void tagSpots();
    // THE CATALOG (activities.h): what there is to go and do. tryActivity books one row's site -- a place, a spot, a
    // group's area or a street corner -- and returns the node to walk to (tripVenue / tripSeat / tripActivity set), -1
    // for nothing; with countOnly, it counts the row's sites instead.
    int tryActivity(Agent& a, int origin, int def, int prevVenue, bool countOnly, int* count);
    std::string venueKind(const Venue& v) const;
    // THE PICKERS' INDEXES (ADR-0513): seats and venues by 256 m cell, and each venue's kind name worked out once, so a
    // pick reads only what is within its reach. Made when first asked for after the seats or venues change; a query
    // gives the indexes in ascending order, so a pick sees its candidates in the order the full scan did.
    struct CellIndex {
        uint64_t madeFor = ~uint64_t(0);
        std::unordered_map<int64_t, std::vector<int>> cells;
    };
    void withinReach(CellIndex& index, uint64_t version, int count, const std::function<engine::Vec2(int)>& at,
                     engine::Vec2 here, Real reach, std::vector<int>& out) const;
    const std::string& venueKindName(int venue) const;
    mutable CellIndex seatIndex_, areaIndex_;
    // THE PART OF THE WALKS A PICK IS MADE IN (ADR-0696): set by chooseActivity for its own length, -1 when the person
    // can leave their part; every candidate the pick reads (a venue, a seat, a group's area, a street corner) is in it
    int pickPart_ = -1;
    bool inPickPart(int node) const;
    // WHO IS CHOOSING (ADR-0725): chooseActivity's scorer for its own length, so a venue they left lately is passed over
    const ActivityScorer* choosing_ = nullptr;
    int choosingNamed_ = -1;   // ...and the row asked for by name, if one was (its hours may not bind it: anyHourByName)
    // ...as a group of parts: parts a transit line joins (its stops' waiting places in each) are one group, since a rider
    // gets between them; made when first asked for, again when the walk points or the lines change
    int partGroup(int part) const;
    mutable std::vector<int> partGroups_;
    mutable std::size_t partGroupsFor_[2] = {~std::size_t(0), ~std::size_t(0)};   // (walk points, lines)
    // THE VENUES BY KIND, each kind its own cell index (ADR-0694): a pick reads only the venues of the kinds its row
    // wants within reach -- one index of every venue had the island's picks read ~400 venues a row, 0.7 ms a pick
    struct KindVenues {
        std::vector<int> venues;   // (ascending)
        mutable CellIndex index;   // (made when first asked for, as the others)
    };
    const KindVenues* venuesOfKind(const std::string& kind) const;
    mutable std::unordered_map<std::string, KindVenues> venuesByKind_;
    mutable uint64_t venuesByKindFor_ = ~uint64_t(0);
    // the walkways' lines as clearOfWalks samples them (a segment every couple of metres), by 32 m cell (ADR-0513)
    mutable std::vector<std::pair<engine::Vec2, engine::Vec2>> walkSegs_;
    mutable std::unordered_map<int64_t, std::vector<int>> walkSegCells_;
    mutable const void* walkSegsFor_ = nullptr;
    uint64_t areasVersion_ = 0;
    mutable std::vector<std::string> venueKindNames_;
    mutable uint64_t venueKindNamesFor_ = ~uint64_t(0);
    uint64_t seatsVersion_ = 0, venuesVersion_ = 0;   // (moved on whenever the seats or the venues are made again)
    std::string siteKindOf(const Agent& a) const;   // the kind of site the agent's trip is for (arrival's dwell)
    engine::Vec2 freeStandingSpot(const Agent& a, engine::Vec2 want, engine::Vec2 along) const;
    void rebuildRoleTables();   // every role's day, from roles_
    // A walker on a walk beside a road (a street's sidewalk or footway stretch, or a corner walk round a junction's kerb:
    // Agent::roadSide): it does not step into that road to get round anyone (no further than Agent::kerbRoom).
    bool onStreet(const Agent& a) const { return onRoute(a) && a.roadSide != 0; }
    // (const but for `a` and `counts`: run for many walkers at once, ADR-0567)
    void advance(Agent& a, Real dt, Real gap, Real minGap, WalkStats& counts) const;
    // advance()'s crossing verdict for a walker: the speed target after the hold at the next crossing on its route.
    struct CrossingGate {
        Real cap = 0;               // speed target after the crossing's hold
        CrossingAhead crossing;     // the next crossing on the route
        bool walkHold = false;      // held at its start now (crossing.toHold is how far that is)
        CrossingKind kind = CrossingKind::Unmarked;   // how they would cross it, going now
    };
    CrossingGate crossingGate(const Agent& a, Real target) const;
    void arrive(Agent& a) const;   // arrival: it stops; whoever sent it says what next (its own Agent only: ADR-0567)
    void computeGaps();
    // The actual advance. step() is the cadence gate in front of it.
    void stepTick(Real dt, Real hoursPerSecond);
    // Begin agent `a` on `route` (found): the trip's state, placed at its start. The one place a trip begins.
    void beginRoute(Agent& a, engine::roads::WalkRoute route);
    // A walk route for a walker from point `from` to point `to`, each end joined to the walks from what its place states
    // when it is handed in (`fromAt`, `toAt`: a door's frontage, walkJoinOn), else from the point (walkJoinNear): not
    // found when the sim holds no road model, an end joins no walk, or no route leads there.
    engine::roads::WalkRoute walkRouteBetween(engine::Vec2 from, engine::Vec2 to, const engine::StatedFrontage* fromAt = nullptr,
                                              const engine::StatedFrontage* toAt = nullptr) const;
    // Where a place states its door fronts the road, when `node` is the node of agent `a`'s home, work or shop (its
    // place's frontage, assignPlaces); null otherwise, or when it states nothing.
    const engine::StatedFrontage* placeFrontageAt(const Agent& a, int node) const;
    // Each place's frontage, by its id (assignPlaces copies it from the places: Place::frontage).
    std::vector<engine::StatedFrontage> placeFrontage_;

    Real pairMinGap(int follower, int leader) const;   // a walker's follow gap
    void measureCommute();   // median commute (see .cpp)
    uint32_t tripRnd(Agent& a); // per-agent stream for TRIP decisions (see .cpp)
    void refreshPose(Agent& a) const;   // (const: it places `a` and reads the sim, so walkPoses can pose copies)

    engine::Vec2 idlePose(int node, uint32_t brain) const;
    // Push a pose OUT of every at-grade carriageway (the brain stands someone getting out of a household's car with
    // it, where there is no sidewalk near: CityBrain::Impl::outOf).
    engine::Vec2 pushPoseClearOfLanes(engine::Vec2 p, engine::Real margin) const;
    uint32_t rnd();
    Real rndUnit();

    WalkPointMap walkPoints_;   // where the people rest, set out from and go to: places on the walks (build)
    std::vector<int> placePoint_;   // per place (PlaceId): its walk point (assignPlaces); -1 none
    std::vector<Agent> agents_;
    // Adopted fleet catalogue; empty = use the built-in table (see setFleet).
    std::vector<VehicleBody> fleet_;
    // THE WALKER AS THE ONE ROUTER SEES IT on this level's walks (roads/route.h bindWalker: the path users' table's
    // "walker" row, its open walks and waits; the base walking pace), bound when the road model is handed over
    // (setRoads); and for each walk along a street, which side of it the street runs (+1: its right walked forward;
    // -1: its left; 0: no street beside it), worked out once from the model (RoadModel::frontageAt of its middle).
    engine::roads::RouteWalker walker_;
    engine::ReachableParts walkParts_;   // the parts of the walks the walker can get round (reachableWalks over walker_.open)
    std::vector<int8_t> walkRoadSide_;
    std::vector<float> walkKerbOff_;   // per walk beside a road: its line's distance from that kerb (m)
    std::vector<uint8_t> advancedLast_;   // did advance() step agent i last tick
    int tetherHeld_ = 0;                 // agents the leash held last tick
    std::vector<Real> gaps_;
    std::vector<Real> minGaps_;   // per-agent follow gap to ITS leader (length-aware)
    std::vector<Real> leaderSpeeds_;   // leader's speed where gaps_ < INF (IDM dv)
    std::vector<SensedGhost> sensed_;   // per-step snapshot of bodies cars/peds may SEE
                                        // (peds + players + external obstacles)
    std::vector<int> sensedIndex_;      // per agent: its slot in sensed_, -1 = absent
    std::vector<int> sensedSet_;        // ...the agents given a slot this tick (cleared next tick)
    std::vector<uint8_t> advancedFlags_;   // per agent: advance() stepped it this tick
    std::vector<int> advancedSet_;         // ...which ones (cleared next tick)
                                        // (lets grid candidates map back to ghosts)
    std::vector<engine::Vec2> externalObstacles_;   // host-injected (the live player)
    std::vector<driving::RoadThing> externalThings_;   // host-injected things on the road (setExternalThings)
    WalkStats walkStats_;                              // crosswalks (ADR-0452)
    std::vector<driving::RoadThing> thingsScratch_;
    std::vector<Real> externalHalf_;                // parallel: a vehicle's half length, 0 = a person
    struct StaticObstacle { engine::Vec2 p; Real clearance; };
    std::vector<engine::Vec2> pushedFrom_;            // each walker's place before the berth passes (step scratch)
    std::vector<StaticObstacle> staticObstacles_;     // host-injected, static (setStaticObstacles / addStaticObstacles)
    std::unordered_map<int64_t, std::vector<int>> obstacleCells_;   // by 8 m cell
    Real obstacleMaxClearance_ = 0;
    template <typename F> void forObstaclesNear(engine::Vec2 p, Real r, F&& f) const {
        if (staticObstacles_.empty()) return;
        constexpr Real kCell = 8.0;
        const int64_t x0 = static_cast<int64_t>(std::floor((p.x - r) / kCell)), x1 = static_cast<int64_t>(std::floor((p.x + r) / kCell));
        const int64_t z0 = static_cast<int64_t>(std::floor((p.y - r) / kCell)), z1 = static_cast<int64_t>(std::floor((p.y + r) / kCell));
        for (int64_t x = x0; x <= x1; ++x)
            for (int64_t z = z0; z <= z1; ++z) {
                auto it = obstacleCells_.find((x << 32) ^ (z & 0xffffffff));
                if (it == obstacleCells_.end()) continue;
                for (int k : it->second) f(staticObstacles_[static_cast<std::size_t>(k)]);
            }
    }
    Real junctionPad_ = 0;              // the sidewalk's width (see setJunctionPad): how many files fit across
    // P4.1 spatial index. grid_ holds every agent (K re-hashed each step —
    // effectively free, place() early-outs on an unchanged cell; V only on its
    // coarse tick, when its position actually moves).
    AgentGrid grid_;
    AgentGrid pedGrid_;               // the K tier's walkers out on the street, rebuilt each tick (the overlap solver)
    std::vector<int> pedGridIds_;
    std::vector<uint8_t> pedGridMark_;   // (out on the street this tick: the grid's update, ADR-0530)
    // THE CROWD'S TICK ON THE JOB POOL (ADR-0567): each moving walker's slot in the move phase (held by its leash, moved,
    // and its walk counts, summed after), and each walker's neighbours as the solver's gather found them
    struct MoveSlot {
        bool held = false, advanced = false;
        WalkStats walk;
    };
    std::vector<MoveSlot> moveSlots_;
    // ...each block of agents' people out on the street (the street list, made a block at a time)
    struct StreetBlock {
        std::vector<int> street, active;
    };
    std::vector<StreetBlock> streetBlocks_;
    // ...and the walkers' files for the gaps (computeGaps): each walker on its route by file, sorted; each file's first
    struct GapEntry {
        long long key = 0;
        Real along = 0;
        int id = 0;
    };
    std::vector<GapEntry> gapEntries_, gapFirsts_;
    std::vector<std::size_t> gapFileFrom_;
    std::vector<std::vector<int>> gathered_;
    RailSim rail_;
    TrainRiders trainRiders_;
    std::string populationCacheDir_;      // setPopulationCacheDir
    PopulationCacheReport popCache_;
                                              // never nest across a live iteration)
    // THE ROLES and each one's day (setRoleCatalog); the wanderers' tables (the agent lab) beside them.
    RoleCatalog roles_ = defaultRoleCatalog();
    PlaceKindCatalog placeKinds_ = defaultPlaceKindCatalog();
    PeopleCatalog people_ = defaultPeopleCatalog();
    HouseholdPlan households_;
    int unhoused_ = 0;
    uint32_t seed_ = 1;   // build()'s: the households' order
    int catchAllRole_ = 0;   // roles_.catchAllJobRole(), kept with the role tables
    std::vector<GoalTable> roleTables_ = [] {
        std::vector<GoalTable> v;
        for (const ResidentRole& r : defaultRoleCatalog().roles) v.push_back(buildDayTable(r.day));
        return v;
    }();
    ActivityCatalog catalog_;   // (activities.lua, setActivityCatalog: no C++ copy, #192)
    int students_ = 0;
    std::vector<Venue> venues_;
    // THE EVENING JOBS (roles.lua side_job): each holder of a role with one, by its share, takes one of the four nearest
    // venues of its kinds open through its shift, within reach of home. Before indexVenueStaffing: their shifts staff it.
    void assignSideJobs();
    int sideJobs_ = 0;
    // Venue::staffed from the hired staff's work windows (their schedules: at work from departHome + the commute to
    // their work departure). Counts of the result in venueStaffing_.
    void indexVenueStaffing();
public:
    struct VenueStaffing { int gated = 0, neverStaffed = 0, staffedNow = 0; };
    VenueStaffing venueStaffing(Real clock) const;
private:
    std::vector<SeatSpot> seats_;
    std::shared_ptr<engine::SpotBook> book_ = std::make_shared<engine::SpotBook>();
    Weather weather_;   // (fair until told: setWeather)
    PersonWetRules personWet_;
    std::vector<AgentId> covered_;                        // (setCovered: sorted, until replaced)
    bool anyWet_ = false;                                 // (anyone wet: the wetness loop runs while true or it rains)
    mutable std::shared_ptr<const engine::WeatherSim> rainFieldSeen_;   // (rainingAnywhere: the field last looked at -- held, as a freed one's address can come back -- and its answer)
    mutable bool rainFieldAny_ = false;
    std::vector<uint8_t> outsideScratch_;
    std::vector<int> wetPeople_, wetScratch_;   // (the wet, by agent index, in order: who dries though not outside)
    double wetnessMs_ = 0;                      // (stepWetness's time, summed: RT_DUMP_STATS, ADR-0617)
    void stepWetness(Real dt);
    bool weatherHeld_ = false;
    struct Loop { std::vector<engine::Vec2> pts; std::vector<Real> cum; Real length = 0; };
    std::vector<Loop> loops_;
    std::vector<ActivityArea> areas_;
    std::vector<Session> sessions_;
    int joinSession(Agent& a, int def, engine::Vec2 here, Real distLo, Real distHi, int nearest);
    void leaveSession(Agent& a);
    bool clearOfWalks(engine::Vec2 p, Real r) const;
    int joinSettled(Agent& a, int def, const std::vector<std::pair<Real, int>>& cand,
                    const std::function<int(const Session&)>& freeRole);
    engine::Vec2 zonePoint(const Session& s, int role, uint32_t bits) const;   // a point in that role's zone
    void releaseSeat(Agent& a);
    bool beginSpotUse(Agent& a, bool far);   // the brain's person at their pick's seat or group (ADR-0512)
    void stepSpots(Real dt);                 // ...and the bodies on one, each tick
    void stepSessions();                     // the groups: gathering, under way, ending
    int pickSeat(Agent& a, engine::Vec2 here);   // a free seat to walk to, reserved; -1 none
    RelationshipTable relationships_;   // surface-level social graph (ADR-0066)
    Real commuteSecondsMedian_ = 0;
    Real commuteSecondsWalk_ = 0;
    // Last step's clock rate, so a sleeping agent can convert "in-world hours
    // until my next event" into a sim-second wake time.
    Real hoursPerSecond_ = 1.0 / 3600.0;   // (real time)
    Real staffingRate_ = 0;   // the clock rate Venue::staffed was worked out at (indexVenueStaffing)
    PhaseTimes phase_;   // print-only instrumentation
    Real clockHours_ = 6.0;
    Real clockTotalHours_ = 0;   // the clock unwrapped (never reset)
    Real simSeconds_ = 0;   // seconds since build — the time base memory decays on
    std::vector<engine::Vec2> crowdBase_;   // scratch: each walker's pose before the crowd offset (Agent::crowdOffset)
    std::vector<uint8_t> crowdHas_;
    Real thinkPeriod_ = 0.35;   // reactive re-decide cadence (s), staggered per agent
    bool daySchedule_ = true;   // false: everyone at home, held for a director (setDaySchedule)
    std::optional<driving::Driving> drivingV2_;   // the new driving model, when the level asks for it (useDrivingV2)
    // The level's road model (setRoads), the driving's road too: shared, so its address stays put while the driving
    // holds a pointer to it.
    std::shared_ptr<const engine::RoadModel> roads_;
    std::string roadsReport_ = "no lane graph yet";
    DrivingHost drivingHost_;   // the hand-over to the new model (startDrivingV2); inactive on a v1 level
    // THE PEOPLE ON THE BUSES (ADR-0484), made with the buses in startDrivingV2; the brain's residents' rides are reported
    // to it (brainRideEvents_)
    BusRiders buses_;
    std::vector<RideEvent> brainRideEvents_;   // ...and the trains' riders' (trainRiders_), in the order they happened
    TransitTimetable transit_;
    void rebuildTransit();   // transit_ from the buses' and the trains' (after either is made)
    CityPoses poses_;           // where the bodies are each fixed step (poses())
    std::function<void(driving::Driving&)> beforeDriving_;   // setBeforeDriving
    // The resident with the agent brain and everything it needs (startBrain; city_brain.h). It reads and moves this
    // sim's agents directly, as the hand-over above does, so it is a friend. Null: none.
    friend class CityBrain;
    std::shared_ptr<CityBrain> brain_;
    void tickBrain(Real dt);    // one tick of it, after the driving's (defined in city_brain.cpp)
    // Cadence state (see setTickPeriod): time banked toward the next tick, and
    // time elapsed since the last one.
    Real tickPeriodSeconds_ = 0.0;
    Real tickAccum_ = 0.0;
    Real sinceTick_ = 0.0;
    bool tickedLastStep_ = false;
    engine::Vec2 tierCenter_;
    std::vector<int> active_;   // the people walking this tick, ascending (stepTick)
    std::vector<int> street_;   // the people out on the street this tick (walking, or standing outside): ADR-0499
    std::vector<int> crowdDirty_;  // takeCrowdChanges
    bool crowdDirtyAll_ = true;
    void crowdChanged(int i) {
        if (crowdDirtyAll_) return;
        if (crowdDirty_.size() > agents_.size()) { crowdDirtyAll_ = true; crowdDirty_.clear(); return; }
        crowdDirty_.push_back(i);
    }
    bool rehashAll_ = true;   // a bulk move (build, setClock): re-place EVERYONE in the grid next tick
    bool haveTierCenter_ = false;
    engine::ProcRng rng_{1};
    // Hands out agent UIDs (ADR-0066): reset at build, then one per agent in
    // order. Separate from rng_ so identity allocation never perturbs the sim's
    // deterministic draw stream.
    AgentIdAllocator ids_;
};

}  // namespace citysim

#endif
