#ifndef RAYTRACER_APPS_CITYSIM_CITY_POSES_H
#define RAYTRACER_APPS_CITYSIM_CITY_POSES_H

// WHERE THE CITY'S BODIES ARE, EACH FIXED STEP (ADR-0454): the sim's side of a body's pose, not the drawing's.
//
// A car entity's body this step (city_car.h CityCarPose) is set here once every fixed step, after the sim's step, and
// read by its kinematic box (city_physics.cpp), the near tier's switch into physics (city_near.cpp), its seats and
// the drawing (city_render.cpp), which blends one bake to the next for smooth frames and owns nothing of the pose.
// A walker standing or walking is posed here too: their kinematic box where the city owns its walkers, and the walkers'
// drawn group, which calls walkerStandingPose.
//
// What a pose stands on and is fitted with lives here with it, given once when the city is built:
//   - the ground (CityGround): the road decks the mesher drew and the terrain under them;
//   - the drawn car models' body facts (CityCarModels): each model's wheels, and which models the buses, the fire
//     engines and the cabs are drawn as;
//   - each car's four-wheel fit memory (the tilt low-pass and its last pose).
// The drawing reads these for what it draws; it never keeps its own.

#include "activities.h"   // Ride
#include "city_car.h"     // CityCarPose, CityCarOnLane
#include "../../engine/clock.h"        // kDefaultFixedStep
#include "../../engine/components.h"
#include "../../engine/procgen/city/road_mesh.h"   // RoadDeckField
#include "../../engine/world.h"
#include "../../rt_math.h"

#include <cstdint>
#include <functional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace citysim {

struct Agent;
class CitySim;
using engine::Mat4;
using engine::Vec3;

// One wheel of a drawn car model, in body-local space (+Z forward, x>0 the driver's left): a mirror of the
// scripting-only engine::WheelPlacement, so the non-scripting build still compiles.
struct CarWheel {
    Vec3 pos;
    Real radius = 0.3;
    Real width = 0.2;
    bool steered = false;
    bool driven = true;
    bool handBrake = false;
};

// THE GROUND A BODY STANDS ON.
struct CityGround {
    std::vector<engine::RoadDeckField> decks;           // the road decks the mesher drew (RoadDeck)
    std::function<double(double, double)> terrain;      // the terrain under them (may be null)
    Real roadLift = 0;                                  // the level's road lift over its terrain
    Real sidewalk = 3.5;                                // how far past a carriageway a deck still counts (m)
    // ON a road: the deck the mesher drew; off it, the terrain and the lift.
    Real groundAt(Real x, Real z) const;
    // The drawn deck nearest `refY` at (x, z), within a few metres; else refY.
    Real deckSurfaceNear(Real x, Real z, Real refY) const;
};

// THE DRAWN CAR MODELS' BODY FACTS (the fleet's drawn models, one per variant).
struct CityCarModels {
    std::vector<std::vector<CarWheel>> wheels;   // per model
    int groups = 0;                              // how many models are drawn (0 before the city is built)
    int bus = -1, fire = -1, taxi = -1;          // the models a bus, a fire engine, a cab are drawn as (-1: none)
    int count() const { return groups > 0 ? groups : 1; }   // (1 with none, so the modulo stays defined)
    // The model a car of fleet slot `slot` and body `type` is drawn as when nobody is driving it.
    int variantOf(int slot, VehicleType type) const;
};

// ONE BODY'S FOUR-WHEEL FIT MEMORY: the tilt low-pass and its last pose (a body that has not moved sits where it sat).
struct FitMemory {
    struct Pose { Real x = 0, z = 0, hx = 0, hz = 0; int slot = -1; bool valid = false; Mat4 m; } pose;
    Vec3 smoothUp{0, 0, 0};
    uint64_t step = 0;   // the step it was last posed at (a car entity's: kept only while it is posed)
    bool live = false;   // (a car entity's: in use, since it was first handed out; a new one is as new)
    // A CAR STANDING OFF THE ROAD (ADR-0519): the pose it was given, and the place, turn and body it was given it for,
    // and the step; while none of them changes it keeps it (the ground is the city's, set at build: ADR-0569)
    struct Parked { Vec3 at; Real qx = 0, qy = 0, qz = 0, qw = 0; int variant = -1; uint64_t step = 0; bool valid = false; } parked;
};

class CityPoses {
public:
    CityGround ground;
    CityCarModels models;

    // A NEW CITY: the fit memories go (their cars are the old city's).
    void reset() {
        carMemory_.clear();
        bodyMembers_.clear();
        keptMembers_.clear();
        roamsMembers_.clear();
        awake_.clear();
        looked_.clear();
        lookedAll_ = true;
        standingWalkers_.clear();
    }

    // THE TILT LOW-PASS: `su`, the last smoothed up-vector, blended toward this step's `up`, with a gain from the step
    // (tau ~0.7 s), so the filter behaves the same at the viewer's 60 Hz and the tests' 10 Hz.
    static Vec3 smoothUp(Vec3& su, Vec3 up, Real dt);
    // FOUR WHEELS ON THE ROAD: a car's body, its middle at (x, z) on the plan and pointing along `heading`, model
    // `slot`'s wheels on the surface under each (`surface(x, z, metres ahead of the middle)`), a plane fitted through
    // them for pitch and roll, at the height that puts the LOWEST tyre on the surface. `lineWheels`: wheels in one line
    // are enough (a two-wheeler: pitch only). `memory` (null: none): the tilt low-pass, stepped by `dt`, and the last
    // pose. False: the model has too few wheels, or no heading.
    bool bodyOnWheels(int slot, bool lineWheels, Real x, Real z, engine::Vec2 heading, FitMemory* memory, Real dt,
                      const std::function<Real(Real, Real, Real)>& surface, Mat4& out) const;
    // A car standing at rest (a parked row, or a car entity off the road): level, its middle at `pos` on the ground
    // under it or up a garage's deck (`parkedY` above -1e29), half its model's height up.
    Mat4 parkedCarPose(int variant, engine::Vec2 pos, engine::Vec2 heading, Real parkedY,
                       const std::vector<Vec3>& halfExtents) const;
    // Each drawn model's half extents (its fleet slot's body), by model.
    std::vector<Vec3> halfExtents(const CitySim& sim) const;
    // A CAR ENTITY'S BODY: between where it was as the sim's tick began (PrevTransform) and where it is (a placement
    // snaps, never slides); while the driving has it (`lane`), on its wheels on the deck nearest its lane height, else
    // level on the ground. `roadRef`: the lane height it is stood by (0 off the road).
    Mat4 carEntityPose(const CitySim& sim, const CityCarOnLane* lane, const engine::Transform& t,
                       const engine::Transform& prev, int variant, const std::vector<Vec3>& he, FitMemory* memory,
                       Real dt, Real* roadRef, bool onDeck = false) const;

    // EVERY CAR ENTITY'S CityCarPose, once a fixed step after the sim's step (`dt`: the step). A phase on the job pool
    // (ADR-0561, sim_phase.h): each car's pose decided on its own -- its own fit memory, read-only everything else --
    // then put on or taken off the cars in the order the world lists them.
    void stepCarPoses(engine::World& world, const CitySim& sim, Real dt);
    // ...one car's, by the one rule (none while it is away, a Jolt car or nowhere): for a car made between steps.
    void poseCarNow(engine::World& world, engine::Entity car, const CitySim& sim);
    // THE CARS LOOKED AT since this was last asked (ADR-0569: the drawing's bake keeps every other car as it baked it).
    // False: every car was looked at (a car made or gone, or the brain's list ran over), so the bake looks at them all.
    bool takeLookedCars(std::vector<engine::Entity>& out);
    // A TEST'S CHECK that no standing car is missed: every car not looked at is decided as well, on a copy of its memory,
    // and one that would have been posed again or taken off is counted (sleepersMissed). Costs a whole pass a step.
    void setCheckSleepers(bool on) { checkSleepers_ = on; }
    uint64_t sleepersMissed() const { return sleepersMissed_; }
    // ...and how the passes went: those over every car, those over the cars named, and the cars looked at in all
    struct LookCounts { uint64_t every = 0, named = 0, cars = 0; };
    const LookCounts& lookCounts() const { return lookCounts_; }

    // A WALKER'S BODY this step: half `height` up over the ground or their deck at their place (blended across the
    // sim's tick), turned the way they go.
    Mat4 walkerPose(const CitySim& sim, const Agent& a, Real height) const;
    // ...standing or walking, as the walkers' group draws them and their box stands: on their board's deck if they
    // ride one, scaled about their feet to their height (people.lua). `feet`: where their feet are before the board.
    Mat4 walkerStandingPose(const CitySim& sim, int ai, Real height, Real* feet) const;
    // EVERY WALKER STANDING OR WALKING (not sitting, lying, indoors or riding), by agent index: their kinematic boxes'
    // poses this step, for a host where the city owns its walkers.
    void walkerBoxPoses(const CitySim& sim, Real height, std::vector<std::pair<int, Mat4>>& out) const;
    // The deck a rider stands on (activities.lua `ride`): a skateboard's or a scooter's, above the ground (m).
    static Real rideDeck(Ride r);

private:
    // ONE CAR'S POSE THIS STEP, as decided (ADR-0561): taken off (away, a Jolt car, nowhere), kept as it stands (a car
    // standing where it was posed), or this one put on
    struct CarPoseCall {
        enum class Do : uint8_t { TakeOff, Keep, Put };
        Do what = Do::Keep;
        CityCarPose pose;
    };
    // THE CAR COMPONENTS' POOLS, looked up once a pass (ADR-0569): each car then asks them by its index, not the world
    // by its component types -- nine hash look-ups a car, 16,000 cars a step
    struct CarPools {
        engine::SparseSet<CityCarBody>* body = nullptr;
        engine::SparseSet<CityCarLink>* link = nullptr;
        engine::SparseSet<engine::Transform>* transform = nullptr;
        engine::SparseSet<engine::PrevTransform>* prev = nullptr;
        engine::SparseSet<engine::Vehicle>* vehicle = nullptr;
        engine::SparseSet<CityCarKept>* kept = nullptr;
        engine::SparseSet<CityCarRoams>* roams = nullptr;
        engine::SparseSet<CityCarOnLane>* lane = nullptr;
        engine::SparseSet<CityCarPose>* pose = nullptr;
        engine::SparseSet<CityBusOnClock>* clock = nullptr;   // (a bus on the clock, ADR-0574)
        engine::SparseSet<CityCarOnDeck>* deck = nullptr;     // (on a garage's deck, ADR-0736)
        explicit CarPools(engine::World& world);
    };
    // ...decided: reads the world and the sim, writes only `memory` (the car's own; null: none made, the car has no body)
    CarPoseCall decideCarPose(const CarPools& pools, engine::Entity e, const CitySim& sim, const std::vector<Vec3>& he,
                              Real dt, FitMemory* memory) const;
    // ...carried out, on one thread: the pose put on the car, or taken off
    // (true: its pose changed -- put on, or taken off one it had)
    static bool applyCarPose(engine::World& world, engine::Entity e, const CarPoseCall& call);
    // the step's cars, their memories (made before the phase: the map is no decide's to grow) and their calls
    std::vector<engine::Entity> poseCars_;
    std::vector<FitMemory*> poseMemories_;
    std::vector<CarPoseCall> poseCalls_;
    // WHO IS LOOKED AT (ADR-0569): the car, keeping and roaming pools' members at the last pass (a change: every car),
    // the cars whose pose changed at their last look, each car's step it was last named at (by entity index), and the
    // cars looked at since the bake last asked (all of them, lookedAll_)
    std::vector<uint32_t> bodyMembers_, keptMembers_, roamsMembers_;
    std::vector<engine::Entity> awake_, looked_;
    std::vector<uint64_t> namedAt_;
    bool lookedAll_ = true;
    bool checkSleepers_ = false;
    uint64_t sleepersMissed_ = 0;
    LookCounts lookCounts_;
    // EACH CAR ENTITY'S FIT MEMORY, by its number (the driving's car ids, from 0), kept while the car is posed: a car
    // that loses its pose (a Jolt car, the player's, nowhere, gone) loses its memory with it and starts afresh when it is
    // posed again. A list, not a map: 6,700 lookups a step were a third of the poses' time on the one thread (ADR-0561).
    std::vector<FitMemory> carMemory_;
    FitMemory& memoryOf(uint32_t car) {
        if (car >= carMemory_.size()) carMemory_.resize(car + 1);
        return carMemory_[car];
    }
    // A WALKER STANDING STILL (ADR-0532), by agent index: their standing pose and what it was worked out from (place,
    // heading, deck, elevation, height, board, size, whether it is blended across the tick). While none of it changes the
    // pose is theirs again, the ground under them asked once every kStillReposeSteps (each on their own step).
    struct StillWalker {
        Vec2 pos, heading;
        Real deckY = 0, elevation = 0, height = 0, scale = 0;
        uint8_t ride = 0;
        bool blended = false, valid = false;
        uint64_t step = 0;
        Mat4 pose;
        Real feet = 0;
    };
    mutable std::vector<StillWalker> standingWalkers_;
    uint64_t steps_ = 0;                                 // fixed steps posed (FitMemory::step)
    Real lastDt_ = engine::kDefaultFixedStep;            // the last step's (poseCarNow between steps)
};

}  // namespace citysim

#endif
