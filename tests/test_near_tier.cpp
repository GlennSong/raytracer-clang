// THE CITY'S CARS AROUND THE PLAYER (ADR-0716; was the near tier's test bed, ADR-0447/0448): every driven car is a lane
// car with a kinematic box, near the player as far from it. On the traffic lab's roads (assets/levels/tests/brain_lab.json)
// through the real LevelLoader, CityRenderSystem, PhysicsSystem, VehicleSystem and CityNearSystem, stepped as the viewer
// steps them, 60 times a second: a lane car gives way to a person crossing, the kerb lane keeps clear of parked cars,
// walkers near the player, the boxes follow their cars, and the player takes a car and gives it back.
//
//   RT_TEST_FILTER=near_tier ./build-viewer/physics_tests

#include "../src/engine/asset_root.h"   // levelFile (ADR-0671)
#include "test_framework.h"
#include "../src/engine/spot_book.h"

#include "../src/apps/citysim/city_brain.h"
#include "../src/apps/citysim/city_car.h"
#include "../src/apps/citysim/city_near.h"
#include "../src/apps/citysim/city_vehicles.h"
#include "../src/engine/scripting/vehicle_spec.h"
#include "../src/apps/citysim/city_physics.h"
#include "../src/apps/citysim/city_render.h"
#include "../src/apps/citysim/city_walkers.h"
#include "../src/apps/citysim/tick_slide.h"
#include "../src/sim_phase.h"
#include "../src/engine/control/city_requests.h"
#include "../src/engine/asset_manager.h"
#include "../src/engine/components.h"
#include "../src/engine/control/control_commands.h"
#include "../src/engine/frame_stats.h"
#include "../src/engine/level_loader.h"
#include "../src/engine/mesh_uploader.h"
#include "../src/engine/physics/physics_world.h"
#include "../src/engine/system.h"
#include "../src/engine/systems/camera_system.h"
#include "../src/engine/systems/physics_system.h"
#include "../src/engine/systems/vehicle_system.h"
#include "../src/renderer/renderer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace engine;
using citysim::CityNearSystem;

namespace {

constexpr Real kStep = 1.0 / 60.0;
constexpr Real kRunUp = 60.0;   // m before the junction a test's car starts (the traffic lab's longest lane in: 69.5 m)
constexpr Real kRunOn = 40.0;   // m along the lane out it is sent to
constexpr Real kRunSeconds = 180.0;   // the most a run is stepped

// A ROUTE THROUGH A JUNCTION WITH LIGHTS (labRoutes, below)
struct LabRoute {
    driving::PathPoint start, to;
    PathId approach, turn, exit;
    Real turnRadius = 0;
};

// Everything a frame needs (as tests/test_player_trace.cpp's rig, FrameOwners building the context as the app does),
// with the city, its near tier and the real VehicleSystem.
struct Rig {
    std::unique_ptr<Renderer> renderer = Renderer::create();
    RendererMeshUploader uploader{*renderer};
    AssetManager assets{uploader};
    World world;
    RenderView view;
    SimClock clock;
    Settings settings;
    JobSystem jobs{0};
    EventBus events;
    DebugDraw debug;
    AudioEngine audio;
    FrameStats stats;
    InputState input;
    InputMap actions;
    PlayerInputs players;
    XrState xr;
    bool quit = false;
    StateTransition transition;
    ControlCommands commands;
    PhysicsSystem physics;
    CameraSystem cameras;
    VehicleSystem vehicles{physics, cameras};
    citysim::CityRenderSystem city;
    CityNearSystem near{city, physics};
    citysim::CityVehicleSystem cityVehicles{city};   // E on a city car: it becomes a drivable one (ADR-0445)
    // THE VIEWER'S KINEMATIC BOXES (ADR-0449): CityPhysicsSystem keeps a box on every drawn car and walker, as the
    // viewer's arena does; the 3b crowd test ran without it, and its near cars never met a drawn car
    citysim::CityPhysicsSystem bridge{city, physics};
    bool withBridge = false;
    bool ok = false;
    double frameMs = 0, frameWorstMs = 0;
    double physicsMs = 0, physicsWorstMs = 0;   // PhysicsSystem's step alone
    uint64_t frames = 0;
    GamepadState pad;          // the stand-in player's pedals (the take-and-give-back case)
    bool withUpdate = false;   // VehicleSystem's per-frame update too (getting in and out)
    // FIXED STEPS IN ONE APP FRAME (RT_NEAR_STEPS_PER_FRAME; the viewer at `sim speed 16` runs 8, the clock's cap) and
    // the city stepped as the app steps it (RT_NEAR_CITY_AS_APP=1: CityRenderSystem::fixedUpdate, not step)
    int stepsPerFrame = std::getenv("RT_NEAR_STEPS_PER_FRAME") ? std::max(1, std::atoi(std::getenv("RT_NEAR_STEPS_PER_FRAME"))) : 1;
    bool cityAsApp = std::getenv("RT_NEAR_CITY_AS_APP") != nullptr;
    std::string pressNext;     // ...and an action pressed on the next frame

    FrameContext ctx() {
        return FrameOwners(world, *renderer, assets, view, clock, settings, jobs, events, debug, audio, stats, input, actions,
                           players, xr, quit, transition, &commands)
            .context(1280, 720, 1280, 720, clock.fixedStep(), 1.0, false);
    }
    // carsPerLaneKm > 0: the town's ambient traffic for this rig (kTestTraffic below), not the level's
    explicit Rig(const std::string& level = "brain_lab", bool daysOff = true, float carsPerLaneKm = 0.0f) {
        if (!LevelLoader::load(engine::levelFile(level, RT_SOURCE_DIR), world, *renderer, view,
                               assets, false))
            return;
        if (carsPerLaneKm > 0.0f) world.each<CitySimConfig>([&](Entity, CitySimConfig& c) { c.carsPerLaneKm = carsPerLaneKm; });
        if (!city.build(world, &assets, nullptr)) return;
        if (citysim::CityBrain* b = city.simMutable().brain(); b && daysOff) b->setDay(false);
        physics.initialize(nullptr);
        physics.createBodies(world);
        FrameContext c = ctx();
        near.onStart(c);
        // (as the arena: ADR-0449. RT_NEAR_BOX_LATE=1 leaves a switched car's box to the next sync, as before the fix:
        // the A/B that shows the crowd test catching it)
        if (!std::getenv("RT_NEAR_BOX_LATE")) near.useBoxes(&bridge);
        vehicles.onStart(c);
        ok = city.sim().drivingV2() != nullptr;
    }
    driving::Driving& d() { return *city.simMutable().drivingV2Mutable(); }
    // one fixed step, in the app's order: physics, the city (the driving's tick), the city's car bridge, the cars
    void frame() {
        if (withUpdate) {
            actions.beginFrame();
            actions.updateGamepad(pad);
            if (!pressNext.empty()) actions.injectPress(pressNext);   // (a key press for this frame)
            pressNext.clear();
        }
        FrameContext c = ctx();
        if (withUpdate) {
            cityVehicles.update(c);   // (registered before VehicleSystem, as in the arena)
            vehicles.update(c);
        }
        const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        physics.fixedUpdate(c);
        const double pms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        physicsMs += pms;
        physicsWorstMs = std::max(physicsWorstMs, pms);
        if (stepsPerFrame > 1 || cityAsApp) {
            // (the app's own fixed step: on a frame of several, the pose bake only on its last two)
            c.fixedStepIndex = static_cast<int>(frames % static_cast<uint64_t>(stepsPerFrame));
            c.fixedStepCount = stepsPerFrame;
            city.fixedUpdate(c);
        } else {
            city.step(world, kStep);
        }
        if (withBridge) bridge.fixedUpdate(c);   // (the arena's order: the city, its boxes, then the near tier)
        near.fixedUpdate(c);
        vehicles.fixedUpdate(c);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        frameMs += ms;
        frameWorstMs = std::max(frameWorstMs, ms);
        ++frames;
    }
    // the fleet slot and vehicle class of the level's first household car (what the lab cars are built as)
    void householdBody(int& slot, uint32_t& cls) {
        world.each<citysim::CityCarBody>([&](Entity, citysim::CityCarBody& b) {
            if (slot < 0) {
                slot = b.slot;
                cls = b.vehicleClass;
            }
        });
    }
    // step until the route's light turns `lamp` from another
    bool waitForLamp(const LabRoute& r, driving::Lamp lamp) {
        bool other = false;
        for (int i = 0; i < static_cast<int>(120 / kStep); ++i) {
            const driving::Lamp now = d().lamp(r.turn);
            if (now != lamp) other = true;
            else if (other) return true;
            frame();
        }
        return false;
    }
};

// WHERE A CAR IS DRAWN, its middle: a physics car's chassis, a lane car's body as the driving lays it
Vec2 middleOf(Rig& rig, Entity e) {
    if (const Vehicle* v = rig.world.get<Vehicle>(e))
        if (v->vehicleId != PhysicsWorld::INVALID_VEHICLE) {
            const Vec3 p = rig.physics.physicsWorld().vehiclePosition(v->vehicleId);
            return Vec2(p.x, p.z);
        }
    const citysim::CityCarBody* b = rig.world.get<citysim::CityCarBody>(e);
    const driving::Car* c = b ? rig.d().car(driving::CarId(b->id)) : nullptr;
    if (!c) return Vec2();
    const driving::CarPose pose = driving::carPose(*rig.d().roads(), rig.d().vehicleClasses(), rig.d().ruleSet(), *c);
    const Vec3 m = (pose.front + pose.rear) * 0.5;
    return Vec2(m.x, m.z);
}

// WHERE A CAR'S FRONT REALLY IS: a physics car's chassis a half driving-class length ahead, a lane car's front bumper
// as the driving lays it
Vec2 frontOf(Rig& rig, Entity e, Real halfLength) {
    if (const Vehicle* v = rig.world.get<Vehicle>(e))
        if (v->vehicleId != PhysicsWorld::INVALID_VEHICLE) {
            const PhysicsWorld& pw = rig.physics.physicsWorld();
            const Vec3 p = pw.vehiclePosition(v->vehicleId), f = pw.vehicleOrientation(v->vehicleId).rotate(Vec3(0, 0, 1));
            return Vec2(p.x, p.z) + normalize(Vec2(f.x, f.z)) * halfLength;
        }
    const citysim::CityCarBody* b = rig.world.get<citysim::CityCarBody>(e);
    const driving::Car* c = b ? rig.d().car(driving::CarId(b->id)) : nullptr;
    if (!c) return Vec2();
    const driving::CarPose pose = driving::carPose(*rig.d().roads(), rig.d().vehicleClasses(), rig.d().ruleSet(), *c);
    return Vec2(pose.front.x, pose.front.z);
}

// A point `along` metres along a path's centre line, and the line's direction there
void pointOn(const LaneGraph& roads, PathId path, Real along, Vec2& at, Vec2& dir) {
    const Path& P = roads.paths[path.index];
    at = roads.points[P.curve.first];
    dir = Vec2(1, 0);
    for (uint32_t k = P.curve.first; k + 1 < P.curve.end(); ++k) {
        const Real a = roads.along[k], b = roads.along[k + 1];
        dir = normalize(roads.points[k + 1] - roads.points[k]);
        at = roads.points[k] + dir * std::clamp(along - a, Real(0), b - a);
        if (along <= b) return;
    }
}

// THE ROUTE'S CENTRE LINE (lane in, connector, lane out), the same for every car measured
Real gapToCar(Vec2 middle, Vec2 forward, Real halfLength, Real halfWidth, Vec2 thing, Real radius) {
    const Vec2 d = thing - middle;
    const Real a = d.x * forward.x + d.y * forward.y, b = d.x * forward.y - d.y * forward.x;
    const Real dx = std::max(Real(0), std::fabs(a) - halfLength), dy = std::max(Real(0), std::fabs(b) - halfWidth);
    return std::sqrt(dx * dx + dy * dy) - radius;
}

// A ROUTE THROUGH A JUNCTION WITH LIGHTS (was city_near.h labRoutes, ADR-0447): from `runUp` m before the lane's end
// into the junction, round the turn, to `runOn` m along the lane out; the tightest turn first (labRoutes, below).
std::vector<LabRoute> labRoutes(const driving::Driving& d, Real runUp, Real runOn) {
    std::vector<LabRoute> out;
    const LaneGraph* roads = d.roads();
    if (!roads || !d.lightsRun()) return out;
    for (uint32_t p = 0; p < roads->paths.size(); ++p) {
        const Path& P = roads->paths[p];
        if (P.kind != PathKind::Connector || !P.from.valid() || P.next.count == 0) continue;
        if (d.lamp(PathId(p)) == driving::Lamp::Dark) continue;
        bool red = false;
        for (Real t = 0; t < d.lightTiming().cycle && !red; t += 1)
            red = driving::lampAt(*roads, d.rightOfWay(), PathId(p), t) == driving::Lamp::Red;
        if (!red) continue;
        const PathId exit = roads->nextPaths[P.next.first];
        if (P.from.index >= roads->paths.size() || exit.index >= roads->paths.size()) continue;
        if (roads->paths[P.from.index].length < runUp + kSamePoint || roads->paths[exit.index].length < runOn) continue;
        LabRoute r;
        r.approach = P.from;
        r.turn = PathId(p);
        r.exit = exit;
        r.turnRadius = P.tightestRadius;
        r.start.path = P.from;
        r.start.along = roads->paths[P.from.index].length - runUp;
        r.to.path = exit;
        r.to.along = runOn;
        out.push_back(r);
    }
    std::sort(out.begin(), out.end(), [](const LabRoute& x, const LabRoute& y) {
        return x.turnRadius != y.turnRadius ? x.turnRadius < y.turnRadius : x.turn.index < y.turn.index;
    });
    return out;
}

// A LANE CAR OF THE TEST'S OWN (was CityNearSystem::labCar): placed at `front` and sent to `to`, drawn by the city
constexpr driving::PersonId kLabPerson = 0xFFFF0000u;
Entity labCar(Rig& rig, uint32_t id, int slot, uint32_t cls, const driving::PathPoint& front, const driving::PathPoint& to,
              std::string* why) {
    driving::Driving* d = rig.city.simMutable().drivingV2Mutable();
    if (!d || cls >= d->vehicleClasses().size()) {
        if (why) *why = "the level has no new driving, or no such vehicle class";
        return Entity{};
    }
    const citysim::VehicleBody& fleet = rig.city.sim().fleetBody(slot);
    const driving::CarId car(id);
    if (!d->placeCar(car, cls, front, {}, why)) return Entity{};
    if (to.path.valid() && !d->beginTrip(car, kLabPerson, to).valid()) {
        d->removeCar(car);
        if (why) *why = "no way from there to the place it was sent to";
        return Entity{};
    }
    citysim::CityCarBody body;
    body.id = id;
    body.slot = slot;
    body.type = fleet.type;
    body.length = fleet.length;
    body.width = fleet.width;
    body.height = fleet.height;
    body.vehicleClass = cls;
    const driving::CarPose pose = driving::carPose(*d->roads(), d->vehicleClasses(), d->ruleSet(), *d->car(car));
    const Vec3 mid = (pose.front + pose.rear) * 0.5;
    Transform where;
    citysim::setCarPose(where, Vec2(mid.x, mid.z), Vec2(pose.body.x, pose.body.z), mid.y);
    const Entity e = rig.world.create();
    rig.world.add<Transform>(e, where);
    rig.world.add<PrevTransform>(e, PrevTransform{where});
    rig.world.add<citysim::CityCarBody>(e, body);
    rig.world.add<citysim::CityCarLink>(e, citysim::CityCarLink{});
    citysim::CityCarOnLane lane;
    lane.car = car;
    lane.roadYFrom = lane.roadY = mid.y;
    lane.driven = to.path.valid();
    rig.world.add<citysim::CityCarOnLane>(e, lane);
    rig.city.simMutable().poses().poseCarNow(rig.world, e, rig.city.sim());
    return e;
}

constexpr Real kThingAhead = 30.0;        // m: the thing stands this far along the lane from where the car starts
constexpr Real kThingRunSeconds = 240.0;  // the most a run is stepped (a test's bound: the checks say what happened)
// A LANE CAR AND A PERSON CROSSING: a person steps into the road ahead of a lane car and walks across it. The car stops
// short of them, and goes on once they are clear.
constexpr Real kCrossFrom = 6.0;      // m to the kerb side of the lane's line, where the person starts
constexpr Real kCrossWhen = 20.0;     // m: they step out when the car's front is this far short of where they cross
constexpr Real kWalkerSpeed = 1.4;    // m/s

TEST_CASE(near_tier_a_lane_car_stops_for_a_person_crossing) {
    Rig rig;
    CHECK(rig.ok);
    if (!rig.ok) return;
    int slot = -1;
    uint32_t cls = 0;
    rig.householdBody(slot, cls);
    const std::vector<LabRoute> routes = labRoutes(rig.d(), kRunUp, kRunOn);
    CHECK(!routes.empty());
    if (routes.empty()) return;
    const LabRoute& r = routes.front();
    const LaneGraph& roads = *rig.d().roads();
    Vec2 cross, dir;
    pointOn(roads, r.approach, r.start.along + kThingAhead + 10, cross, dir);
    const Vec2 kerbward(dir.y, -dir.x);
    std::string why;
    const Entity e = labCar(rig, 1000, slot, cls, r.start, r.to, &why);
    CHECK(e.valid());
    if (!e.valid()) return;
    const driving::CarId id(1000);
    const Real halfLength = rig.d().vehicleClasses().at(cls).length * 0.5;
    const Real halfWidth = rig.d().vehicleClasses().at(cls).width * 0.5;
    bool walking = false, stopped = false, wentOn = false, arrived = false;
    Real walked = 0, closest = 1e9, speedAtStep = 0;
    for (int i = 0; i < static_cast<int>(kThingRunSeconds / kStep); ++i) {
        const driving::Car* c = rig.d().car(id);
        if (!c) break;
        if (!c->driven) {
            arrived = true;
            break;
        }
        const Vec2 front = frontOf(rig, e, halfLength);
        const Real toCross = (cross - front).x * dir.x + (cross - front).y * dir.y;
        if (!walking && toCross <= kCrossWhen) {
            walking = true;
            speedAtStep = c->speed;
        }
        Vec2 person = cross + kerbward * kCrossFrom;
        if (walking) {
            walked = std::min(walked + kWalkerSpeed * kStep, 2 * kCrossFrom);
            person = cross + kerbward * (kCrossFrom - walked);
        }
        driving::RoadThing th;
        th.id = 77;
        th.person = true;
        th.at = person;
        th.halfAcross = citysim::CitySim::kWalkerHalfAcross;
        th.velocity = walking && walked < 2 * kCrossFrom ? kerbward * -kWalkerSpeed : Vec2();
        rig.city.simMutable().setExternalThings({th});
        rig.frame();
        const Vec2 mid = middleOf(rig, e);
        closest = std::min(closest, gapToCar(mid, dir, halfLength, halfWidth, person, th.halfAcross));
        if (walking && c->speed < driving::kStandingBelow) stopped = true;
        if (stopped && walked >= 2 * kCrossFrom && c->speed > 1.0) wentOn = true;
    }
    std::printf("    [thing] a person crossing ahead of a lane car (it was at %.1f m/s when they stepped out): stopped %d, "
                "the least gap %.2f m, went on once they were clear %d, arrived %d; horns %llu\n",
                speedAtStep, stopped ? 1 : 0, closest, wentOn ? 1 : 0, arrived ? 1 : 0,
                static_cast<unsigned long long>(rig.d().thingCounts().horns));
    CHECK(walking && stopped);
    CHECK(closest > 0);
    CHECK(wentOn && arrived);
}

// ---- Sitting 3b: the near tier in the crowd (ADR-0448) ---------------------------------------------------------------


constexpr Real kWalkSpeed = 1.4;      // m/s: the stand-in player walking
constexpr Real kDriveSpeed = 12.0;    // m/s: ...and then at a driving speed
constexpr int kWalkMinutes = 6;
constexpr int kDriveMinutes = 6;
constexpr Real kRouteLong = 2500.0;   // m of streets the stand-in follows (back along them when they run out)
constexpr Real kOffLane = 0.5;              // m: a near car's front this far off its lane's centre is off its lane
constexpr Real kStandingBelowSpeed = 0.1;   // m/s: ...and standing, slower than this
constexpr int kProbeStepsPerFrame = 8;      // the clock's cap (clock.h MAX_STEPS_PER_ADVANCE), what `sim speed 16` runs
// WHAT IS LEFT (ADR-0451): since drivers see what is in their way, whatever it is, no near car touches a parked car, a
// person on foot or another near car (each checked: 0). The chassis hits left are the ground: car 83 scraping the road
// under hard braking (the ground is a static body, which a driver's look never sees). A near car pushed off its line
// steers back within kSteerBack.
// STATE AFTER THE #306 RE-BAKE (ADR-0478, ADR-0479): the S7 bake put the near cars across sub-millimetre sidewalk slivers
// standing as 10 cm kerb faces in traffic_lab's j7 and j19 (hits on other things 0 -> 65, the longest off its lane 9.5 ->
// 220.7 s, car 148 resting against j19's). ADR-0479 opens the layers by 1 cm and the slivers are gone: hits on other
// things 65 -> 3 (car 179 on s260's real kerb at 0.69 m/s, and two on a walker), the longest off its lane 220.7 -> 4.3 s.
// STILL FAILING, left on purpose: hits on walkers 2, car 220 touching a walker on s15 at j11 (-259.8, 47.7) at 1.6 m/s,
// then 0.15 m/s. The pins below are not retaken until it passes (now: 14 at minute 9, in 76, out 64,
// 0x79168141d1414b43).
constexpr uint32_t kChassisHitsKnown = 8;
constexpr Real kOffLaneKnownWorst = 5;      // s: kSteerBack, the time a car pushed off its line takes to steer back


// THE STAND-IN PLAYER'S ROUTE: lane centre lines end to end from the lane nearest `from`, each the first lane on from
// the last (a busy part of the lab: its signalled junction at -270, 0 that the crowd's cars cross at the busy minute)
// Where the player's route starts on ci_town (the crowd test's level since ADR-0671; river_town's before, ADR-0492):
// the lane nearest downtown's centre, where the town's hubs put its busiest streets
const Vec2 kCiTownBusy(0, 0);
// THE TRAFFIC THESE RIGS RUN ci_town WITH: the near tier is about the cars and people round the player, and the rig runs
// the whole town's driving on one thread at 60 Hz (~29 us a car a tick, #395) -- the level's 10 cars a lane-km (~700) cost
// over a second a simulated second. 2 a lane-km (~140) still sends cars past the player every few seconds.
constexpr float kTestTraffic = 2.0f;
// ...and the cases about the walkers, whose subject is the people: a handful of cars (~9). The driving's look ahead is
// most of a ci_town rig's time (#395): 2 a lane-km made the near-LOD case 104 s, this 35 s.
constexpr float kFewCars = 0.1f;
// ...and on traffic_lab (its 300 cars that drive round for ever): beside the signalled junction at -270, 0
const Vec2 kTrafficLabJunction(-270, 0);

Entity standInPlayer(Rig& rig, Vec2 at) {
    // (the level's own player, standing at its spawn, is not the one followed: the stand-in is the only player)
    std::vector<Entity> players;
    rig.world.each<ControlledBy>([&](Entity e, ControlledBy&) { players.push_back(e); });
    for (const Entity e : players) rig.world.remove<ControlledBy>(e);
    const Entity p = rig.world.create();
    Transform t;
    t.position = Vec3(at.x, 1.0, at.y);
    rig.world.add<Transform>(p, t);
    rig.world.add<ControlledBy>(p, ControlledBy{});
    return p;
}

}  // namespace

// THE KERB LANE KEEPS CLEAR OF PARKED CARS (ADR-0450, #302): on traffic_lab's roads (as brain_crowd, which drove them,
// until ADR-0492), along every lane path beside a kerb
// parking band, sampled every kClearanceStep, the side gap from a car on the path to a car in the nearest kerb space
// beside it, and from the car to its street's centre line (oncoming traffic beyond), each for the WIDEST car of the
// fleet on both sides. Before #302 the line ran through the band's inner part and the gap to a parked van was below 0.
constexpr Real kClearanceStep = 2.0;     // m along a path between samples
constexpr Real kBesideSpace = 4.0;       // m: a space whose middle is within this of the sample, along the road, is beside it
constexpr Real kLeastSideGap = 0.3;      // m: a car passing a parked car leaves at least this
TEST_CASE(near_tier_the_kerb_lane_keeps_clear_of_parked_cars) {
    Rig rig("traffic_lab", false);
    CHECK(rig.ok);
    if (!rig.ok) return;
    const RoadModel& model = *rig.d().model();
    const LaneGraph& roads = *rig.d().roads();
    Real widest = 0;
    for (int s = 0; s < rig.city.sim().fleetSize(); ++s) widest = std::max(widest, rig.city.sim().fleetBody(s).width);
    Real leastToParked = 1e9, leastToMiddle = 1e9, mostToParked = 0, widthDriven = 0;
    int paths = 0, samples = 0;
    for (uint32_t pi = 0; pi < roads.paths.size(); ++pi) {
        const Path& P = roads.paths[pi];
        if (P.kind != PathKind::Lane || P.street >= model.streets.size()) continue;
        const ModelSection& sec = model.streets[P.street].section;
        if (!(sec.parking > 0)) continue;
        const std::vector<KerbSpace> spaces = model.kerbSpacesOf(ModelStreetId(P.street));
        bool any = false;
        for (Real at = kClearanceStep; at < P.length - kClearanceStep; at += kClearanceStep) {
            const Vec2 q = roads.pointAt(PathId(pi), at), dir = roads.directionAt(PathId(pi), at);
            const RoadFrontage f = model.frontageAt(q);
            if (f.valid()) leastToMiddle = std::min(leastToMiddle, f.distance);
            for (const KerbSpace& sp : spaces) {
                KerbSpacePose pose;
                if (!model.kerbSpacePose(sp, pose)) continue;
                const Vec2 d = pose.at - q;
                if (std::fabs(d.x * dir.x + d.y * dir.y) > kBesideSpace) continue;
                const Real side = std::fabs(d.x * dir.y - d.y * dir.x);
                if (side > sec.parking + P.width) continue;   // (the far kerb's spaces)
                leastToParked = std::min(leastToParked, side);
                mostToParked = std::max(mostToParked, side);
                any = true;
                ++samples;
            }
        }
        if (any) {
            ++paths;
            widthDriven = P.width;
        }
    }
    const Real gapToParked = leastToParked - widest, gapToMiddle = leastToMiddle - widest * 0.5;
    std::printf("    [kerb-lane] %d lane paths beside parked spaces, %d samples; driven width %.2f m; a car's middle from a "
                "parked car's middle %.2f-%.2f m; from the centre line at least %.2f m; the widest car %.2f m: side gap to a "
                "parked car of that width %.2f m, to the centre line %.2f m (%.2f m between two passing)\n",
                paths, samples, widthDriven, leastToParked, mostToParked, leastToMiddle, widest, gapToParked, gapToMiddle,
                2 * gapToMiddle);
    CHECK(paths > 0);
    CHECK(gapToParked >= kLeastSideGap);
    CHECK(gapToMiddle >= kLeastSideGap * 0.5);
}

// THE WALKERS ON ONE ci_town (ADR-0672: three cases that each loaded the town, one load now; #398 the knock counts), with CityWalkerSystem
// stepped as the viewer steps it and the posed records asked for (the viewer has them where the renderer has the GPU
// crowd). In order, the player in the busiest part of town:
// - A NEAR LOD (ADR-0538): the people with a walker are the ones out on the street within the brain's near ring of the
//   player, never one past its leaving radius. The island's viewer ran at 5 fps when every person out on the street
//   island-wide had one (8,652). Counted here, and again at the town's south-west edge at the end: fewer there.
// - POSED WALKERS (ADR-0528): a near person with no capsule is a record, not an entity: every record's agent out on the
//   street within the near ring, records and agents one to one. A record starts where the entities' own slide has the
//   walker as its tick begins (CityRenderSystem::drawnAgentPos) and ends where the sim has it, and between ticks the
//   slide over it (tick_slide.h, the rule crowd.comp copies) is drawnAgentPos. `who?` knows a posed walker; `knock`
//   gives the nearest posed one a capsule and throws it.
// - THE PLAYER'S CAR KNOCKS A WALKER DOWN (ADR-0569): a car the player drives is an engine::Vehicle, which the walkers
//   list from the Vehicles themselves, not from the city's cars (carsNear asks only the cars on a lane). A Jolt car set
//   going at a walker with a capsule from behind it, at 12 m/s, throws it: `knock?` counts one more.
TEST_CASE(near_tier_walkers_near_lod_posed_and_knocked) {
    Rig rig("ci_town", false, kFewCars);
    CHECK(rig.ok);
    if (!rig.ok) return;
    citysim::CityWalkerSystem walkers(rig.city, rig.physics);
    walkers.forcePosedRecords(true);
    // (the verbs the engine lists, which the walker system answers: application_commands.cpp)
    for (const char* v : {"who?", "knock?", "walkers?"})
        rig.commands.add(v, v, "listed for the walker system", [](const engine::ControlCommand&) { return std::string("err none"); });
    FrameContext c = rig.ctx();
    walkers.onStart(c);
    const Entity player = standInPlayer(rig, kCiTownBusy);
    const citysim::CitySim& sim = rig.city.sim();
    const auto step = [&]() {
        rig.frame();
        FrameContext f = rig.ctx();
        walkers.fixedUpdate(f);
    };
    const auto run = [&](Vec2 at, Real seconds) {
        rig.world.get<Transform>(player)->position = Vec3(at.x, 1.0, at.y);
        for (int t = 0; t < static_cast<int>(seconds / kStep); ++t) step();
    };
    const auto knocks = [&]() {
        const std::string a = rig.commands.run(engine::parseControlCommand("knock?"));
        return std::atoi(a.c_str() + (a.rfind("ok ", 0) == 0 ? 3 : 0));
    };

    // A NEAR LOD: who has a walker, by distance
    const auto count = [&](const char* where, Vec2 at) {
        int out = 0, total = 0;
        Real farthest = 0;
        for (const int id : walkers.walkerAgents()) {
            if (id < 0 || id >= static_cast<int>(sim.agents().size())) continue;
            ++total;
            const Real d = (sim.agents()[static_cast<std::size_t>(id)].pos - at).length();
            farthest = std::max(farthest, d);
            out += d > sim.pedDemoteRadius ? 1 : 0;
        }
        int street = 0;
        for (const int i : sim.streetAgents()) street += sim.pedVisible(i) ? 1 : 0;
        std::printf("    [walkers] %s: %d walkers of %d people out on the street (the near ring %.0f m, leaving at %.0f m); "
                    "the farthest %.0f m, past the leaving radius %d\n",
                    where, total, street, sim.pedPromoteRadius, sim.pedDemoteRadius, farthest, out);
        CHECK(out == 0);
        CHECK(total < street);
        return total;
    };
    run(kCiTownBusy, 120);
    while (!sim.tickedLastStep()) step();   // (just after a tick: the records are this tick's)
    const int inTown = count("the busiest part of town", kCiTownBusy);
    CHECK(inTown > 0);

    // POSED WALKERS: the records, at a tick
    {
        const std::vector<int>& ids = walkers.posedAgents();
        const std::vector<engine::Renderer::CrowdPosed>& recs = walkers.posedRecords();
        const int entities = static_cast<int>(walkers.walkerAgents().size()) - static_cast<int>(ids.size());   // (the walkers with one)
        CHECK(ids.size() == recs.size());
        CHECK(!ids.empty());
        int startsOnSlide = 0, endsAtSim = 0, out = 0;
        for (std::size_t k = 0; k < ids.size() && k < recs.size(); ++k) {
            const citysim::Agent& a = sim.agents()[static_cast<std::size_t>(ids[k])];
            out += (!sim.pedVisible(ids[k]) || (a.pos - kCiTownBusy).length() > sim.pedDemoteRadius) ? 1 : 0;
            const Vec2 drawn = rig.city.drawnAgentPos(ids[k]);
            startsOnSlide += (Vec2(recs[k].from[0], recs[k].from[2]) - drawn).length() < 1e-3 ? 1 : 0;
            endsAtSim += (Vec2(recs[k].to[0], recs[k].to[2]) - a.pos).length() < 1e-3 ? 1 : 0;
        }
        std::printf("    [posed] %zu posed walkers (records %zu, %zu kinds) and %d walker entities; %d begin on the entities' slide, %d end "
                    "where the sim has them, %d out of the near ring or off the street\n",
                    ids.size(), recs.size(), rig.city.nearCrowd().kinds.size(), entities, startsOnSlide, endsAtSim, out);
        CHECK(out == 0);
        // (a body just given up eases from where its capsule was: those few are off by its handoff)
        CHECK(startsOnSlide * 10 >= static_cast<int>(ids.size()) * 9);
        CHECK(endsAtSim * 10 >= static_cast<int>(ids.size()) * 9);
        // between ticks: the slide over a record is drawnAgentPos
        const std::vector<int> idsAtTick = ids;
        const std::vector<engine::Renderer::CrowdPosed> recsAtTick = recs;
        step();
        CHECK(!sim.tickedLastStep());
        const Real frac = citysim::tickSlideFraction(sim.secondsSinceTick(), sim.tickPeriod());
        CHECK(frac > 0.0 && frac < 1.0);
        int slidAlike = 0, slid = 0;
        for (std::size_t k = 0; k < idsAtTick.size(); ++k) {
            const Vec2 from(recsAtTick[k].from[0], recsAtTick[k].from[2]), to(recsAtTick[k].to[0], recsAtTick[k].to[2]);
            if ((from - rig.city.drawnAgentPos(idsAtTick[k])).length() > 5.0) continue;   // (a handoff's)
            ++slid;
            const Vec2 onRecord = citysim::tickSlidePos(from, to, frac);
            // (drawnAgentPos at this step: the agent's own tick ends, which a record without a handoff is)
            slidAlike += (onRecord - rig.city.drawnAgentPos(idsAtTick[k])).length() < 0.05 ? 1 : 0;
        }
        std::printf("    [posed] between ticks (%.2f of the tick): %d of %d records slide where the entities' rule draws them\n", frac,
                    slidAlike, slid);
        CHECK(slid > 0 && slidAlike * 10 >= slid * 9);
        // who? knows a posed walker: the sim's description, and how it is drawn
        const int asked = walkers.posedAgents().empty() ? idsAtTick.front() : walkers.posedAgents().front();
        rig.commands.run(engine::parseControlCommand("who? " + std::to_string(asked)));
        step();
        const std::string who = rig.commands.run(engine::parseControlCommand("who?"));
        std::printf("    [posed] who? %d: %s\n", asked, who.substr(0, 160).c_str());
        CHECK(who.find("posed by the GPU crowd") != std::string::npos);
        // knock: the walker nearest the player is thrown -- a posed one is given a capsule first (within 2 s). (Capsules
        // only within a metre of the player, so the nearest is a posed one.)
        walkers.setBodyRadius(1.0);
        run(kCiTownBusy, 1.0);
        int capsules = 0;
        rig.world.each<engine::CharacterController>([&](Entity, engine::CharacterController&) { ++capsules; });
        std::printf("    [posed] with capsules only within a metre: %d capsules, %zu posed\n", capsules, walkers.posedAgents().size());
        const int before = knocks();
        rig.events.publish(engine::KnockRequest{});
        run(kCiTownBusy, 2.5);
        const int after = knocks();
        std::printf("    [posed] knocks before %d, after %d\n", before, after);
        CHECK(after > before);
    }

    // THE PLAYER'S CAR: capsules back at their usual reach, then a walker with one, walking, come at from behind
    walkers.setBodyRadius(140.0);
    run(kCiTownBusy, 10.0);
    {
        // where each capsule is and which way it goes (over a quarter of a second)
        const auto capsulesNow = [&]() {
            std::vector<std::pair<Entity, Vec3>> out;
            rig.world.each<Transform, engine::CharacterController>(
                [&](Entity e, Transform& t, engine::CharacterController&) { out.push_back({e, t.position}); });
            return out;
        };
        const std::vector<std::pair<Entity, Vec3>> before = capsulesNow();
        run(kCiTownBusy, 0.25);
        Entity target;
        Vec3 at, vel;
        for (const std::pair<Entity, Vec3>& b : before) {
            const Transform* t = rig.world.get<Transform>(b.first);
            if (!t || !rig.world.has<engine::CharacterController>(b.first)) continue;
            const Vec3 v = (t->position - b.second) * (1.0 / 0.25);
            if (std::sqrt(v.x * v.x + v.z * v.z) < 0.8) continue;   // (walking, so it has a way to be come at from behind)
            target = b.first;
            at = t->position;
            vel = v;
            break;
        }
        CHECK(target.valid());
        if (target.valid()) {
            const int knocksBefore = knocks();
            // the car: 6 m behind it on its way, aimed at where it will be, going at 12 m/s
            const Vec2 dir = engine::normalize(Vec2(vel.x, vel.z));
            constexpr Real kCarSpeed = 12.0;
            const Vec2 from = Vec2(at.x, at.z) - dir * 6.0;
            const Vec2 aim = Vec2(at.x, at.z) + Vec2(vel.x, vel.z) * (6.0 / kCarSpeed);
            const Vec2 heading = engine::normalize(aim - from);
            const Entity car = rig.world.create();
            Transform t;
            t.position = Vec3(from.x, at.y + 0.2, from.y);
            t.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(heading.x, heading.y));
            rig.world.add<Transform>(car, t);
            rig.world.add<engine::PrevTransform>(car, engine::PrevTransform{t});
            Vehicle v;
            v.startMoving = true;
            v.startVelocity = Vec3(heading.x * kCarSpeed, 0, heading.y * kCarSpeed);
            rig.world.add<Vehicle>(car, v);
            run(kCiTownBusy, 2.0);
            const int knocksAfter = knocks();
            std::printf("    [knock] the car made: %d; knocks before %d, after %d\n",
                        rig.world.get<Vehicle>(car) && rig.world.get<Vehicle>(car)->vehicleId != PhysicsWorld::INVALID_VEHICLE ? 1 : 0,
                        knocksBefore, knocksAfter);
            CHECK(knocksAfter > knocksBefore);
        }
    }

    // A NEAR LOD, at the edge of town
    const Vec2 edge(-900, -300);
    run(edge, 30);
    const int atEdge = count("the town's south-west edge", edge);
    CHECK(atEdge < inTown);
    FrameContext f = rig.ctx();
    walkers.onStop(f);
}

// THE WALKERS' CAPSULES MOVED ON THE JOB POOL (ADR-0562): ci_town's downtown for a minute, CityWalkerSystem
// stepped as the viewer steps it, at 1 thread and the viewer's count (RT_REPEAT_THREADS for others) -- every walker's capsule where
// it ended, bit for bit, and the driving's state, the same each time.
TEST_CASE(near_tier_walkers_are_repeatable) {
    const int seconds = std::getenv("RT_REPEAT_SECONDS") ? std::atoi(std::getenv("RT_REPEAT_SECONDS")) : 60;
    const auto runOnce = [seconds](int threads) -> uint64_t {
        engine::sim_phase::setThreads(threads);
        Rig rig("ci_town", false, kFewCars);
        CHECK(rig.ok);
        if (!rig.ok) return 0;
        citysim::CityWalkerSystem walkers(rig.city, rig.physics);
        FrameContext c = rig.ctx();
        walkers.onStart(c);
        const Entity player = standInPlayer(rig, kCiTownBusy);
        rig.world.get<Transform>(player)->position = Vec3(kCiTownBusy.x, 1.0, kCiTownBusy.y);
        for (int t = 0; t < static_cast<int>(seconds / kStep); ++t) {
            rig.frame();
            FrameContext f = rig.ctx();
            walkers.fixedUpdate(f);
        }
        uint64_t h = rig.d().stateHash();
        const auto mix = [&h](double v) {
            uint64_t bits = 0;
            std::memcpy(&bits, &v, sizeof(v) < sizeof(bits) ? sizeof(v) : sizeof(bits));
            h = (h ^ bits) * 1099511628211ull;
        };
        int capsules = 0;
        const PhysicsWorld& pw = rig.physics.physicsWorld();
        rig.world.each<Transform, CharacterController>([&](Entity, Transform& t, CharacterController& cc) {
            if (cc.characterId == INVALID_CHARACTER) return;
            ++capsules;
            const Vec3 p = pw.characterPosition(cc.characterId);
            mix(p.x); mix(p.y); mix(p.z);
            mix(t.position.x); mix(t.position.y); mix(t.position.z);
        });
        std::printf("    [repeat] %d thread(s): %d s, %d capsules, %zu walkers; the hash %016llx\n", threads, seconds, capsules,
                    walkers.walkerAgents().size(), static_cast<unsigned long long>(h));
        CHECK(capsules > 0);
        FrameContext f = rig.ctx();
        walkers.onStop(f);
        return h;
    };
    // one thread against the viewer's own count (ADR-0671: 24 as well was a third town load, ~70 s, for an order bug
    // that shows at any count over one); RT_REPEAT_THREADS=1,8,24 for more
    std::vector<int> counts = {1, engine::sim_phase::kDefaultSimThreads};
    if (const char* e = std::getenv("RT_REPEAT_THREADS")) {
        counts.clear();
        for (const char* c = e; *c;) {
            counts.push_back(std::atoi(c));
            while (*c && *c != ',') ++c;
            if (*c == ',') ++c;
        }
    }
    const uint64_t one = runOnce(counts.front());
    for (std::size_t k = 1; k < counts.size(); ++k) CHECK(runOnce(counts[k]) == one);
    engine::sim_phase::setThreads(0);
}

// THE DRAWN CARS' BOXES FOLLOW THEIR CARS EVERY FIXED STEP (ADR-0454): eight fixed steps a frame, as the viewer runs at
// `sim speed 16`, on traffic_lab (300 cars, no near tier), with the viewer's kinematic boxes. Each step, every lane
// car's box moves by what the car moved (the bridge sets the box's target in one step and the next physics step
// carries it there, so the box's move this step is the car's move the step before). Before ADR-0454 the boxes were
// read from the drawing's bake, which ran only on a frame's last two steps: they stood still for six steps and then
// jumped six steps' worth.
TEST_CASE(near_tier_boxes_follow_their_cars_every_fixed_step) {
    Rig rig("traffic_lab", false);
    CHECK(rig.ok);
    if (!rig.ok) return;
    rig.withBridge = true;
    rig.cityAsApp = true;
    rig.stepsPerFrame = kProbeStepsPerFrame;
    constexpr Real kBoxFollows = 0.02;   // m: a box's step off its car's step (the kinematic move is exact to the step)
    constexpr Real kPutDown = 5.0;       // m: a car moved further in one step was put down again, not driven
    constexpr int kSteps = 6 * 60;       // six seconds
    struct Seen { Vec2 box, car, carBefore; int steps = 0; };
    std::map<uint32_t, Seen> seen;
    uint64_t looks = 0, off = 0;
    Real worst = 0;
    uint32_t worstCar = 0;
    int worstStep = 0;
    for (int i = 0; i < kSteps; ++i) {
        rig.frame();
        rig.world.each<citysim::CityCarBody, citysim::CityCarOnLane>(
            [&](Entity e, citysim::CityCarBody& b, citysim::CityCarOnLane&) {
                const PhysicsBodyId box = rig.bridge.entityCarBox(rig.world, e);
                if (box == INVALID_PHYSICS_BODY) {
                    seen.erase(b.id);
                    return;
                }
                const Vec3 bp = rig.physics.physicsWorld().bodyPosition(box);
                const Vec2 boxAt(bp.x, bp.z), carAt = middleOf(rig, e);
                std::map<uint32_t, Seen>::iterator s = seen.find(b.id);
                if (s == seen.end()) {
                    seen[b.id] = Seen{boxAt, carAt, carAt, 1};
                    return;
                }
                Seen& was = s->second;
                if (was.steps >= 2) {
                    const Vec2 carMove = was.car - was.carBefore;
                    if (carMove.length() < kPutDown) {
                        const Real miss = ((boxAt - was.box) - carMove).length();
                        ++looks;
                        if (miss > kBoxFollows) ++off;
                        if (miss > worst) {
                            worst = miss;
                            worstCar = b.id;
                            worstStep = i;
                        }
                    }
                }
                was.carBefore = was.car;
                was.car = carAt;
                was.box = boxAt;
                ++was.steps;
            });
    }
    std::printf("    [boxes] %llu looks at a lane car's box over %d fixed steps at %d a frame: %llu off their car's step by "
                "more than %.2f m; the worst %.3f m (car %u, step %d)\n",
                static_cast<unsigned long long>(looks), kSteps, rig.stepsPerFrame, static_cast<unsigned long long>(off),
                kBoxFollows, worst, worstCar, worstStep);
    CHECK(looks > 10000u);
    CHECK(off == 0u);
}

// THE PLAYER TAKES A NEAR CAR AND GIVES IT BACK (#293; ADR-0448), on brain_lab: ana drives her household's car (car
// 0); it becomes a physics car; the stand-in player gets in with the real key (VehicleSystem's enter, which only changes
// who is at the wheel), drives it a little, stops and gets out; the household has it back where it stands, and ana uses
// it again.
TEST_CASE(near_tier_the_player_takes_a_lane_car_and_gives_it_back) {
    Rig rig;
    CHECK(rig.ok);
    citysim::CityBrain* brain = rig.city.simMutable().brain();
    CHECK(brain != nullptr);
    if (!rig.ok || !brain) return;
    rig.withUpdate = true;
    rig.pad.connected = true;
    rig.actions.bindAxis("drive_throttle", GamepadAxis::RightTrigger, 1.0);
    rig.actions.bindButton("drive_brake", GamepadAxis::LeftTrigger);
    const Entity car = brain->carEntity(0);
    CHECK(car.valid());
    if (!car.valid()) return;
    std::string why;
    CHECK(brain->goTo(0, "far", &why));
    // her car on the road at speed, a lane car (ADR-0716: the driving's record is where it is)
    bool near = false;
    for (int i = 0; i < static_cast<int>(240 / kStep) && !near; ++i) {
        rig.frame();
        const citysim::CityCarOnLane* lane = rig.world.get<citysim::CityCarOnLane>(car);
        // (on a lane with 40 m of it left: the player stops it on that street, not in a junction, where a car left is
        // off the road for the brain, ADR-0443 -- it rolls on while the player gets to it, a lane car until then)
        const driving::Car* dc = lane ? rig.d().car(lane->car) : nullptr;
        const bool midStreet = dc && rig.d().roads()->paths[dc->path.index].kind == PathKind::Lane &&
                               rig.d().roads()->paths[dc->path.index].length - dc->along > 40.0;
        if (lane && lane->driven && lane->speed > 8.0 && midStreet)
            near = true;
    }
    CHECK(near);
    if (!near) {
        std::printf("    [near-take] her car was never driving mid-street at speed\n");
        return;
    }
    // HER SEAT (ADR-0578): the driver's seat of her car is hers in the spot book
    const SpotKey wheel{SpotGroup{car, 0}, 0};
    CHECK(rig.city.sim().spotBook().holderOf(wheel) == brain->residentAgent(0));
    // THE KEY: the stand-in player beside it, E
    const Entity player = standInPlayer(rig, Vec2());
    bool inIt = false;
    for (int i = 0; i < 120 && !inIt; ++i) {
        const Transform* ct = rig.world.get<Transform>(car);
        rig.world.get<Transform>(player)->position = ct->position + Vec3(0, 0.5, 0);
        if (i % 10 == 0) rig.pressNext = "enter_vehicle";
        rig.frame();
        const Vehicle* v = rig.world.get<Vehicle>(car);
        inIt = v && v->driver == player;
    }
    CHECK(inIt);
    rig.frame();   // (the city sees who is at the wheel)
    const citysim::CityCarLink* link = rig.world.get<citysim::CityCarLink>(car);
    std::printf("    [near-take] in it: taken %u; the household's link away %d; ana is %s; the car a Vehicle %d\n",
                rig.near.counts().taken, link && link->away ? 1 : 0, brain->stateName(0).c_str(),
                rig.world.has<Vehicle>(car) ? 1 : 0);
    CHECK(rig.near.counts().taken == 1u);
    CHECK(link && link->away);
    CHECK(rig.city.sim().spotBook().holderOf(wheel) == SpotBook::kPlayer);   // (hers let go as she was put out; the player's)
    // DRIVE IT a little, then stop
    // (straight on, the wheel let go: a short run, so it is still on the road when it stops)
    rig.pad.axes[static_cast<std::size_t>(GamepadAxis::RightTrigger)] = 0.4f;
    for (int i = 0; i < static_cast<int>(1 / kStep); ++i) rig.frame();
    rig.pad.axes[static_cast<std::size_t>(GamepadAxis::RightTrigger)] = 0;
    rig.pad.axes[static_cast<std::size_t>(GamepadAxis::LeftTrigger)] = 1.0f;
    const Vehicle* v = rig.world.get<Vehicle>(car);
    Real moved = 0;
    for (int i = 0; i < static_cast<int>(8 / kStep) && v; ++i) {
        rig.frame();
        v = rig.world.get<Vehicle>(car);
        if (v) moved = std::max(moved, rig.physics.physicsWorld().vehicleVelocity(v->vehicleId).length());
        // (stopped: out at once -- the brake held at rest puts the box in reverse, and it creeps back from there)
        if (v && i > 10 && rig.physics.physicsWorld().vehicleVelocity(v->vehicleId).length() < 0.3) break;
        if (v && std::getenv("RT_NEAR_LOG") && i % 30 == 0)
            std::printf("    [near-take] braking: %.2f m/s, brake %.2f, throttle %.2f\n",
                        rig.physics.physicsWorld().vehicleVelocity(v->vehicleId).length(), v->brake, v->throttle);
    }
    rig.pad.axes[static_cast<std::size_t>(GamepadAxis::LeftTrigger)] = 0;
    // OUT, and given back
    rig.pressNext = "enter_vehicle";
    rig.frame();
    for (int i = 0; i < static_cast<int>(10 / kStep) && rig.near.counts().givenBack == 0; ++i) rig.frame();
    const Transform* at = rig.world.get<Transform>(car);
    std::printf("    [near-take] drove it at up to %.2f m/s; given back %u, at %.1f %.1f; a Vehicle %d; the household's link away "
                "%d\n",
                moved, rig.near.counts().givenBack, at->position.x, at->position.z, rig.world.has<Vehicle>(car) ? 1 : 0,
                link && link->away ? 1 : 0);
    CHECK(moved > 2.0);
    CHECK(rig.near.counts().givenBack == 1u);
    CHECK(!rig.world.has<Vehicle>(car));
    CHECK(link && !link->away);
    // THE HOUSEHOLD USES IT AGAIN: ana sent on, by car
    CHECK(brain->goTo(0, "work", &why));
    bool usedAgain = false;
    for (int i = 0; i < static_cast<int>(300 / kStep) && !usedAgain; ++i) {
        rig.frame();
        const citysim::CityCarOnLane* lane = rig.world.get<citysim::CityCarOnLane>(car);
        usedAgain = lane && lane->driven;
    }
    std::printf("    [near-take] ana's plan: %s | %s; her car on a trip again %d\n", brain->planText(0).c_str(),
                brain->planReason(0).c_str(), usedAgain ? 1 : 0);
    CHECK(usedAgain);
}


// THE PLAYER'S CAR STRIKES A LANE CAR (ADR-0716), on the traffic lab: a drivable car (the fleet's own spec) is put
// behind a driven lane car, in its lane and facing its way, and sent into it 12 m/s faster. The struck car's kinematic
// box meets the Jolt chassis; the driving makes it a wreck where it stands.
TEST_CASE(near_tier_the_players_car_strikes_a_lane_car_into_a_wreck) {
    Rig rig("traffic_lab", false);
    CHECK(rig.ok);
    if (!rig.ok) return;
    rig.withBridge = true;
    constexpr Real kBehind = 10.0;    // m behind the lane car's middle the drivable car starts
    constexpr Real kFaster = 12.0;    // m/s faster than the lane car (struck_at is 4.5; the contact reads lower)
    // a driven lane car with a box, moving, mid-lane with room behind it
    Entity target;
    driving::CarId targetId;
    for (int i = 0; i < static_cast<int>(60 / kStep) && !target.valid(); ++i) {
        rig.frame();
        rig.world.each<citysim::CityCarOnLane>([&](Entity e, citysim::CityCarOnLane& lane) {
            if (target.valid() || !lane.driven || lane.speed < 4.0) return;
            const driving::Car* c = rig.d().car(lane.car);
            if (!c || rig.d().roads()->paths[c->path.index].kind != PathKind::Lane || c->along < kBehind + 15.0) return;
            if (rig.bridge.entityCarBox(rig.world, e) == INVALID_PHYSICS_BODY) return;
            target = e;
            targetId = lane.car;
        });
    }
    CHECK(target.valid());
    if (!target.valid()) return;
    int slot = -1;
    uint32_t cls = 0;
    rig.householdBody(slot, cls);
    engine::VehicleSpec spec;
    std::string why;
    const bool built = citysim::slotVehicleSpec(rig.city, slot < 0 ? 0 : slot, spec, nullptr, &why);
    if (!built) std::printf("    [strike] no drivable spec: %s\n", why.c_str());
    CHECK(built);
    if (!built) return;
    const driving::Car* c = rig.d().car(targetId);
    Vec2 at, dir;
    pointOn(*rig.d().roads(), c->path, c->along, at, dir);
    const Vec2 mid = middleOf(rig, target);
    const Vec2 from = mid - dir * kBehind;
    const Transform* tt = rig.world.get<Transform>(target);
    const Vec3 pos(from.x, tt->position.y + spec.config.chassisHalfExtent.y + 0.35, from.y);
    const Entity mine = engine::spawnVehicle(rig.world, rig.assets, spec, pos, std::atan2(dir.x, dir.y) * 57.29577951308232);
    rig.frame();   // (VehicleSystem makes its Jolt car)
    const Vehicle* v = rig.world.get<Vehicle>(mine);
    CHECK(v && v->vehicleId != PhysicsWorld::INVALID_VEHICLE);
    if (!v || v->vehicleId == PhysicsWorld::INVALID_VEHICLE) return;
    const PhysicsBodyId body = rig.physics.physicsWorld().vehicleBody(v->vehicleId);
    const Real speed = rig.world.get<citysim::CityCarOnLane>(target)->speed + kFaster;
    bool hit = false;
    for (int i = 0; i < static_cast<int>(4 / kStep) && !hit; ++i) {
        if (i < 30) rig.physics.physicsWorld().setLinearVelocity(body, Vec3(dir.x * speed, 0, dir.y * speed));
        rig.frame();
        hit = rig.near.counts().struck > 0;
    }
    std::printf("    [strike] struck %u, bumps %u; the driving's struck %llu, wreck %d\n", rig.near.counts().struck,
                rig.near.counts().bumps, static_cast<unsigned long long>(rig.d().crashCounts().struck),
                rig.d().isWreck(targetId) ? 1 : 0);
    CHECK(rig.near.counts().struck == 1u);
    CHECK(rig.d().crashCounts().struck == 1u);
    CHECK(rig.d().isWreck(targetId));
}
