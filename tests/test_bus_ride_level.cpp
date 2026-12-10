// THE PLAYER RIDES A BUS IN THE BUS LAB (ci_town until ADR-0674, river_town before ADR-0671; ADR-0486; the level test ADR-0459
// deleted with the old buses, back on the new). The ride is a bus test, so it runs where buses are all that happens: a
// town's emergent traffic promises no one bus reaches its next stop in time (ADR-0674). The boards case stays on ci_town
// for its regional buses, lowered onto the clock beyond the ring and raised back.
// The real level through LevelLoader on the NullRenderer, Jolt, the real PlayerSystem walking the player, the city
// stepped as the app steps it (its kinematic boxes, the near tier and the VehicleSystem in the arena's order), and the
// BusRideSystem. A script on the pad: wait for a bus to stand at a stop, walk to its doorway from the pavement and in
// when its doors are open, sit,
// stand, try the door while it drives (it stays shut), and walk out at the next stop.
//
// What it holds the ride to:
//   - ON by walking: the player walks into the doorway's mouth while the bus stands, and is aboard that bus;
//   - HELD: standing still, aboard a standing bus, the player's place in its frame does not move; driving, it never
//     jumps (no step moves it more than a few centimetres in the bus) -- the carrier is the bus's own pose;
//   - never physical: the bus carrying the player is never made a physics car by the near tier (its box would push
//     the player out);
//   - E sits you on an offered seat and E stands you up;
//   - the doors (city_driving.h busDoorsOpen, ADR-0487) are shut while it drives: walking at the doorway does not get
//     you off; on and off only while they are fully open;
//   - OFF at the next stop through the doorway, onto the pavement beside the bus, standing on the ground.
//
//   RT_BUS_RIDE_LOG=1   a line a second: the bus, its stop, where you are in it

#include "../src/engine/asset_root.h"   // levelFile (ADR-0671)
#include "test_framework.h"

#include "../src/apps/citysim/city_bus_ride.h"
#include "../src/apps/citysim/city_car.h"
#include "../src/apps/citysim/city_driving.h"
#include "../src/apps/citysim/city_near.h"
#include "../src/apps/citysim/city_physics.h"
#include "../src/apps/citysim/city_render.h"
#include "../src/engine/asset_manager.h"
#include "../src/engine/components.h"
#include "../src/engine/control/control_commands.h"
#include "../src/engine/frame_stats.h"
#include "../src/engine/interact_broker.h"
#include "../src/engine/level_loader.h"
#include "../src/engine/mesh_uploader.h"
#include "../src/engine/physics/physics_world.h"
#include "../src/engine/riding.h"
#include "../src/engine/system.h"
#include "../src/engine/systems/camera_system.h"
#include "../src/engine/systems/physics_system.h"
#include "../src/engine/systems/player_system.h"
#include "../src/engine/systems/prefab_use_system.h"
#include "../src/engine/interaction.h"
#include "../src/engine/prefab_batch.h"
#include "../src/engine/spot_book.h"
#include "../src/engine/systems/vehicle_system.h"
#include "../src/renderer/renderer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>

using namespace engine;
using citysim::BusCabin;

namespace {

constexpr Real kStillMost = 0.01;    // m: standing still aboard a standing bus, your place in it moves this much at most
constexpr Real kStepMost = 0.05;     // m: driving, one step moves you this much at most in the bus (no jumps)
constexpr Real kLeanMost = 0.25;     // m: ...and seated, this far from where you sat at most (the capsule hangs straight
                                     //    down from the eye on a slope: engine/riding.h's riderCentre)
constexpr Real kRodeLeast = 40.0;    // m: the bus took you at least this far

// Everything a frame needs, as tests/test_near_tier.cpp's rig (FrameOwners building the context as the app does), with
// the player and the bus ride added in the arena's order.
struct Rig {
    std::unique_ptr<Renderer> renderer = Renderer::create();
    RendererMeshUploader uploader{*renderer};
    AssetManager assets{uploader};
    World world;
    RenderView view;
    SimClock clock;
    Settings settings;
    JobSystem jobs{0};   // synchronous: the same steps every run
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
    PlayerSystem player{cameras.flyController(), physics};
    citysim::CityRenderSystem city;
    citysim::CityPhysicsSystem bridge{city, physics};
    citysim::BusRideSystem bus{city, physics, cameras.flyController()};
    citysim::CityNearSystem near{city, physics};
    VehicleSystem vehicles{physics, cameras};
    PrefabUseSystem prefabs{&physics};
    bool withPrefabs = false;   // (the seats on the kerb props: the shelter case, ADR-0576)
    GamepadState pad;
    double time = 0;
    bool ok = false;

    FrameContext ctx() {
        return FrameOwners(world, *renderer, assets, view, clock, settings, jobs, events, debug, audio, stats, input, actions,
                           players, xr, quit, transition, &commands)
            .context(1280, 720, 1280, 720, clock.fixedStep(), 1.0, false);
    }
    FlyCameraController& fly() { return cameras.flyController(); }

    explicit Rig(const char* level) {
        if (!LevelLoader::load(engine::levelFile(level, RT_SOURCE_DIR), world, *renderer, view, assets,
                               false))
            return;
        // the town's ambient cars thinned to a handful (0.1 a lane-km, from 10: ~9 cars): the buses are what is ridden,
        // and the driving's look ahead over every car of the town is most of a ci_town rig's time (#395)
        world.each<CitySimConfig>([](Entity, CitySimConfig& c) { c.carsPerLaneKm = 0.1f; });
        if (!city.build(world, &assets, nullptr)) return;
        pad.connected = true;
        actions.bindAxis("cam_forward", GamepadAxis::LeftY, -1.0);   // (CameraSystem's movement axes, as the trace test)
        actions.bindAxis("cam_right", GamepadAxis::LeftX, 1.0);
        physics.initialize(nullptr);
        physics.createBodies(world);
        FrameContext c = ctx();
        player.onStart(c);
        bus.onStart(c);
        near.onStart(c);
        near.useBoxes(&bridge);
        vehicles.onStart(c);
        prefabs.onStart(c);
        fly().positionLocked = true;
        ok = city.sim().drivingV2() != nullptr && body().valid();
    }

    Entity body() {
        Entity out;
        world.each<Transform, CharacterController, ControlledBy>(
            [&](Entity e, Transform&, CharacterController&, ControlledBy&) { out = e; });
        return out;
    }
    Vec3 centre() { return world.get<Transform>(body())->position; }
    Real centreUp() {
        const CharacterController* cc = world.get<CharacterController>(body());
        return cc->halfHeight + cc->radius;
    }
    void place(const Vec3& feet) {
        const Entity e = body();
        const Vec3 at = feet + Vec3(0, centreUp() + 0.02, 0);
        physics.physicsWorld().setCharacterPosition(world.get<CharacterController>(e)->characterId, at);
        world.get<Transform>(e)->position = at;
        if (PrevTransform* p = world.get<PrevTransform>(e)) p->value.position = at;
    }
    // face (level) toward a world direction, and push the stick forward (or let it go)
    void walk(const Vec3& dir, bool go) {
        if (dir.x * dir.x + dir.z * dir.z > 1e-8) fly().yaw = std::atan2(dir.x, -dir.z) * Real(180) / Real(3.14159265358979);
        fly().pitch = 0;
        pad.axes[static_cast<std::size_t>(GamepadAxis::LeftY)] = go ? -1.0f : 0.0f;
        pad.axes[static_cast<std::size_t>(GamepadAxis::LeftX)] = 0.0f;
    }
    // E on the bus's offer (sit on the nearest seat offered, or stand up)
    bool pressE() {
        const Entity e = body();
        const InteractOffers* o = world.get<InteractOffers>(e);
        if (!o) return false;
        const InteractOffer* best = nullptr;
        Real bestD = 1e9;
        for (const InteractOffer& offer : o->list) {
            if (offer.provider != "bus") continue;
            const Real d = (offer.anchor - centre()).length();
            if (d < bestD) bestD = d, best = &offer;
        }
        if (!best) return false;
        InteractCommand c;
        c.provider = best->provider;
        c.entity = best->entity;
        c.key = best->key;
        world.add<InteractCommand>(e, c);
        return true;
    }

    // One frame the way the arena runs one: input; the per-frame updates; one fixed step in the arena's order (physics,
    // the player, the city, its boxes, the bus ride, the near tier, the vehicles)
    void frame() {
        actions.beginFrame();
        actions.updateGamepad(pad);
        FrameContext c = ctx();
        if (InteractOffers* o = world.get<InteractOffers>(body())) o->list.clear();   // (the broker clears them)
        player.update(c);
        if (withPrefabs) prefabs.update(c);
        bus.update(c);
        vehicles.update(c);
        c.fixedStepIndex = 0;
        c.fixedStepCount = 1;
        physics.fixedUpdate(c);
        player.fixedUpdate(c);
        city.fixedUpdate(c);
        bridge.fixedUpdate(c);
        bus.fixedUpdate(c);
        near.fixedUpdate(c);
        vehicles.fixedUpdate(c);
        time += clock.fixedStep();
    }

    // where the player's capsule centre is in the bus's frame (false: the bus is not one with a saloon this step)
    bool inBus(Entity b, Vec3& local, BusCabin* cabinOut = nullptr, Mat4* frameOut = nullptr) {
        BusCabin cabin;
        Mat4 m;
        if (!city.busCabinOf(world, b, cabin, &m)) return false;
        local = m.inverse().transformPoint(centre());
        if (cabinOut) *cabinOut = cabin;
        if (frameOut) *frameOut = m;
        return true;
    }
};

const citysim::CityBusRuns* runsOf(Rig& r, Entity b) { return r.world.get<citysim::CityBusRuns>(b); }

}  // namespace

TEST_CASE(bus_lab_the_player_walks_onto_a_bus_rides_it_and_walks_off_at_the_next_stop) {
    Rig r("bus_lab");
    CHECK(r.ok);
    if (!r.ok) return;
    const bool log = std::getenv("RT_BUS_RIDE_LOG") != nullptr;
    const int perSecond = static_cast<int>(std::lround(1.0 / r.clock.fixedStep()));
    // 1. A BUS JUST ARRIVED AT A STOP: the first bus seen to go from driving to standing (its whole dwell ahead)
    Entity b;
    std::map<uint32_t, bool> wasStanding;
    for (int i = 0; i < 180 * perSecond && !b.valid(); ++i) {
        r.frame();
        r.world.each<citysim::CityBusRuns, citysim::CityCarBody>([&](Entity e, citysim::CityBusRuns& runs, citysim::CityCarBody& body) {
            const bool before = wasStanding.count(body.id) ? wasStanding[body.id] : true;
            wasStanding[body.id] = runs.standing;
            BusCabin cabin;
            if (!b.valid() && runs.standing && !before && r.city.busCabinOf(r.world, e, cabin, nullptr) && !cabin.doors.empty())
                b = e;
        });
    }
    CHECK(b.valid());
    if (!b.valid()) return;
    const uint32_t busId = r.world.get<citysim::CityCarBody>(b)->id;
    const uint32_t firstStop = runsOf(r, b)->stop;

    // 2. ON: put down on the pavement a step out from its middle door, and walk in
    BusCabin cabin;
    Mat4 at;
    Vec3 local;
    CHECK(r.inBus(b, local, &cabin, &at));
    const int door = cabin.doors.size() > 1 ? 1 : 0;
    Vec3 outside = citysim::busOutside(cabin, door);
    outside.x += 0.8;   // (a step further out than where you land getting off)
    r.place(at.transformPoint(outside) + Vec3(0, 0.3, 0));
    for (int i = 0; i < 4 * perSecond && !r.bus.riding().valid() && runsOf(r, b)->standing; ++i) {
        Mat4 now;
        if (!r.inBus(b, local, nullptr, &now)) break;
        // (to the doorway, and wait there till the doors are open, as a person does: pushing at a shut bus climbs it)
        if (citysim::busDoorsOpen(*runsOf(r, b))) {
            r.walk(now.transformPoint(citysim::busInside(cabin, door)) - r.centre(), true);
        } else {
            Vec3 to = now.transformPoint(citysim::busOutside(cabin, door)) - r.centre();
            to.y = 0;
            r.walk(to, to.length() > 0.15);
        }
        r.frame();
        if (log && i % (perSecond / 4) == 0 && r.inBus(b, local))
            std::printf("    [bus ride] walking in t %.2f s: doors %.2f open, feet at %.3f %.3f %.3f in the bus (door %d at %.2f %.2f %.2f)\n",
                        r.time, citysim::busDoorsOpenness(*runsOf(r, b)), local.x, local.y - r.centreUp(), local.z, door,
                        cabin.doors[static_cast<std::size_t>(door)].x, cabin.doors[static_cast<std::size_t>(door)].y,
                        cabin.doors[static_cast<std::size_t>(door)].z);
    }
    std::printf("    [bus ride] bus %u at stop %u, door %d: aboard %d after %.1f s\n", busId, firstStop, door,
                r.bus.riding() == b ? 1 : 0, r.time);
    CHECK(r.bus.riding() == b);
    if (r.bus.riding() != b) return;
    CHECK(citysim::busDoorsOpen(*runsOf(r, b)));   // (on through an open door: ADR-0487)

    // 3. HELD STILL in a standing bus (the stick let go)
    r.walk(Vec3(0, 0, 0), false);
    for (int i = 0; i < 10; ++i) r.frame();   // (the step taken in settles)
    Vec3 still;
    CHECK(r.inBus(b, still));
    Real stillWorst = 0;
    for (int i = 0; i < perSecond && runsOf(r, b)->standing; ++i) {
        r.frame();
        if (r.inBus(b, local)) stillWorst = std::max(stillWorst, (local - still).length());
    }
    std::printf("    [bus ride] standing still aboard: moved %.4f m in the bus\n", stillWorst);
    CHECK(stillWorst <= kStillMost);

    // 4. SIT (E on the nearest seat offered); seated, your place in the bus is the seat's
    bool pressed = false;
    for (int i = 0; i < 5 && !pressed; ++i) {
        r.frame();
        pressed = r.pressE();
    }
    CHECK(pressed);
    for (int i = 0; i < 3; ++i) r.frame();
    CHECK(r.bus.seat() >= 0);
    const int seat = r.bus.seat();
    // (the seat is the player's in the spot book, and no rider is on it: ADR-0577)
    const SpotKey mySeat{citysim::BusRiders::groupOf(b), static_cast<uint32_t>(std::max(0, seat))};
    CHECK(r.city.sim().spotBook().holderOf(mySeat) == SpotBook::kPlayer);
    {
        std::vector<std::pair<int, int>> seatedRiders;
        std::vector<int> standingRiders;
        r.city.sim().buses().aboardOn(b, seatedRiders, standingRiders);
        for (const std::pair<int, int>& sr : seatedRiders) CHECK(sr.first != seat);
    }

    // 5. RIDE: seated until it has set off and gone a way, never physical, never a jump in the bus
    Vec3 seated;
    CHECK(r.inBus(b, seated));
    const Vec3 setOffAt = r.world.get<citysim::CityCarPose>(b) ? Vec3(r.world.get<citysim::CityCarPose>(b)->body.m[0][3], 0,
                                                                     r.world.get<citysim::CityCarPose>(b)->body.m[2][3])
                                                               : Vec3(0, 0, 0);
    Real rode = 0, leanWorst = 0, jumpWorst = 0;
    bool everPhysical = false, leftStop = false;
    Vec3 prevLocal = seated, prevBus = setOffAt;
    auto rideStep = [&]() {
        r.frame();
        everPhysical = everPhysical || r.world.has<Vehicle>(b);
        const citysim::CityCarPose* pose = r.world.get<citysim::CityCarPose>(b);
        if (pose) {
            const Vec3 p(pose->body.m[0][3], 0, pose->body.m[2][3]);
            rode += (p - prevBus).length();
            prevBus = p;
        }
        if (r.bus.riding() == b && r.inBus(b, local)) {
            jumpWorst = std::max(jumpWorst, (local - prevLocal).length());
            prevLocal = local;
        }
        if (!runsOf(r, b)->standing) leftStop = true;
    };
    for (int i = 0; i < 240 * perSecond && r.bus.riding() == b && (!leftStop || rode < kRodeLeast); ++i) {
        rideStep();
        if (r.bus.seat() >= 0 && r.inBus(b, local)) leanWorst = std::max(leanWorst, (local - seated).length());
        if (log && i % perSecond == 0)
            std::printf("    [bus ride] t %.0f s: stop %u standing %d, rode %.1f m, you at %.3f %.3f %.3f in it (seat %d)\n", r.time,
                        runsOf(r, b)->stop, runsOf(r, b)->standing ? 1 : 0, rode, local.x, local.y, local.z, r.bus.seat());
    }
    std::printf("    [bus ride] seated on seat %d: rode %.1f m, %.3f m off the seat at worst, worst step in the bus %.4f m, "
                "ever physical %d\n", seat, rode, leanWorst, jumpWorst, everPhysical ? 1 : 0);
    CHECK(r.bus.riding() == b);
    CHECK(leftStop && rode >= kRodeLeast);
    CHECK(leanWorst <= kLeanMost);

    // 6. STAND UP (E), and walk to the doorway and on out while it drives: the doors are shut
    const Real jumpSeated = jumpWorst;
    pressed = false;
    for (int i = 0; i < 5 && !pressed; ++i) {
        rideStep();
        pressed = r.pressE();
    }
    CHECK(pressed);
    for (int i = 0; i < 3; ++i) rideStep();
    CHECK(r.bus.seat() < 0);
    CHECK(r.city.sim().spotBook().holderOf(mySeat) == SpotBook::kFree);   // (stood up: let go)
    if (r.inBus(b, local)) prevLocal = local;   // (standing up moves you from the seat to the aisle: not a jump)
    jumpWorst = jumpSeated;
    bool offWhileDriving = false;
    Vec3 beyond = citysim::busOutside(cabin, door);
    beyond.x += 2.0;
    int pushedAtShutDoor = 0;
    for (int i = 0; i < 240 * perSecond && r.bus.riding() == b && !runsOf(r, b)->standing; ++i) {
        Mat4 now;
        if (r.inBus(b, local, nullptr, &now)) r.walk(now.transformPoint(beyond) - r.centre(), true);
        const bool wasAboard = r.bus.riding() == b;
        const Vec3 before = local;
        rideStep();
        if (wasAboard && r.bus.riding() != b && !citysim::busDoorsOpen(*runsOf(r, b))) offWhileDriving = true;
        ++pushedAtShutDoor;
        if (log && (i % perSecond == 0 || (wasAboard && r.bus.riding() != b) || (local - before).length() > kStepMost))
            std::printf("    [bus ride] door push t %.2f s: aboard %d, stop %u standing %d, you at %.3f %.3f %.3f in it, centre %.2f %.2f %.2f\n",
                        r.time, r.bus.riding() == b ? 1 : 0, runsOf(r, b)->stop, runsOf(r, b)->standing ? 1 : 0, local.x, local.y,
                        local.z, r.centre().x, r.centre().y, r.centre().z);
        if (log && i % (20 * perSecond) == 10 * perSecond)
            if (const citysim::CityCarOnLane* ol = r.world.get<citysim::CityCarOnLane>(b))
                if (ol->speed < 0.1)
                    std::printf("    [bus ride] the bus at rest, not at a stop; its driver card:\n%s\n",
                                r.city.sim().drivingV2()->describeCar(ol->car).c_str());
    }
    std::printf("    [bus ride] pushed at the shut door for %.1f s; off while it drove %d; at stop %u now, standing %d\n",
                pushedAtShutDoor / static_cast<double>(perSecond), offWhileDriving ? 1 : 0, runsOf(r, b)->stop,
                runsOf(r, b)->standing ? 1 : 0);
    CHECK(!offWhileDriving);   // (not off through a shut door)
    CHECK(runsOf(r, b)->standing && runsOf(r, b)->stop != firstStop);
    CHECK(jumpWorst <= kStepMost);
    CHECK(!everPhysical);

    // 7. OFF at the next stop: the same push takes you out through the open doorway
    bool offShut = false;
    for (int i = 0; i < 4 * perSecond && r.bus.riding() == b; ++i) {
        Mat4 now;
        if (r.inBus(b, local, nullptr, &now)) r.walk(now.transformPoint(beyond) - r.centre(), true);
        r.frame();
        if (r.bus.riding() != b && !citysim::busDoorsOpen(*runsOf(r, b))) offShut = true;
    }
    CHECK(!r.bus.riding().valid());
    CHECK(!offShut);   // (out through an open door)
    // (a little further out onto the pavement, then the stick let go: not taken back on)
    for (int i = 0; i < perSecond / 2; ++i) {
        Mat4 now;
        if (r.inBus(b, local, nullptr, &now)) r.walk(now.transformPoint(beyond) - r.centre(), true);
        r.frame();
    }
    r.walk(Vec3(0, 0, 0), false);
    CHECK(!r.bus.riding().valid());
    CHECK(!r.world.has<Passenger>(r.body()));
    CHECK(!r.world.has<citysim::CityCarCarriesPlayer>(b));
    // ...beside the bus on the kerb side, standing on the ground (not falling through it)
    for (int i = 0; i < perSecond; ++i) r.frame();
    const Real y0 = r.centre().y;
    for (int i = 0; i < perSecond; ++i) r.frame();
    Mat4 now;
    CHECK(r.inBus(b, local, nullptr, &now));
    const Real floorY = now.transformPoint(Vec3(0, citysim::busFloor(cabin), 0)).y;
    const Real feetY = r.centre().y - r.centreUp();
    std::printf("    [bus ride] off: %.2f m out from the bus's middle (half width %.2f); feet %.2f m below its floor; "
                "settled %.3f m in the last second\n", local.x, cabin.halfWidth, floorY - feetY, std::fabs(r.centre().y - y0));
    CHECK(local.x > cabin.halfWidth);
    CHECK(std::fabs(r.centre().y - y0) < 0.05);
    CHECK(floorY - feetY > -0.2 && floorY - feetY < 1.0);
}

// A BUS THE NEAR TIER CARRIES KEEPS TO ITS LINE (#397, ADR-0674): the player stood in the middle of the bus lab, every
// bus within the near tier's 150 m becomes a Jolt car for the stretch it is near, and is handed back beyond it. Over seven
// minutes the bus goes round its whole line -- every stop called at -- and is a physics car for part of it. On ci_town a
// physics bus stood for good on a free road (bus 695: 0 m/s, 1.56 m off its lane); here it is the only thing happening.
TEST_CASE(bus_lab_a_bus_the_near_tier_carries_calls_at_every_stop) {
    Rig r("bus_lab");
    CHECK(r.ok);
    if (!r.ok) return;
    const bool log = std::getenv("RT_BUS_RIDE_LOG") != nullptr;
    const int perSecond = static_cast<int>(std::lround(1.0 / r.clock.fixedStep()));
    r.place(Vec3(150, 0.5, 80));   // (the middle of the two blocks: the near ring reaches most of the loop)
    std::map<uint32_t, uint64_t> callsAtStart, callsNow;
    std::map<uint32_t, int> physicalSteps, stillSteps, stillWorst;
    for (int i = 0; i < 420 * perSecond; ++i) {
        r.frame();
        r.world.each<citysim::CityBusRuns, citysim::CityCarBody>([&](Entity e, citysim::CityBusRuns& runs, citysim::CityCarBody& body) {
            if (!callsAtStart.count(body.id)) callsAtStart[body.id] = runs.calls;
            callsNow[body.id] = runs.calls;
            if (!r.world.has<Vehicle>(e)) { stillSteps[body.id] = 0; return; }
            ++physicalSteps[body.id];
            const citysim::CityNearCar* n = r.world.get<citysim::CityNearCar>(e);
            const driving::Car* c = n ? r.city.sim().drivingV2()->car(n->car) : nullptr;
            // (a physics bus off its stops and not moving: how long it stands so at worst)
            if (c && !runs.standing && std::fabs(r.world.get<Vehicle>(e)->speed) < 0.05) stillWorst[body.id] = std::max(stillWorst[body.id], ++stillSteps[body.id]);
            else stillSteps[body.id] = 0;
            if (log && i % (10 * perSecond) == 0) {   // (a line every ten seconds)
                const Transform* t = r.world.get<Transform>(e);
                std::printf("    [near bus] t %.0f: stop %u standing %d calls %llu at %.1f %.1f speed %.2f | %s\n", r.time, runs.stop, runs.standing ? 1 : 0,
                            static_cast<unsigned long long>(runs.calls), t->position.x, t->position.z, c ? c->speed : -1.0,
                            c ? driving::describeCar(*r.city.sim().drivingV2(), n->car).substr(0, 400).c_str() : "");
            }
            if (log && stillSteps[body.id] == 10 * perSecond) {   // (stood ten seconds off its stops: what holds it)
                const Vehicle* v = r.world.get<Vehicle>(e);
                const engine::AgentDriver* ad = r.world.get<engine::AgentDriver>(e);
                const Transform* t = r.world.get<Transform>(e);
                std::printf("    [near bus] STILL t %.1f: at %.2f %.2f %.2f; vehicle speed %.2f throttle %.2f brake %.2f hand %.2f steer %.2f; "
                            "command speed %.2f ff %.2f lane %.1f %.1f -> %.1f %.1f\n%s\n", r.time, t->position.x, t->position.y, t->position.z,
                            v->speed, v->throttle, v->brake, v->handBrake, v->steer, ad ? ad->command.desiredSpeed : -1.0,
                            ad ? ad->command.feedForward : 0.0, ad ? ad->command.laneA.x : 0.0, ad ? ad->command.laneA.y : 0.0,
                            ad ? ad->command.laneB.x : 0.0, ad ? ad->command.laneB.y : 0.0,
                            driving::describeCar(*r.city.sim().drivingV2(), n->car).substr(0, 900).c_str());
            }
        });
    }
    CHECK(!callsNow.empty());
    int physicalBuses = 0;
    for (const auto& [id, calls] : callsNow) {
        const uint64_t called = calls - callsAtStart[id];
        std::printf("    [near bus] bus %u: called at %llu stops in 420 s; a physics car %.1f s, stood still off its stops %.1f s "
                    "at worst\n", id, static_cast<unsigned long long>(called), physicalSteps[id] / static_cast<double>(perSecond),
                    stillWorst[id] / static_cast<double>(perSecond));
        CHECK(called >= 7);   // (the lab's line has 7 stops: once round)
        if (physicalSteps[id] > 0) ++physicalBuses;
    }
    CHECK(physicalBuses > 0);
}

// THE BOARDS STAY ON THEIR BUSES (ADR-0574 step 3): every board instance a bake puts on a bus -- front, rear, side and the
// one inside -- is a plain pose (its bottom row 0 0 0 1: no lamp mask carried over from the body, which projected the
// board's triangles out across the town while the brake lamps or indicators were lit) whose middle lies inside its own
// bus's box (half its length, a metre to spare), every second of three minutes of ci_town round the player's start:
// buses braking at their stops, lowered onto the clock beyond the ring and raised back onto the road.
TEST_CASE(ci_town_bus_boards_stay_on_their_buses) {
    Rig r("ci_town");
    CHECK(r.ok);
    if (!r.ok) return;
    const int perSecond = static_cast<int>(std::lround(1.0 / r.clock.fixedStep()));
    int checked = 0, unplain = 0, outside = 0, lit = 0, stopRows = 0;
    for (int s = 0; s < 180; ++s) {
        for (int i = 0; i < perSecond; ++i) r.frame();
        {   // (the frame's own update, which makes the boards' groups the first time: the rig steps only the fixed steps)
            FrameContext c = r.ctx();
            r.city.update(c);
        }
        for (const Entity ge : r.city.busBoardGroups()) {
            const InstanceGroup* g = r.world.get<InstanceGroup>(ge);
            if (!g) continue;
            for (std::size_t k = 0; k < g->transforms.size() && k < g->ids.size(); ++k) {
                const Mat4& m = g->transforms[k];
                if (m.m[3][0] != 0 || m.m[3][1] != 0 || m.m[3][2] != 0 || m.m[3][3] != 1) ++unplain;
                if ((g->ids[k] >> 56) != 0x6B) { ++stopRows; continue; }   // (a stop's timetable row, ADR-0575: plain, not on a bus)
                ++checked;
                const uint32_t id = static_cast<uint32_t>((g->ids[k] >> 8) & 0xFFFFFFFFull);
                const Entity bus = citysim::carEntityNumbered(r.world, id);
                const citysim::CityCarBody* body = bus.valid() ? r.world.get<citysim::CityCarBody>(bus) : nullptr;
                const citysim::CityCarPose* pose = bus.valid() ? r.world.get<citysim::CityCarPose>(bus) : nullptr;
                if (!body || !pose) { ++outside; continue; }
                const Vec3 at(m.m[0][3], m.m[1][3], m.m[2][3]), mid(pose->body.m[0][3], pose->body.m[1][3], pose->body.m[2][3]);
                if ((at - mid).length() > body->length * 0.5 + 1.0) ++outside;
            }
        }
        // (how many buses' bodies carried a lamp mask this second: the case the boards were wrong in)
        for (const Entity ge : r.city.carGroups()) {
            const InstanceGroup* g = r.world.get<InstanceGroup>(ge);
            if (!g) continue;
            for (std::size_t k = 0; k < g->transforms.size(); ++k) lit += g->transforms[k].m[3][0] != 0 ? 1 : 0;
        }
    }
    const citysim::DrivingCounts& dc = r.city.sim().drivingHost().counts();
    std::printf("    [boards] %d boards looked at (and %d stop timetable rows), %d not a plain pose, %d off their bus; %d lit car "
                "bodies seen; buses lowered %llu, raised %llu\n",
                checked, stopRows, unplain, outside, lit, static_cast<unsigned long long>(dc.busLowered), static_cast<unsigned long long>(dc.busRaised));
    CHECK(checked > 100);
    CHECK(lit > 0);
    CHECK(unplain == 0);
    CHECK(outside == 0);
    CHECK(stopRows > 0);   // (ci_town's stops have their timetables)
}

// THE SPOT BOOK (ADR-0576): the player sitting on a shelter's seat is one of the city's bookings. The player sits on a
// free seat of a ci_town shelter (its E offer, PrefabUseSystem); one of the city's people waiting there then takes
// another seat (the city's own pick, CitySim::pickSpot, the riders' query); the seat that person holds is not offered
// to the player, and E on it does nothing; standing up lets the player's seat go. The group's queries: free seats,
// two side by side, who is in it.
TEST_CASE(ci_town_the_player_and_a_rider_book_the_shelter_seats_in_one_book) {
    Rig r("ci_town");
    CHECK(r.ok);
    if (!r.ok) return;
    r.withPrefabs = true;
    SpotBook& book = r.city.sim().spotBook();
    CHECK(findSpotBook(r.world) == &book);   // (one book: the world's, the sim's)
    // a shelter: a group of the book with four seats
    const CitySimConfig* cfg = nullptr;
    r.world.each<CitySimConfig>([&](Entity, CitySimConfig& c) { cfg = &c; });
    CHECK(cfg != nullptr);
    if (!cfg) return;
    SpotGroup g;
    std::vector<const CitySimConfig::SitSpotSpec*> seats;
    for (const CitySimConfig::SitSpotSpec& q : cfg->sitSpots) {
        if (q.use < 0 || q.tags.find("transit") == std::string::npos) continue;
        const SpotGroup here{q.holder, q.copy};
        if (seats.empty()) g = here;
        if (here == g) seats.push_back(&q);
    }
    std::printf("    [spots] %zu spots booked of the book's %zu groups at the start; a shelter with %zu seats\n", book.booked(),
                book.groups(), seats.size());
    CHECK(seats.size() == 4);
    if (seats.size() < 4) return;
    std::vector<uint32_t> freeNow;
    book.freeIn(g, freeNow);
    CHECK(freeNow.size() == 4);
    // the seat's world place, and where to stand in front of it
    auto standBefore = [&](const CitySimConfig::SitSpotSpec& q) {
        const Vec3 at(q.x, q.hip - 0.46, q.z);
        r.place(at + Vec3(q.faceX, 0, q.faceZ) * 0.55);
        r.walk(Vec3(-q.faceX, 0, -q.faceZ), false);
    };
    auto offerFor = [&](uint32_t use) -> const InteractOffer* {
        const InteractOffers* o = r.world.get<InteractOffers>(r.body());
        if (!o) return nullptr;
        for (const InteractOffer& offer : o->list)
            if (offer.provider == "prefab" && offer.entity == g.owner &&
                offer.key == ((static_cast<uint64_t>(g.part) << 16) | use))
                return &offer;
        return nullptr;
    };
    auto pressOn = [&](Entity e, uint64_t key) {
        InteractCommand c;
        c.provider = "prefab";
        c.entity = e;
        c.key = key;
        r.world.add<InteractCommand>(r.body(), c);
    };
    // THE PLAYER SITS on the first seat
    const CitySimConfig::SitSpotSpec& mine = *seats[0];
    standBefore(mine);
    for (int i = 0; i < 4; ++i) r.frame();
    const InteractOffer* sit = offerFor(static_cast<uint32_t>(mine.use));
    CHECK(sit != nullptr);
    if (!sit) return;
    pressOn(sit->entity, sit->key);
    for (int i = 0; i < 3; ++i) r.frame();
    CHECK(r.world.has<Seated>(r.body()));
    const SpotKey mineKey{g, static_cast<uint32_t>(mine.use)};
    CHECK(book.holderOf(mineKey) == SpotBook::kPlayer);
    // A RIDER ARRIVES and asks for a seat at the stop, nearest the player's: theirs is another
    citysim::ActivityQuery q;
    q.kinds = citysim::spotKindBit(citysim::SpotKind::Sit);
    q.tags = citysim::spot_tag::kTransit;
    q.maxDist = 8.0;
    q.nearest = 1;
    const int rider = 0;
    const int riderSeat = r.city.simMutable().pickSpotFor(rider, Vec2(mine.x, mine.z), q);
    CHECK(riderSeat >= 0);
    if (riderSeat < 0) return;
    const SpotKey riderKey = r.city.sim().spots()[static_cast<std::size_t>(riderSeat)].key;
    CHECK(!(riderKey == mineKey));
    CHECK(book.holderOf(riderKey) == rider);
    std::vector<std::pair<uint32_t, int32_t>> who;
    book.whoIn(g, who);
    std::printf("    [spots] the player on seat %u, the rider (agent %d) on %u of the group; %zu in it\n", mineKey.spot, rider,
                riderKey.spot, who.size());
    CHECK(riderKey.group == g ? who.size() == 2 : who.size() == 1);
    // two side by side still free, and not on either taken seat
    std::vector<uint32_t> pair;
    if (riderKey.group == g) {
        CHECK(book.adjacentFree(g, 2, pair));
        CHECK(pair.size() == 2);
        for (uint32_t s : pair) CHECK(s != mineKey.spot && s != riderKey.spot);
        std::vector<uint32_t> three;
        CHECK(!book.adjacentFree(g, 4, three));
    }
    // STAND UP: the player's seat is let go
    const Seated* seated = r.world.get<Seated>(r.body());
    if (seated) pressOn(seated->set, seated->piece);
    for (int i = 0; i < 3; ++i) r.frame();
    CHECK(!r.world.has<Seated>(r.body()));
    CHECK(book.holderOf(mineKey) == SpotBook::kFree);
    // THE RIDER'S SEAT: not offered, and E on it does nothing
    if (riderKey.group == g) {
        const CitySimConfig::SitSpotSpec* theirs = nullptr;
        for (const CitySimConfig::SitSpotSpec* s : seats)
            if (static_cast<uint32_t>(s->use) == riderKey.spot) theirs = s;
        CHECK(theirs != nullptr);
        if (!theirs) return;
        standBefore(*theirs);
        for (int i = 0; i < 4; ++i) r.frame();
        CHECK(offerFor(riderKey.spot) == nullptr);
        pressOn(g.owner, (static_cast<uint64_t>(g.part) << 16) | riderKey.spot);
        for (int i = 0; i < 3; ++i) r.frame();
        CHECK(!r.world.has<Seated>(r.body()));
        CHECK(book.holderOf(riderKey) == rider);
    }
}
