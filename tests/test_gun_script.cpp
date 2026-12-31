#include "test_framework.h"

#include "../src/engine/scripting/script_system.h"
#include "../src/engine/scripting/script_behaviour.h"
#include "../src/engine/world.h"
#include "../src/engine/components.h"
#include "../src/engine/event_bus.h"
#include "../src/engine/audio/audio_engine.h"   // PlaySound
#include "../src/engine/input/input_map.h"
#include "../src/renderer/renderer.h"   // CameraState
#include "../src/renderer/event.h"
#include "../src/rt_math.h"

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace engine;  // namespace migration (ADR-0015)

namespace {

// Read the actual shipped gun script, so this test exercises what runs in-game.
std::string gunSource() {
    std::ifstream in(std::string(RT_SOURCE_DIR) + "/assets/scripts/gun.lua");
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// A player entity: Transform + RigidBody + ControlledBy (how PlayerSystem finds
// it) + the gun ScriptBehaviour.
Entity makePlayer(World& w, const std::string& script) {
    Entity e = w.create();
    w.add<Transform>(e, Transform());
    RigidBody rb;
    w.add<RigidBody>(e, rb);
    w.add<ControlledBy>(e, ControlledBy{0});
    ScriptBehaviour sb;
    sb.source = script;
    w.add<ScriptBehaviour>(e, sb);
    return e;
}

// The gun ships holstered (slot 1 = bare hands); pressing slot 2 (Num2) draws it. Tests bind the
// slots and press Num2 to equip before firing / before the viewmodel follows the camera.
void bindSlots(InputMap& input) {
    input.bindButton("slot_1", KeyCode::Num1);
    input.bindButton("slot_2", KeyCode::Num2);
}
void pressKey(InputMap& input, KeyCode key) {
    Event e(EventType::KeyPressed);
    e.key = key;
    input.processEvent(e);
}

// A camera looking down +Z from the origin, so aim forward = (0,0,1).
CameraState forwardCamera() {
    CameraState c;
    c.position = Vec3(0, 1, 0);
    c.target = Vec3(0, 1, 1);
    c.up = Vec3(0, 1, 0);
    return c;
}

// The first entity that has a Velocity but is not the player — i.e. a spawned
// bullet (the player has none).
Entity findBullet(World& w, Entity player) {
    Entity found;
    w.each<Velocity, RigidBody>([&](Entity e, Velocity&, RigidBody&) {
        if (e != player) found = e;
    });
    return found;
}

}  // namespace

TEST_CASE(gun_does_not_fire_without_input) {
    World world;
    Entity player = makePlayer(world, gunSource());
    InputMap input;
    input.bindButton("fire", MouseButton::Left);
    CameraState cam = forwardCamera();

    ScriptSystem sys;
    sys.setServices(&input, &cam, /*assets=*/nullptr);

    input.beginFrame();          // no fire event this frame
    sys.tick(world, 0.016);

    CHECK(!findBullet(world, player).valid());   // nothing spawned
}

TEST_CASE(gun_fires_a_physics_block_along_camera_aim) {
    World world;
    Entity player = makePlayer(world, gunSource());
    InputMap input;
    input.bindButton("fire", MouseButton::Left);
    bindSlots(input);
    CameraState cam = forwardCamera();   // forward = +Z

    EventBus events;
    ScriptSystem sys;
    sys.setServices(&input, &cam, nullptr, &events);

    // Draw the gun (Num2) AND press fire this frame; M:update equips before it checks fire.
    input.beginFrame();
    pressKey(input, KeyCode::Num2);
    Event click(EventType::MouseButtonPressed);
    click.button = MouseButton::Left;
    input.processEvent(click);
    CHECK(input.pressed("fire"));

    sys.tick(world, 0.016);

    Entity bullet = findBullet(world, player);
    if (!bullet.valid()) { CHECK(false); return; }

    // It's a dynamic box launched forward at the gun's 20 m/s.
    RigidBody* rb = world.get<RigidBody>(bullet);
    Velocity* vel = world.get<Velocity>(bullet);
    Collider* col = world.get<Collider>(bullet);
    if (!rb || !vel || !col) { CHECK(false); return; }
    CHECK(rb->motion == BodyMotion::Dynamic);
    CHECK(col->shape == ColliderShape::Box);
    CHECK_APPROX(vel->linear.z, 20.0, 1e-6);     // +Z aim * speed
    CHECK_APPROX(vel->linear.x, 0.0, 1e-6);
    CHECK_APPROX(vel->linear.y, 0.0, 1e-6);
    // Spawned in front of the eye (z ~ 0.5 ahead), not at the origin.
    Transform* t = world.get<Transform>(bullet);
    if (t) CHECK(t->position.z > 0.4);
}

// Glenn's walk (2026-09-14): "I can shoot the gun through the window". The
// muzzle sits half a metre in front of the eye; at a pane that is already
// outside. With the host's muzzle check bound, a wall between eye and
// muzzle swallows the shot.
TEST_CASE(gun_shot_is_swallowed_when_the_muzzle_is_behind_a_wall) {
    World world;
    Entity player = makePlayer(world, gunSource());
    InputMap input;
    input.bindButton("fire", MouseButton::Left);
    bindSlots(input);
    CameraState cam = forwardCamera();   // eye (0,1,0), forward +Z, muzzle ~z 0.5
    EventBus events;
    ScriptSystem sys;
    sys.setServices(&input, &cam, nullptr, &events);
    // A "pane" at z = 0.3: anything from the eye to a point beyond it is blocked.
    sys.setMuzzleCheck([](const Vec3& from, const Vec3& to) {
        return (from.z - 0.3) * (to.z - 0.3) < 0.0;
    });
    input.beginFrame();
    pressKey(input, KeyCode::Num2);
    Event click(EventType::MouseButtonPressed);
    click.button = MouseButton::Left;
    input.processEvent(click);
    sys.tick(world, 0.016);
    CHECK(!findBullet(world, player).valid());   // swallowed
}

TEST_CASE(gun_spawns_a_procgen_model_that_follows_the_camera) {
    // start() generates the gun mesh with the procgen builders and spawns it as
    // its own camera-following entity (a ScriptBehaviour, no physics). Proves the
    // procgen builders are reachable from a gameplay script and that spawn.model
    // + the follow behaviour wire up.
    World world;
    Entity player = makePlayer(world, gunSource());
    InputMap input;
    input.bindButton("fire", MouseButton::Left);
    bindSlots(input);
    CameraState cam = forwardCamera();   // eye (0,1,0), forward +Z, right (-1,0,0)

    ScriptSystem sys;
    sys.setServices(&input, &cam, /*assets=*/nullptr);

    input.beginFrame();
    sys.tick(world, 0.016);   // start() spawns the model (deferred -> created now), holstered

    // The model is the scripted entity that isn't the player (and has no physics).
    Entity model;
    world.each<ScriptBehaviour, Transform>([&](Entity e, ScriptBehaviour&, Transform&) {
        if (e != player) model = e;
    });
    if (!model.valid()) { CHECK(false); return; }
    CHECK(!world.has<RigidBody>(model));      // a viewmodel, not a physics body

    input.beginFrame();
    pressKey(input, KeyCode::Num2);   // draw the gun; the follow behaviour now glues it to the camera
    sys.tick(world, 0.016);

    Transform* t = world.get<Transform>(model);
    if (!t) { CHECK(false); return; }
    // pos = eye + fwd*0.35 + right*0.18 - up*0.18 = (-0.18, 0.82, 0.35)
    CHECK_APPROX(t->position.x, -0.18, 1e-5);
    CHECK_APPROX(t->position.y, 0.82, 1e-5);
    CHECK_APPROX(t->position.z, 0.35, 1e-5);
    // look_along produced a valid (unit) orientation. Facing +Z happens to be
    // the identity here (the model's local forward is +Z), so check normalization
    // rather than non-identity.
    CHECK_APPROX(t->orientation.length(), 1.0, 1e-6);
}

TEST_CASE(gun_fires_once_per_press_not_while_held) {
    World world;
    Entity player = makePlayer(world, gunSource());
    InputMap input;
    input.bindButton("fire", MouseButton::Left);
    bindSlots(input);
    CameraState cam = forwardCamera();

    EventBus events;
    ScriptSystem sys;
    sys.setServices(&input, &cam, nullptr, &events);

    auto countBullets = [&]() {
        int n = 0;
        world.each<Velocity, RigidBody>([&](Entity e, Velocity&, RigidBody&) {
            if (e != player) ++n;
        });
        return n;
    };

    // Frame 1: draw the gun (Num2) and press -> one shot. equipped persists for later frames.
    input.beginFrame();
    pressKey(input, KeyCode::Num2);
    Event click(EventType::MouseButtonPressed);
    click.button = MouseButton::Left;
    input.processEvent(click);
    sys.tick(world, 0.016);
    CHECK(countBullets() == 1);

    // Frame 2: button still held (no new press event) -> no new shot.
    input.beginFrame();
    sys.tick(world, 0.016);
    CHECK(countBullets() == 1);

    // Frame 3: release then press again -> a second shot.
    input.beginFrame();
    Event release(EventType::MouseButtonReleased);
    release.button = MouseButton::Left;
    input.processEvent(release);
    sys.tick(world, 0.016);
    input.beginFrame();
    input.processEvent(click);
    sys.tick(world, 0.016);
    CHECK(countBullets() == 2);
}

TEST_CASE(bare_hands_shove_and_kick_and_a_drawn_gun_does_neither) {
    World world;
    Entity player = makePlayer(world, gunSource());
    InputMap input;
    input.bindButton("fire", MouseButton::Left);
    input.bindButton("kick", MouseButton::Right);
    bindSlots(input);
    CameraState cam = forwardCamera();
    EventBus events;
    ScriptSystem sys;
    sys.setServices(&input, &cam, nullptr, &events);
    std::vector<double> pushes;
    Vec3 way;
    sys.setPush([&](const Vec3&, const Vec3& w, double, double impulse, double speed) {
        CHECK(speed > 0);   // (without one, an arm gets the whole of a kick)
        pushes.push_back(impulse);
        way = w;
        return true;
    });
    const auto click = [&](MouseButton button, bool draws) {
        input.beginFrame();
        if (draws) pressKey(input, KeyCode::Num2);
        for (const EventType type : {EventType::MouseButtonPressed, EventType::MouseButtonReleased}) {
            Event e(type);
            e.button = button;
            input.processEvent(e);
            if (type == EventType::MouseButtonPressed) sys.tick(world, 0.016);
        }
    };
    click(MouseButton::Left, false);
    CHECK(pushes.size() == 1);
    CHECK(way.z > 1 && way.z < 2);   // the way you look, no further than an arm
    click(MouseButton::Right, false);
    CHECK(pushes.size() == 2 && pushes[1] > pushes[0]);
    CHECK(!findBullet(world, player).valid());
    click(MouseButton::Left, true);
    click(MouseButton::Right, false);
    CHECK(pushes.size() == 2);
    CHECK(findBullet(world, player).valid());
}

TEST_CASE(gun_fire_emits_a_shot_sound_cue) {
    World world;
    makePlayer(world, gunSource());
    InputMap input;
    input.bindButton("fire", MouseButton::Left);
    bindSlots(input);
    CameraState cam = forwardCamera();

    EventBus events;
    std::vector<PlaySound> cues;
    events.subscribe<PlaySound>([&](const PlaySound& c) { cues.push_back(c); });

    ScriptSystem sys;
    sys.setServices(&input, &cam, nullptr, &events);

    input.beginFrame();
    pressKey(input, KeyCode::Num2);
    Event click(EventType::MouseButtonPressed);
    click.button = MouseButton::Left;
    input.processEvent(click);
    sys.tick(world, 0.016);

    // The cue is deferred (enqueue), delivered at the frame dispatch.
    CHECK(cues.empty());
    events.dispatchQueued();
    CHECK(cues.size() == 1);
    if (!cues.empty()) {
        CHECK(cues[0].clip == "sfx/shot");
        CHECK(!cues[0].spatial);              // the player's own gun plays flat
        CHECK(cues[0].pitch >= 0.95f);
        CHECK(cues[0].pitch <= 1.05f);
    }
}
