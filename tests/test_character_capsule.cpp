// The capsule a moving character is bumped into by (ADR-0821): it goes where the hips go, and when the clip jumps back to its
// start it is put there, and does not sweep through what stands between.
#include "test_framework.h"
#include "../src/engine/posed_character.h"
#include "../src/engine/systems/character_system.h"
#include "../src/engine/systems/physics_system.h"

#include <memory>

using namespace engine;
namespace anim = engine::anim;

TEST_CASE(a_characters_capsule_follows_its_hips_and_jumps_back_with_the_clip) {
    // one bone that goes 3 m along x in a second, held there half a second
    anim::Skeleton bones;
    Transform rest;
    rest.position = Vec3(0, 1, 0);
    const int hips = bones.addJoint("hips", -1, rest);
    bones.finalize();
    anim::Clip clip;
    clip.duration = 1;
    clip.hold = 0.5;
    anim::ClipChannel along;
    along.joint = hips;
    along.tT = {0, 1};
    along.T = {Vec3(0, 1, 0), Vec3(3, 1, 0)};
    clip.channels.push_back(along);

    World world;
    PosedCharacter who;
    who.skeleton = std::make_shared<const anim::Skeleton>(bones);
    who.plays.resize(1);
    who.plays.front().clip = std::make_shared<const anim::Clip>(clip);
    who.at.position = Vec3(10, 0, 0);
    who.hips = hips;
    who.capsuleMiddle = 0.9;
    who.capsule = world.create();
    Transform middle;
    middle.position = capsulePlace(who, 0);
    CHECK_APPROX((middle.position - Vec3(10, 0.9, 0)).length(), 0.0, 1e-9);
    Collider shape;
    shape.shape = ColliderShape::Capsule;
    shape.radius = 0.25;
    shape.halfHeight = 0.65;
    RigidBody body;
    body.motion = BodyMotion::Kinematic;
    world.add<Transform>(who.capsule, middle);
    world.add<PrevTransform>(who.capsule, PrevTransform{middle});
    world.add<Collider>(who.capsule, shape);
    world.add<RigidBody>(who.capsule, body);
    const Entity capsule = who.capsule;
    world.add<PosedCharacter>(world.create(), who);

    PhysicsSystem physics;
    physics.initialize();
    physics.createBodies(world);
    CharacterSystem characters(true, &physics);
    const Real dt = 1.0 / 60.0;
    const auto run = [&](int from, int to) {
        for (int i = from; i < to; ++i) {
            characters.moveCapsules(world, (i + 1) * dt, dt);
            physics.step(world, dt);
        }
        return world.get<Transform>(capsule)->position;
    };
    CHECK_APPROX((run(0, 30) - Vec3(11.5, 0.9, 0)).length(), 0.0, 0.01);
    CHECK_APPROX((run(30, 85) - Vec3(13, 0.9, 0)).length(), 0.0, 0.01);   // held at the end
    // Something loose, put half way back once it has gone by: the way back must not touch it
    const Entity box = world.create();
    Transform between;
    between.position = Vec3(11.5, 0.9, 0);
    Collider cube;
    cube.shape = ColliderShape::Box;
    cube.halfExtent = Vec3(0.2, 0.2, 0.2);
    RigidBody loose;
    loose.motion = BodyMotion::Dynamic;
    world.add<Transform>(box, between);
    world.add<PrevTransform>(box, PrevTransform{between});
    world.add<Collider>(box, cube);
    world.add<RigidBody>(box, loose);
    physics.createBodies(world);
    const Vec3 back = run(85, 93);
    CHECK(back.x < 10.3);
    CHECK_APPROX(world.get<Transform>(box)->position.x, 11.5, 0.01);
    physics.shutdown();
}
