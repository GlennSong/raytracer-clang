// A character's loose parts (ADR-0826): what hangs from it swings as a thing of its length does, is stopped by what lies
// behind it, is met by nothing in the world, and is not flung about when its clip jumps back to the start. A lock of hair keeps
// its shape, trails and comes back; a limb pushes what meets it; a tight skirt spans the gap between two legs.
#include "test_framework.h"
#include "../src/engine/anim/loose.h"
#include "../src/engine/anim/skinned_mesh.h"
#include "../src/engine/physics/physics_world.h"
#include "../src/engine/posed_character.h"
#include "../src/engine/systems/character_system.h"
#include "../src/engine/systems/physics_system.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

using namespace engine;
namespace anim = engine::anim;

namespace {

constexpr Real kStep = 1.0 / 60.0;

// 5 cm long, hanging in front of something: 2 degrees into it, 100 out, 55 to either side
PhysicsWorld::HangingPart pull(Real damping) {
    PhysicsWorld::HangingPart part;
    part.length = 0.05;
    part.behind = 2 * DEG_TO_RAD;
    part.lift = 100 * DEG_TO_RAD;
    part.side = 55 * DEG_TO_RAD;
    part.damping = damping;
    return part;
}

// Which way it hangs
Vec3 hangs(const PhysicsWorld& world, PhysicsWorld::HangingId id) {
    Quat turned;
    CHECK(world.hangingTurn(id, turned));
    return turned.rotate(Vec3(0, -1, 0));
}

Real degreesOut(const Vec3& way) { return std::atan2(way.z, -way.y) * RAD_TO_DEG; }

Quat about(const Vec3& axis, Real degrees) { return Quat::fromAxisAngle(axis, degrees * DEG_TO_RAD); }

// A lock of hair 12 cm long that stands straight out to the side, held at its first point: the ties keep it as long, the springs
// as it was made
PhysicsWorld::SoftPart lock() {
    PhysicsWorld::SoftPart part;
    for (int i = 0; i < 4; ++i) part.points.push_back({i == 0 ? Real(0) : Real(4), 0, -1});
    for (int i = 0; i < 3; ++i) part.ties.push_back({i, i + 1, 0});
    part.damping = 6;
    part.thick = 0.01;
    part.shaped = true;
    return part;
}

std::vector<Vec3> lockAt(const Vec3& root) {
    std::vector<Vec3> at;
    for (int i = 0; i < 4; ++i) at.push_back(root + Vec3(0.04 * i, 0, 0));
    return at;
}

std::vector<Vec3> pointsOf(const PhysicsWorld& world, PhysicsWorld::SoftId id) {
    std::vector<Vec3> at;
    CHECK(world.softPoints(id, at));
    return at;
}

// A block to lie on or be pushed by, 10 cm each way
std::vector<Vec3> block() {
    std::vector<Vec3> corners;
    for (int i = 0; i < 8; ++i) corners.push_back(Vec3(i & 1 ? 0.05 : -0.05, i & 2 ? 0.05 : -0.05, i & 4 ? 0.05 : -0.05));
    return corners;
}

}  // namespace

TEST_CASE(a_hanging_part_hangs_straight_down_and_stays) {
    PhysicsWorld world;
    world.initialize();
    const PhysicsWorld::HangingId id = world.addHanging(pull(0.13), Vec3(0, 1, 0), Quat());
    for (int i = 0; i < 120; ++i) world.update(kStep, 1);
    CHECK_APPROX((hangs(world, id) - Vec3(0, -1, 0)).length(), 0.0, 0.01);
    // its carrier leans back a little at a time, by 40 degrees: the part still hangs straight down, away from it
    for (int i = 1; i <= 120; ++i) {
        world.moveHanging(id, Vec3(0, 1, 0), about(Vec3(1, 0, 0), 40.0 * std::min(i, 60) / 60), kStep);
        world.update(kStep, 1);
    }
    CHECK_APPROX((hangs(world, id) - Vec3(0, -1, 0)).length(), 0.0, 0.03);
    // ...and forwards: what is behind it comes down on it, and it goes no further into that than 2 degrees
    for (int i = 1; i <= 240; ++i) {
        world.moveHanging(id, Vec3(0, 1, 0), about(Vec3(1, 0, 0), 40.0 - 80.0 * std::min(i, 120) / 120), kStep);
        world.update(kStep, 1);
    }
    CHECK_APPROX(std::abs(degreesOut(hangs(world, id))), 38.0, 1.5);
    world.shutdown();
}

TEST_CASE(a_hanging_part_swings_as_a_rod_of_its_length) {
    PhysicsWorld world;
    world.initialize();
    // To the side, where nothing stops it: let go 20 degrees off, and timed over five swings
    const PhysicsWorld::HangingId id = world.addHanging(pull(0), Vec3(0, 1, 0), Quat());
    world.moveHanging(id, Vec3(0.012, 1, 0), Quat(), kStep);
    std::vector<Real> crossed;
    Real before = 0;
    constexpr Real kFine = kStep / 4;
    for (int i = 0; i < 1200 && crossed.size() < 11; ++i) {
        world.update(kFine, 1);
        if (i == 0) world.moveHanging(id, Vec3(0.012, 1, 0), Quat(), kFine);
        const Real side = hangs(world, id).x;
        if (before * side < 0) crossed.push_back(i * kFine);
        before = side;
    }
    CHECK(crossed.size() == 11);
    const Real period = (crossed.back() - crossed.front()) / 5;
    CHECK_APPROX(period, TAU * std::sqrt(0.05 * 2 / 3 / 9.81), 0.04);
    world.shutdown();
}

TEST_CASE(nothing_in_the_world_meets_a_hanging_part) {
    PhysicsWorld world;
    world.initialize();
    const PhysicsWorld::HangingId id = world.addHanging(pull(0.13), Vec3(0, 1, 0), Quat());
    // a ball right on it falls as if it were not there, and it hangs as if the ball were not
    const PhysicsBodyId ball = world.addSphere(0.1, Vec3(0, 1, 0), Quat(), BodyMotion::Dynamic);
    for (int i = 0; i < 30; ++i) world.update(kStep, 1);
    Quat turned;
    const Vec3 where = world.bodyPosition(ball);
    CHECK_APPROX(where.x, 0.0, 1e-4);
    CHECK(where.y < 0);
    CHECK_APPROX((hangs(world, id) - Vec3(0, -1, 0)).length(), 0.0, 0.01);
    PhysicsWorld::RayHit hit;
    CHECK(!world.castRayHit(Vec3(0, 0.98, 1), Vec3(0, 0, -2), hit));
    world.removeHanging(id);
    CHECK(!world.hangingTurn(id, turned));
    world.shutdown();
}

TEST_CASE(a_lock_of_hair_keeps_its_shape_trails_and_comes_back) {
    PhysicsWorld world;
    world.initialize();
    const PhysicsWorld::SoftId id = world.addSoft(lock(), lockAt(Vec3(0, 1, 0)));
    const auto step = [&](const Vec3& root) {
        world.moveSoft(id, lockAt(root), Quat(), kStep);
        world.update(kStep, 1);
    };
    for (int i = 0; i < 120; ++i) step(Vec3(0, 1, 0));
    CHECK_APPROX((pointsOf(world, id)[3] - Vec3(0.12, 1, 0)).length(), 0.0, 0.002);   // its weight does not pull it down
    // its head turns away under it, 30 cm in a fifth of a second: the tip is left behind, and no further off than it is long
    Real behind = 0;
    for (int i = 1; i <= 12; ++i) {
        step(Vec3(0, 1, 0.025 * i));
        behind = std::max(behind, 0.025 * i - pointsOf(world, id)[3].z);
        CHECK_APPROX((pointsOf(world, id)[1] - pointsOf(world, id)[0]).length(), 0.04, 0.004);
    }
    CHECK(behind > 0.02 && behind < 0.12);
    for (int i = 0; i < 120; ++i) step(Vec3(0, 1, 0.3));
    CHECK_APPROX((pointsOf(world, id)[3] - Vec3(0.12, 1, 0.3)).length(), 0.0, 0.002);
    // put 3 m away at a stroke, it is there, and still
    world.placeSoft(id, lockAt(Vec3(3, 1, 0)));
    for (int i = 0; i < 10; ++i) {
        step(Vec3(3, 1, 0));
        CHECK_APPROX((pointsOf(world, id)[3] - Vec3(3.12, 1, 0)).length(), 0.0, 0.01);
    }
    world.removeSoft(id);
    std::vector<Vec3> none;
    CHECK(!world.softPoints(id, none));
    world.shutdown();
}

TEST_CASE(a_limb_pushes_the_soft_parts_that_meet_it_and_nothing_else) {
    PhysicsWorld world;
    world.initialize();
    const PhysicsBodyId arm = world.addLimb(block(), Vec3(0.12, 0.8, 0), Quat());
    const PhysicsBodyId other = world.addLimb(block(), Vec3(0.12, -5, 0), Quat());
    PhysicsWorld::SoftPart minds = lock(), ignores = lock();
    minds.meets = {arm};
    ignores.meets = {other};
    const PhysicsWorld::SoftId pushed = world.addSoft(minds, lockAt(Vec3(0, 1, 0))), left = world.addSoft(ignores, lockAt(Vec3(0, 1, 0)));
    // the arm comes up under the tip, to 3 cm above where it would be
    for (int i = 1; i <= 120; ++i) {
        world.moveKinematic(arm, Vec3(0.12, 0.8 + 0.18 * std::min(i, 60) / 60, 0), Quat(), kStep);
        world.moveSoft(pushed, lockAt(Vec3(0, 1, 0)), Quat(), kStep);
        world.moveSoft(left, lockAt(Vec3(0, 1, 0)), Quat(), kStep);
        world.update(kStep, 1);
    }
    CHECK(pointsOf(world, pushed)[3].y > 1.03);
    CHECK_APPROX(pointsOf(world, left)[3].y, 1.0, 0.002);
    // nothing in the world meets the arm: a ball falls through it, and no ray finds it
    const PhysicsBodyId ball = world.addSphere(0.05, Vec3(0.12, 1.2, 0), Quat(), BodyMotion::Dynamic);
    PhysicsWorld::RayHit hit;
    CHECK(!world.castRayHit(Vec3(0.12, 0.98, 1), Vec3(0, 0, -2), hit));
    for (int i = 0; i < 60; ++i) world.update(kStep, 1);
    CHECK(world.bodyPosition(ball).y < 0);
    world.shutdown();
}

TEST_CASE(a_soft_part_caught_on_the_wrong_side_of_a_limb_comes_back) {
    PhysicsWorld world;
    world.initialize();
    PhysicsWorld::SoftPart part = lock();
    for (size_t i = 1; i < part.points.size(); ++i) part.points[i].strays = 0.02;
    const PhysicsBodyId limb = world.addLimb(block(), Vec3(0.12, 1, -0.2), Quat());
    const PhysicsWorld::SoftId id = world.addSoft(part, lockAt(Vec3(0, 1, 0)));
    // a limb goes right through where it is and stays just past it
    for (int i = 1; i <= 90; ++i) {
        world.moveKinematic(limb, Vec3(0.12, 1, -0.2 + 0.28 * std::min(i, 30) / 30), Quat(), kStep);
        world.moveSoft(id, lockAt(Vec3(0, 1, 0)), Quat(), kStep);
        world.update(kStep, 1);
    }
    CHECK_APPROX((pointsOf(world, id)[3] - Vec3(0.12, 1, 0)).length(), 0.0, 0.01);
    world.shutdown();
}

TEST_CASE(a_soft_part_lies_on_the_floor_once_it_may_and_goes_through_it_until_then) {
    PhysicsWorld world;
    world.initialize();
    world.addBox(Vec3(5, 0.5, 5), Vec3(0, -0.5, 0), Quat(), BodyMotion::Static);
    PhysicsWorld::SoftPart part = lock();
    for (size_t i = 1; i < part.points.size(); ++i) part.points[i].strays = 0.02;
    const PhysicsWorld::SoftId apart = world.addSoft(part, lockAt(Vec3(0, 0.2, 0))), out = world.addSoft(part, lockAt(Vec3(0, 0.2, 1)));
    world.letSoftMeet(out, {INVALID_PHYSICS_BODY}, true);
    // both are brought down until where they are held is 3 cm under the floor, further than they stray
    for (int i = 1; i <= 180; ++i) {
        const Real y = 0.2 - 0.23 * std::min(i, 90) / 90;
        world.moveSoft(apart, lockAt(Vec3(0, y, 0)), Quat(), kStep);
        world.moveSoft(out, lockAt(Vec3(0, y, 1)), Quat(), kStep);
        world.update(kStep, 1);
        if (i > 120) CHECK(pointsOf(world, out)[3].y > 0);
    }
    CHECK_APPROX(pointsOf(world, apart)[3].y, -0.03, 0.005);
    CHECK_APPROX(pointsOf(world, out)[0].y, -0.03, 1e-4);   // (its root goes with what it hangs from, whatever is there)
    world.shutdown();
}

TEST_CASE(a_tight_skirt_spans_the_gap_between_two_legs) {
    // Two rows of twelve round the hips
    constexpr int kRound = 12;
    anim::Skeleton bones;
    const int hips = bones.addJoint("hips", -1, Transform());
    std::vector<int> joints;
    for (int row = 0; row < 2; ++row)
        for (int i = 0; i < kRound; ++i) {
            const Real a = TAU * i / kRound;
            Transform at;
            at.position = Vec3(0.2 * std::sin(a), -0.1 - 0.1 * row, 0.2 * std::cos(a));
            joints.push_back(bones.addJoint((row == 0 ? "top_" : "hem_") + std::to_string(i + 1), hips, at));
        }
    bones.finalize();
    anim::SoftRule rule;
    rule.rows = {"top_", "hem_"};
    rule.sinks = 0.01;
    const anim::SoftNet net = anim::softNet(rule, joints, bones, {});
    CHECK(net.strands.size() == static_cast<size_t>(kRound));
    if (net.strands.size() != static_cast<size_t>(kRound)) return;
    const auto at = [&](anim::Pose& pose, size_t strand, size_t row) -> Vec3& { return pose.locals[static_cast<size_t>(net.strands[strand].joints[row])].position; };

    // As it was made, it stays
    anim::Pose pose = anim::Pose::bind(bones);
    anim::tighten(net, bones, pose);
    CHECK_APPROX((at(pose, 3, 1) - bones.joint(net.strands[3].joints[1]).bindLocal.position).length(), 0.0, 1e-6);

    // Two thighs come forward by 20 cm with the points on either side of the front, which stays behind in the gap
    at(pose, kRound - 1, 1).z += 0.2;
    at(pose, 1, 1).z += 0.2;
    const Real line = at(pose, 1, 1).z;
    CHECK(at(pose, 0, 1).z < line);
    anim::tighten(net, bones, pose);
    CHECK(at(pose, 0, 1).z > line - 0.001);

    // ...and a hem carried up past the row above it is put back under that
    pose = anim::Pose::bind(bones);
    at(pose, 0, 1).y = 0;
    anim::tighten(net, bones, pose);
    CHECK(at(pose, 0, 1).y < at(pose, 0, 0).y - 0.05);

    // A loose one is left as the legs carry it
    anim::SoftNet loose = net;
    loose.rule.sinks = -1;
    pose = anim::Pose::bind(bones);
    at(pose, 0, 1).y = 0;
    anim::tighten(loose, bones, pose);
    CHECK_APPROX(at(pose, 0, 1).y, 0.0, 1e-9);
}

TEST_CASE(a_skirt_is_held_clear_of_skin_that_two_bones_move) {
    // Two rows of twelve round a barrel of skin 1 cm inside them, which goes half with the hips and half with a thigh
    constexpr int kRound = 12, kRings = 9;
    constexpr Real kOut = 0.2, kSkin = 0.19;
    anim::Skeleton bones;
    const int hips = bones.addJoint("hips", -1, Transform()), thigh = bones.addJoint("thigh", hips, Transform());
    std::vector<int> joints;
    for (int row = 0; row < 2; ++row)
        for (int i = 0; i < kRound; ++i) {
            const Real a = TAU * i / kRound;
            Transform at;
            at.position = Vec3(kOut * std::sin(a), -0.1 - 0.1 * row, kOut * std::cos(a));
            joints.push_back(bones.addJoint((row == 0 ? "top_" : "hem_") + std::to_string(i + 1), hips, at));
        }
    bones.finalize();
    anim::SkinnedMesh skin;
    for (int ring = 0; ring < kRings; ++ring)
        for (int i = 0; i < 3 * kRound; ++i) {
            const Real a = TAU * i / (3 * kRound);
            Vertex v;
            v.normal = Vec3(std::sin(a), 0, std::cos(a));
            v.position = v.normal * kSkin + Vec3(0, -0.06 - 0.02 * ring, 0);
            skin.bind.vertices.push_back(v);
            VertexWeights w;
            w.joints[0] = static_cast<uint16_t>(hips);
            w.joints[1] = static_cast<uint16_t>(thigh);
            w.weights[0] = w.weights[1] = 0.5f;
            skin.influences.push_back(w);
        }
    anim::SoftRule rule;
    rule.rows = {"top_", "hem_"};
    rule.sinks = 0.01;
    const anim::SoftNet net = anim::softNet(rule, joints, bones, {skin});
    CHECK(!net.skin.empty());
    if (net.skin.empty()) return;
    const auto place = [&](const anim::Pose& pose, size_t strand, size_t row) { return pose.locals[static_cast<size_t>(net.strands[strand].joints[row])]; };

    // As it was made, it stays
    const anim::Pose made = anim::Pose::bind(bones);
    anim::Pose pose = made;
    anim::clearSkin(net, bones, pose);
    for (size_t strand = 0; strand < static_cast<size_t>(kRound); ++strand) {
        CHECK_APPROX((place(pose, strand, 1).position - place(made, strand, 1).position).length(), 0.0, 1e-6);
        CHECK_APPROX(std::abs(place(pose, strand, 1).orientation.dot(place(made, strand, 1).orientation)), 1.0, 1e-6);
    }

    // The thigh comes forward by 10 cm, so the skin does by 5: at the front the skirt goes with it, corners and all between them,
    // and it stays where it was at the back
    pose.locals[static_cast<size_t>(thigh)].position = Vec3(0, 0, 0.1);
    anim::clearSkin(net, bones, pose);
    for (size_t row = 0; row < 2; ++row) {
        const Vec3 front = place(pose, 0, row).position, beside = place(pose, 1, row).position;
        CHECK(front.z > kOut + 0.048);
        CHECK(front.z < kOut + 0.06);
        CHECK(((front + beside) * 0.5).z > ((place(made, 0, row).position + place(made, 1, row).position) * 0.5).z + 0.045);
        CHECK_APPROX((place(pose, kRound / 2, row).position - place(made, kRound / 2, row).position).length(), 0.0, 1e-6);
    }
}

TEST_CASE(a_characters_loose_part_hangs_from_it_and_stays_calm_when_the_clip_jumps_back) {
    // A chest that stands half a second, goes 3 m along x in another half, stands two, and is back at its start; a pull hangs
    // from it
    anim::Skeleton bones;
    Transform rest;
    rest.position = Vec3(0, 1, 0);
    const int chest = bones.addJoint("chest", -1, rest);
    rest.position = Vec3(0, 0, 0.1);
    rest.orientation = about(Vec3(1, 0, 0), 180);   // (its own y points down, along it)
    const int zip = bones.addJoint("zip", chest, rest);
    bones.finalize();
    anim::Clip clip;
    clip.duration = 1;
    clip.hold = 2;
    anim::ClipChannel along;
    along.joint = chest;
    along.tT = {0, 0.5, 1};
    along.T = {Vec3(0, 1, 0), Vec3(0, 1, 0), Vec3(3, 1, 0)};
    clip.channels.push_back(along);

    World world;
    PosedCharacter made;
    made.skeleton = std::make_shared<const anim::Skeleton>(bones);
    made.plays.resize(1);
    made.plays.front().clip = std::make_shared<const anim::Clip>(clip);
    made.size = 2;
    anim::HangingBone part;
    part.joint = zip;
    part.along = Vec3(0, 1, 0);
    part.away = Vec3(0, 0, -1);
    part.length = 0.025;
    part.behind = 2 * DEG_TO_RAD;
    part.lift = 100 * DEG_TO_RAD;
    part.side = 55 * DEG_TO_RAD;
    part.damping = 0.13;
    anim::LooseParts parts;
    parts.hanging = {part};
    made.parts = std::make_shared<const anim::LooseParts>(parts);
    const Entity her = world.create();
    world.add<PosedCharacter>(her, made);

    PhysicsSystem physics;
    physics.initialize();
    CharacterSystem characters(true, &physics);
    // how far it is off straight down, in the picture at the end of each step
    std::vector<Real> off;
    characters.moveLoose(world, 0, kStep);
    for (int i = 1; i <= 240; ++i) {
        physics.step(world, kStep);
        characters.moveLoose(world, i * kStep, kStep);
        PosedCharacter& who = *world.get<PosedCharacter>(her);
        const Vec3 way = poseAt(who, i * kStep)[static_cast<size_t>(zip)].transformDirection(Vec3(0, 1, 0));
        off.push_back(std::acos(std::clamp(-normalize(way).y, Real(-1), Real(1))) * RAD_TO_DEG);
    }
    CHECK(*std::max_element(off.begin(), off.begin() + 55) > 20);     // it was left behind as she set off...
    CHECK(off[175] < 2);                                              // ...and has come to rest where she stands
    CHECK(*std::max_element(off.begin() + 175, off.begin() + 205) < 2);   // the jump back does not fling it
    // As recorded: it goes with the clip, and no part is left in the physics
    world.get<PosedCharacter>(her)->loose = false;
    characters.moveLoose(world, 4, kStep);
    CHECK(world.get<PosedCharacter>(her)->swings.empty());
    CHECK_APPROX((poseAt(*world.get<PosedCharacter>(her), 0.5)[static_cast<size_t>(zip)].transformDirection(Vec3(0, 1, 0)) - Vec3(0, -1, 0)).length(), 0.0, 1e-6);
    world.get<PosedCharacter>(her)->loose = true;
    characters.moveLoose(world, 4, kStep);
    CHECK(world.get<PosedCharacter>(her)->swings.size() == 1);
    world.destroy(her);
    characters.moveLoose(world, 4 + kStep, kStep);   // (she is gone, and it with her)
    physics.shutdown();
}
