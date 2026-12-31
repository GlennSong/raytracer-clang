// A character's body as solid pieces (ADR-0827): rigs.lua's table on a real person, and that person gone limp. It falls from the
// pose it was in and as it was moving, lies on the ground, keeps its bones as long as they were and its joints inside what they
// do, is a body others meet, and plays on when it is limp no longer.
#include "test_framework.h"
#include "../src/engine/anim/character_kit.h"
#include "../src/engine/anim/solid_body.h"
#include "../src/engine/components.h"
#include "../src/engine/posed_character.h"
#include "../src/engine/systems/character_system.h"
#include "../src/engine/systems/physics_system.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

using namespace engine;
namespace anim = engine::anim;

namespace {

constexpr Real kStep = 1.0 / 60.0;

const anim::CharacterKit& city() { return anim::peopleKit(); }

const anim::SolidBody& adult() {
    static const anim::SolidBody body = anim::kitSolid(city(), "adult", {});
    return body;
}

// A city person who walks on the spot, in a world with a floor whose top is at 0
struct Scene {
    World world;
    PhysicsSystem physics;
    CharacterSystem characters{true, &physics};
    Entity entity;
    int steps = 0;

    explicit Scene(const std::string& clip) {
        const anim::CharacterKit::Body& its = city().bodies.at("adult");
        PosedCharacter made;
        made.skeleton = std::make_shared<const anim::Skeleton>(its.model.skeleton);
        made.solid = std::make_shared<const anim::SolidBody>(adult());
        made.limbs = std::make_shared<const anim::LimbRig>(anim::kitShape(city(), "adult").limbs);
        made.size = 1.8 / anim::standingHeight(city(), "adult");
        made.at.position = Vec3(3, 0, -2);
        made.at.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), 0.7);
        made.hips = its.roles.joint(anim::humanoidRig(), "hips");
        made.plays.resize(1);
        made.plays.front().clip = std::make_shared<const anim::Clip>(*city().clip("adult", clip));
        physics.initialize();
        ground().addBox(Vec3(20, 0.5, 20), Vec3(0, -0.5, 0), Quat(), BodyMotion::Static, 0, 0.9);

        made.capsuleMiddle = 0.9;
        made.capsule = world.create();
        Transform middle;
        middle.position = capsulePlace(made, 0);
        Collider capsule;
        capsule.shape = ColliderShape::Capsule;
        capsule.radius = 0.25;
        capsule.halfHeight = 0.65;
        RigidBody solid;
        solid.motion = BodyMotion::Kinematic;
        world.add<Transform>(made.capsule, middle);
        world.add<PrevTransform>(made.capsule, PrevTransform{middle});
        world.add<Collider>(made.capsule, capsule);
        world.add<RigidBody>(made.capsule, solid);
        physics.createBodies(world);

        entity = world.create();
        world.add<PosedCharacter>(entity, made);
        step(1);
    }
    ~Scene() { physics.shutdown(); }

    PhysicsWorld& ground() { return physics.physicsWorld(); }
    PosedCharacter& who() { return *world.get<PosedCharacter>(entity); }
    void step(int times) {
        for (int i = 0; i < times; ++i) {
            ++steps;
            physics.step(world, kStep);
            characters.moveCapsules(world, steps * kStep, kStep);
            characters.moveLoose(world, steps * kStep, kStep);
        }
    }
    // Where its pieces' joints are drawn at the end of the last step, in the world
    std::vector<Vec3> drawn() {
        const Mat4 toWorld = who().at.matrix() * Mat4::scale(who().size, who().size, who().size);
        const std::vector<Mat4>& bones = poseAt(who(), steps * kStep);
        std::vector<Vec3> out;
        for (const anim::SolidPiece& piece : who().solid->pieces)
            out.push_back(toWorld.transformPoint(bones[static_cast<size_t>(piece.joint)].transformPoint(Vec3(0, 0, 0))));
        return out;
    }
};

}  // namespace

TEST_CASE(a_city_person_is_a_whole_body_of_solid_pieces) {
    const anim::SolidBody& body = adult();
    // (that rig has no upper chest: what it weighs is the chest's)
    CHECK(body.pieces.size() == 19);
    CHECK(body.find("upper_chest") < 0);
    CHECK_APPROX(body.pieces[static_cast<size_t>(body.find("chest"))].share, 0.215, 1e-9);
    Real whole = 0;
    for (size_t p = 0; p < body.pieces.size(); ++p) {
        const anim::SolidPiece& piece = body.pieces[p];
        whole += piece.share;
        CHECK(piece.skin.size() >= 4);
        CHECK(p == 0 ? piece.parent < 0 : piece.parent >= 0 && piece.parent < static_cast<int>(p));
        CHECK(piece.bare == (piece.role == "head"));
    }
    CHECK_APPROX(whole, 1.0, 1e-9);
    CHECK(body.pieces[static_cast<size_t>(body.pieces[static_cast<size_t>(body.find("hand.L"))].parent)].role == "forearm.L");
    // 1.8 m tall
    const Real size = 1.8 / anim::standingHeight(city(), "adult");
    CHECK_APPROX(body.weight * size * size, 21 * 1.8 * 1.8, 1e-6);
    // Both sides are one another's mirror, and as modelled no joint is past its range
    const std::vector<Quat> rest = anim::jointTurns(city().bodies.at("adult").model.skeleton, anim::Pose::bind(city().bodies.at("adult").model.skeleton));
    const auto bendOf = [&](const std::string& role) {
        const anim::SolidPiece& piece = body.pieces[static_cast<size_t>(body.find(role))];
        const anim::JointBend bend = anim::jointBend(piece, rest[static_cast<size_t>(body.pieces[static_cast<size_t>(piece.parent)].joint)], rest[static_cast<size_t>(piece.joint)]);
        CHECK(anim::pastLimit(piece, bend) <= 0);
        return bend;
    };
    for (const char* role : {"upper_arm", "forearm", "thigh", "shin", "foot"}) {
        const anim::JointBend left = bendOf(std::string(role) + ".L"), right = bendOf(std::string(role) + ".R");
        CHECK_APPROX(std::abs(left.ahead), std::abs(right.ahead), 0.02);
        CHECK_APPROX(std::abs(left.aside), std::abs(right.aside), 0.02);
    }
}

TEST_CASE(a_joints_range_grows_to_take_in_a_bend_past_it_and_no_other) {
    const anim::SolidPiece& thigh = adult().pieces[static_cast<size_t>(adult().find("thigh.L"))];
    const Quat middle = thigh.middle * thigh.own.inverse();   // (how the thigh is turned in the middle of its range)
    const auto bent = [&](Real ahead, Real round) {
        return thigh.middle * Quat::fromAxisAngle(Vec3(0, 0, 1), ahead) * Quat::fromAxisAngle(Vec3(1, 0, 0), round) * thigh.own.inverse();
    };
    const anim::JointBend bend = anim::jointBend(thigh, Quat(), bent(0.5, -0.3));
    CHECK_APPROX(bend.ahead, 0.5, 1e-9);
    CHECK_APPROX(bend.aside, 0.0, 1e-9);
    CHECK_APPROX(bend.round, -0.3, 1e-9);
    CHECK_APPROX(anim::reaching(thigh, Quat(), middle).ahead, thigh.ahead, 1e-12);   // inside: nothing changes
    // 20 degrees further ahead than it goes: the far side stays where it was
    const Real past = 20 * DEG_TO_RAD;
    const anim::SolidPiece grown = anim::reaching(thigh, Quat(), bent(thigh.ahead + past, 0));
    CHECK_APPROX(grown.ahead, thigh.ahead + past / 2, 1e-6);
    CHECK_APPROX(anim::pastLimit(grown, anim::jointBend(grown, Quat(), bent(thigh.ahead + past, 0))), 0.0, 1e-6);
    CHECK_APPROX(anim::pastLimit(grown, anim::jointBend(grown, Quat(), bent(-thigh.ahead, 0))), 0.0, 1e-6);
    CHECK_APPROX(grown.aside, thigh.aside, 1e-9);
    // Whichever way it is bent, the grown range has it
    for (int i = 0; i < 200; ++i) {
        const Quat any = Quat(std::sin(i * 1.3), std::sin(i * 2.1 + 1), std::sin(i * 0.7 + 2), std::sin(i * 1.9 + 3)).normalized();
        const anim::SolidPiece reaches = anim::reaching(thigh, Quat(), any);
        CHECK(anim::pastLimit(reaches, anim::jointBend(reaches, Quat(), any)) < 1e-6);
    }
}

TEST_CASE(a_limp_person_falls_lies_on_the_ground_and_plays_on) {
    Scene scene("walk");
    scene.step(40);
    const std::vector<Vec3> earlier = scene.drawn();
    scene.step(1);
    const std::vector<Vec3> last = scene.drawn();
    scene.who().limp = true;
    scene.step(1);   // (the physics takes it here, where it is)
    const std::vector<Vec3> taken = scene.drawn();
    scene.step(1);
    const std::vector<Vec3> first = scene.drawn();
    for (size_t p = 0; p < last.size(); ++p) {
        // it goes on as it was going: no piece leaps
        CHECK((taken[p] - last[p] - (last[p] - earlier[p])).length() < 0.02);
        CHECK((first[p] - taken[p] - (taken[p] - last[p])).length() < 0.02);
    }

    const std::vector<anim::SolidPiece>& pieces = scene.who().solid->pieces;
    std::vector<Real> bones;
    for (size_t p = 1; p < pieces.size(); ++p) bones.push_back((taken[p] - taken[static_cast<size_t>(pieces[p].parent)]).length());
    for (int i = 0; i < 5 * 60; ++i) {
        scene.step(1);
        const std::vector<Vec3> now = scene.drawn();
        for (size_t p = 1; p < pieces.size(); ++p) CHECK_APPROX((now[p] - now[static_cast<size_t>(pieces[p].parent)]).length(), bones[p - 1], 1e-6);
    }
    const PosedCharacter::Fallen& fallen = *scene.who().fallen;
    const std::vector<Vec3> now = scene.drawn();
    Real top = 0, lowest = 1;
    for (size_t p = 0; p < pieces.size(); ++p) {
        CHECK((fallen.after[p].at - fallen.before[p].at).length() < 0.002);   // at rest
        CHECK((fallen.after[p].at - now[p]).length() < 0.01);                 // and drawn where the physics has it
        top = std::max(top, now[p].y);
        for (const Vec3& s : pieces[p].skin) lowest = std::min(lowest, (fallen.after[p].at + fallen.after[p].turned.rotate(s * scene.who().size)).y);
        // (a walk stays inside the table's ranges)
        if (p > 0) CHECK(anim::pastLimit(pieces[p], anim::jointBend(pieces[p], fallen.after[static_cast<size_t>(pieces[p].parent)].turned, fallen.after[p].turned)) < 5 * DEG_TO_RAD);
    }
    CHECK(top < 0.7);          // down
    CHECK(lowest > -0.03);     // on the ground, to within what the physics lets touching things overlap (2 cm)

    // Others meet its pieces where they lie, and its capsule no longer
    PhysicsWorld::RayHit hit;
    const Vec3 hips = now[0];
    CHECK(scene.ground().castRayHit(hips + Vec3(0, 1, 0), Vec3(0, -2, 0), hit));
    CHECK(hit.dynamic && hit.point.y > hips.y);
    const Vec3 stood = scene.who().at.position;
    CHECK(!scene.ground().castRayHit(stood + Vec3(0, 1.5, 2), Vec3(0, 0, -4), hit));

    // Limp no longer: it plays on, and nothing of it is left lying
    scene.who().limp = false;
    scene.step(2);
    CHECK(!scene.who().fallen);
    CHECK(scene.drawn()[0].y > 0.8);
    CHECK(scene.ground().castRayHit(stood + Vec3(0, 1.5, 2), Vec3(0, 0, -4), hit));
    if (scene.ground().castRayHit(hips + Vec3(0, 0.6, 0), Vec3(0, -2, 0), hit) && (hips - stood).length() > 0.6) CHECK(!hit.dynamic);
}

TEST_CASE(a_limp_person_is_taken_away_with_the_character) {
    Scene scene("stand");
    scene.who().limp = true;
    scene.step(2);
    const Vec3 hips = scene.drawn()[0];
    PhysicsWorld::RayHit hit;
    CHECK(scene.ground().castRayHit(hips + Vec3(0, 0, 1), Vec3(0, 0, -2), hit));
    scene.world.destroy(scene.entity);
    scene.characters.moveLoose(scene.world, (scene.steps + 1) * kStep, kStep);
    CHECK(!scene.ground().castRayHit(hips + Vec3(0, 0, 1), Vec3(0, 0, -2), hit));
}
