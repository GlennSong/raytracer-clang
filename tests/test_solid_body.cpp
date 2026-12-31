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

// What a person stands on, at (3, 0, -2): it goes down towards +z by so many degrees, or in steps. The edge of the one they stand on
// is `edge` ahead of them
struct Under {
    Real slope = 0;                  // degrees
    Real rise = 0, going = 0.28, edge = 0.14;   // of a step (m; no rise: no steps)
};

// A city person who walks on the spot, in a world with a floor whose top is at 0
struct Scene {
    World world;
    PhysicsSystem physics;
    CharacterSystem characters{true, &physics};
    Entity entity;
    int steps = 0;

    explicit Scene(const std::string& clip, bool muscled = false, Real floorThick = 1, const Under& under = {}, Real faces = 0.7) {
        const anim::CharacterKit::Body& its = city().bodies.at("adult");
        PosedCharacter made;
        made.skeleton = std::make_shared<const anim::Skeleton>(its.model.skeleton);
        made.solid = std::make_shared<const anim::SolidBody>(adult());
        made.limbs = std::make_shared<const anim::LimbRig>(anim::kitShape(city(), "adult").limbs);
        made.size = 1.8 / anim::standingHeight(city(), "adult");
        made.at.position = Vec3(3, 0, -2);
        made.at.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), faces);
        made.hips = its.roles.joint(anim::humanoidRig(), "hips");
        made.muscled = muscled;
        made.plays.resize(1);
        made.plays.front().clip = std::make_shared<const anim::Clip>(*city().clip("adult", clip));
        physics.initialize();
        if (under.rise > 0) {
            constexpr int kSteps = 14;   // (each way)
            for (int n = -kSteps; n <= kSteps; ++n) {
                const Vec3 half(5, 2, under.going / 2);
                ground().addBox(half, made.at.position + Vec3(0, -under.rise * n - half.y, under.edge + under.going * (n - 0.5)), Quat(), BodyMotion::Static, 0, 0.9);
            }
        } else {
            const Quat tilt = Quat::fromAxisAngle(Vec3(1, 0, 0), under.slope * DEG_TO_RAD);
            const Vec3 half(20, floorThick / 2, 20), middle = under.slope > 0 ? made.at.position : Vec3(0, 0, 0);
            ground().addBox(half, middle + tilt.rotate(Vec3(0, -half.y, 0)), tilt, BodyMotion::Static, 0, 0.9);
        }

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

    // Limp no longer: it gets up and plays on, others walk into its capsule where it now stands, and nothing of it is left lying
    scene.who().limp = false;
    scene.step(12 * 60);
    CHECK(!scene.who().fallen);
    const Vec3 up = scene.drawn()[0];
    CHECK(up.y > 0.8);
    CHECK(scene.ground().castRayHit(up + Vec3(0, 0.3, 2), Vec3(0, 0, -4), hit));
    CHECK(!hit.dynamic);
    for (int i = 0; i < 8; ++i) {
        const Vec3 beside = up + Quat::fromAxisAngle(Vec3(0, 1, 0), i * PI / 4).rotate(Vec3(0, 0, 0.6));
        CHECK(!scene.ground().castRayHit(beside, Vec3(0, -2, 0), hit) || !hit.dynamic);
    }
}

namespace {

// How far each piece is drawn from the other scene's: on average, and the furthest
struct Apart {
    Real mean = 0, most = 0;
};
Apart apart(const std::vector<Vec3>& a, const std::vector<Vec3>& b) {
    Apart out;
    for (size_t p = 0; p < a.size(); ++p) {
        const Real d = (a[p] - b[p]).length();
        out.mean += d / static_cast<Real>(a.size());
        out.most = std::max(out.most, d);
    }
    return out;
}

}  // namespace

// ADR-0828
TEST_CASE(muscles_walk_a_person_as_recorded) {
    // (the run lands harder than legs can hold: it gives a little)
    struct Case {
        const char* clip;
        Real mean, most, leap;
    };
    for (const Case& of : {Case{"walk", 0.01, 0.03, 0.02}, Case{"run", 0.08, 0.2, 0.05}}) {
        Scene recorded(of.clip), strong(of.clip);
        recorded.step(40);
        strong.step(40);
        CHECK(apart(recorded.drawn(), strong.drawn()).most <= 0);
        strong.who().muscled = true;
        std::vector<Vec3> was = strong.drawn(), meant = recorded.drawn();
        Apart worst;
        const auto follow = [&](int steps) {
            Real leap = 0;   // how much further a piece goes in one step than the recording's does
            for (int i = 0; i < steps; ++i) {
                recorded.step(1);
                strong.step(1);
                const std::vector<Vec3> now = strong.drawn(), means = recorded.drawn();
                for (size_t p = 0; p < now.size(); ++p) leap = std::max(leap, ((now[p] - was[p]) - (means[p] - meant[p])).length());
                const Apart is = apart(now, means);
                worst = {std::max(worst.mean, is.mean), std::max(worst.most, is.most)};
                was = now;
                meant = means;
            }
            return leap;
        };
        CHECK(follow(4 * 60) < of.leap);
        CHECK(strong.who().fallen.has_value());
        CHECK(worst.mean < of.mean);
        CHECK(worst.most < of.most);
        // Given back: no leap, and all of it as recorded a moment later
        strong.who().muscled = false;
        CHECK(follow(60) < of.leap);
        CHECK(!strong.who().fallen);
        CHECK(apart(recorded.drawn(), strong.drawn()).most < 1e-9);
    }
}

TEST_CASE(a_person_who_starts_on_their_muscles_is_not_in_their_own_way) {
    Scene recorded("walk"), strong("walk", true);
    recorded.step(60);
    strong.step(60);
    CHECK(strong.who().fallen.has_value());
    CHECK(apart(recorded.drawn(), strong.drawn()).most < 0.03);
    // only its pieces are met there, not the capsule round it
    PhysicsWorld::RayHit hit;
    const Vec3 stood = strong.who().at.position;
    CHECK(!strong.ground().castRayHit(stood + Vec3(0, 1, 2), Vec3(0, 0, -4), hit, strong.who().fallen->bodies));
}

TEST_CASE(muscles_give_way_to_a_blow_and_come_back) {
    Scene recorded("stand"), strong("stand");
    strong.who().muscled = true;
    recorded.step(60);
    strong.step(60);
    const size_t hand = static_cast<size_t>(adult().find("forearm.R"));
    const Vec3 at = strong.drawn()[hand], out = strong.who().at.orientation.rotate(Vec3(0, 0, 1));
    const PhysicsBodyId block = strong.ground().addBox(Vec3(0.1, 0.1, 0.1), at + out * 0.6, Quat(), BodyMotion::Dynamic, 0, 0.5);
    strong.ground().setLinearVelocity(block, out * -8);
    Real furthest = 0;
    for (int i = 0; i < 30; ++i) {
        recorded.step(1);
        strong.step(1);
        furthest = std::max(furthest, (strong.drawn()[hand] - recorded.drawn()[hand]).length());
    }
    CHECK(furthest > 0.03);
    recorded.step(90);
    strong.step(90);
    CHECK(apart(recorded.drawn(), strong.drawn()).mean < 0.03);
}

TEST_CASE(a_push_moves_what_can_move_and_a_person_gives_way_to_it) {
    Scene scene("stand", true);
    scene.step(60);
    const size_t chest = static_cast<size_t>(adult().find("chest"));
    const Vec3 before = scene.drawn()[chest], out = scene.who().at.orientation.rotate(Vec3(0, 0, 1));
    const Vec3 hand = before + out;
    CHECK(!scene.ground().push(hand, out * -0.5, 0.2, 150));   // out of reach
    // A wall between: no
    const PhysicsBodyId wall = scene.ground().addBox(Vec3(2, 2, 0.05), before + out * 0.5, scene.who().at.orientation, BodyMotion::Static);
    CHECK(!scene.ground().push(hand, out * -1.5, 0.2, 150));
    scene.ground().removeBody(wall);
    CHECK(scene.ground().push(hand, out * -1.5, 0.2, 150));
    Real most = 0;
    for (int i = 0; i < 30; ++i) {
        scene.step(1);
        most = std::max(most, (scene.drawn()[chest] - before).length());
    }
    CHECK(most > 0.03);
    CHECK(!scene.who().limp);
    CHECK(!scene.ground().push(Vec3(-5, 1, -5), Vec3(0, -2, 0), 0.2, 500));   // the ground
}

// A hand held up in front of a chest took the whole blow, and flew off at 40 m/s
TEST_CASE(a_push_goes_through_an_arm_to_the_body_behind_it) {
    Scene scene("stand", true);
    scene.step(60);
    const std::vector<Vec3> now = scene.drawn();
    const size_t hand = static_cast<size_t>(adult().find("hand.L")), hips = static_cast<size_t>(adult().find("hips"));
    // From the hand's own side, level with it, in towards the hips
    const Vec3 way = normalize(Vec3(now[hips].x - now[hand].x, 0, now[hips].z - now[hand].z));
    CHECK(scene.ground().push(now[hand] - way * 0.6, way * 1.5, 0.2, 100));
    scene.step(1);
    CHECK((scene.drawn()[hand] - now[hand]).length() / kStep < 10);
}

// ADR-0829: from every side, the whole body goes with it and comes back, no faster than it went
TEST_CASE(a_person_who_is_nudged_sways_and_rights_themselves) {
    for (int side = 0; side < 4; ++side) {
        Scene recorded("stand"), shoved("stand", true);
        recorded.step(60);
        shoved.step(60);
        const size_t chest = static_cast<size_t>(adult().find("chest")), hips = static_cast<size_t>(adult().find("hips"));
        CHECK(hips < shoved.drawn().size());
        const Vec3 way = Quat::fromAxisAngle(Vec3(0, 1, 0), side * PI / 2).rotate(Vec3(0, 0, 1));
        CHECK(shoved.ground().push(shoved.drawn()[chest] - way, way * 1.5, 0.2, 12));
        Real sway = 0, furthest = 0, back = 0, out = 0, was = 0;
        for (int i = 0; i < 180; ++i) {
            recorded.step(1);
            shoved.step(1);
            sway = std::max(sway, dot(shoved.drawn()[hips] - recorded.drawn()[hips], way));
            const Real off = dot(shoved.drawn()[chest] - recorded.drawn()[chest], way);
            furthest = std::max(furthest, off);
            out = std::max(out, off - was);
            back = std::max(back, was - off);
            was = off;
        }
        CHECK(sway > 0.02);
        CHECK(furthest > 0.02);
        CHECK(back < out);
        CHECK(!shoved.who().limp);
        CHECK(!shoved.who().footwork.moved());
        CHECK(apart(recorded.drawn(), shoved.drawn()).most < 0.02);
    }
}

// ADR-0830: too hard to lean back from, they put a foot out, stay up, and go on from there just as they were going
TEST_CASE(a_person_who_is_shoved_steps_and_goes_on_from_there) {
    for (int side = 0; side < 4; ++side) {
        Scene recorded("stand"), shoved("stand", true);
        recorded.step(60);
        shoved.step(60);
        const size_t chest = static_cast<size_t>(adult().find("chest"));
        const Vec3 way = Quat::fromAxisAngle(Vec3(0, 1, 0), side * PI / 2).rotate(Vec3(0, 0, 1));
        CHECK(shoved.ground().push(shoved.drawn()[chest] - way, way * 1.5, 0.2, 60, 5));   // (gun.lua's shove)
        bool down = false;
        for (int i = 0; i < 180; ++i) {
            recorded.step(1);
            shoved.step(1);
            down = down || shoved.who().down.has_value() || shoved.who().limp;
        }
        CHECK(!down);
        const std::vector<Vec3> is = shoved.drawn(), was = recorded.drawn();
        const Vec3 moved = is.front() - was.front();
        CHECK(dot(moved, way) > 0.1);
        CHECK(std::abs(moved.y) < 0.01);
        for (size_t p = 0; p < is.size(); ++p) CHECK((is[p] - was[p] - moved).length() < 0.02);
    }
}

// ADR-0834. Glenn, 2026-12-31: "Her joints should have constraints ... You can't bend an ankle back that far."
TEST_CASE(a_joint_is_brought_back_within_its_range_and_no_further) {
    for (const anim::SolidPiece& piece : adult().pieces) {
        if (piece.parent < 0) continue;
        for (int i = 0; i < 100; ++i) {
            const Quat any = Quat(std::sin(i * 1.3), std::sin(i * 2.1 + 1), std::sin(i * 0.7 + 2), std::sin(i * 1.9 + 3)).normalized();
            const Quat parent = Quat::fromAxisAngle(Vec3(0, 1, 0), i * 0.1), kept = anim::withinRange(piece, parent, any);
            CHECK(anim::pastLimit(piece, anim::jointBend(piece, parent, kept)) < 1e-6);
            // (one that is inside already stays as it is)
            CHECK(std::abs(anim::withinRange(piece, parent, kept).dot(kept)) > 1 - 1e-9);
        }
    }
}

TEST_CASE(getting_up_asks_nothing_of_a_body_that_its_joints_do_not_do) {
    const anim::FallRules& rules = anim::fallRules();
    CHECK(rules.valid());
    const anim::Skeleton& skeleton = city().bodies.at("adult").model.skeleton;
    const anim::LimbRig limbs = anim::kitShape(city(), "adult").limbs;
    const std::vector<anim::SolidPiece>& pieces = adult().pieces;
    const auto past = [&](const anim::Pose& pose, size_t p) {
        const std::vector<Quat> turns = anim::jointTurns(skeleton, pose);
        const anim::SolidPiece& above = pieces[static_cast<size_t>(pieces[p].parent)];
        return anim::pastLimit(pieces[p], anim::jointBend(pieces[p], turns[static_cast<size_t>(above.joint)], turns[static_cast<size_t>(pieces[p].joint)]));
    };
    for (const anim::FallRules::Way* way : {&rules.front, &rules.back}) {
        // It gets up with force, but not in jumps: no muscle could follow one, and it would leave its clothes behind
        constexpr Real kStep = 1.0 / 60, kAtOnce = 0.8;   // (m/s, in one step)
        Vec3 was, went;
        Real highest = 0, sudden = 0, standing = 0;
        for (int i = 0; i < 8 * 60; ++i) {
            const anim::Rising rising = anim::risingAt(*way, i * kStep);
            const Vec3 at = anim::placeOf(anim::worldJointMatrices(skeleton, anim::writtenPose(rules, rising.posture, adult(), limbs, skeleton)), limbs.hips);
            const Vec3 goes = (at - was) / kStep;
            if (i > 1) sudden = std::max(sudden, (goes - went).length());
            if (i > 0) went = goes;
            was = at;
            highest = std::max(highest, at.y);
            standing = at.y;
        }
        CHECK(sudden < kAtOnce);
        if (way == &rules.back) CHECK(highest > standing + 0.05);   // (off its toes: the hop)
        for (Real since = 0; since < 8; since += 0.05) {
            const anim::Rising rising = anim::risingAt(*way, since);
            const anim::Pose held = anim::posturePose(rules, rising.posture, adult(), limbs, skeleton);
            const anim::Pose written = anim::writtenPose(rules, rising.posture, adult(), limbs, skeleton);
            for (size_t p = 1; p < pieces.size(); ++p) CHECK(past(held, p) < 1e-6);
            const std::vector<Mat4> bones = anim::worldJointMatrices(skeleton, written);
            for (const char* side : {"L", "R"}) {
                // What is written has the hips fold no further than they do: put right afterwards, the feet would be elsewhere
                CHECK(past(written, static_cast<size_t>(adult().find(std::string("thigh.") + side))) < 1e-6);
                // ...and no knee in the ground
                if (rising.posture.stands >= 1) CHECK(anim::placeOf(bones, pieces[static_cast<size_t>(adult().find(std::string("shin.") + side))].joint).y > 0);
            }
        }
    }
}

// ADR-0831: knocked over from any side they brace, land, lie, get up where they lay, and go on facing the way they did
TEST_CASE(a_person_knocked_off_their_feet_gets_up_and_goes_on) {
    bool front = false, back = false;
    for (int side = 0; side < 4; ++side) {
        Scene recorded("stand"), kicked("stand", true);
        recorded.step(60);
        kicked.step(60);
        const size_t chest = static_cast<size_t>(adult().find("chest")), head = static_cast<size_t>(adult().find("head"));
        const Vec3 way = Quat::fromAxisAngle(Vec3(0, 1, 0), side * PI / 2).rotate(Vec3(0, 0, 1));
        CHECK(kicked.ground().push(kicked.drawn()[chest] - way, way * 1.5, 0.2, 400));
        std::vector<Vec3> was = kicked.drawn();
        Real lowest = 2, fastest = 0;
        bool rose = false;
        for (int i = 0; i < 12 * 60; ++i) {
            recorded.step(1);
            kicked.step(1);
            const std::vector<Vec3> is = kicked.drawn();
            lowest = std::min(lowest, is[head].y);
            const bool up = kicked.who().down && kicked.who().down->rises >= 0;
            if (up) (kicked.who().down->back ? back : front) = true;
            // ...and its joints go no further than they do (it lands with a leg flung out, now and then: that comes back in as it lies)
            if (up && kicked.who().fallen) {
                const std::vector<BonePlace>& at = kicked.who().fallen->after;
                for (size_t p = 1; p < at.size(); ++p) {
                    const anim::SolidPiece& piece = adult().pieces[p];
                    CHECK(anim::pastLimit(piece, anim::jointBend(piece, at[static_cast<size_t>(piece.parent)].turned, at[p].turned)) < 10 * DEG_TO_RAD);
                }
            }
            rose = rose || up;
            // Getting up and stepping back into it, nothing of them jumps
            for (size_t p = 0; p < is.size() && rose; ++p) fastest = std::max(fastest, (is[p] - was[p]).length() / kStep);
            was = is;
        }
        CHECK(lowest < 0.4);
        CHECK(rose);
        CHECK(fastest < 6);
        CHECK(!kicked.who().down);
        CHECK(!kicked.who().limp);
        CHECK(kicked.who().footwork.to.turn == 0);
        const std::vector<Vec3> is = kicked.drawn(), meant = recorded.drawn();
        const Vec3 moved = is.front() - meant.front();
        CHECK(std::abs(moved.y) < 0.01);
        for (size_t p = 0; p < is.size(); ++p) CHECK((is[p] - meant[p] - moved).length() < 0.02);
    }
    CHECK(front);
    CHECK(back);
}

TEST_CASE(a_person_who_was_limp_gets_up_from_where_they_lie) {
    Scene scene("stand");
    scene.step(60);
    const Real stood = scene.drawn().front().y;
    scene.who().limp = true;
    scene.step(3 * 60);
    CHECK(scene.drawn().front().y < 0.5);
    scene.who().limp = false;
    scene.step(1);
    CHECK(scene.who().down.has_value());
    CHECK(scene.drawn().front().y < 0.5);
    scene.step(12 * 60);
    CHECK(!scene.who().down);
    CHECK(!scene.who().fallen);   // (its muscles were off before, and are again)
    CHECK_APPROX(scene.drawn().front().y, stood, 0.02);
}

TEST_CASE(a_person_who_falls_out_of_the_world_is_put_back) {
    Scene scene("stand", true);
    scene.step(60);
    const Vec3 stood = scene.drawn().front();
    scene.who().down = PosedCharacter::Down();
    scene.who().down->since = scene.who().down->held = scene.steps * kStep;
    scene.step(1);
    for (const PhysicsBodyId piece : scene.who().fallen->bodies) scene.ground().teleport(piece, Vec3(100, 0, 0), Quat());
    scene.step(static_cast<int>((anim::fallRules().lost + 0.5) * 60));
    CHECK(!scene.who().down);
    CHECK((scene.drawn().front() - stood).length() < 0.05);
}

// Glenn, 2026-12-31: "Her arm has gone through the ground and she can't get up"
TEST_CASE(a_person_struck_as_they_lie_stays_above_the_ground_and_gets_up) {
    for (const char* struck : {"hand.L", "forearm.L", "forearm.R", "upper_arm.R", "foot.L"}) {
        // (a floor as thick as a level's: far enough into it, the nearest way out is underneath)
        Scene scene("stand", true, 0.4);
        scene.step(60);
        const size_t chest = static_cast<size_t>(adult().find("chest")), part = static_cast<size_t>(adult().find(struck));
        CHECK(scene.ground().push(scene.drawn()[chest] - Vec3(0, 0, 1), Vec3(0, 0, 1.5), 0.2, 400));
        scene.step(110);
        CHECK(scene.who().down.has_value());
        // As hard as anything can: no limit to how fast it leaves
        const Vec3 at = scene.drawn()[part];
        CHECK(scene.ground().push(at + Vec3(0, 1, 0), Vec3(0, -1.5, 0), 0.05, 350));
        Real lowest = 1;
        for (int i = 0; i < 14 * 60; ++i) {
            scene.step(1);
            for (const Vec3& p : scene.drawn()) lowest = std::min(lowest, p.y);
        }
        CHECK(lowest > -0.05);
        CHECK(!scene.who().down);
        CHECK(scene.drawn().front().y > 0.8);
    }
}

TEST_CASE(a_push_sends_nothing_off_faster_than_the_hand_goes) {
    Scene scene("stand", true);
    const Vec3 far(-5, 0.5, 5);
    const PhysicsBodyId ball = scene.ground().addBox(Vec3(0.1, 0.1, 0.1), far, Quat(), BodyMotion::Dynamic, 0, 0.5);
    CHECK(scene.ground().push(far - Vec3(1, 0, 0), Vec3(1.5, 0, 0), 0.1, 350, 12));
    CHECK_APPROX(scene.ground().getLinearVelocity(ball).x, 12, 0.01);
    CHECK(scene.ground().push(far - Vec3(1, 0, 0), Vec3(1.5, 0, 0), 0.1, 350, 12));
    CHECK_APPROX(scene.ground().getLinearVelocity(ball).x, 12, 0.01);   // (it goes as fast already)
    // An arm gives way: whoever it belongs to keeps their feet, under a blow that floors them at the chest
    scene.step(60);
    const size_t arm = static_cast<size_t>(adult().find("forearm.L"));
    const Vec3 at = scene.drawn()[arm], out = scene.who().at.orientation.rotate(Vec3(0, 0, 1));
    CHECK(scene.ground().push(at + out, out * -1.1, 0.05, 350, 12));
    std::vector<Vec3> was = scene.drawn();
    Real fastest = 0;
    for (int i = 0; i < 120; ++i) {
        scene.step(1);
        const std::vector<Vec3> is = scene.drawn();
        for (size_t p = 0; p < is.size(); ++p) fastest = std::max(fastest, (is[p] - was[p]).length() / kStep);
        CHECK(!scene.who().down);
        was = is;
    }
    CHECK(fastest > 1);
    CHECK(fastest < 20);
}

// Glenn, 2026-12-31: "if I bump into her by walking into her should she not stumble?"
TEST_CASE(a_person_who_is_walked_into_steps_out_of_the_way) {
    for (const Real speed : {1.0, 6.0}) {
        Scene scene("stand", true);
        scene.step(60);
        const Vec3 stood = scene.drawn().front(), way(0, 0, 1);
        CharacterController walker;
        walker.characterId = scene.ground().addCharacter(walker.halfHeight, walker.radius, Vec3(stood.x + 0.2, 0.92, stood.z - 1.2), walker.stepHeight, 50);
        scene.world.add<CharacterController>(scene.world.create(), walker);
        for (int i = 0; i < 180; ++i) {
            const Vec3 at = scene.ground().characterPosition(walker.characterId);
            scene.ground().moveCharacter(walker.characterId, at.z < stood.z - 0.3 ? way * speed : Vec3(0, 0, 0), kStep);
            scene.step(1);
            CHECK(!scene.who().down);
        }
        // Whoever comes stops where they stood, so they are somewhere else, and stand there
        CHECK(scene.who().footwork.moved());
        CHECK(dot(scene.drawn().front() - stood, way) > 0.15);
        CHECK_APPROX(scene.drawn().front().y, stood.y, 0.02);
    }
}

// ADR-0833: nothing but their feet holds anybody up, so how these are decides what a push does. The sideways force on somebody who
// is pushed is no more than what presses at the edge of their feet
TEST_CASE(what_a_push_does_depends_on_how_the_feet_are) {
    Scene scene("stand", true);
    scene.step(60);
    const size_t chest = static_cast<size_t>(adult().find("chest"));
    CHECK(scene.who().poise.has_value());
    if (!scene.who().poise) return;
    // The way they have the most room, and the way they have the least
    const PosedCharacter::Poise stands = *scene.who().poise;
    const auto room = [&](const Vec3& way) {
        Real out = 0;
        while (anim::insideBy(stands.is.footprint, stands.leans + Vec2(way.x, way.z) * out) > 0) out += 0.002;
        return out;
    };
    const auto wayOf = [](int side) { return Quat::fromAxisAngle(Vec3(0, 1, 0), side * PI / 8).rotate(Vec3(0, 0, 1)); };
    int wide = 0, narrow = 0;
    for (int side = 0; side < 16; ++side) {
        if (room(wayOf(side)) > room(wayOf(wide))) wide = side;
        if (room(wayOf(side)) < room(wayOf(narrow))) narrow = side;
    }
    CHECK(room(wayOf(wide)) > 1.4 * room(wayOf(narrow)));
    // Between the two there is a push that one of them takes standing, and the other only with a step
    int between = 0;
    for (const Real hard : {12.0, 16.0, 20.0, 24.0, 28.0}) {
        bool stepped[2];
        for (int k = 0; k < 2; ++k) {
            Scene pushed("stand", true);
            pushed.step(60);
            const Vec3 way = wayOf(k == 0 ? wide : narrow);
            CHECK(pushed.ground().push(pushed.drawn()[chest] - way, way * 1.5, 0.2, hard, 5));
            pushed.step(90);
            CHECK(!pushed.who().down);
            stepped[k] = pushed.who().footwork.moved();
        }
        CHECK(!stepped[0] || stepped[1]);
        between += !stepped[0] && stepped[1];
    }
    CHECK(between > 0);
}

// Glenn, 2026-12-31: "If I shoot her hand the force might cause her to twist to the side"
TEST_CASE(a_blow_out_at_an_arm_turns_the_whole_body_the_way_it_went) {
    Real turned[2];
    for (int k = 0; k < 2; ++k) {
        // (its arms swing as it walks: the hand is out ahead of it)
        Scene recorded("walk"), struck("walk", true);
        recorded.step(60);
        struck.step(60);
        const size_t hand = static_cast<size_t>(adult().find("hand.L"));
        const Vec3 at = struck.drawn()[hand], hips = struck.drawn().front(), out = normalize(Vec3(at.x - hips.x, 0, at.z - hips.z));
        const Vec3 way = Vec3(out.z, 0, -out.x) * (k == 0 ? 1 : -1);   // (across: turned a quarter to the left of `out`, seen from above)
        CHECK(struck.ground().push(at - way * 0.2, way * 0.26, 0.06, 30, 20));
        const auto facing = [](Scene& scene) {
            const std::vector<Vec3> is = scene.drawn();
            const Vec3 across = is[static_cast<size_t>(adult().find("upper_arm.L"))] - is[static_cast<size_t>(adult().find("upper_arm.R"))];
            return std::atan2(across.x, across.z);
        };
        turned[k] = 0;
        for (int i = 0; i < 40; ++i) {
            recorded.step(1);
            struck.step(1);
            const Real is = wrapRadians(facing(struck) - facing(recorded));
            if (std::abs(is) > std::abs(turned[k])) turned[k] = is;
        }
    }
    CHECK(turned[0] > 3 * DEG_TO_RAD);
    CHECK(turned[1] < -3 * DEG_TO_RAD);
}

// ADR-0833: a kick may floor somebody or not, and nobody who is let alone puts a foot out, whatever they do
TEST_CASE(somebody_kicked_keeps_their_feet_now_and_then_and_nobody_steps_for_nothing) {
    int fell = 0, stood = 0;
    for (int side = 0; side < 8; ++side) {
        Scene kicked("stand", true);
        kicked.step(60);
        const Vec3 way = Quat::fromAxisAngle(Vec3(0, 1, 0), side * PI / 4).rotate(Vec3(0, 0, 1));
        CHECK(kicked.ground().push(kicked.drawn()[static_cast<size_t>(adult().find("chest"))] - way, way * 1.5, 0.2, 90, 12));   // (gun.lua's kick)
        bool down = false;
        for (int i = 0; i < 120; ++i) {
            kicked.step(1);
            down = down || kicked.who().down.has_value();
            // Stepping to stay up, their feet land no further apart than their legs open (ADR-0834): one does not go twice in a row
            const anim::LimbRig& limbs = *kicked.who().limbs;
            const std::vector<Mat4>& bones = poseAt(kicked.who(), kicked.steps * kStep);
            std::vector<Vec3> feet;
            for (const anim::Limb& limb : limbs.limbs)
                if (limb.leg) feet.push_back(anim::placeOf(bones, limb.end));
            const Vec3 apart = feet[0] - feet[1];
            constexpr Real kLate = 0.1;   // (leg lengths: the body is where its steps are, give or take)
            if (!down) CHECK(std::hypot(apart.x, apart.z) < (2 * std::sin(adult().muscles.step.opens / 2 * DEG_TO_RAD) + kLate) * limbs.leg);
        }
        ++(down ? fell : stood);
    }
    CHECK(fell > 0);
    CHECK(stood > 0);
    for (const char* clip : {"stand", "walk", "run"}) {
        for (int begins = 0; begins < 6; ++begins) {
            Scene alone(clip);
            alone.step(20 + 9 * begins);
            alone.who().muscled = true;
            alone.step(5 * 60);
            CHECK(!alone.who().footwork.moved());
            CHECK(!alone.who().down);
        }
    }
}

// Glenn, 2026-12-31: "she fell over but then flopped around further and further until she was flung off the stage"
TEST_CASE(a_limp_person_who_is_hit_comes_to_rest) {
    Scene scene("stand", true);
    scene.step(60);
    const size_t chest = static_cast<size_t>(adult().find("chest"));
    const Vec3 at = scene.drawn()[chest], out = scene.who().at.orientation.rotate(Vec3(0, 0, 1));
    const PhysicsBodyId block = scene.ground().addBox(Vec3(0.25, 0.25, 0.25), at + out, Quat(), BodyMotion::Dynamic, 0.7, 0.3);
    scene.ground().setLinearVelocity(block, out * -10);
    scene.step(20);
    scene.who().limp = true;
    scene.step(40);
    // From here on nothing gives it speed but its own weight
    Vec3 was = scene.drawn().front();
    Real fastest = 0;
    for (int i = 0; i < 7 * 60; ++i) {
        scene.step(1);
        const Vec3 is = scene.drawn().front(), went = is - was;
        fastest = i < 6 * 60 ? 0 : std::max(fastest, went.length() / kStep);
        CHECK(Vec3(went.x, 0, went.z).length() / kStep < 10);
        was = is;
    }
    CHECK(fastest < 0.1);
    CHECK(was.y < 0.5);
}

TEST_CASE(a_person_whose_muscles_stop_falls_from_where_they_were) {
    Scene scene("walk");
    scene.who().muscled = true;
    scene.step(60);
    const std::vector<Vec3> earlier = scene.drawn();
    scene.step(1);
    std::vector<Vec3> last = scene.drawn();
    scene.who().limp = true;
    scene.step(1);
    std::vector<Vec3> now = scene.drawn();
    for (size_t p = 0; p < now.size(); ++p) CHECK((now[p] - last[p] - (last[p] - earlier[p])).length() < 0.02);
    scene.step(5 * 60);
    now = scene.drawn();
    CHECK(now[static_cast<size_t>(adult().find("head"))].y < 0.7);
    CHECK(now[0].y < 0.5);
    // One body, not two: straight down through its hips there is nothing under it but the floor
    PhysicsWorld::RayHit hit;
    CHECK(scene.ground().castRayHit(now[0] + Vec3(0, 1, 0), Vec3(0, -2, 0), hit, scene.who().fallen->bodies));
    CHECK(!hit.dynamic);
}

// ADR-0832: the footprint and the dot, by hand
TEST_CASE(weight_heads_for_where_its_speed_carries_it) {
    const std::vector<Vec3> square = {Vec3(-0.1, 2, -0.1), Vec3(0.1, 2, -0.1), Vec3(0.1, 2, 0.1), Vec3(-0.1, 2, 0.1), Vec3(0, 2, 0)};
    const anim::Balance rests = anim::balanceOf(square, 0, Vec3(0.02, 3, 0), Vec3(0, 0, 0), 9.81);
    CHECK(rests.stands());
    CHECK(rests.footprint.size() == 4);
    CHECK_APPROX(rests.floor, 2.0, 1e-9);
    CHECK_APPROX(rests.heads.x, 0.02, 1e-9);
    CHECK_APPROX(anim::insideBy(rests.footprint, rests.heads), 0.08, 1e-9);
    // 1 m up, at 0.88 m/s (what the gun's cube does to her): 28 cm on, and that is 20 cm past the edge
    const anim::Balance goes = anim::balanceOf(square, 0, Vec3(0.02, 3, 0), Vec3(0.88, 5, 0), 9.81);
    CHECK_APPROX(goes.heads.x, 0.02 + 0.88 * std::sqrt(1 / 9.81), 1e-9);
    CHECK_APPROX(goes.heads.y, 0.0, 1e-9);
    CHECK_APPROX(anim::insideBy(goes.footprint, goes.heads), 0.1 - goes.heads.x, 1e-9);
    // Lower down, the same speed carries it less far
    CHECK(anim::balanceOf(square, 0, Vec3(0.02, 2.6, 0), Vec3(0.88, 0, 0), 9.81).heads.x < goes.heads.x - 0.05);
    // Brought back to halfway out, or left where it is if it is nearer than that
    CHECK_APPROX(anim::keptWithin(goes.footprint, goes.heads, 0.5).x, 0.05, 1e-9);
    CHECK_APPROX(anim::keptWithin(goes.footprint, rests.heads, 0.5).x, 0.02, 1e-9);
    // On a toe there is nothing to be inside of, and in the air nothing at all
    const anim::Balance toe = anim::balanceOf({Vec3(0, 0, 0)}, 0, Vec3(0.03, 1, 0), Vec3(0, 0, 0), 9.81);
    CHECK(toe.stands());
    CHECK_APPROX(anim::insideBy(toe.footprint, toe.heads), -0.03, 1e-9);
    const anim::Balance air = anim::balanceOf({}, 0.5, Vec3(0, 1.5, 0), Vec3(0, 0, 0), 9.81);
    CHECK(!air.stands());
    CHECK_APPROX(air.floor, 0.5, 1e-9);
}

TEST_CASE(a_person_who_stands_is_balanced_and_a_shove_takes_that_from_them) {
    for (int side = 0; side < 4; ++side) {
        Scene scene("stand", true);
        scene.step(60);
        scene.characters.feelBalance(scene.world, scene.steps * kStep, kStep);
        CHECK(scene.who().poise.has_value());
        if (!scene.who().poise) return;
        const PosedCharacter::Poise stands = *scene.who().poise;
        // Two feet, 26 cm across and 20 cm long
        CHECK(area(stands.is.footprint) > 0.03 && area(stands.is.footprint) < 0.08);
        CHECK(stands.inside > 0.03);
        CHECK((stands.dot - stands.leans).length() < 0.005);
        CHECK(stands.is.weight.y > 0.8 && stands.is.weight.y < 1.1);
        // The middle of its weight is the middle of what the physics weighs: it is nearly over its own hips
        const Vec3 hips = scene.drawn()[0];
        CHECK(Vec3(stands.is.weight.x - hips.x, 0, stands.is.weight.z - hips.z).length() < 0.05);

        const size_t chest = static_cast<size_t>(adult().find("chest"));
        const Vec3 way = Quat::fromAxisAngle(Vec3(0, 1, 0), side * PI / 2).rotate(Vec3(0, 0, 1));
        CHECK(scene.ground().push(scene.drawn()[chest] - way, way * 1.5, 0.2, 60, 5));   // (gun.lua's shove)
        Real least = 1, along = 0;
        for (int i = 0; i < 10 && scene.who().poise; ++i) {
            scene.step(1);
            scene.characters.feelBalance(scene.world, scene.steps * kStep, kStep);
            if (!scene.who().poise || scene.who().footwork.moved()) break;   // (a foot goes out: from then on, that is what it stands by)
            const Vec2 off = scene.who().poise->dot - scene.who().poise->leans;
            if (scene.who().poise->inside < least) along = (off.x * way.x + off.y * way.z) / off.length();
            least = std::min(least, scene.who().poise->inside);
        }
        CHECK(least < 0);
        CHECK(along > 0.9);
    }
}

TEST_CASE(nobody_who_is_down_or_limp_has_a_balance_and_feeling_it_moves_nobody) {
    Scene plain("walk", true), felt("walk", true);
    for (int i = 0; i < 90; ++i) {
        plain.step(1);
        felt.step(1);
        felt.characters.feelBalance(felt.world, felt.steps * kStep, kStep);
    }
    const std::vector<Vec3> a = plain.drawn(), b = felt.drawn();
    for (size_t p = 0; p < a.size(); ++p) CHECK((a[p] - b[p]).length() == 0);
    CHECK(felt.who().poise.has_value());
    felt.who().limp = true;
    felt.step(1);
    felt.characters.feelBalance(felt.world, felt.steps * kStep, kStep);
    CHECK(!felt.who().poise.has_value());
}

// ADR-0835
TEST_CASE(nobody_slides_down_a_slope_or_steps_on_it_for_nothing) {
    for (const Real slope : {5.0, 20.0}) {
        for (const Real faces : {0.0, PI / 2, PI}) {
            Scene scene("look_about", true, 1, {slope}, faces);
            scene.step(30);
            const Vec3 began = scene.drawn()[0];
            Real furthest = 0;
            for (int i = 0; i < 8 * 60; ++i) {
                scene.step(1);
                const Vec3 off = scene.drawn()[0] - began;
                furthest = std::max(furthest, Vec3(off.x, 0, off.z).length());
            }
            CHECK(!scene.who().down.has_value());
            CHECK(!scene.who().footwork.moved());
            CHECK(furthest < 0.05);   // (on the flat it sways 3 cm)
        }
    }
}

TEST_CASE(a_foot_half_over_the_edge_of_a_step_is_held_up_as_far_as_the_edge) {
    Scene scene("stand", true, 1, {0, 0.18, 0.28, 0.03}, 0);
    scene.step(60);
    CHECK(scene.who().poise.has_value());
    if (!scene.who().poise) return;
    // Its heels are on the step and its toes over the next one: 26 cm across, and as deep as from the heels to the edge
    const Poly2& on = scene.who().poise->is.footprint;
    Real ends = -1e9;
    for (const Vec2& p : on) ends = std::max(ends, p.y);
    CHECK(area(on) > 0.008);
    CHECK_APPROX(ends, scene.who().at.position.z + 0.03, 0.02);
    scene.step(4 * 60);
    CHECK(!scene.who().down.has_value());
}

TEST_CASE(getting_up_puts_the_feet_on_the_ground_there_is) {
    const Under slope{20}, stairs{0, 0.18};
    for (const Under& under : {slope, stairs}) {
        for (const Real way : {0.0, PI}) {
            Scene scene("stand", true, 1, under, 0);
            scene.step(60);
            const Vec3 goes(std::sin(way), 0, std::cos(way)), chest = scene.drawn()[static_cast<size_t>(adult().find("chest"))];
            CHECK(scene.ground().push(chest - goes, goes * 1.5, 0.2, 260, 5));
            Real off = 0, times = 0;
            bool fell = false, gotUp = false;
            for (int i = 0; i < 10 * 60; ++i) {
                scene.step(1);
                PosedCharacter& who = scene.who();
                fell = fell || who.down;
                gotUp = gotUp || (fell && !who.down);
                if (!who.down || who.down->rises < 0) continue;
                // Where its muscles take each foot: the lowest of it, over the ground there
                const std::vector<BonePlace> sought = soughtAt(who, scene.steps * kStep);
                for (const anim::Limb& limb : who.limbs->limbs) {
                    if (!limb.leg) continue;
                    for (size_t p = 0; p < sought.size(); ++p) {
                        if (who.solid->pieces[p].joint != limb.end) continue;
                        Vec3 lowest(0, 1e9, 0), at, out;
                        for (const Vec3& s : who.solid->pieces[p].skin) {
                            const Vec3 point = sought[p].at + sought[p].turned.rotate(s * who.size);
                            if (point.y < lowest.y) lowest = point;
                        }
                        if (!who.ground(lowest + Vec3(0, 0.8, 0), Vec3(0, -3, 0), at, out)) continue;
                        off += std::abs(lowest.y - at.y);
                        times += 1;
                    }
                }
            }
            CHECK(fell);
            CHECK(gotUp);
            // (on stairs one in six falls again at once: the get-up is a floor's, and its legs catch on the step above. ADR-0835)
            if (under.rise <= 0) CHECK(!scene.who().down.has_value());
            CHECK(times > 0);
            CHECK(off / times < 0.08);   // (with a level floor in mind: 5 to 34 cm)
        }
    }
}

TEST_CASE(ground_taken_as_one_slope_goes_as_it_does_and_lies_on_the_edges_of_steps) {
    std::vector<anim::Footing> slope, steps;
    for (int x = -2; x <= 2; ++x)
        for (int z = -6; z <= 6; ++z) {
            const Vec3 at(x * 0.2, 0, z * 0.07);
            slope.push_back({true, Vec3(at.x, 0.3 * at.x - 0.5 * at.z + 2, at.z), Vec3(0, 1, 0)});
            steps.push_back({true, Vec3(at.x, -0.18 * std::floor(at.z / 0.28), at.z), Vec3(0, 1, 0)});
        }
    slope.push_back({false, Vec3(9, 9, 9), Vec3(0, 1, 0)});   // (where there was none)
    const anim::Footing one = anim::slopeOf(slope, Vec3(0, 0, 0), 0.5), stair = anim::slopeOf(steps, Vec3(0, 0, 0), 0.5);
    CHECK_APPROX(one.under(Vec3(0.4, 0, -0.3)), 0.3 * 0.4 + 0.5 * 0.3 + 2, 1e-9);
    for (const anim::Footing& f : steps) CHECK(f.at.z < -0.4 || f.at.z > 0.4 || stair.under(f.at) > f.at.y - 1e-9);
    CHECK_APPROX(stair.under(Vec3(0, 0, 0)) - stair.under(Vec3(0, 0, 0.28)), 0.18, 0.03);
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
