// THE PLAYER'S KIT PERSON OVER THE BLOCK POSE (anim/kit_body.h, ADR-0765): stood, the kit's own standing figure with its
// soles on the ground; holding, the palms on the holds though its arms are shorter; every pose keeps the bones' lengths.
#include "test_framework.h"

#include "../src/engine/anim/kit_body.h"
#include "../src/engine/anim/kit_play.h"
#include "../src/engine/player/driver_seat.h"

#include <algorithm>
#include <cmath>

using namespace engine;
namespace anim = engine::anim;

namespace {

const anim::KitBody& person() {
    static anim::KitBody body;
    static const bool made = body.make(anim::peopleKit(), anim::peopleKit().player);
    (void)made;
    return body;
}

void span(const RenderMesh& m, Vec3& lo, Vec3& hi) {
    lo = Vec3(1e9, 1e9, 1e9);
    hi = lo * -1.0;
    for (const Vertex& v : m.vertices) {
        lo = Vec3(std::min(lo.x, v.position.x), std::min(lo.y, v.position.y), std::min(lo.z, v.position.z));
        hi = Vec3(std::max(hi.x, v.position.x), std::max(hi.y, v.position.y), std::max(hi.z, v.position.z));
    }
}

}  // namespace

TEST_CASE(kit_body_the_player_is_named_in_the_manifest) {
    const anim::KitPerson& who = anim::peopleKit().player;
    const anim::CharacterKit& kit = anim::peopleKit();
    CHECK(kit.bodies.count(who.body) == 1);
    CHECK(kit.tops.count(who.top) == 1);
    CHECK(kit.bottoms.count(who.bottom) == 1);
    CHECK(kit.shoes.count(who.shoe) == 1);
    CHECK(std::find(kit.hairs.begin(), kit.hairs.end(), who.hair) != kit.hairs.end());
    for (const char* slot : {"skin", "top", "bottom", "shoes", "sole", "hair"}) CHECK(who.colour.count(slot) == 1);
    CHECK(person().valid());
}

TEST_CASE(kit_body_stands_on_the_ground_facing_ahead) {
    for (const Real scale : {1.0, 1.22}) {
        BodyPose stand;
        stand.position = Vec3(5, 0.9 * scale, -3);
        stand.scale = scale;
        const anim::KitBody::Posed p = person().pose(poseBlocks(stand), scale, {});
        Vec3 lo, hi;
        span(person().mesh(p, anim::KitBody::Whole, Vec3(0, 0, 0)), lo, hi);
        CHECK(std::abs(lo.y) < 0.01 * scale);                 // the soles on the ground
        CHECK(std::abs(hi.y - 1.8 * scale) < 0.06 * scale);   // as tall as the capsule
        CHECK(hi.z + 3 > -(lo.z + 3));                        // the toes ahead (+z), not behind
        CHECK(hi.x - lo.x < 0.9 * scale);                     // the arms down, a little out
        const anim::KitBody::Posed& same = p;
        CHECK(person().grip(same, 0).x > 5 && person().grip(same, 1).x < 5);   // its left hand on its left
    }
}

TEST_CASE(kit_body_held_hands_land_on_the_holds) {
    // a climb's holds overhead, a scooter's bar in front, a bar straight above at the blocks' full stretch
    const Vec3 holds[3][2] = {{Vec3(0.25, 1.75, 0.35), Vec3(-0.25, 1.95, 0.35)},
                              {Vec3(0.25, 1.05, 0.40), Vec3(-0.25, 1.05, 0.40)},
                              {Vec3(0.29, 2.00, 0.02), Vec3(-0.29, 2.00, 0.02)}};
    for (const Vec3 (&h)[2] : holds) {
        BodyPose pose;
        pose.position = Vec3(0, 0.9, 0);
        reachTo(pose, BlockBody::ArmL, h[0]);
        reachTo(pose, BlockBody::ArmR, h[1]);
        anim::KitBody::Held held;
        held.hand[0] = held.hand[1] = true;
        const anim::KitBody::Posed p = person().pose(poseBlocks(pose), 1, held);
        for (int k = 0; k < 2; ++k) CHECK((person().grip(p, k) - h[k]).length() < 0.05);
    }
}

TEST_CASE(kit_body_drives_with_hands_on_the_wheel_and_feet_on_the_pedals) {
    const SeatGeometry seat;   // (the engine's own car seat)
    for (const Real steer : {-0.6, 0.0, 0.6}) {
        const std::array<PartTransform, BlockBody::kParts> blocks = poseBlocks(seatedPose(seat, SeatSway{}, steer, 0, 1));
        anim::KitBody::Held held;
        held.hand[0] = held.hand[1] = held.feet = held.hip = true;
        const anim::KitBody::Posed p = person().pose(blocks, 1, held);
        for (int k = 0; k < 2; ++k) {
            CHECK((person().grip(p, k) - seatGrip(seat, k, steer)).length() < 0.05);
            CHECK((person().sole(p, k) - seatFoot(seat, k, 0)).length() < 0.12);   // (the foot lies flatter than the shin)
        }
    }
}

TEST_CASE(kit_body_the_first_person_arm_reaches_its_hand) {
    const Vec3 shoulder(0.2, 1.4, 0);
    for (const Vec3& at : {Vec3(0.2, 1.3, 0.4), Vec3(0.05, 1.5, 0.3), Vec3(0.3, 2.1, 0.5)}) {
        const anim::KitBody::Posed p = person().armOnly(0, shoulder, Quat::identity(), at, Vec3(-1, 0, 0), 1);
        CHECK((person().grip(p, 0) - at).length() < 0.01);
        const RenderMesh m = person().mesh(p, anim::KitBody::LeftArm, shoulder);
        CHECK(!m.indices.empty());
        for (const Vertex& v : m.vertices) CHECK(v.position.length() < 1.2);   // only the arm
    }
}

TEST_CASE(kit_body_keeps_its_shape_in_every_pose) {
    // no pose tears the skin: each edge stays within a few times its bind length, and nothing is lost to a NaN
    BodyPose stand;
    const RenderMesh rest = person().mesh(person().pose(poseBlocks(stand), 1, {}), anim::KitBody::Whole, Vec3(0, 0, 0));
    for (int i = 0; i < 60; ++i) {
        BodyPose pose;
        const Real a = i * 0.7, b = i * 1.3;
        pose.orientation = Quat::fromAxisAngle(normalize(Vec3(std::sin(a), 1, std::cos(b))), a);
        pose.armL = normalize(Vec3(0.8 + 0.5 * std::sin(a), std::cos(b), std::sin(b)));
        pose.armR = normalize(Vec3(-0.8 - 0.5 * std::cos(a), std::sin(b), std::cos(a)));
        pose.legL = normalize(Vec3(0.1, -1, std::sin(a)));
        pose.legR = normalize(Vec3(-0.1, -1, std::cos(b)));
        pose.elbowL = pose.kneeR = 1.2 * (0.5 + 0.5 * std::sin(b));
        pose.elbowR = pose.kneeL = 1.2 * (0.5 + 0.5 * std::cos(a));
        const RenderMesh m = person().mesh(person().pose(poseBlocks(pose), 1, {}), anim::KitBody::Whole, Vec3(0, 0, 0));
        CHECK(m.vertices.size() == rest.vertices.size());
        Real worst = 0;
        for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3)
            for (std::size_t c = 0; c < 3; ++c) {
                const std::size_t p = m.indices[t + c], q = m.indices[t + (c + 1) % 3];
                const Real was = (rest.vertices[p].position - rest.vertices[q].position).length();
                const Real is = (m.vertices[p].position - m.vertices[q].position).length();
                CHECK(std::isfinite(is));
                worst = std::max(worst, is - was);
            }
        CHECK(worst < 0.25);
    }
}

// ON ITS FEET (ADR-0766): the crowd's clips played on the player's skeleton.
TEST_CASE(kit_body_plays_the_crowds_clips) {
    for (const char* clip : {"stand", "walk", "run", "look_about"}) {
        anim::KitAnim a;
        const Real d = anim::kitClipDuration(anim::kKitAdult, clip);
        CHECK(d > 0);
        for (Real u : {0.0, 0.3, 0.6}) {
            anim::kitAnimTo(a, anim::KitClipTime{clip, u * d}, d, 1.0);
            const anim::KitBody::Posed p =
                person().played(anim::kitAnimPose(anim::kKitAdult, a), Vec3(4, 2, 7), Quat::identity(), 1.0);
            Vec3 lo, hi;
            span(person().mesh(p, anim::KitBody::Whole, Vec3(0, 0, 0)), lo, hi);
            CHECK(lo.y > 1.97 && lo.y < 2.12);   // a sole on (or, running, just off) the ground
            CHECK(hi.y > 3.6 && hi.y < 3.95);
            CHECK(std::abs(person().hip(p).x - 4) < 0.1 && std::abs(person().hip(p).z - 7) < 0.15);
        }
    }
}

TEST_CASE(kit_body_crouches_on_its_own_feet) {
    anim::KitAnim a;
    anim::kitAnimTo(a, anim::KitClipTime{"stand", 0}, 0, 1.0);
    const anim::KitBody::Posed stood = person().played(anim::kitAnimPose(anim::kKitAdult, a), Vec3(0, 0, 0), Quat::identity(), 1.0);
    anim::KitBody::Posed low = stood;
    person().crouch(low, 0.34, 0.5);
    for (int k = 0; k < 2; ++k) CHECK((person().sole(low, k) - person().sole(stood, k)).length() < 0.01);
    CHECK(person().hip(low).y < person().hip(stood).y - 0.3);
    Vec3 lo, hi;
    span(person().mesh(low, anim::KitBody::Whole, Vec3(0, 0, 0)), lo, hi);
    CHECK(lo.y > -0.02);
    CHECK(hi.y < 1.5);
}

TEST_CASE(kit_body_blends_between_a_clip_and_a_hold) {
    // from a walk to hanging off a bar: half way the bones are still their own lengths, and the ends are the two poses
    anim::KitAnim a;
    anim::kitAnimTo(a, anim::KitClipTime{"walk", 0.2}, 0, 1.0);
    const anim::KitBody::Posed walk = person().played(anim::kitAnimPose(anim::kKitAdult, a), Vec3(0, 0, 0), Quat::identity(), 1.0);
    anim::KitBody::Posed held = walk;
    const Vec3 point = person().hip(walk) + Vec3(-0.3, 0.7, 0.35);
    person().reach(held, 1, point);
    CHECK((person().grip(held, 1) - point).length() < 0.01);
    BodyPose lying;
    lying.position = Vec3(1, 0.3, 0);
    lying.orientation = Quat::fromAxisAngle(Vec3(1, 0, 0), 1.4);
    const anim::KitBody::Posed limp = person().pose(poseBlocks(lying), 1.0, {});
    const Real arm = (person().wrist(walk, 0) - person().grip(walk, 0)).length();
    for (Real k : {0.0, 0.25, 0.5, 0.75, 1.0}) {
        const anim::KitBody::Posed p = person().blend(walk, limp, k);
        CHECK(std::abs((person().wrist(p, 0) - person().grip(p, 0)).length() - arm) < 1e-6);
        Vec3 lo, hi;
        span(person().mesh(p, anim::KitBody::Whole, Vec3(0, 0, 0)), lo, hi);
        CHECK((hi - lo).length() < 2.4);
    }
    CHECK((person().grip(person().blend(walk, limp, 1.0), 1) - person().grip(limp, 1)).length() < 1e-9);
}

// OFF THE GROUND AND FLAT OUT (ADR-0767)
TEST_CASE(kit_body_jumps_leaps_and_sprints) {
    for (int body : {anim::kKitAdult, anim::kKitChild, anim::kKitElder}) {
        for (const char* clip : {"sprint", "jump", "leap", "fall"}) CHECK(anim::kitClipDuration(body, clip) > 0.3);
        CHECK(anim::kitSprintStrideLength(body) > 1.2 * anim::kitRunStrideLength(body));
    }
    // by its speed up: the take-off, the top, the ground
    CHECK_APPROX(anim::kitJumpShare(4.3), 0.0, 1e-9);
    CHECK_APPROX(anim::kitJumpShare(0.0), 0.5, 1e-9);
    CHECK_APPROX(anim::kitJumpShare(-9.0), 1.0, 1e-9);
    // at the top of a jump the feet are up under the body; at both ends the legs are long
    Real under[3] = {0, 0, 0};
    for (int i = 0; i < 3; ++i) {
        anim::KitAnim a;
        const Real d = anim::kitClipDuration(anim::kKitAdult, "jump");
        anim::kitAnimTo(a, anim::KitClipTime{"jump", 0.4995 * i * d}, d, 1.0);
        const anim::KitBody::Posed p = person().played(anim::kitAnimPose(anim::kKitAdult, a), Vec3(0, 0, 0), Quat::identity(), 1.0);
        under[i] = person().hip(p).y - person().sole(p, 0).y;
        CHECK(person().grip(p, 0).x > person().grip(p, 1).x);   // the arms never cross
    }
    CHECK(under[1] < under[0] - 0.08);
    CHECK(under[1] < under[2] - 0.08);
}
