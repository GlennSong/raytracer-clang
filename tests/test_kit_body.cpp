// THE PLAYER'S KIT PERSON OVER THE BLOCK POSE (anim/kit_body.h, ADR-0765): stood, the kit's own standing figure with its
// soles on the ground; holding, the palms on the holds though its arms are shorter; every pose keeps the bones' lengths.
#include "test_framework.h"

#include "../src/engine/anim/kit_body.h"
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
