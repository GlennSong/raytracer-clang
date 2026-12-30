// A character that moves (ADR-0821): a clip from a file of its own, held at its end; its points as the GPU is given the sum
// for them against the engine's own skinning; the bounds of a pose; one joint's place without the rest of the pose.
#include "test_framework.h"
#include "../src/engine/anim/character_kit.h"
#include "../src/engine/anim/skinned_mesh.h"
#include "../src/engine/debug_draw.h"
#include "../src/engine/posed_character.h"
#include "../src/renderer/posed_mesh.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

using namespace engine;
namespace anim = engine::anim;

namespace {

const anim::CharacterKit& people() {
    static const anim::CharacterKit kit = anim::loadCharacterKit("lowpoly");
    return kit;
}

anim::Playing playing(const anim::Clip& clip) {
    anim::Playing p;
    p.clip = std::make_shared<const anim::Clip>(clip);
    return p;
}

PosedCharacter walker(const char* clip, Real size) {
    PosedCharacter who;
    const anim::CharacterKit::Body& body = people().bodies.at("adult");
    who.skeleton = std::make_shared<const anim::Skeleton>(body.model.skeleton);
    who.plays = {playing(*people().clip("adult", clip))};
    who.size = size;
    return who;
}

// Hips and a lock of hair that hangs from them, both moved to the side by 2 in the clip's one second
struct Swaying {
    int hips = 0, lock = 0;
    anim::Clip sway;
    PosedCharacter who;

    Swaying() {
        anim::Skeleton bones;
        Transform up;
        up.position = Vec3(0, 1, 0);
        hips = bones.addJoint("mixamorig:Hips", -1, up);
        lock = bones.addJoint("mixamorig:Hair_1", hips, up);
        bones.finalize();
        sway = toSide(2);
        who.skeleton = std::make_shared<const anim::Skeleton>(bones);
        who.plays = {playing(sway)};
        const anim::RigTable& table = anim::humanoidRig();
        who.sets = std::make_shared<const anim::BoneSets>(
            anim::sortBones(table, anim::mapRoles(table, bones, "mixamo"), bones, "mixamo", {{"hair", {"Hair"}}}));
        who.hips = hips;
    }
    anim::Clip toSide(Real far) const {
        anim::Clip out;
        out.duration = 1;
        for (const int joint : {hips, lock}) {
            anim::ClipChannel c;
            c.joint = joint;
            c.tT = {0, 1};
            c.T = {Vec3(0, 1, 0), Vec3(far, 1, 0)};
            out.channels.push_back(c);
        }
        return out;
    }
    // how far to the side a bone has been carried from its rest (a row of the skinning matrix ends in its move)
    Real carried(int joint, Real now) { return poseRows(who, now)[static_cast<size_t>(joint) * 12 + 3]; }
};

}  // namespace

TEST_CASE(a_posed_mesh_is_where_the_engine_skins_it_and_inside_its_bounds) {
    CHECK(people().valid());
    if (!people().valid()) return;
    PosedCharacter who = walker("walk", 1.3);
    const anim::Clip& walk = *who.plays.front().clip;
    const Real step = walk.duration / 7;
    for (int moment = 0; moment < 7; ++moment) {
        const std::vector<float> rows = poseRows(who, moment * step);
        CHECK(rows.size() == static_cast<size_t>(who.skeleton->jointCount()) * 12);
        std::vector<Mat4> skin = anim::skinningMatrices(
            *who.skeleton, anim::worldJointMatrices(*who.skeleton, anim::sampleClip(*who.skeleton, walk, moment * step)));
        for (Mat4& m : skin) m = Mat4::scale(who.size, who.size, who.size) * m;
        Real farthest = 0, outside = 0;
        for (const anim::SkinnedMesh& mesh : people().bodies.at("adult").model.meshes) {
            std::vector<PosedInfluence> on;
            for (const VertexWeights& w : mesh.influences) on.push_back(packInfluence(w));
            const BoundingSphere bounds = posedBounds(jointReaches(mesh.bind.vertices, on), rows.data());
            const RenderMesh want = anim::skinMesh(mesh, skin);
            for (size_t i = 0; i < on.size(); ++i) {
                const Vec3 at = posedPoint(rows.data(), on[i], mesh.bind.vertices[i].position);
                farthest = std::max(farthest, (at - want.vertices[i].position).length());
                outside = std::max({outside, bounds.boxMin.x - at.x, bounds.boxMin.y - at.y, bounds.boxMin.z - at.z,
                                    at.x - bounds.boxMax.x, at.y - bounds.boxMax.y, at.z - bounds.boxMax.z,
                                    (at - bounds.center).length() - bounds.radius});
            }
        }
        CHECK_APPROX(farthest, 0.0, 0.0005);
        CHECK_APPROX(outside, 0.0, 1e-5);
    }
}

TEST_CASE(packed_influences_always_come_to_the_whole) {
    VertexWeights w;
    const PosedInfluence none = packInfluence(w);
    CHECK(none.joints[0] == 0 && none.weights[0] == 65535);
    for (int i = 1; i < 101; ++i) {   // (at 101 they are all nothing again)
        for (int k = 0; k < 4; ++k) {
            w.joints[k] = static_cast<uint16_t>(200 + k);
            w.weights[k] = static_cast<float>((i * (k + 3) * 37) % 101) / 101.0f;
        }
        const PosedInfluence p = packInfluence(w);
        CHECK(p.weights[0] + p.weights[1] + p.weights[2] + p.weights[3] == 65535);
        CHECK(p.joints[3] == 203);
    }
}

TEST_CASE(one_joints_place_is_the_whole_poses) {
    if (!people().valid()) return;
    const PosedCharacter who = walker("walk", 1);
    const int foot = who.skeleton->find("foot.L");
    CHECK(foot >= 0);
    for (int i = 0; i < 9; ++i) {
        const Real t = who.plays.front().clip->duration * i / 6;   // (into the second round too)
        const std::vector<Mat4> world = anim::worldJointMatrices(*who.skeleton, anim::sampleClip(*who.skeleton, *who.plays.front().clip, t));
        CHECK_APPROX((anim::playedPlace(*who.skeleton, who.plays, foot, t) - world[foot].transformPoint(Vec3(0, 0, 0))).length(), 0.0, 1e-9);
    }
}

TEST_CASE(a_clip_may_come_from_a_file_of_its_own_and_hold_its_end) {
    if (!people().valid()) return;
    const std::string dir = "test_added_clip_kit";
    std::filesystem::create_directories(dir);
    for (const char* file : {"/one.glb", "/moves.glb"})
        std::filesystem::copy_file(people().dir + "/adult.glb", dir + file, std::filesystem::copy_options::overwrite_existing);
    const std::string walk = people().clips.at("walk").animation;
    std::ofstream(dir + "/character.lua")
        << "character = { rig = 'ours', bodies = { adult = 'one.glb' }, as_made = true, clips = {\n"
        << "  walk = '" << walk << "', dance = { file = 'moves.glb', clip = '" << walk << "', hold = 2 },\n"
        << "  lost = { file = 'not_here.glb' } } }";
    const anim::CharacterKit kit = anim::loadCharacterKitFrom(dir);
    CHECK(kit.valid());
    if (!kit.valid()) return;
    const anim::Clip* own = kit.clip("adult", "walk");
    const anim::Clip* dance = kit.clip("adult", "dance");
    CHECK(own != nullptr && dance != nullptr);
    CHECK(kit.clip("adult", "lost") == nullptr);
    if (own != nullptr && dance != nullptr) {
        const anim::Skeleton& bones = kit.bodies.at("adult").model.skeleton;
        CHECK_APPROX(own->hold, 0.0, 1e-12);
        CHECK_APPROX(dance->duration, own->duration, 1e-9);
        const int foot = bones.find("foot.L");
        const Real half = own->duration / 2;
        const auto footOf = [&](const anim::Clip& c, Real t) { return anim::playedPlace(bones, {playing(c)}, foot, t); };
        CHECK_APPROX((footOf(*dance, half) - footOf(*own, half)).length(), 0.0, 1e-9);   // the same keys, matched by name
        // its last pose for two seconds, and then its first
        CHECK_APPROX(dance->loopTime(dance->duration + 1.9), dance->duration, 1e-9);
        CHECK(dance->rounds(dance->duration + 1.9) == 0);
        CHECK_APPROX(dance->loopTime(dance->duration + 2 + half), half, 1e-9);
        CHECK(dance->rounds(dance->duration + 2 + half) == 1);
        CHECK_APPROX(own->loopTime(own->duration + half), half, 1e-9);   // (one that ends as it began runs straight on)
    }
    std::filesystem::remove_all(dir);
}

// A set that sleeps (ADR-0822) stays as it was modelled, riding on what it hangs from; the others play on.
TEST_CASE(a_sleeping_set_keeps_its_rest_and_the_rest_plays_on) {
    Swaying s;
    PosedCharacter& who = s.who;
    const int hips = s.hips, lock = s.lock;
    const auto carried = [&](int joint) { return s.carried(joint, 0.5); };
    CHECK_APPROX(carried(hips), 1.0, 1e-5);
    CHECK_APPROX(carried(lock), 2.0, 1e-5);
    CHECK(!setAsleep(who, "skirt", true));
    CHECK(setAsleep(who, "hair", true));
    CHECK_APPROX(carried(hips), 1.0, 1e-5);
    CHECK_APPROX(carried(lock), 1.0, 1e-5);   // (with the hips, and no further)
    CHECK_APPROX(capsulePlace(who, 0.5).x, 1.0, 1e-9);
    DebugDraw lines;
    drawBones(who, lines);
    CHECK(lines.lineCount() == 1);
    CHECK_APPROX(lines.lines()[0].b.x, 1.0, 1e-9);
    CHECK(setAsleep(who, "body", true));
    CHECK_APPROX(capsulePlace(who, 0.5).x, 0.0, 1e-9);   // (the capsule goes where the hips are drawn)
    CHECK(setAsleep(who, "hair", false));
    CHECK_APPROX(carried(lock), 1.0, 1e-5);
}

// ADR-0823: a new movement comes in over the old one, both running on, and starts where the hips are
TEST_CASE(a_movement_fades_in_over_another_and_starts_where_they_stand) {
    Swaying s;
    std::map<std::string, Movement> can;
    can["further"] = {std::make_shared<const anim::Clip>(s.toSide(6)), 0.4};
    s.who.movements = std::make_shared<const std::map<std::string, Movement>>(can);
    CHECK_APPROX(s.carried(s.hips, 0.5), 1.0, 1e-5);
    CHECK(!playMovement(s.who, "nothing", {}, 0.5));
    CHECK(!playMovement(s.who, "further", {"skirt"}, 0.5));
    CHECK(s.who.plays.size() == 1);
    CHECK(playMovement(s.who, "further", {}, 0.5));
    CHECK_APPROX(s.carried(s.hips, 0.5), 1.0, 1e-5);           // (nothing has jumped)
    // half way: half of the old one, at 0.7 of its second, and half of the new, 0.2 in and moved to where the hips were
    CHECK_APPROX(s.carried(s.hips, 0.7), 0.5 * 1.4 + 0.5 * (1.0 + 1.2), 1e-5);
    CHECK_APPROX(capsulePlace(s.who, 0.7).x, 0.5 * 1.4 + 0.5 * (1.0 + 1.2), 1e-9);
    CHECK(s.who.plays.size() == 2);
    CHECK_APPROX(s.carried(s.hips, 0.95), 1.0 + 6 * 0.45, 1e-5);
    CHECK(s.who.plays.size() == 1);                            // (the old one no longer shows)
}

TEST_CASE(a_layer_moves_its_own_set_and_goes_out_again) {
    Swaying s;
    std::map<std::string, Movement> can;
    can["further"] = {std::make_shared<const anim::Clip>(s.toSide(6)), 0};
    can["same"] = {std::make_shared<const anim::Clip>(s.sway), 0};
    s.who.movements = std::make_shared<const std::map<std::string, Movement>>(can);
    CHECK(playMovement(s.who, "further", {"hair"}, 0));
    CHECK_APPROX(s.carried(s.hips, 0.5), 1.0, 1e-5);
    CHECK_APPROX(s.carried(s.lock, 0.5), 1.0 + 3.0, 1e-5);
    CHECK(playMovement(s.who, "same", {}, 0.5));               // a new movement for the body goes under the layer
    CHECK_APPROX(s.carried(s.hips, 0.75), 1.0 + 0.5, 1e-5);
    CHECK_APPROX(s.carried(s.lock, 0.75), 1.5 + 4.5, 1e-5);
    CHECK(s.who.plays.size() == 2);
    stopLayers(s.who, 0.75);
    CHECK_APPROX(s.carried(s.lock, 0.75), 1.5 + 0.5, 1e-5);
    CHECK(s.who.plays.size() == 1);
}

TEST_CASE(a_movement_starts_facing_the_way_they_face) {
    Swaying s;
    anim::Clip about = s.toSide(2);   // the same way to the side, walked with the back to it
    const Quat round = Quat::fromAxisAngle(Vec3(0, 1, 0), PI);
    for (anim::ClipChannel& c : about.channels)
        if (c.joint == s.hips) {
            c.tR = {0, 1};
            c.R = {round, round};
        }
    std::map<std::string, Movement> can;
    can["about"] = {std::make_shared<const anim::Clip>(about), 0.4};
    s.who.movements = std::make_shared<const std::map<std::string, Movement>>(can);
    CHECK(playMovement(s.who, "about", {}, 0.5));
    for (const Real now : {0.5, 0.6, 0.7, 0.8, 0.95}) {
        const std::vector<Mat4>& bones = poseAt(s.who, now);
        CHECK_APPROX(bones[static_cast<size_t>(s.hips)].m[2][2], 1.0, 1e-9);   // it never turns round
        CHECK_APPROX(bones[static_cast<size_t>(s.hips)].m[1][3], 1.0, 1e-9);
    }
    CHECK_APPROX(poseAt(s.who, 0.95)[static_cast<size_t>(s.hips)].m[0][3], 1.0 - 2 * 0.45, 1e-9);   // and goes the way it faces
}
