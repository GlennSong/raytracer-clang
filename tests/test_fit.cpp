// A movement made for one body, on another (ADR-0824): limbs point the same way on both whatever way they were modelled, the
// hips travel by the length of the legs, a bone in between that one lacks passes its turn on, and the city's people and a
// character on the shared bones can play each other's clips.
#include "test_framework.h"
#include "../src/engine/anim/character_kit.h"
#include "../src/engine/anim/fit.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

using namespace engine;
namespace anim = engine::anim;

namespace {

const anim::RigTable& table() { return anim::humanoidRig(); }

// A body made up of the roles given, each at its place at rest and turned some way of its own
struct Made {
    anim::Skeleton bones;
    anim::RoleMap roles;
    std::vector<Quat> turned;

    void add(const std::string& role, const Vec3& place, const Quat& turn) {
        if (roles.joints.empty()) roles.joints.assign(table().roles.size(), -1);
        const int r = table().roleIndex(role);
        int above = table().roles[static_cast<size_t>(r)].parent;
        while (above >= 0 && roles.joints[static_cast<size_t>(above)] < 0) above = table().roles[static_cast<size_t>(above)].parent;
        const int parent = above < 0 ? -1 : roles.joints[static_cast<size_t>(above)];
        Transform local;
        const Mat4 over = parent < 0 ? Mat4() : bones.bindWorld()[static_cast<size_t>(parent)];
        local.position = over.inverse().transformPoint(place);
        local.orientation = (parent < 0 ? Quat() : turned[static_cast<size_t>(parent)].inverse()) * turn;
        roles.joints[static_cast<size_t>(r)] = bones.addJoint(role, parent, local);
        turned.push_back(turn);
    }
    int at(const std::string& role) const { return roles.joint(table(), role); }
};

// Arms straight out with an upper chest, or hanging at a slant without one; `size` times as big
Made person(bool armsOut, Real size, const Quat& axes) {
    Made m;
    const auto add = [&](const char* role, const Vec3& place) { m.add(role, place * size, axes); };
    add("hips", Vec3(0, 1, 0));
    add("spine", Vec3(0, 1.1, 0));
    add("chest", Vec3(0, 1.2, 0));
    if (armsOut) add("upper_chest", Vec3(0, 1.3, 0));
    add("neck", Vec3(0, 1.5, 0));
    add("head", Vec3(0, 1.6, 0));
    for (const Real side : {1.0, -1.0}) {
        const std::string s = side > 0 ? ".L" : ".R";
        const Vec3 way = armsOut ? Vec3(side, 0, 0) : Vec3(side * 0.6, -0.8, 0);
        const Vec3 top(side * 0.2, 1.4, 0);
        add(("shoulder" + s).c_str(), Vec3(side * 0.05, 1.4, 0));
        add(("upper_arm" + s).c_str(), top);
        add(("forearm" + s).c_str(), top + way * 0.3);
        add(("hand" + s).c_str(), top + way * 0.55);
        add(("thigh" + s).c_str(), Vec3(side * 0.1, 0.95, 0));
        add(("shin" + s).c_str(), Vec3(side * 0.1, 0.5, 0));
        add(("foot" + s).c_str(), Vec3(side * 0.1, 0.05, 0));
    }
    return m;
}

Vec3 along(const Made& m, const anim::Pose& pose, const std::string& from, const std::string& to) {
    const std::vector<Mat4> world = anim::worldJointMatrices(m.bones, pose);
    return normalize(world[static_cast<size_t>(m.at(to))].transformPoint(Vec3(0, 0, 0)) -
                     world[static_cast<size_t>(m.at(from))].transformPoint(Vec3(0, 0, 0)));
}

// Every joint turned some way, the hips moved as well
anim::Pose busy(const Made& m) {
    anim::Pose pose = anim::Pose::bind(m.bones);
    for (size_t j = 0; j < pose.locals.size(); ++j) {
        const Real a = 0.3 * std::sin(1.7 * static_cast<Real>(j) + 0.4);
        pose.locals[j].orientation = pose.locals[j].orientation * Quat::fromEuler(a, 0.8 * a, -1.1 * a);
    }
    pose.locals[0].position = pose.locals[0].position + Vec3(0.4, -0.1, 0.2);
    return pose;
}

const Quat kOdd = Quat::fromEuler(0.7, -1.1, 0.4), kOther = Quat::fromEuler(-0.2, 2.0, 1.3);

}  // namespace

TEST_CASE(between_takes_one_direction_to_the_other) {
    const Vec3 ways[] = {Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, -2, 0), Vec3(0, 3, 0), Vec3(1, 2, -0.5), Vec3(0, 0, -1)};
    for (const Vec3& a : ways)
        for (const Vec3& b : ways) CHECK_APPROX((Quat::between(a, b).rotate(normalize(a)) - normalize(b)).length(), 0.0, 1e-6);
}

TEST_CASE(limbs_point_the_same_way_on_both_bodies) {
    const Made out = person(true, 1, kOdd), hanging = person(false, 1.7, kOther);
    for (const bool there : {true, false}) {
        const Made &from = there ? out : hanging, &to = there ? hanging : out;
        const anim::Fit fit = anim::fitBetween(table(), from.bones, from.roles, to.bones, to.roles);
        CHECK(fit.valid());
        for (const anim::Pose& pose : {anim::Pose::bind(from.bones), busy(from)}) {
            const anim::Pose fitted = anim::fitPose(fit, from.bones, pose, to.bones, anim::Pose::bind(to.bones));
            for (const char* side : {".L", ".R"}) {
                const std::string s = side;
                const std::string pairs[][2] = {{"upper_arm" + s, "forearm" + s}, {"forearm" + s, "hand" + s},
                                                {"thigh" + s, "shin" + s}, {"shin" + s, "foot" + s}};
                for (const std::string(&pair)[2] : pairs)
                    CHECK_APPROX((along(from, pose, pair[0], pair[1]) - along(to, fitted, pair[0], pair[1])).length(), 0.0, 1e-5);
            }
            CHECK_APPROX((along(from, pose, "neck", "head") - along(to, fitted, "neck", "head")).length(), 0.0, 1e-5);
            const Real size = there ? 1.7 : 1 / 1.7;
            const Vec3 went = pose.locals[0].position - from.bones.joint(0).bindLocal.position;
            const Vec3 goes = fitted.locals[0].position - to.bones.joint(0).bindLocal.position;
            CHECK_APPROX((goes - went * size).length(), 0.0, 1e-9);
        }
    }
}

TEST_CASE(a_bone_in_between_that_one_lacks_passes_its_turn_on) {
    const Made out = person(true, 1, Quat()), hanging = person(false, 1, Quat());
    const anim::Fit fit = anim::fitBetween(table(), out.bones, out.roles, hanging.bones, hanging.roles);
    CHECK(fit.bones[static_cast<size_t>(hanging.at("chest"))].turnsWith == out.at("upper_chest"));
    CHECK(fit.bones[static_cast<size_t>(hanging.at("hand.L"))].turnsWith == out.at("hand.L"));
    // ...but a chest does not turn as a shoulder, where the shoulders are what is missing
    Made plain;
    for (const char* role : {"hips", "spine", "chest", "upper_chest", "neck", "head", "upper_arm.L", "forearm.L", "hand.L", "upper_arm.R",
                             "forearm.R", "hand.R", "thigh.L", "shin.L", "foot.L", "thigh.R", "shin.R", "foot.R"})
        plain.add(role, Vec3(0, 1, 0), Quat());
    const anim::Fit without = anim::fitBetween(table(), out.bones, out.roles, plain.bones, plain.roles);
    CHECK(without.bones[static_cast<size_t>(plain.at("upper_chest"))].turnsWith == out.at("upper_chest"));
}

TEST_CASE(on_the_shared_bones_turns_are_copied_as_they_are_and_the_face_slides_by_its_size) {
    Made big = person(true, 1, kOdd), small = person(true, 0.8, kOdd);
    for (const char* role : {"eye.L", "eye.R", "lip_up"}) {
        const Vec3 place(role[4] == 'L' ? 0.03 : role[4] == 'R' ? -0.03 : 0.0, 1.7, 0.1);
        big.add(role, place, kOdd);
        small.add(role, Vec3(place.x / 2, place.y * 0.8, place.z * 0.8), kOdd);   // (eyes half as far apart)
    }
    big.bones.standard = small.bones.standard = 1;
    const anim::Fit fit = anim::fitBetween(table(), big.bones, big.roles, small.bones, small.roles);
    anim::Pose pose = busy(big);
    Transform& lip = pose.locals[static_cast<size_t>(big.at("lip_up"))];
    lip.position = lip.position + Vec3(0.002, 0.004, -0.001);
    const anim::Pose fitted = anim::fitPose(fit, big.bones, pose, small.bones, anim::Pose::bind(small.bones));
    for (size_t j = 0; j < fitted.locals.size(); ++j)
        CHECK_APPROX(std::abs(fitted.locals[j].orientation.dot(pose.locals[j].orientation)), 1.0, 1e-9);
    const int at = small.at("lip_up");
    CHECK_APPROX((fitted.locals[static_cast<size_t>(at)].position - small.bones.joint(at).bindLocal.position - Vec3(0.001, 0.002, -0.0005)).length(), 0.0, 1e-9);
    const int hand = small.at("hand.L");
    CHECK((fitted.locals[static_cast<size_t>(hand)].position - small.bones.joint(hand).bindLocal.position).length() == 0);
}

// There and back again, the city's walk is the city's walk
TEST_CASE(the_citys_walk_goes_to_another_body_and_back) {
    const anim::CharacterKit& kit = anim::peopleKit();
    CHECK(kit.valid());
    if (!kit.valid()) return;
    const anim::CharacterKit::Body& adult = kit.bodies.at("adult");
    const anim::Skeleton& theirs = adult.model.skeleton;
    const anim::Clip* walk = kit.clip("adult", "walk");
    const Made other = person(true, 0.6, kOdd);
    const anim::Fit there = anim::fitBetween(table(), theirs, adult.roles, other.bones, other.roles);
    const anim::Fit back = anim::fitBetween(table(), other.bones, other.roles, theirs, adult.roles);
    const anim::Clip hers = anim::fitClip(there, theirs, *walk, other.bones, anim::Pose::bind(other.bones));
    CHECK(hers.valid());
    CHECK_APPROX(hers.duration, walk->duration, 1e-12);
    const anim::Clip again = anim::fitClip(back, other.bones, hers, theirs, anim::Pose::bind(theirs));
    for (int i = 0; i < 9; ++i) {
        const Real t = walk->duration * i / 8;
        const std::vector<Quat> was = anim::jointTurns(theirs, anim::sampleClip(theirs, *walk, t));
        const std::vector<Quat> is = anim::jointTurns(theirs, anim::sampleClip(theirs, again, t));
        for (const char* role : {"hips", "spine", "chest", "head", "upper_arm.L", "forearm.R", "hand.L", "thigh.R", "shin.L", "foot.R"}) {
            const size_t j = static_cast<size_t>(adult.roles.joint(table(), role));
            CHECK(std::abs(was[j].dot(is[j])) > 0.99999);
        }
    }
}

TEST_CASE(a_kit_borrows_another_kits_clip_by_name) {
    const anim::CharacterKit& kit = anim::peopleKit();
    if (!kit.valid()) return;
    CHECK(anim::isBorrowed("lowpoly/walk") && !anim::isBorrowed("walk"));
    anim::BorrowedClip out;
    std::string why;
    std::map<std::string, anim::CharacterKit> lenders;
    CHECK(anim::borrowClip(kit, "child", "lowpoly/walk", lenders, out, why));   // (the same kit's: fitted all the same)
    CHECK(out.clip.name == "lowpoly/walk");
    CHECK_APPROX(out.clip.duration, kit.clip("child", "walk")->duration, 1e-9);
    CHECK(!anim::borrowClip(kit, "child", "lowpoly/no_such", lenders, out, why));
    CHECK(why.find("no_such") != std::string::npos);
    CHECK(!anim::borrowClip(kit, "child", "nobody/walk", lenders, out, why));
    CHECK(why.find("nobody") != std::string::npos);
}
