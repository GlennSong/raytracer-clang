// Where a character looks and how it blinks (ADR-0823, assets/scripts/gaze.lua): the eyes end on the thing, nothing turns
// further than it can, what is out of reach is let go, and a shut eye is shut wherever it points.
#include "test_framework.h"
#include "../src/engine/anim/gaze.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

using namespace engine;
namespace anim = engine::anim;

namespace {

// A head on a neck on a chest, with two eyes and an upper and a lower lid each. The bones of the head are turned at
// rest, as a real rig's are, so that nothing can lean on their axes.
struct Face {
    anim::Skeleton bones;
    anim::GazeRig rig;
    std::map<std::string, int> at;

    Face() {
        const anim::RigTable& table = anim::humanoidRig();
        const auto add = [&](const char* role, const char* parent, const Vec3& place, const Quat& turn) {
            Transform t;
            t.position = place;
            t.orientation = turn;
            at[role] = bones.addJoint(role, *parent ? at.at(parent) : -1, t);
        };
        const Quat tilt = Quat::fromEuler(0.3, -0.8, 0.5);
        add("hips", "", Vec3(0, 1, 0), Quat());
        add("neck", "hips", Vec3(0, 0.5, 0), tilt);
        add("head", "neck", tilt.inverse().rotate(Vec3(0, 0.1, 0)), Quat());
        for (const char* side : {"L", "R"}) {
            const std::string eye = std::string("eye.") + side;
            const Vec3 place = tilt.inverse().rotate(Vec3(*side == 'L' ? 0.03 : -0.03, 0.08, 0.08));
            add(eye.c_str(), "head", place, tilt.inverse());
            for (const char* lid : {"lid_up_2.", "lid_low_2."}) add((lid + std::string(side)).c_str(), "head", place, tilt.inverse());
        }
        bones.finalize();
        anim::RoleMap roles;
        for (const anim::RigTable::Role& r : table.roles) roles.joints.push_back(at.count(r.name) ? at.at(r.name) : -1);
        rig = anim::gazeRig(anim::gazeRules(), table, roles, bones);
    }
    Vec3 place(const anim::Pose& pose, const std::string& role) const {
        return anim::worldJointMatrices(bones, pose)[static_cast<size_t>(at.at(role))].transformPoint(Vec3(0, 0, 0));
    }
    // Which way a joint that faced +z at rest faces now
    Vec3 faces(const anim::Pose& pose, const std::string& role) const {
        const size_t j = static_cast<size_t>(at.at(role));
        const Mat4 turned = anim::worldJointMatrices(bones, pose)[j] * bones.bindWorld()[j].inverse();
        return normalize(turned.transformPoint(Vec3(0, 0, 1)) - turned.transformPoint(Vec3(0, 0, 0)));
    }
    // The pose after it has looked at `target` for `seconds`
    anim::Pose look(const Vec3* target, anim::Gaze& gaze, Real from, Real seconds) const {
        anim::Pose pose;
        for (int i = 0; i <= static_cast<int>(seconds * 60); ++i) {
            pose = anim::Pose::bind(bones);
            anim::lookAt(anim::gazeRules(), rig, bones, target, from + i / 60.0, gaze, pose);
        }
        return pose;
    }
};

Real degreesBetween(const Vec3& a, const Vec3& b) { return std::acos(std::clamp(dot(normalize(a), normalize(b)), Real(-1), Real(1))) / DEG_TO_RAD; }

}  // namespace

TEST_CASE(both_eyes_end_on_what_is_looked_at) {
    CHECK(anim::gazeRules().valid());
    const Face face;
    CHECK(face.rig.head.size() == 2 && face.rig.eyes.size() == 2 && face.rig.lids.size() == 4);
    for (const Vec3 target : {Vec3(0, 1.7, 3), Vec3(2.5, 1.9, 1.5), Vec3(-2.5, 1.2, 1.5), Vec3(0.6, 2.6, 2.0)}) {
        anim::Gaze gaze;
        const anim::Pose pose = face.look(&target, gaze, 0, 3);
        CHECK(gaze.sees);
        for (const char* eye : {"eye.L", "eye.R"})
            CHECK_APPROX(degreesBetween(face.faces(pose, eye), target - face.place(pose, eye)), 0.0, 0.1);
        CHECK(degreesBetween(face.faces(pose, "head"), Vec3(0, 0, 1)) < anim::gazeRules().headReach.side + 1);
        CHECK_APPROX(face.faces(pose, "hips").z, 1.0, 1e-9);
    }
}

TEST_CASE(a_look_takes_time_and_lets_go_of_what_is_behind) {
    const Face face;
    const Vec3 beside(2.5, 1.7, 1.5), behind(0.3, 1.7, -3);
    anim::Gaze gaze;
    face.look(nullptr, gaze, 0, 0.1);
    Real last = 0;
    anim::Pose pose;
    for (int i = 1; i <= 120; ++i) {   // no picture turns the head by more than a few degrees
        pose = anim::Pose::bind(face.bones);
        anim::lookAt(anim::gazeRules(), face.rig, face.bones, &beside, 0.1 + i / 60.0, gaze, pose);
        const Real turned = degreesBetween(face.faces(pose, "head"), Vec3(0, 0, 1));
        CHECK(std::abs(turned - last) < 5);
        last = turned;
    }
    CHECK(last > 40);
    pose = face.look(&behind, gaze, 2.1 + 1 / 60.0, 4);
    CHECK(!gaze.sees);
    CHECK_APPROX(degreesBetween(face.faces(pose, "head"), Vec3(0, 0, 1)), 0.0, 0.1);
    CHECK_APPROX(degreesBetween(face.faces(pose, "eye.L"), Vec3(0, 0, 1)), 0.0, 0.1);
}

TEST_CASE(blinks_come_every_few_seconds_and_the_same_each_time) {
    const anim::GazeRules& rules = anim::gazeRules();
    int blinks = 0;
    Real before = 0, longest = 0, lastAt = 0;
    for (int i = 0; i < 60 * 600; ++i) {
        const Real t = i / 60.0, shut = anim::blinkAt(rules, t, 7);
        CHECK(shut >= 0 && shut <= 1);
        CHECK(shut == anim::blinkAt(rules, t, 7));
        if (shut > 0.5 && before <= 0.5) {
            ++blinks;
            longest = std::max(longest, t - lastAt);
            lastAt = t;
        }
        before = shut;
    }
    CHECK(blinks > 600 / rules.every && blinks < 1.4 * 600 / rules.every);
    CHECK(longest < 2 * rules.every);
}

TEST_CASE(a_shut_eye_is_shut_wherever_it_points) {
    const Face face;
    const Vec3 up(0.4, 2.8, 2);
    anim::Gaze gaze;
    const anim::Pose open = face.look(&up, gaze, 0, 3);
    anim::Pose shut = open, plain = anim::Pose::bind(face.bones);
    anim::shutLids(face.rig, face.bones, 1, shut);
    anim::shutLids(face.rig, face.bones, 1, plain);
    for (const anim::GazeRig::Lid& lid : face.rig.lids) {
        const size_t j = static_cast<size_t>(lid.joint);
        CHECK_APPROX(std::abs(shut.locals[j].orientation.dot(plain.locals[j].orientation)), 1.0, 1e-9);
        CHECK(std::abs(open.locals[j].orientation.dot(plain.locals[j].orientation)) < 0.9999);
    }
    // the upper lid went up with the eye, a part of the way
    const Vec3 lid = face.faces(open, "lid_up_2.L");
    CHECK(lid.y > face.faces(open, "head").y + 0.01 && lid.y < face.faces(open, "eye.L").y);
}
