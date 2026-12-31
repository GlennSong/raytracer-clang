// Limits and reaches (ADR-0825): a limb brought to a point gets there with its bones as long as they were and its knee on the
// side it was; elbows and knees stay inside their limits; feet stand on a slope and on a step as they stood on the flat; a
// palm lies on what it holds; and a borrowed movement's feet and hands land where the old body's did.
#include "test_framework.h"
#include "../src/engine/anim/character_kit.h"
#include "../src/engine/anim/fit.h"
#include "../src/engine/anim/landing.h"
#include "../src/engine/anim/limbs.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <vector>

using namespace engine;
namespace anim = engine::anim;

namespace {

struct Person {
    const anim::CharacterKit& kit;
    const anim::Skeleton& bones;
    anim::BodyShape shape;

    Person(const anim::CharacterKit& k, const std::string& body)
        : kit(k), bones(k.bodies.at(body).model.skeleton), shape(anim::kitShape(k, body)) {}
    const anim::LimbRig& rig() const { return shape.limbs; }
};

const Person& adult() {
    static const Person person(anim::peopleKit(), "adult");
    return person;
}

const anim::StanceRules& rules() { return anim::humanoidRig().stance; }

anim::Pose at(const Person& who, const std::string& clip, Real t) { return anim::sampleClip(who.bones, *who.kit.clip("adult", clip), t); }
Vec3 place(const std::vector<Mat4>& bones, int joint) { return bones[static_cast<size_t>(joint)].transformPoint(Vec3(0, 0, 0)); }

// Every bone is as long in the one pose as in the other
bool sameBones(const Person& who, const anim::Pose& a, const anim::Pose& b) {
    const std::vector<Mat4> wa = anim::worldJointMatrices(who.bones, a), wb = anim::worldJointMatrices(who.bones, b);
    for (int j = 0; j < who.bones.jointCount(); ++j) {
        const int parent = who.bones.joint(j).parent;
        if (parent < 0 || who.bones.joint(parent).parent < 0) continue;   // (the hips may move)
        if (!approxEqual((place(wa, j) - place(wa, parent)).length(), (place(wb, j) - place(wb, parent)).length(), 1e-6)) return false;
    }
    return true;
}

bool inLimits(const Person& who, const anim::Pose& pose) {
    const std::vector<Mat4> bones = anim::worldJointMatrices(who.bones, pose);
    const std::vector<Quat> turns = anim::jointTurns(who.bones, pose);
    for (const anim::Limb& limb : who.rig().limbs) {
        const Real fold = anim::limbFold(who.rig(), limb, bones, turns);
        if (strictlyBefore(fold, limb.least, 2e-3) || strictlyPast(fold, limb.most, 2e-3)) return false;
    }
    return true;
}

bool identical(const anim::Pose& a, const anim::Pose& b) {
    for (size_t j = 0; j < a.locals.size(); ++j)
        if ((a.locals[j].position - b.locals[j].position).lengthSquared() > 0 || std::abs(a.locals[j].orientation.dot(b.locals[j].orientation)) < 1 - 1e-15) return false;
    return true;
}

using Height = std::function<anim::Footing(const Vec3&)>;

// Stands the pose on that ground, long since settled
anim::Pose stood(const Person& who, anim::Pose pose, const Height& ground) {
    std::vector<anim::Footing> found;
    for (const Vec3& p : anim::footProbes(who.rig(), anim::worldJointMatrices(who.bones, pose))) found.push_back(ground(p));
    anim::Stance stance;
    anim::standOn(rules(), who.rig(), who.bones, found, 0, stance, pose);
    return pose;
}

// How far a foot's lowest point is over that ground
Real clearance(const anim::Limb& leg, const std::vector<Mat4>& bones, const Height& ground) {
    Real least = 1e9;
    for (const anim::BodyPoint& p : leg.sole) least = std::min(least, p.in(bones).y - ground(p.in(bones)).under(p.in(bones)));
    return least;
}

}  // namespace

TEST_CASE(a_body_has_two_arms_and_two_legs_with_soles_and_palms) {
    const anim::LimbRig& rig = adult().rig();
    CHECK(rig.limbs.size() == 4 && anim::humanoidRig().limbs.size() == 4);
    CHECK(rig.leg > 0 && rules().ankle > 0 && rules().drop > 0 && rules().step > 0 && rules().settle > 0 && rules().hold > 0);
    const std::vector<Mat4> bones = adult().bones.bindWorld();
    for (const anim::Limb& limb : rig.limbs) {
        CHECK(limb.least < 0 && limb.most > 2);
        if (!limb.leg) {
            CHECK((limb.palm.in(bones) - place(bones, limb.end)).length() < 0.2 * rig.leg);
            continue;
        }
        CHECK(limb.sole.size() >= 2);
        CHECK(std::abs(anim::soleHeight(limb, bones)) < 0.01);                          // it stands on the floor
        CHECK(limb.sole[1].in(bones).z - limb.sole[0].in(bones).z > 0.1 * rig.leg);     // heel first, then toes
    }
}

TEST_CASE(a_limb_brought_to_a_point_gets_there) {
    const Person& who = adult();
    for (const char* clip : {"stand", "walk", "run", "sit"})
        for (const Real t : {0.0, 0.2, 0.5}) {
            const anim::Pose before = at(who, clip, t);
            const std::vector<Mat4> bones = anim::worldJointMatrices(who.bones, before);
            const std::vector<Quat> turns = anim::jointTurns(who.bones, before);
            for (const anim::Limb& limb : who.rig().limbs) {
                const Vec3 root = place(bones, limb.upper), end = place(bones, limb.end);
                for (const Vec3& by : {Vec3(0, 0, 0), Vec3(0, 0.1, 0), Vec3(0.04, 0.05, -0.06), Vec3(-0.03, 0.08, 0.1)}) {
                    const Real whole = (place(bones, limb.lower) - root).length() + (end - place(bones, limb.lower)).length();
                    const Vec3 way = end + by - root;
                    const Vec3 to = root + normalize(way) * std::min(way.length(), 0.97 * whole);
                    anim::Pose pose = before;
                    anim::bringEnd(who.rig(), limb, who.bones, to, pose);
                    const std::vector<Mat4> after = anim::worldJointMatrices(who.bones, pose);
                    CHECK((place(after, limb.end) - to).length() < 1e-3);
                    CHECK(sameBones(who, before, pose));
                    CHECK(inLimits(who, pose));
                    const Quat turned = anim::jointTurns(who.bones, pose)[static_cast<size_t>(limb.end)];
                    CHECK(std::abs(turned.dot(turns[static_cast<size_t>(limb.end)])) > 1 - 1e-9);   // the hand or foot is turned as it was
                }
                // where it is already: nothing moves
                anim::Pose still = before;
                anim::bringEnd(who.rig(), limb, who.bones, end, still);
                CHECK((place(anim::worldJointMatrices(who.bones, still), limb.lower) - place(bones, limb.lower)).length() < 1e-3);
            }
        }
}

TEST_CASE(elbows_and_knees_do_not_bend_backwards) {
    const Person& who = adult();
    for (const Real wrong : {-1.0, 3.1, 3.4}) {
        anim::Pose pose = at(who, "stand", 0);
        for (const anim::Limb& limb : who.rig().limbs) {
            const std::vector<Quat> turns = anim::jointTurns(who.bones, pose);
            const Vec3 hinge = (turns[static_cast<size_t>(limb.upper)] * who.rig().rest[static_cast<size_t>(limb.upper)].inverse()).rotate(limb.hinge);
            anim::turnJoint(who.bones, limb.lower, Quat::fromAxisAngle(hinge, wrong), pose);
        }
        CHECK(!inLimits(who, pose));
        anim::limitFolds(who.rig(), who.bones, pose);
        CHECK(inLimits(who, pose));
        // Folded too far, even past its own upper half, it stays folded; bent backwards, it is as good as straight
        const std::vector<Mat4> bones = anim::worldJointMatrices(who.bones, pose);
        const std::vector<Quat> turns = anim::jointTurns(who.bones, pose);
        for (const anim::Limb& limb : who.rig().limbs) CHECK((anim::limbFold(who.rig(), limb, bones, turns) > 2) == (wrong > 0));
    }
    // what the clips do is left as it is
    for (const std::pair<const std::string, anim::CharacterKit::ClipSource>& row : who.kit.clips)
        for (const Real t : {0.0, 0.3, 0.7}) {
            const anim::Pose before = at(who, row.first, t);
            anim::Pose pose = before;
            anim::limitFolds(who.rig(), who.bones, pose);
            CHECK(identical(before, pose));
        }
}

TEST_CASE(feet_stand_on_the_ground_there_is) {
    const Person& who = adult();
    const Real leg = who.rig().leg;
    const Height flat = [](const Vec3& p) { return anim::Footing{true, Vec3(p.x, 0, p.z), Vec3(0, 1, 0)}; };
    const auto slope = [](Real x, Real z) { return Height([out = normalize(Vec3(x, 1, z))](const Vec3&) { return anim::Footing{true, Vec3(0, 0, 0), out}; }); };
    const Height step = [leg](const Vec3& p) { return anim::Footing{true, Vec3(p.x, p.x > 0 ? 0.2 * leg : 0, p.z), Vec3(0, 1, 0)}; };
    const Height none = [](const Vec3&) { return anim::Footing{}; };
    for (const char* clip : {"stand", "walk"})
        for (const Real t : {0.0, 0.15, 0.3, 0.45, 0.6}) {
            const anim::Pose before = at(who, clip, t);
            CHECK(identical(before, stood(who, before, flat)));
            CHECK(identical(before, stood(who, before, none)));
            const std::vector<Mat4> bones = anim::worldJointMatrices(who.bones, before);
            for (const Height& ground : {slope(0.25, 0), slope(0, 0.3), slope(-0.2, -0.2), step}) {
                const anim::Pose pose = stood(who, before, ground);
                const std::vector<Mat4> after = anim::worldJointMatrices(who.bones, pose);
                CHECK(sameBones(who, before, pose));
                CHECK(inLimits(who, pose));
                for (const anim::Limb& limb : who.rig().limbs)
                    if (limb.leg) CHECK(std::abs(clearance(limb, after, ground) - anim::soleHeight(limb, bones)) < 0.004);
            }
        }
}

TEST_CASE(a_step_under_a_foot_takes_time) {
    const Person& who = adult();
    const Real leg = who.rig().leg;
    anim::Stance stance;
    Real last = 0, most = 0;
    for (int i = 0; i < 90; ++i) {
        anim::Pose pose = at(who, "stand", 0);
        const Real up = i < 30 ? 0 : 0.2 * leg;
        const std::vector<anim::Footing> ground(4, {true, Vec3(0, up, 0), Vec3(0, 1, 0)});
        anim::standOn(rules(), who.rig(), who.bones, ground, i / 60.0, stance, pose);
        const Real now = place(anim::worldJointMatrices(who.bones, pose), who.rig().hips).y;
        if (i > 0) most = std::max(most, std::abs(now - last));
        last = now;
    }
    CHECK(most < 0.08 * leg);                                                      // no jump...
    const Real stands = place(anim::worldJointMatrices(who.bones, at(who, "stand", 0)), who.rig().hips).y;
    CHECK(approxEqual(last, stands + 0.2 * leg, 1e-3));                            // ...and it gets there
}

TEST_CASE(a_palm_lies_on_what_it_holds) {
    const Person& who = adult();
    const anim::Pose before = at(who, "stand", 0);
    const std::vector<Mat4> bones = anim::worldJointMatrices(who.bones, before);
    for (const anim::Limb& limb : who.rig().limbs) {
        if (limb.leg) continue;
        const Vec3 shoulder = place(bones, limb.upper);
        const Real side = shoulder.x > 0 ? 1 : -1, arm = (place(bones, limb.lower) - shoulder).length() + (place(bones, limb.end) - place(bones, limb.lower)).length();
        const Vec3 rail = shoulder + Vec3(side * 0.35, -0.6, 0.35) * arm;
        anim::Pose pose = before;
        CHECK(anim::layHand(who.rig(), limb, who.bones, rail, Vec3(0, 1, 0), 0, pose) < 1);
        CHECK(identical(before, pose));   // (nothing yet: it only says how far it is)
        anim::layHand(who.rig(), limb, who.bones, rail, Vec3(0, 1, 0), 1, pose);
        const std::vector<Mat4> after = anim::worldJointMatrices(who.bones, pose);
        CHECK((limb.palm.in(after) - rail).length() < 1e-3);
        const Vec3 faces = anim::jointTurns(who.bones, pose)[static_cast<size_t>(limb.end)].rotate(limb.palmOut);
        CHECK(faces.y < -0.99);
        CHECK(sameBones(who, before, pose) && inLimits(who, pose));
        CHECK(anim::layHand(who.rig(), limb, who.bones, shoulder + Vec3(0, 0, 3 * arm), Vec3(0, 1, 0), 0, pose) > 1);
    }
}

TEST_CASE(a_borrowed_movements_feet_land_as_high_as_the_other_bodys) {
    // the child plays the adult's clips: shorter legs, another build
    const anim::CharacterKit& kit = anim::peopleKit();
    const Person child(kit, "child");
    const Real size = child.rig().leg / adult().rig().leg;
    for (const char* name : {"walk", "run"}) {
        const anim::Clip& clip = *kit.clip("adult", name);
        const anim::Fit fit = anim::fitBetween(anim::humanoidRig(), adult().bones, kit.bodies.at("adult").roles, child.bones, kit.bodies.at("child").roles);
        const anim::Clip got = anim::fitClip(fit, adult().bones, clip, child.bones, anim::Pose::bind(child.bones),
                                             [&](const anim::Pose& theirs, anim::Pose& pose) { anim::land(adult().shape, adult().bones, theirs, child.shape, child.bones, pose); });
        CHECK(got.valid());
        for (int i = 0; i < 20; ++i) {
            const Real t = clip.duration * i / 20;
            const std::vector<Mat4> a = anim::worldJointMatrices(adult().bones, anim::sampleClip(adult().bones, clip, t));
            const std::vector<Mat4> b = anim::worldJointMatrices(child.bones, anim::sampleClip(child.bones, got, t));
            for (size_t l = 0; l < child.rig().limbs.size(); ++l)
                if (child.rig().limbs[l].leg) CHECK(std::abs(anim::soleHeight(child.rig().limbs[l], b) - size * anim::soleHeight(adult().rig().limbs[l], a)) < 0.006);
        }
    }
}

TEST_CASE(a_hand_on_the_hip_lands_on_the_other_bodys_hip) {
    const Person child(anim::peopleKit(), "child");
    // the adult's palm on a place on its own hip...
    anim::Pose theirs = at(adult(), "stand", 0);
    const anim::Limb& arm = adult().rig().limbs[0];
    size_t spot = 0;
    Real best = 1e9;
    const std::vector<Mat4> stand = anim::worldJointMatrices(adult().bones, theirs);
    const Vec3 hip = place(stand, adult().rig().hips) + Vec3(arm.palm.in(stand).x > 0 ? 1.0 : -1.0, 0.1, 0);
    for (size_t n = 0; n < adult().shape.skin.size(); ++n) {
        if (adult().shape.skin[n].joint < 0 || child.shape.skin[n].joint < 0) continue;
        const Real far = (adult().shape.skin[n].in(stand) - hip).length();
        if (far < best) best = far, spot = n;
    }
    anim::layHand(adult().rig(), arm, adult().bones, adult().shape.skin[spot].in(stand), Vec3(hip.x > 0 ? 1 : -1, 0, 0), 1, theirs);
    // ...is on the same place of the child's
    const anim::Fit fit = anim::fitBetween(anim::humanoidRig(), adult().bones, anim::peopleKit().bodies.at("adult").roles, child.bones, anim::peopleKit().bodies.at("child").roles);
    anim::Pose pose = anim::fitPose(fit, adult().bones, theirs, child.bones, anim::Pose::bind(child.bones));
    anim::land(adult().shape, adult().bones, theirs, child.shape, child.bones, pose);
    const std::vector<Mat4> bones = anim::worldJointMatrices(child.bones, pose);
    CHECK((child.rig().limbs[0].palm.in(bones) - child.shape.skin[spot].in(bones)).length() < 0.03);
}

TEST_CASE(a_skirt_goes_with_the_thighs) {
    // the adult in a skirt of four bones hung from the hips: in front of and behind each thigh, halfway down
    anim::Skeleton bones = adult().bones;
    anim::LimbRig rig = adult().rig();
    const std::vector<Mat4> bare = bones.bindWorld();
    const Mat4 toHips = bare[static_cast<size_t>(rig.hips)].inverse();
    for (const size_t l : {size_t(2), size_t(3)})
        for (const Real z : {0.06, -0.06}) {
            Transform local;
            local.position = toHips.transformPoint((place(bare, rig.limbs[l].upper) + place(bare, rig.limbs[l].lower)) * 0.5 + Vec3(0, 0, z * rig.leg));
            rig.skirt.push_back(bones.addJoint("skirt", rig.hips, local));
            rig.rest.push_back(Quat());
        }
    const anim::Pose was = anim::Pose::bind(bones);
    anim::Pose pose = was;
    anim::carrySkirt(rig, bones, was, pose);
    CHECK(identical(was, pose));                                             // legs still: so is the skirt
    anim::turnJoint(bones, rig.limbs[2].upper, Quat::fromAxisAngle(Vec3(1, 0, 0), -0.6), pose);   // the left thigh forward
    anim::carrySkirt(rig, bones, was, pose);
    const std::vector<Mat4> rest = bones.bindWorld(), now = anim::worldJointMatrices(bones, pose);   // (with the skirt's own bones)
    CHECK(place(now, rig.skirt[0]).z > place(rest, rig.skirt[0]).z + 0.05 * rig.leg);   // its front goes with it
    CHECK((place(now, rig.skirt[2]) - place(rest, rig.skirt[2])).length() < 0.05 * rig.leg);   // the other leg's hardly
    for (const size_t l : {size_t(2), size_t(3)}) {
        const Vec3 hip = place(now, rig.limbs[l].upper), way = normalize(place(now, rig.limbs[l].lower) - hip);
        for (const int j : rig.skirt) {
            const Vec3 d = place(now, j) - hip;
            CHECK((d - way * dot(d, way)).length() > 0.055 * rig.leg);       // and none of it is in a thigh
        }
    }
}

TEST_CASE(a_stride_is_shortened) {
    const Person& who = adult();
    const anim::Clip& walk = *who.kit.clip("adult", "walk");
    const Real wide = anim::widestStride(who.rig(), who.bones, walk);
    CHECK(wide > 30 * DEG_TO_RAD);
    Real now = 0;
    for (int i = 0; i < 60; ++i) {
        anim::Pose pose = anim::sampleClip(who.bones, walk, walk.duration * i / 60);
        anim::shortenStride(who.rig(), who.bones, 0.5, pose);
        const std::vector<Mat4> bones = anim::worldJointMatrices(who.bones, pose);
        const std::vector<anim::Limb>& l = who.rig().limbs;
        const Vec3 a = place(bones, l[2].lower) - place(bones, l[2].upper), b = place(bones, l[3].lower) - place(bones, l[3].upper);
        now = std::max(now, std::atan2(cross(a, b).length(), dot(a, b)));
    }
    CHECK(std::abs(now - 0.5 * wide) < 0.1 * wide);
}
