#include "limbs.h"

#include "../block_body.h"
#include "skinned_mesh.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

namespace {

const Vec3 kUp(0, 1, 0);

// The way a limb's hinge points now: it turns with the upper half
Vec3 hingeNow(const LimbRig& rig, const Limb& limb, const std::vector<Quat>& turns) {
    const size_t u = static_cast<size_t>(limb.upper);
    return (turns[u] * rig.rest[u].inverse()).rotate(limb.hinge);
}

}  // namespace

Vec3 placeOf(const std::vector<Mat4>& bones, int joint) { return bones[static_cast<size_t>(joint)].transformPoint(Vec3(0, 0, 0)); }

Quat hingedFrame(const Vec3& x, const Vec3& z) {
    const Vec3 a = normalize(x);
    return frameOf(a, cross(normalize(z - a * dot(z, a)), a));
}

void turnTo(const Skeleton& skeleton, int joint, const Quat& to, Pose& pose) {
    turnJoint(skeleton, joint, to * jointTurns(skeleton, pose)[static_cast<size_t>(joint)].inverse(), pose);
}

void slideJoint(const Skeleton& skeleton, int joint, const Vec3& by, Pose& pose) {
    const int over = skeleton.joint(joint).parent;
    const Quat above = over < 0 ? Quat() : jointTurns(skeleton, pose)[static_cast<size_t>(over)];
    Vec3& at = pose.locals[static_cast<size_t>(joint)].position;
    at = at + above.inverse().rotate(by);
}

Real legRoom(const Limb& limb, const std::vector<Mat4>& bones, const Vec3& goal) {
    constexpr Real kStretched = 0.998; // (of the leg: a knee is never quite straight)
    const Vec3 hip = placeOf(bones, limb.upper), knee = placeOf(bones, limb.lower), ankle = placeOf(bones, limb.end);
    const Real reach = std::max(kStretched * ((knee - hip).length() + (ankle - knee).length()), (ankle - hip).length());
    const Real aside = Vec3(goal.x - hip.x, 0, goal.z - hip.z).lengthSquared();
    return goal.y + std::sqrt(std::max(reach * reach - aside, Real(0))) - hip.y;
}

LimbRig limbRig(const RigTable& table, const RoleMap& roles, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes) {
    LimbRig rig;
    rig.hips = roles.joint(table, "hips");
    rig.rest = jointTurns(skeleton, Pose::bind(skeleton));
    const std::vector<Mat4> bones = skeleton.bindWorld();

    for (const RigTable::LimbRule& rule : table.limbs) {
        Limb limb;
        limb.upper = roles.joint(table, rule.upper);
        limb.lower = roles.joint(table, rule.lower);
        limb.end = roles.joint(table, rule.end);
        if (limb.upper < 0 || limb.lower < 0 || limb.end < 0) continue;
        limb.leg = rule.leg;
        limb.least = rule.least * DEG_TO_RAD;
        limb.most = rule.most * DEG_TO_RAD;
        const Vec3 down = normalize(placeOf(bones, limb.lower) - placeOf(bones, limb.upper));
        // (they face +z: a knee folds the shin back, an elbow the forearm forward)
        limb.hinge = normalize(cross(down, Vec3(0, 0, limb.leg ? -1 : 1)));
        if (limb.leg) rig.leg = std::max(rig.leg, placeOf(bones, limb.upper).y);
        rig.limbs.push_back(limb);
    }

    // The skin of each hand and foot. A bone past them (a finger, the end of the toes) counts as the one it hangs from.
    using Skin = SkinPoint;
    std::vector<std::vector<Skin>> ends(rig.limbs.size());
    std::vector<int> whose(static_cast<size_t>(skeleton.jointCount()), -1);
    for (int j = 0; j < skeleton.jointCount(); ++j) {
        const int parent = skeleton.joint(j).parent;
        if (parent >= 0) whose[static_cast<size_t>(j)] = whose[static_cast<size_t>(parent)];
        for (size_t l = 0; l < rig.limbs.size(); ++l)
            if (rig.limbs[l].end == j) whose[static_cast<size_t>(j)] = static_cast<int>(l);
    }
    for (const Skin& s : restSkin(skeleton, meshes))
        if (whose[static_cast<size_t>(s.joint)] >= 0) ends[static_cast<size_t>(whose[static_cast<size_t>(s.joint)])].push_back(s);
    for (size_t l = 0; l < rig.limbs.size(); ++l) {
        Limb& limb = rig.limbs[l];
        const auto fixed = [&](const Vec3& at, int joint) { return BodyPoint{joint, bones[static_cast<size_t>(joint)].inverse().transformPoint(at)}; };
        if (limb.leg) {
            // what touches the ground: the rearmost, the foremost and the outermost points of what is lowest
            constexpr Real kTouches = 0.015;   // (of the leg)
            std::vector<Skin> low;
            Real floor = 1e9;
            for (const Skin& s : ends[l]) floor = std::min(floor, s.at.y);
            for (const Skin& s : ends[l])
                if (s.at.y < floor + kTouches * rig.leg) low.push_back(s);
            if (low.empty()) low.push_back({Vec3(placeOf(bones, limb.end).x, 0, placeOf(bones, limb.end).z), limb.end});
            const auto furthest = [&](const Vec3& way) {
                const Skin& s = *std::max_element(low.begin(), low.end(), [&](const Skin& a, const Skin& b) { return dot(a.at, way) < dot(b.at, way); });
                limb.sole.push_back(fixed(Vec3(s.at.x, floor, s.at.z), s.joint));
            };
            for (const Vec3& way : {Vec3(0, 0, -1), Vec3(0, 0, 1), Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(1, 0, 1), Vec3(-1, 0, 1)}) furthest(way);
        } else {
            // the palm looks across the forearm, down as far as that lets it
            const Vec3 wrist = placeOf(bones, limb.end), along = normalize(wrist - placeOf(bones, limb.lower));
            const Vec3 out = normalize(along * along.y - kUp);
            Real far = 0, thick = 0;
            for (const Skin& s : ends[l])
                if (s.joint == limb.end) far = std::max(far, dot(s.at - wrist, along));
            for (const Skin& s : ends[l])
                if (s.joint == limb.end && dot(s.at - wrist, along) > 0.3 * far) thick = std::max(thick, dot(s.at - wrist, out));
            limb.palm = fixed(wrist + along * (0.6 * far) + out * thick, limb.end);
            limb.palmOut = rig.rest[static_cast<size_t>(limb.end)].inverse().rotate(out);
        }
    }
    return rig;
}

Real limbFold(const LimbRig& rig, const Limb& limb, const std::vector<Mat4>& bones, const std::vector<Quat>& turns) {
    const Vec3 a = normalize(placeOf(bones, limb.lower) - placeOf(bones, limb.upper)), b = normalize(placeOf(bones, limb.end) - placeOf(bones, limb.lower));
    return std::atan2(dot(cross(a, b), hingeNow(rig, limb, turns)), dot(a, b));
}

void limitFolds(const LimbRig& rig, const Skeleton& skeleton, Pose& pose, const std::vector<char>& asleep) {
    constexpr Real kOver = 1e-3;
    const std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    const std::vector<Quat> turns = jointTurns(skeleton, pose);
    for (const Limb& limb : rig.limbs) {   // (none hangs from another)
        if (marked(asleep, limb.lower)) continue;
        Real fold = limbFold(rig, limb, bones, turns);
        // (folded past its own upper half reads as bent far backwards: it goes back to whichever end of its range is nearer)
        if (fold < (limb.least + limb.most) / 2 - PI) fold += TAU;
        const Real kept = std::clamp(fold, limb.least, limb.most);
        if (std::abs(kept - fold) > kOver) turnJoint(skeleton, limb.lower, Quat::fromAxisAngle(hingeNow(rig, limb, turns), kept - fold), pose);
    }
}

void bringEnd(const LimbRig& rig, const Limb& limb, const Skeleton& skeleton, const Vec3& end, Pose& pose) {
    std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    const std::vector<Quat> turns = jointTurns(skeleton, pose);
    const Vec3 root = placeOf(bones, limb.upper), middle = placeOf(bones, limb.lower), tip = placeOf(bones, limb.end);
    const Vec3 a = middle - root, b = tip - middle;

    // 1. Folded until it is as long as the way there. (A limb that is past straight stays so, inside its limit.)
    constexpr Real kStraight = 0.05;   // (radians: nearer than this the fold itself does not say about which axis)
    const Real was = limbFold(rig, limb, bones, turns);
    const Real side = was < 0 ? -1 : 1, bent = std::atan2(cross(a, b).length(), dot(a, b));
    const Vec3 axis = bent > kStraight ? normalize(cross(a, b)) * side : hingeNow(rig, limb, turns);
    const Real now = bent > kStraight ? bent * side : was;
    Real fold = foldToSpan(a.length(), b.length(), (end - root).length());
    fold = side < 0 && -fold >= limb.least ? -fold : std::min(fold, limb.most);
    turnJoint(skeleton, limb.lower, Quat::fromAxisAngle(axis, fold - now), pose);

    // 2. ...and the whole of it swung round to there. (Quat::between leaves a quarter of a degree, 4 mm at a foot)
    bones = worldJointMatrices(skeleton, pose);
    const Vec3 from = placeOf(bones, limb.end) - root, to = end - root, across = cross(from, to);
    if (across.lengthSquared() > 0) turnJoint(skeleton, limb.upper, Quat::fromAxisAngle(normalize(across), std::atan2(across.length(), dot(from, to))), pose);
    turnTo(skeleton, limb.end, turns[static_cast<size_t>(limb.end)], pose);
}

Real soleHeight(const Limb& leg, const std::vector<Mat4>& bones) {
    Real low = 1e9;
    for (const BodyPoint& p : leg.sole) low = std::min(low, p.in(bones).y);
    return low;
}

std::vector<Vec3> footProbes(const LimbRig& rig, const std::vector<Mat4>& bones) {
    std::vector<Vec3> out;
    for (const Limb& limb : rig.limbs)
        if (limb.leg)
            for (size_t k = 0; k < 2; ++k) out.push_back(limb.sole[k].in(bones));
    return out;
}

void standOn(const StanceRules& rules, const LimbRig& rig, const Skeleton& skeleton, const std::vector<Footing>& ground, Real now,
             Stance& stance, Pose& pose) {
    constexpr Real kFlat = 1e-3;       // (metres, and of the slope: floors are not level to the last bit)
    constexpr Real kLongest = 0.4;     // (s: longer than this between two pictures and the time has jumped)
    const Real dt = now - stance.last;
    const bool glides = stance.last >= 0 && dt >= 0 && dt <= kLongest && stance.rise.size() == rig.limbs.size();
    const Real part = glides ? 1 - std::exp(-dt * rules.settle) : Real(1);
    stance.last = now;
    stance.rise.resize(rig.limbs.size(), 0);
    stance.out.resize(rig.limbs.size(), kUp);

    const std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    const std::vector<Quat> turns = jointTurns(skeleton, pose);
    struct Foot {
        size_t limb;
        Vec3 middle;       // under it
        Real above, down;  // how far the clip has it off the flat, and 1: standing .. 0: in the air
        Vec3 ankle;        // where that goes
        Quat turn;
    };
    std::vector<Foot> feet;
    bool flat = true;
    for (size_t l = 0, probe = 0; l < rig.limbs.size(); ++l) {
        const Limb& limb = rig.limbs[l];
        if (!limb.leg) continue;
        Foot foot;
        foot.limb = l;
        foot.middle = (limb.sole[0].in(bones) + limb.sole[1].in(bones)) * 0.5;
        foot.above = soleHeight(limb, bones);
        foot.down = 1 - smoothstep(Real(0), rules.lifted * rig.leg, foot.above);
        // the higher of the grounds under its heel and its toes: a foot half on a step stands on the step
        Real rise = 0;
        Vec3 out = kUp;
        bool any = false;
        for (size_t k = 0; k < 2; ++k, ++probe) {
            if (probe >= ground.size() || !ground[probe].found) continue;
            const Real here = ground[probe].under(foot.middle);
            if (any && here <= rise) continue;
            any = true;
            rise = here;
            out = ground[probe].out;
        }
        rise = std::clamp(rise, -rules.drop * rig.leg, rules.step * rig.leg);
        if (std::abs(rise) < kFlat && (out - kUp).length() < kFlat) {
            rise = 0;
            out = kUp;
        }
        stance.rise[l] += (rise - stance.rise[l]) * part;
        stance.out[l] = normalize(stance.out[l] + (out - stance.out[l]) * part);
        if (std::abs(stance.rise[l]) < kFlat * 0.1 && rise == 0) stance.rise[l] = 0;
        if ((stance.out[l] - out).length() < kFlat * 0.1) stance.out[l] = out;
        flat = flat && stance.rise[l] == 0 && (stance.out[l] - kUp).lengthSquared() <= 0;
        feet.push_back(foot);
    }
    if (flat || feet.empty() || rig.hips < 0) return;

    // Each foot: along the ground as far as an ankle turns, its lowest point as far above it as it was above the flat
    for (Foot& foot : feet) {
        const Limb& limb = rig.limbs[foot.limb];
        const Vec3 out = stance.out[foot.limb], was = placeOf(bones, limb.end);
        const Vec3 across = cross(kUp, out);
        const Real slope = std::atan2(across.length(), out.y);
        foot.turn = slope > 0 ? Quat::fromAxisAngle(normalize(across), std::min(slope, rules.ankle * DEG_TO_RAD) * foot.down) : Quat();
        foot.ankle = was + kUp * stance.rise[foot.limb];
        const Footing plane{true, Vec3(foot.middle.x, stance.rise[foot.limb], foot.middle.z), out};
        Real clear = 1e9;
        for (const BodyPoint& p : limb.sole) {
            const Vec3 at = foot.ankle + foot.turn.rotate(p.in(bones) - was);
            clear = std::min(clear, at.y - plane.under(at));
        }
        foot.ankle.y += foot.above - clear;
    }

    // The hips go with the lower of the feet that stand, and lower still where a leg would not reach
    const auto counts = [&](const Foot& foot) {
        Real others = 0;
        for (const Foot& f : feet)
            if (f.limb != foot.limb) others += stance.rise[f.limb] / static_cast<Real>(std::max<size_t>(feet.size() - 1, 1));
        return others + (stance.rise[foot.limb] - others) * foot.down;
    };
    Real shift = 1e9;
    for (const Foot& foot : feet) shift = std::min(shift, counts(foot));
    for (const Foot& foot : feet) shift = std::min(shift, legRoom(rig.limbs[foot.limb], bones, foot.ankle));
    shift = std::max(shift, -rules.drop * rig.leg);
    slideJoint(skeleton, rig.hips, kUp * shift, pose);

    for (const Foot& foot : feet) {
        const Limb& limb = rig.limbs[foot.limb];
        bringEnd(rig, limb, skeleton, foot.ankle, pose);
        turnTo(skeleton, limb.end, foot.turn * turns[static_cast<size_t>(limb.end)], pose);
    }
}

Real layHand(const LimbRig& rig, const Limb& arm, const Skeleton& skeleton, const Vec3& at, const Vec3& out, Real weight, Pose& pose) {
    const std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    const Quat was = jointTurns(skeleton, pose)[static_cast<size_t>(arm.end)];
    const Quat there = Quat::between(was.rotate(arm.palmOut), out * -1.0) * was;
    const Vec3 wrist = placeOf(bones, arm.end), goes = at - there.rotate(arm.palm.at);
    const Vec3 root = placeOf(bones, arm.upper), elbow = placeOf(bones, arm.lower);
    const Real takes = (goes - root).length() / ((elbow - root).length() + (wrist - elbow).length());
    if (weight <= 0) return takes;
    bringEnd(rig, arm, skeleton, wrist + (goes - wrist) * weight, pose);
    turnTo(skeleton, arm.end, Quat::slerp(was, there, weight), pose);
    return takes;
}

// (The rule and its lengths are the phone app's, `dressed` in its Pose.swift; as shares of her leg here.)
void carrySkirt(const LimbRig& rig, const Skeleton& skeleton, const Pose& was, Pose& pose) {
    constexpr Real kAbove = 0.029, kOver = 0.053;   // it begins to follow this far above the hip joints, and does wholly over this length
    constexpr Real kSides = 0.8;                    // how sharply it is one leg's or the other's, across the hips
    constexpr Real kThick = 0.082;                  // nothing further than this from a thigh's middle is pushed away from it
    if (rig.skirt.empty() || rig.hips < 0) return;
    struct Thigh {
        Transform was, now;
        Vec3 down, goes;   // the way it points
    };
    std::vector<Thigh> thighs;   // all in the space of the hips, which both thighs and skirt hang from
    bool moved = false;
    for (const Limb& limb : rig.limbs) {
        if (!limb.leg || skeleton.joint(limb.upper).parent != rig.hips) continue;
        const size_t j = static_cast<size_t>(limb.upper);
        const Vec3 knee = skeleton.joint(limb.lower).bindLocal.position;
        thighs.push_back({was.locals[j], pose.locals[j], normalize(was.locals[j].orientation.rotate(knee)), normalize(pose.locals[j].orientation.rotate(knee))});
        moved = moved || std::abs(thighs.back().was.orientation.dot(thighs.back().now.orientation)) < 1 - 1e-9;
    }
    if (thighs.size() != 2 || !moved) return;
    const Vec3 middle = (thighs[0].was.position + thighs[1].was.position) * 0.5, across = thighs[0].was.position - thighs[1].was.position;
    const auto carried = [](const Thigh& t, const Vec3& p) { return t.now.position + t.now.orientation.rotate(t.was.orientation.inverse().rotate(p - t.was.position)); };
    // From the line down the middle of a thigh, straight out to `p` (above the joint: from the joint)
    const auto from = [](const Vec3& p, const Vec3& hip, const Vec3& way) { return p - hip - way * std::max(dot(p - hip, way), Real(0)); };
    for (const int j : rig.skirt) {
        if (skeleton.joint(j).parent != rig.hips) continue;
        const Transform& old = was.locals[static_cast<size_t>(j)];
        const Vec3 p = old.position;
        const Real first = smoothstep01(0.5 + kSides * dot(p - middle, across) / across.lengthSquared());   // how much it is the first leg's
        const Real below = dot(p - thighs[0].was.position, thighs[0].down) * first + dot(p - thighs[1].was.position, thighs[1].down) * (1 - first);
        const Real follows = smoothstep01((below / rig.leg + kAbove) / kOver);
        Vec3 at = p + ((carried(thighs[0], p) - p) * first + (carried(thighs[1], p) - p) * (1 - first)) * follows;
        for (int round = 0; round < 2; ++round)
            for (const Thigh& t : thighs) {
                const Vec3 out = from(at, t.now.position, t.goes);
                const Real far = out.length(), keep = std::min(from(p, t.was.position, t.down).length(), kThick * rig.leg);
                if (far < keep && far > 0) at = at + out * ((keep - far) / far);
            }
        const auto spin = [](const Thigh& t) { return t.now.orientation * t.was.orientation.inverse(); };
        Transform& local = pose.locals[static_cast<size_t>(j)];
        local.position = at;
        local.orientation = (Quat::slerp(Quat(), Quat::slerp(spin(thighs[1]), spin(thighs[0]), first), follows) * old.orientation).normalized();
    }
}

}  // namespace anim
}  // namespace engine
