#include "footwork.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

namespace {

// Where that part has a point of the clip's, and how far it is turned
struct Placed {
    Vec3 at;
    Real turn = 0;
};
Placed placed(const Footwork::Part& part, const Standing& to, const Vec3& p, Real now) {
    const Real way = part.way(now);
    const Vec3 was = part.held ? part.held->ankle : part.from.place(p);
    return {was + (to.place(p) - was) * way, part.from.turn + (to.turn - part.from.turn) * way};
}

// The part goes on to somewhere else from where it is now
void leave(Footwork::Part& part, const Standing& to, const Vec3& p, Real now, Real since, Real over) {
    const Placed is = placed(part, to, p, now);
    part.from.turn = is.turn;
    part.from.by = is.at - part.from.turned().rotate(p);
    part.since = since;
    part.over = over;
    part.held.reset();
}

}  // namespace

Real Footwork::Part::way(Real now) const { return over > 0 ? smoothstep01(std::clamp((now - since) / over, Real(0), Real(1))) : Real(1); }

bool Footwork::under(Real now) const {
    return std::any_of(feet.begin(), feet.end(), [&](const Part& p) { return now < p.since + p.over; });
}

void stepTo(Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, const Pose& pose, const Standing& to, size_t first, Real now, Real over, bool holds) {
    const std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    Pose is = pose;
    standAt(footwork, rig, skeleton, now, is);
    const std::vector<Mat4> there = worldJointMatrices(skeleton, is);
    const std::vector<Quat> turns = jointTurns(skeleton, is);
    footwork.feet.resize(rig.limbs.size());
    Real since = now + over;
    for (size_t l = 0; l < rig.limbs.size(); ++l) {
        const Limb& limb = rig.limbs[l];
        if (!limb.leg) continue;
        leave(footwork.feet[l], footwork.to, placeOf(bones, limb.end), now, l == first ? now : since, over);
        if (l == first) continue;
        if (holds) footwork.feet[l].held = Footwork::Part::Held{placeOf(there, limb.end), turns[static_cast<size_t>(limb.end)]};
        since += over;
    }
    leave(footwork.hips, footwork.to, placeOf(bones, rig.hips), now, now, since - now);
    footwork.to = to;
}

Vec3 hipsAt(const Footwork& footwork, const Vec3& clip, Real now) {
    return footwork.moved() ? placed(footwork.hips, footwork.to, clip, now).at : clip;
}

void moveBy(const Standing& by, const LimbRig& rig, const Skeleton& skeleton, Pose& pose) {
    const Vec3 hips = placeOf(worldJointMatrices(skeleton, pose), rig.hips);
    turnJoint(skeleton, rig.hips, by.turned(), pose);
    slideJoint(skeleton, rig.hips, by.place(hips) - hips, pose);
}

void feetAs(const Pose& where, const LimbRig& rig, const Skeleton& skeleton, Pose& pose) {
    const std::vector<Mat4> bones = worldJointMatrices(skeleton, where);
    const std::vector<Quat> turns = jointTurns(skeleton, where);
    for (const Limb& limb : rig.limbs) {
        if (!limb.leg) continue;
        bringEnd(rig, limb, skeleton, placeOf(bones, limb.end), pose);
        turnTo(skeleton, limb.end, turns[static_cast<size_t>(limb.end)], pose);
    }
}

void joinAt(Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, const Pose& is, const Pose& clip, Real turns, Real now, Real over) {
    const std::vector<Mat4> there = worldJointMatrices(skeleton, is), bones = worldJointMatrices(skeleton, clip);
    const size_t hips = static_cast<size_t>(rig.hips);
    const auto heading = [&](const Pose& pose) {
        const Vec3 ahead = (jointTurns(skeleton, pose)[hips] * rig.rest[hips].inverse()).rotate(Vec3(0, 0, 1));
        return std::atan2(ahead.x, ahead.z);
    };
    Real turned = heading(is) - heading(clip);
    turned = std::atan2(std::sin(turned), std::cos(turned));
    // Turned so, the clip has each part where it is
    const auto from = [&](int joint) {
        Standing s;
        s.turn = turned;
        s.by = placeOf(there, joint) - s.turned().rotate(placeOf(bones, joint));
        return s;
    };
    footwork.feet.assign(rig.limbs.size(), {});
    Real since = now;
    for (size_t l = 0; l < rig.limbs.size(); ++l) {
        if (!rig.limbs[l].leg) continue;
        footwork.feet[l] = {from(rig.limbs[l].end), since, over};
        since += over;
    }
    footwork.hips = {from(rig.hips), now, since - now};
    footwork.to.turn = turned - std::clamp(turned, -turns, turns);
    const Vec3 slid = placeOf(there, rig.hips) - footwork.to.turned().rotate(placeOf(bones, rig.hips));
    footwork.to.by = Vec3(slid.x, 0, slid.z);
}

void turnBy(Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, const Pose& clip, Real by, Real now, Real over) {
    const Vec3 hips = placeOf(worldJointMatrices(skeleton, clip), rig.hips), is = footwork.to.place(hips);
    Standing to;
    to.turn = footwork.to.turn + by;
    const Vec3 slid = is - to.turned().rotate(hips);
    to.by = Vec3(slid.x, footwork.to.by.y, slid.z);
    // (turning left, the left foot goes first: it opens the way)
    size_t first = rig.limbs.size();
    for (size_t l = 0; l < rig.limbs.size(); ++l) {
        const Limb& limb = rig.limbs[l];
        if (limb.leg && (first == rig.limbs.size() || (limb.sole.front().in(skeleton.bindWorld()).x > 0) == (by > 0))) first = l;
    }
    stepTo(footwork, rig, skeleton, clip, to, first, now, over);
}

bool turnBack(Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, const Pose& clip, Real turns, Real now, Real over) {
    if (footwork.to.turn == 0 || footwork.under(now) || turns <= 0) return false;
    turnBy(footwork, rig, skeleton, clip, -std::clamp(footwork.to.turn, -turns, turns), now, over);
    return true;
}

void standAt(const Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, Real now, Pose& pose) {
    if (!footwork.moved() || rig.hips < 0) return;
    const std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    const std::vector<Quat> turns = jointTurns(skeleton, pose);
    const Vec3 up(0, 1, 0), hips = placeOf(bones, rig.hips);
    const Placed goes = placed(footwork.hips, footwork.to, hips, now);
    turnJoint(skeleton, rig.hips, Quat::fromAxisAngle(up, goes.turn), pose);
    slideJoint(skeleton, rig.hips, goes.at - hips, pose);
    if (!footwork.under(now)) return;

    const std::vector<Mat4> there = worldJointMatrices(skeleton, pose);
    struct Foot {
        const Limb* limb;
        Vec3 ankle;
        Quat turn;
    };
    std::vector<Foot> feet;
    Real shift = 0;
    for (size_t l = 0; l < footwork.feet.size(); ++l) {
        const Limb& limb = rig.limbs[l];
        if (!limb.leg) continue;
        const Footwork::Part& part = footwork.feet[l];
        Placed at = placed(part, footwork.to, placeOf(bones, limb.end), now);
        const Real gone = std::clamp((now - part.since) / part.over, Real(0), Real(1));
        at.at = at.at + up * (footwork.lift * std::sin(PI * gone));
        const Quat clip = turns[static_cast<size_t>(limb.end)];
        feet.push_back({&limb, at.at, part.held ? Quat::slerp(part.held->turned, footwork.to.turned() * clip, part.way(now)) : Quat::fromAxisAngle(up, at.turn) * clip});
        shift = std::min(shift, legRoom(limb, there, at.at));
    }
    slideJoint(skeleton, rig.hips, up * shift, pose);
    for (const Foot& foot : feet) {
        bringEnd(rig, *foot.limb, skeleton, foot.ankle, pose);
        turnTo(skeleton, foot.limb->end, foot.turn, pose);
    }
}

}  // namespace anim
}  // namespace engine
