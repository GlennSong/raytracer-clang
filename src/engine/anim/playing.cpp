#include "playing.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

namespace {

// Lays one joint of a movement over what is under it
void cover(Real weight, const Transform& local, Transform& under) { under = weight >= 1 ? local : lerp(under, local, weight); }

// (a root joint's local is its place in the skeleton's space, so shifting that shifts the whole movement)
void shift(const Playing& play, const Skeleton& skeleton, int joint, Transform& local) {
    if (skeleton.joint(joint).parent >= 0) return;
    if (play.turned != 0) {
        const Quat turn = Quat::fromAxisAngle(Vec3(0, 1, 0), play.turned);
        local.position = turn.rotate(local.position);
        local.orientation = turn * local.orientation;
    }
    local.position = local.position + play.moved;
}

// Which way something faces along the ground, that faced +z at `rest`: an angle about the upright. False: up or down.
bool heading(const Mat4& now, const Mat4& rest, Real& out) {
    constexpr Real kFlat = 0.1;   // (less of its way than this along the ground, and it has no heading to speak of)
    const Mat4 turned = now * rest.inverse();
    const Vec3 ahead = turned.transformPoint(Vec3(0, 0, 1)) - turned.transformPoint(Vec3(0, 0, 0));
    out = std::atan2(ahead.x, ahead.z);
    return std::hypot(ahead.x, ahead.z) > kFlat;
}

}  // namespace

Real Playing::weight(Real now) const {
    if (fade <= 0) return ends >= 0 && now >= ends ? 0 : 1;
    const Real in = smoothstep01((now - began) / fade);
    return ends < 0 ? in : in * (1 - smoothstep01((now - ends) / fade));
}

Pose playedPose(const Skeleton& skeleton, const std::vector<Playing>& plays, Real now, const std::vector<char>& asleep) {
    Pose pose = Pose::bind(skeleton);
    for (const Playing& play : plays) {
        const Real weight = play.weight(now);
        if (weight <= 0) continue;
        std::vector<char> skip = asleep;
        if (!play.everywhere()) {
            skip.resize(static_cast<size_t>(skeleton.jointCount()), 0);
            for (int j = 0; j < skeleton.jointCount(); ++j)
                if (!play.moves(j)) skip[static_cast<size_t>(j)] = 1;
        }
        Pose over = sampleClip(skeleton, *play.clip, play.into(now), true, skip);
        for (int j = 0; j < skeleton.jointCount(); ++j) {
            const size_t at = static_cast<size_t>(j);
            if (marked(skip, j)) continue;
            shift(play, skeleton, j, over.locals[at]);
            cover(weight, over.locals[at], pose.locals[at]);
        }
    }
    return pose;
}

Mat4 playedJoint(const Skeleton& skeleton, const std::vector<Playing>& plays, int joint, Real now, const std::vector<char>& asleep) {
    Mat4 toRoot;
    for (int j = joint; j >= 0; j = skeleton.joint(j).parent) {
        Transform local = skeleton.joint(j).bindLocal;
        const bool sleeps = marked(asleep, j);
        for (const Playing& play : plays) {
            const Real weight = play.weight(now);
            if (sleeps || weight <= 0 || !play.moves(j)) continue;
            Transform over = sampleJoint(skeleton, *play.clip, j, play.into(now));
            shift(play, skeleton, j, over);
            cover(weight, over, local);
        }
        toRoot = local.matrix() * toRoot;
    }
    return toRoot;
}

Vec3 playedPlace(const Skeleton& skeleton, const std::vector<Playing>& plays, int joint, Real now, const std::vector<char>& asleep) {
    return playedJoint(skeleton, plays, joint, now, asleep).transformPoint(Vec3(0, 0, 0));
}

void startWhere(const Skeleton& skeleton, const std::vector<Playing>& plays, int joint, Real now, Playing& next) {
    next.turned = 0;
    next.moved = Vec3();
    const Real fade = next.fade;
    next.fade = 0;   // (asked for whole, not as far in as it is)
    const Mat4 rest = playedJoint(skeleton, {}, joint, now), here = playedJoint(skeleton, plays, joint, now);
    Real facing = 0, its = 0;
    if (heading(here, rest, facing) && heading(playedJoint(skeleton, {next}, joint, now), rest, its)) next.turned = facing - its;
    const Vec3 way = here.transformPoint(Vec3(0, 0, 0)) - playedPlace(skeleton, {next}, joint, now);
    next.moved = Vec3(way.x, 0, way.z);   // (how high it is stays the clip's)
    next.fade = fade;
}

void addPlaying(std::vector<Playing>& plays, Playing next) {
    const std::vector<Playing>::iterator layers =
        std::find_if(plays.begin(), plays.end(), [](const Playing& p) { return !p.everywhere(); });
    plays.insert(next.everywhere() ? layers : plays.end(), std::move(next));
}

void dropCovered(std::vector<Playing>& plays, Real now) {
    const auto hides = [&](const Playing& over, const Playing& under) {
        if (over.ends >= 0 || over.weight(now) < 1) return false;
        if (over.everywhere()) return true;
        if (under.everywhere()) return false;
        for (size_t j = 0; j < under.on.size(); ++j)
            if (under.on[j] != 0 && !over.moves(static_cast<int>(j))) return false;
        return true;
    };
    for (size_t i = plays.size(); i-- > 0;) {
        bool gone = plays[i].ends >= 0 && now >= plays[i].ends + plays[i].fade;
        for (size_t k = i + 1; k < plays.size() && !gone; ++k) gone = hides(plays[k], plays[i]);
        if (gone) plays.erase(plays.begin() + static_cast<std::ptrdiff_t>(i));
    }
}

}  // namespace anim
}  // namespace engine
