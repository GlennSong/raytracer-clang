#include "clip.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

namespace {

// The key segment holding t: index of the key at or before it, and how far toward the next (0..1).
void segment(const std::vector<Real>& times, Real t, size_t& i, Real& f) {
    if (times.size() < 2 || t <= times.front()) { i = 0; f = 0; return; }
    if (t >= times.back()) { i = times.size() - 1; f = 0; return; }
    std::vector<Real>::const_iterator it = std::upper_bound(times.begin(), times.end(), t);
    i = static_cast<size_t>(it - times.begin()) - 1;
    const Real span = times[i + 1] - times[i];
    f = span > 0 ? (t - times[i]) / span : 0;
}

Vec3 sampleVec(const std::vector<Real>& times, const std::vector<Vec3>& v, Real t) {
    size_t i;
    Real f;
    segment(times, t, i, f);
    if (f == 0 || i + 1 >= v.size()) return v[std::min(i, v.size() - 1)];
    return v[i] + (v[i + 1] - v[i]) * f;
}

Quat sampleQuat(const std::vector<Real>& times, const std::vector<Quat>& q, Real t) {
    size_t i;
    Real f;
    segment(times, t, i, f);
    if (f == 0 || i + 1 >= q.size()) return q[std::min(i, q.size() - 1)];
    return Quat::slerp(q[i], q[i + 1], f);
}

// The channel's joint at `t` on the file's clock; what it does not key stays as it is in `x`
void sampleChannel(const ClipChannel& c, Real t, Transform& x) {
    if (!c.T.empty()) x.position = sampleVec(c.tT, c.T, t);
    if (!c.R.empty()) x.orientation = sampleQuat(c.tR, c.R, t).normalized();
    if (!c.S.empty()) x.scale = sampleVec(c.tS, c.S, t);
}

bool sleeps(const std::vector<char>& asleep, int joint) {
    return joint < static_cast<int>(asleep.size()) && asleep[static_cast<size_t>(joint)] != 0;
}

}  // namespace

Real Clip::loopTime(Real seconds) const {
    Real local = std::fmod(seconds, duration + hold);
    if (local < 0) local += duration + hold;
    return std::min(local, duration);
}

long Clip::rounds(Real seconds) const { return static_cast<long>(std::floor(seconds / (duration + hold))); }

Pose sampleClip(const Skeleton& skeleton, const Clip& clip, Real seconds, bool loop, const std::vector<char>& asleep) {
    Pose pose = Pose::bind(skeleton);
    if (!clip.valid()) return pose;
    const Real t = clip.start + (loop ? clip.loopTime(seconds) : std::clamp(seconds, Real(0), clip.duration));
    for (const ClipChannel& c : clip.channels)
        if (c.joint >= 0 && c.joint < skeleton.jointCount() && !sleeps(asleep, c.joint)) sampleChannel(c, t, pose.locals[c.joint]);
    return pose;
}

Vec3 jointPlace(const Skeleton& skeleton, const Clip& clip, int joint, Real seconds, const std::vector<char>& asleep) {
    const bool plays = clip.valid();
    const Real t = plays ? clip.start + clip.loopTime(seconds) : 0;
    Mat4 toRoot;
    for (int j = joint; j >= 0; j = skeleton.joint(j).parent) {
        Transform local = skeleton.joint(j).bindLocal;
        if (plays && !sleeps(asleep, j))
            for (const ClipChannel& c : clip.channels)
                if (c.joint == j) sampleChannel(c, t, local);
        toRoot = local.matrix() * toRoot;
    }
    return Vec3(toRoot.m[0][3], toRoot.m[1][3], toRoot.m[2][3]);
}

}  // namespace anim
}  // namespace engine
