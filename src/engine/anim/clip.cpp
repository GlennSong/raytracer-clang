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

}  // namespace

Pose sampleClip(const Skeleton& skeleton, const Clip& clip, Real seconds, bool loop) {
    Pose pose = Pose::bind(skeleton);
    if (!clip.valid()) return pose;
    Real local = seconds;
    if (loop) {
        local = std::fmod(seconds, clip.duration);
        if (local < 0) local += clip.duration;
    } else {
        local = std::clamp(seconds, Real(0), clip.duration);
    }
    const Real t = clip.start + local;
    for (const ClipChannel& c : clip.channels) {
        if (c.joint < 0 || c.joint >= skeleton.jointCount()) continue;
        Transform& x = pose.locals[c.joint];
        if (!c.T.empty()) x.position = sampleVec(c.tT, c.T, t);
        if (!c.R.empty()) x.orientation = sampleQuat(c.tR, c.R, t).normalized();
        if (!c.S.empty()) x.scale = sampleVec(c.tS, c.S, t);
    }
    return pose;
}

}  // namespace anim
}  // namespace engine
