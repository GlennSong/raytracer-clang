#include "kit_play.h"

#include "../../hash.h"
#include "../../log.h"
#include "../procgen/person.h"   // kStrideLength, kWalkAnimMinSpeed

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

int kitBodyIndex(const std::string& name) {
    for (int b : {kKitChild, kKitElder})
        if (name == kitBodyName(b)) return b;
    return kKitAdult;
}

const char* kitBodyName(int body) {
    static const char* kNames[3] = {"adult", "child", "elder"};
    return kNames[body < 0 || body > 2 ? 0 : body];
}

Real kitBodyHeight(int body) {
    static Real heights[3] = {0, 0, 0};
    Real& h = heights[body < 0 || body > 2 ? 0 : body];
    if (h > 0) return h;
    h = standingHeight(peopleKit(), kitBodyName(body));
    return h;
}

namespace {
// THE CLIP'S OWN STRIDE (Glenn, 2026-12-11: "their feet are slidey"): the legs ran on the engine's 1.5 m a cycle,
// whatever the clip's steps were. A walk or run clip goes on the spot, so a planted foot slides back under the body
// at the speed the clip moves; that speed over one cycle is the distance a cycle covers. Measured on the left ankle
// while it is within 2 cm of its lowest (its stance), in the 1.8 m person's metres. `fallback` without the clip.
Real clipStride(int body, const char* clipName, Real fallback) {
    const CharacterKit& kit = peopleKit();
    const std::string name = kitBodyName(body);
    if (!kit.valid() || !kit.bodies.count(name)) return fallback;
    const Clip* c = kit.clip(name, clipName);
    const Skeleton& sk = kit.bodies.at(name).model.skeleton;
    const int foot = sk.find("foot.L");
    if (!c || foot < 0) return fallback;
    constexpr int kSamples = 240;
    std::vector<Vec3> at(kSamples);
    Real lowest = 1e9;
    for (int i = 0; i < kSamples; ++i) {
        const std::vector<Mat4> w = worldJointMatrices(sk, sampleClip(sk, *c, c->duration * i / kSamples));
        at[static_cast<std::size_t>(i)] = w[static_cast<std::size_t>(foot)].transformPoint(Vec3(0, 0, 0));
        lowest = std::min(lowest, at[static_cast<std::size_t>(i)].y);
    }
    const Real dt = c->duration / kSamples;
    Real back = 0, time = 0;
    for (int i = 0; i < kSamples; ++i) {
        const Vec3& p = at[static_cast<std::size_t>(i)];
        const Vec3& q = at[static_cast<std::size_t>((i + 1) % kSamples)];
        if (p.y > lowest + 0.02 || q.y > lowest + 0.02) continue;
        back += p.z - q.z;   // (forward is +Z: a planted foot goes back)
        time += dt;
    }
    Real L = fallback;
    if (time > 0.05 * c->duration && back > 0) L = back / time * c->duration * (1.8 / kitBodyHeight(body));
    LOG_INFO << "[kit] " << name << " " << clipName << " clip: " << L << " m a stride (as drawn, 1.8 m tall)";
    return L;
}
}  // namespace

Real kitStrideLength(int body) {
    static Real strides[3] = {0, 0, 0};
    Real& L = strides[body < 0 || body > 2 ? 0 : body];
    if (L <= 0) L = clipStride(body, "walk", kStrideLength);
    return L;
}

Real kitRunStrideLength(int body) {
    static Real strides[3] = {-1, -1, -1};
    Real& L = strides[body < 0 || body > 2 ? 0 : body];
    if (L < 0) L = clipStride(body, "run", 0);
    return L;
}

Real kitSprintStrideLength(int body) {
    static Real strides[3] = {-1, -1, -1};
    Real& L = strides[body < 0 || body > 2 ? 0 : body];
    if (L < 0) L = clipStride(body, "sprint", kitRunStrideLength(body));
    return L;
}

Real kitJumpShare(Real up) {
    constexpr Real kJumpUp = 4.3;   // (LocomotionTuning::jumpSpeed: what the clips are drawn for)
    return 0.5 - 0.5 * std::clamp(up / kJumpUp, Real(-1), Real(1));
}

bool kitStride(Real& stridePhase, Real& stillFor, Real speed, Real dt, int body,
               Real stride, Real runStride, KitClipTime& out, Real standAfter) {
    const bool running = runStride > 0 && speed > kKitRunFrom;
    const Real cycle = running ? runStride : stride;
    if (speed > kWalkAnimMinSpeed && cycle > 0) {
        stridePhase += speed * dt / cycle;
        stridePhase -= std::floor(stridePhase);
        stillFor = 0;
    } else {
        stillFor += dt;
    }
    if (stillFor >= standAfter) return false;
    // the engine's stride phase 0 is the legs crossing (strideSwing = 0); the clips' 0 is the left heel striking, a
    // quarter of a stride before they cross
    const char* clip = running && kitClipDuration(body, "run") > 0 ? "run" : "walk";
    Real u = stridePhase + 0.25;
    u -= std::floor(u);
    out.clip = clip;
    out.seconds = u * kitClipDuration(body, clip);
    return true;
}

KitClipTime kitIdleClip(const std::vector<std::string>& clips, Real seconds, int body, uint32_t who) {
    KitClipTime out;
    if (clips.empty()) return out;
    // the turn's length: the first loop's (the set's loops are made the same length)
    const Real first = kitClipDuration(body, clips[0]);
    const Real turn = first > 0 ? first : 5.0;
    const Real t = std::max(seconds, Real(0));
    const uint32_t k = static_cast<uint32_t>(t / turn);
    const std::string& pick = clips.size() == 1 ? clips[0] : clips[hashPair(who, k) % clips.size()];
    const Real d = kitClipDuration(body, pick);
    if (d <= 0) return out;
    out.clip = pick;
    out.seconds = std::fmod(t - turn * k, d);
    return out;
}

const std::vector<std::string>* kitWaitIdles() {
    const CharacterKit& kit = peopleKit();
    if (!kit.valid()) return nullptr;
    std::map<std::string, std::vector<std::string>>::const_iterator it = kit.idleSets.find("wait");
    return it == kit.idleSets.end() || it->second.empty() ? nullptr : &it->second;
}

bool kitAvailable() { return peopleKit().valid(); }

Real kitClipDuration(int body, const std::string& clip) {
    const CharacterKit& kit = peopleKit();
    const Clip* c = kit.valid() ? kit.clip(kitBodyName(body), clip) : nullptr;
    return c && c->duration > 0 ? c->duration : 0;
}

namespace {
std::vector<std::string>& clipNames() {
    static std::vector<std::string> names;
    return names;
}
}  // namespace

int kitClipId(const std::string& clip) {
    std::vector<std::string>& names = clipNames();
    std::vector<std::string>::iterator it = std::find(names.begin(), names.end(), clip);
    if (it != names.end()) return static_cast<int>(it - names.begin());
    names.push_back(clip);
    return static_cast<int>(names.size()) - 1;
}

const std::string& kitClipName(int id) {
    static const std::string none;
    const std::vector<std::string>& names = clipNames();
    return id >= 0 && id < static_cast<int>(names.size()) ? names[static_cast<std::size_t>(id)] : none;
}

void kitAnimTo(KitAnim& a, const KitClipTime& want, Real duration, Real dt) {
    const int id = kitClipId(want.clip);
    if (id == a.clip) {
        // on in the same clip: its time moved the short way round to the one wanted (a loop wraps; the time runs on)
        Real d = want.seconds - (duration > 0 ? std::fmod(a.t, duration) : a.t);
        if (duration > 0) d -= duration * std::floor(d / duration + 0.5);
        a.t += d;
    } else {
        // A NEW CLIP: what played fades out where it was left (a clip fading out already is dropped)
        a.from = a.clip;
        a.fromT = a.t;
        a.fade = a.clip < 0 ? 1 : 0;
        a.clip = id;
        a.t = want.seconds;
    }
    if (a.from >= 0) {
        a.fade = std::min<Real>(1, a.fade + dt / kKitBlend);
        if (a.fade >= 1) a.from = -1;
    }
}

Pose kitAnimPose(int body, const KitAnim& a) {
    const CharacterKit& kit = peopleKit();
    const std::string name = kitBodyName(body);
    std::map<std::string, CharacterKit::Body>::const_iterator b = kit.bodies.find(name);
    if (b == kit.bodies.end()) return Pose();
    const Skeleton& sk = b->second.model.skeleton;
    const Clip* c = kit.clip(name, kitClipName(a.clip));
    Pose pose = c ? sampleClip(sk, *c, a.t) : Pose::bind(sk);
    if (c && a.hard > 0 && kitClipName(a.clip) == "run") {
        // at the same moment of the stride: both loops start as the left foot strikes
        const Clip* sprint = kit.clip(name, "sprint");
        if (sprint) pose = lerpPose(pose, sampleClip(sk, *sprint, a.t / c->duration * sprint->duration), a.hard);
    }
    const Clip* from = a.from >= 0 ? kit.clip(name, kitClipName(a.from)) : nullptr;
    return from ? lerpPose(sampleClip(sk, *from, a.fromT), pose, a.fade) : pose;
}

}  // namespace anim
}  // namespace engine
