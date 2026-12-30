#include "posed_character.h"

#include "anim/skinned_mesh.h"
#include "debug_draw.h"

#include <algorithm>
#include <cmath>

namespace engine {

namespace {

bool sleeps(const PosedCharacter& who, int set) { return anim::marked(who.asleep, set); }

// Which joints sleep (empty: none does)
std::vector<char> sleepingJoints(const PosedCharacter& who) {
    std::vector<char> out;
    if (who.sets == nullptr || std::find(who.asleep.begin(), who.asleep.end(), 1) == who.asleep.end()) return out;
    out.reserve(who.sets->of.size());
    for (const int set : who.sets->of) out.push_back(sleeps(who, set) ? 1 : 0);
    return out;
}

// From the skeleton's space to the world
Mat4 stands(const PosedCharacter& who) { return who.at.matrix() * Mat4::scale(who.size, who.size, who.size); }

// How much of what its lids do comes from clips with blinks of their own, 0 .. 1
Real recordedBlinks(const PosedCharacter& who, int lid, Real now) {
    Real share = 0;
    for (const anim::Playing& play : who.plays) {
        if (!play.moves(lid)) continue;
        const Real weight = play.weight(now);
        share += ((play.blinks ? 1 : 0) - share) * weight;
    }
    return share;
}

// Nothing it does would look any different at `now` than it did when last shown
bool still(const PosedCharacter& who, Real now) {
    if (who.shownAt < 0 || who.jumped) return false;
    if (now == who.shownAt) return true;   // (while editing, or paused)
    if (who.live && who.gazeRig != nullptr) return false;
    return std::all_of(who.plays.begin(), who.plays.end(), [&](const anim::Playing& p) {   // (holding its last pose)
        return p.weight(now) == p.weight(who.shownAt) && p.clip->loopTime(p.into(now)) == p.clip->loopTime(p.into(who.shownAt));
    });
}

}  // namespace

bool playMovement(PosedCharacter& who, const std::string& name, const std::vector<std::string>& sets, Real now, bool fades) {
    if (who.movements == nullptr) return false;
    const std::map<std::string, Movement>::const_iterator found = who.movements->find(name);
    if (found == who.movements->end()) return false;
    anim::Playing next;
    next.clip = found->second.clip;
    next.blinks = found->second.blinks;
    next.began = now;
    if (!sets.empty()) next.on.assign(static_cast<size_t>(who.skeleton->jointCount()), 0);
    for (const std::string& set : sets) {
        const int which = who.sets != nullptr ? who.sets->find(set) : -1;
        if (which < 0) return false;
        for (size_t j = 0; j < next.on.size(); ++j)
            if (who.sets->of[j] == which) next.on[j] = 1;
    }
    if (who.hips >= 0 && next.moves(who.hips) && !who.plays.empty()) anim::startWhere(*who.skeleton, who.plays, who.hips, now, next);
    next.fade = fades && !who.plays.empty() ? found->second.fade : 0;
    if (next.fade <= 0) who.jumped = true;
    anim::addPlaying(who.plays, std::move(next));
    return true;
}

void stopLayers(PosedCharacter& who, Real now, bool fades) {
    for (anim::Playing& play : who.plays) {
        if (play.everywhere() || play.ends >= 0) continue;
        if (!fades) play.fade = 0;
        play.ends = now;
    }
    if (!fades) who.jumped = true;
}

bool setAsleep(PosedCharacter& who, const std::string& set, bool asleep) {
    const int which = who.sets != nullptr ? who.sets->find(set) : -1;
    if (which < 0) return false;
    who.asleep.resize(who.sets->names.size(), 0);
    who.asleep[static_cast<size_t>(which)] = asleep ? 1 : 0;
    who.jumped = true;
    return true;
}

const std::vector<Mat4>& poseAt(PosedCharacter& who, Real now) {
    const anim::Skeleton& skeleton = *who.skeleton;
    const std::vector<char> asleep = sleepingJoints(who);
    anim::dropCovered(who.plays, now);

    // 1. What it plays, and the layers over it
    anim::Pose pose = anim::playedPose(skeleton, who.plays, now, asleep);
    if (who.live && who.gazeRig != nullptr) {
        const anim::GazeRules& rules = anim::gazeRules();
        // 2. Where it looks (and the way back from there, once it no longer does)
        constexpr Real kBack = 1e-4;   // (radians, and as a share: nobody sees less)
        const bool away = who.gaze.attention > kBack || std::abs(who.gaze.head.side) > kBack || std::abs(who.gaze.head.up) > kBack;
        if (who.looksAt) {
            const Vec3 target = stands(who).inverse().transformPoint(*who.looksAt);
            anim::lookAt(rules, *who.gazeRig, skeleton, &target, now, who.gaze, pose, asleep);
        } else if (away) {
            anim::lookAt(rules, *who.gazeRig, skeleton, nullptr, now, who.gaze, pose, asleep);
        } else {
            who.gaze = {};
        }
        // 3. Its blinks, last: a shut eye is shut wherever it points
        if (!who.gazeRig->lids.empty()) {
            const Real own = recordedBlinks(who, who.gazeRig->lids.front().joint, now);
            anim::shutLids(*who.gazeRig, skeleton, anim::blinkAt(rules, now, who.seed) * (1 - own), pose, asleep);
        }
    }
    who.bones = anim::worldJointMatrices(skeleton, pose);
    return who.bones;
}

std::vector<float> poseRows(PosedCharacter& who, Real now) {
    const anim::Skeleton& skeleton = *who.skeleton;
    std::vector<float> rows;
    rows.reserve(static_cast<size_t>(skeleton.jointCount()) * 12);
    anim::appendSkinRows(anim::skinningMatrices(skeleton, poseAt(who, now)), Mat4::scale(who.size, who.size, who.size),
                         static_cast<uint32_t>(skeleton.jointCount()), rows);
    return rows;
}

bool showPose(PosedCharacter& who, Real now, Renderer& renderer) {
    if (still(who, now)) return false;
    const bool cut = who.shownAt < 0 || who.jumped || leapt(who, who.shownAt, now);
    renderer.poseMeshes(who.meshes, poseRows(who, now), cut);
    who.shownAt = now;
    who.jumped = false;
    return true;
}

void drawBones(const PosedCharacter& who, DebugDraw& out) {
    const Mat4 toWorld = stands(who);
    std::vector<Mat4> bones = who.bones;
    std::vector<Vec3> colours;
    for (size_t j = 0; j < bones.size(); ++j) {
        bones[j] = toWorld * bones[j];
        const int set = who.sets != nullptr ? who.sets->of[j] : 0;
        colours.push_back(sleeps(who, set) ? Vec3(0.35, 0.35, 0.35) : setColour(set));
    }
    anim::debugDrawSkeleton(out, *who.skeleton, bones, colours);
}

Vec3 setColour(int set) {
    constexpr Real kGolden = 0.61803398875;   // steps round the colour wheel by this never come close to an earlier one
    const auto wave = [&](Real shift) { return 0.5 + 0.5 * std::cos(TAU * (set * kGolden + shift)); };
    return Vec3(wave(0), wave(1.0 / 3.0), wave(2.0 / 3.0));
}

Vec3 capsulePlace(const PosedCharacter& who, Real now) {
    Vec3 under(0, 0, 0);
    if (who.hips >= 0) under = anim::playedPlace(*who.skeleton, who.plays, who.hips, now, sleepingJoints(who)) * who.size;
    return who.at.position +
           who.at.orientation.rotate(Vec3(under.x * who.at.scale.x, who.capsuleMiddle, under.z * who.at.scale.z));
}

bool leapt(const PosedCharacter& who, Real from, Real to) {
    return std::any_of(who.plays.begin(), who.plays.end(), [&](const anim::Playing& p) {
        return p.clip->hold > 0 && from >= p.began && p.clip->rounds(p.into(from)) != p.clip->rounds(p.into(to));
    });
}

}  // namespace engine
