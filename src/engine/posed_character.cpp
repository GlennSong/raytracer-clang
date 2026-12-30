#include "posed_character.h"

#include "anim/skinned_mesh.h"
#include "debug_draw.h"

#include <algorithm>
#include <cmath>

namespace engine {

namespace {

bool sleeps(const PosedCharacter& who, int set) {
    return set >= 0 && set < static_cast<int>(who.asleep.size()) && who.asleep[static_cast<size_t>(set)] != 0;
}

// Which joints sleep, as sampleClip takes them (empty: none does)
std::vector<char> sleepingJoints(const PosedCharacter& who) {
    std::vector<char> out;
    if (who.sets == nullptr || std::find(who.asleep.begin(), who.asleep.end(), 1) == who.asleep.end()) return out;
    out.reserve(who.sets->of.size());
    for (const int set : who.sets->of) out.push_back(sleeps(who, set) ? 1 : 0);
    return out;
}

// Where each bone is, in the skeleton's own space
std::vector<Mat4> bonesAt(const PosedCharacter& who, Real seconds) {
    return anim::worldJointMatrices(
        *who.skeleton, anim::sampleClip(*who.skeleton, *who.clip, who.time + seconds, true, sleepingJoints(who)));
}

}  // namespace

bool setAsleep(PosedCharacter& who, const std::string& set, bool asleep) {
    const int which = who.sets != nullptr ? who.sets->find(set) : -1;
    if (which < 0) return false;
    who.asleep.resize(who.sets->names.size(), 0);
    who.asleep[static_cast<size_t>(which)] = asleep ? 1 : 0;
    return true;
}

Vec3 setColour(int set) {
    constexpr Real kGolden = 0.61803398875;   // steps round the colour wheel by this never come close to an earlier one
    const auto wave = [&](Real shift) { return 0.5 + 0.5 * std::cos(TAU * (set * kGolden + shift)); };
    return Vec3(wave(0), wave(1.0 / 3.0), wave(2.0 / 3.0));
}

void drawBones(const PosedCharacter& who, Real seconds, DebugDraw& out) {
    const Mat4 stands = who.at.matrix() * Mat4::scale(who.size, who.size, who.size);
    std::vector<Mat4> bones = bonesAt(who, seconds);
    std::vector<Vec3> colours;
    for (size_t j = 0; j < bones.size(); ++j) {
        bones[j] = stands * bones[j];
        const int set = who.sets != nullptr ? who.sets->of[j] : 0;
        colours.push_back(sleeps(who, set) ? Vec3(0.35, 0.35, 0.35) : setColour(set));
    }
    anim::debugDrawSkeleton(out, *who.skeleton, bones, colours);
}

std::vector<float> poseRows(const PosedCharacter& who, Real seconds) {
    const anim::Skeleton& bones = *who.skeleton;
    std::vector<float> rows;
    rows.reserve(static_cast<size_t>(bones.jointCount()) * 12);
    anim::appendSkinRows(anim::skinningMatrices(bones, bonesAt(who, seconds)),
                         Mat4::scale(who.size, who.size, who.size), static_cast<uint32_t>(bones.jointCount()), rows);
    return rows;
}

Vec3 capsulePlace(const PosedCharacter& who, Real seconds) {
    Vec3 under(0, 0, 0);
    if (who.hips >= 0)
        under = anim::jointPlace(*who.skeleton, *who.clip, who.hips, who.time + seconds, sleepingJoints(who)) * who.size;
    return who.at.position +
           who.at.orientation.rotate(Vec3(under.x * who.at.scale.x, who.capsuleMiddle, under.z * who.at.scale.z));
}

bool showPose(PosedCharacter& who, Real seconds, Renderer& renderer) {
    const Real moment = who.clip->loopTime(who.time + seconds);
    const bool same = who.asleep == who.shownAsleep;
    if (moment == who.shownTime && same) return false;   // (while editing, paused, or holding its last pose)
    const long round = who.clip->rounds(who.time + seconds);
    const bool cut = who.shownTime < 0 || !same || (round != who.shownRound && who.clip->hold > 0);
    renderer.poseMeshes(who.meshes, poseRows(who, seconds), cut);
    who.shownTime = moment;
    who.shownAsleep = who.asleep;
    who.shownRound = round;
    return true;
}

}  // namespace engine
