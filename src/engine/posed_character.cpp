#include "posed_character.h"

#include "anim/skinned_mesh.h"

namespace engine {

std::vector<float> poseRows(const PosedCharacter& who, Real seconds) {
    const anim::Skeleton& bones = *who.skeleton;
    const anim::Pose pose = anim::sampleClip(bones, *who.clip, who.time + seconds);
    std::vector<float> rows;
    rows.reserve(static_cast<size_t>(bones.jointCount()) * 12);
    anim::appendSkinRows(anim::skinningMatrices(bones, anim::worldJointMatrices(bones, pose)),
                         Mat4::scale(who.size, who.size, who.size), static_cast<uint32_t>(bones.jointCount()), rows);
    return rows;
}

Vec3 capsulePlace(const PosedCharacter& who, Real seconds) {
    Vec3 under(0, 0, 0);
    if (who.hips >= 0) under = anim::jointPlace(*who.skeleton, *who.clip, who.hips, who.time + seconds) * who.size;
    return who.at.position +
           who.at.orientation.rotate(Vec3(under.x * who.at.scale.x, who.capsuleMiddle, under.z * who.at.scale.z));
}

bool showPose(PosedCharacter& who, Real seconds, Renderer& renderer) {
    const Real moment = who.clip->loopTime(who.time + seconds);
    if (moment == who.shownTime) return false;   // (while editing, paused, or holding its last pose)
    const long round = who.clip->rounds(who.time + seconds);
    const bool cut = who.shownTime < 0 || (round != who.shownRound && who.clip->hold > 0);
    renderer.poseMeshes(who.meshes, poseRows(who, seconds), cut);
    who.shownTime = moment;
    who.shownRound = round;
    return true;
}

}  // namespace engine
