#ifndef RAYTRACER_ENGINE_ANIM_LANDING_H
#define RAYTRACER_ENGINE_ANIM_LANDING_H

#include "clip.h"
#include "limbs.h"

#include <vector>

namespace engine {
namespace anim {

// WHERE A BORROWED MOVEMENT'S HANDS AND FEET LAND (ADR-0825). Turns alone (fit.h) leave a foot above or under the floor and
// a hand beside the hip it rests on, because the two bodies have other lengths and widths. This puts them right in each
// pose as the clip is fitted, so it costs nothing while the clip plays.
struct BodyShape {
    LimbRig limbs;
    // Its skin round the body, the head and the thighs, at the same places on every body: n of one is n of another. One
    // with no joint: there is no skin there.
    std::vector<BodyPoint> skin;
};
BodyShape bodyShape(const RigTable& table, const RoleMap& roles, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes);

// `pose` is `theirs` as the fit has it on the new body. Each foot goes as high over the floor as theirs is, by the length
// of the legs, the hips with the one that stands; a palm close to their body goes as close to the same place on this one.
void land(const BodyShape& from, const Skeleton& fromSkeleton, const Pose& theirs, const BodyShape& to, const Skeleton& skeleton, Pose& pose);

// The furthest its thighs open in the clip (radians)
Real widestStride(const LimbRig& rig, const Skeleton& skeleton, const Clip& clip);
// The thighs swung only `by` times as far from rest, and the feet as far out from under the hips
void shortenStride(const LimbRig& rig, const Skeleton& skeleton, Real by, Pose& pose);

}  // namespace anim
}  // namespace engine

#endif
