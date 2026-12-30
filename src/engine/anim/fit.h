#ifndef RAYTRACER_ENGINE_ANIM_FIT_H
#define RAYTRACER_ENGINE_ANIM_FIT_H

#include "clip.h"
#include "rig_roles.h"

#include <functional>
#include <vector>

namespace engine {
namespace anim {

// A MOVEMENT MADE FOR ONE BODY, ON ANOTHER (ADR-0824): how two skeletons go together, by role. Both must face the same way
// at rest. Which bones are lined up first and what sizes go by is rigs.lua's (`rigs.fits`, RigTable::lineUp and sizes).
struct Fit {
    struct Bone {
        int turnsWith = -1;       // the other body's joint it turns as; -1: it stays as it is
        Quat rest;                // ...its own turn when that one is not turned at all
        int slidesWith = -1;      // the other body's joint it slides as; -1: it keeps its place
        Real size = 1;            // ...and how much further than that one
    };
    std::vector<Bone> bones;      // one a joint of the new body

    bool valid() const { return !bones.empty(); }
};
// Invalid when either lacks a role it must have
Fit fitBetween(const RigTable& table, const Skeleton& from, const RoleMap& fromRoles, const Skeleton& to, const RoleMap& toRoles);

// `pose` of the one, on the other. What the fit does not reach is as in `base`, a pose of the new body.
Pose fitPose(const Fit& fit, const Skeleton& from, const Pose& pose, const Skeleton& to, const Pose& base);
// The whole clip, keyed wherever the old one was. `after`: what is done to each pose once it is fitted, given the one it
// came from (landing.h).
Clip fitClip(const Fit& fit, const Skeleton& from, const Clip& clip, const Skeleton& to, const Pose& base,
             const std::function<void(const Pose& theirs, Pose& pose)>& after = {});

}  // namespace anim
}  // namespace engine

#endif
