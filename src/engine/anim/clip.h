#ifndef RAYTRACER_ENGINE_ANIM_CLIP_H
#define RAYTRACER_ENGINE_ANIM_CLIP_H

#include "skeleton.h"

#include <string>
#include <vector>

namespace engine {
namespace anim {

// AN ANIMATION CLIP (ADR-0684, #407 step 1c): keyed joint-local transforms over time, as a glTF animation holds
// them. One channel per animated joint; each of translation / rotation / scale has its own keys (a file may key
// only rotations). Joints a clip does not key keep their bind local. Sampling interpolates linearly (rotation by
// slerp) between the keys either side; a looping clip wraps, and its first and last keys are the same pose.
struct ClipChannel {
    int joint = -1;                 // skeleton index
    std::vector<Real> tT, tR, tS;   // key times (seconds, the file's own clock)
    std::vector<Vec3> T, S;
    std::vector<Quat> R;
};

struct Clip {
    std::string name;
    Real start = 0;                 // the first key's time (Blender exports start at frame 1 = 1/30 s)
    Real duration = 0;              // last key - first key
    // A CLIP THAT ENDS ELSEWHERE THAN IT BEGAN (a dance): looping, it keeps its last pose this long (s) and then jumps to
    // its first. 0: it ends as it began, and runs straight on.
    Real hold = 0;
    std::vector<ClipChannel> channels;

    bool valid() const { return duration > 0 && !channels.empty(); }
    // How far into itself it is after `seconds` of looping, and how many times it has been through
    Real loopTime(Real seconds) const;
    long rounds(Real seconds) const;
};

// The pose `seconds` into the clip (0 = its first key). Looping wraps the time into [0, duration); otherwise it
// holds the last key. A joint marked in `asleep` (one a joint; none given: all awake) keeps its bind local.
Pose sampleClip(const Skeleton& skeleton, const Clip& clip, Real seconds, bool loop = true, const std::vector<char>& asleep = {});
// Where one joint is in that pose, looping, without working out the rest (in the skeleton's own space)
Vec3 jointPlace(const Skeleton& skeleton, const Clip& clip, int joint, Real seconds, const std::vector<char>& asleep = {});

}  // namespace anim
}  // namespace engine

#endif
