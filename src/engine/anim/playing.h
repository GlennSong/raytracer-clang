#ifndef RAYTRACER_ENGINE_ANIM_PLAYING_H
#define RAYTRACER_ENGINE_ANIM_PLAYING_H

#include "clip.h"

#include <memory>
#include <vector>

namespace engine {
namespace anim {

// A MOVEMENT BEING PLAYED (ADR-0823). Several lie over one another in a list, each covering what is under it by its weight:
// one that comes in over the whole body is a fade, one over some of the joints is a layer. All of them run on while they
// are mixed. `now` everywhere is the character's own clock (s).
struct Playing {
    std::shared_ptr<const Clip> clip;
    Real began = 0;           // when it started...
    Real time = 0;            // ...and how far into the clip that was
    Real fade = 0;            // it comes in over this long
    Real ends = -1;           // from this moment it goes out again, as slowly; below 0: it stays
    std::vector<char> on;     // per joint, 1: it moves this one; empty: all of them
    Real turned = 0;          // the whole of it turned this far about the upright through the skeleton's origin (radians)...
    Vec3 moved;               // ...and then shifted this far from where the clip has it
    bool blinks = false;      // the clip has blinks of its own

    Real into(Real now) const { return time + now - began; }
    Real weight(Real now) const;   // 0 .. 1
    bool moves(int joint) const { return on.empty() || marked(on, joint); }
    bool everywhere() const { return on.empty(); }
};

// The pose they come to. Joints marked in `asleep` (one a joint; none given: all awake) keep their bind local.
Pose playedPose(const Skeleton& skeleton, const std::vector<Playing>& plays, Real now, const std::vector<char>& asleep = {});
// One joint in that pose, without working out the rest, and where it is (in the skeleton's own space)
Mat4 playedJoint(const Skeleton& skeleton, const std::vector<Playing>& plays, int joint, Real now, const std::vector<char>& asleep = {});
Vec3 playedPlace(const Skeleton& skeleton, const std::vector<Playing>& plays, int joint, Real now, const std::vector<char>& asleep = {});
// Turns and shifts `next` so that at `now` it has `joint` over the same spot, and facing the same way, as `plays` do
void startWhere(const Skeleton& skeleton, const std::vector<Playing>& plays, int joint, Real now, Playing& next);

// Puts `next` over the others: a whole-body one under the layers, a layer on top.
void addPlaying(std::vector<Playing>& plays, Playing next);
// Takes out the ones nothing shows of any more: gone out, or wholly under a later one.
void dropCovered(std::vector<Playing>& plays, Real now);

}  // namespace anim
}  // namespace engine

#endif
