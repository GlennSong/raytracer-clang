#ifndef RAYTRACER_ENGINE_ANIM_FOOTWORK_H
#define RAYTRACER_ENGINE_ANIM_FOOTWORK_H

#include "limbs.h"
#include "skeleton.h"

#include <optional>
#include <vector>

namespace engine {
namespace anim {

// WHERE ITS MOVEMENT GOES ON (ADR-0830). A clip was made on one spot of the floor and one way round. Somebody who is pushed puts
// a foot out, and goes on with it from where they then stand. Everything here is in the skeleton's own space.

// From where the clip has a thing to where it is now: turned about the upright through the skeleton's origin, then slid
struct Standing {
    Vec3 by;
    Real turn = 0;                    // radians
    Quat turned() const { return Quat::fromAxisAngle(Vec3(0, 1, 0), turn); }
    Vec3 place(const Vec3& p) const { return turned().rotate(p) + by; }
};

struct Footwork {
    Standing to;                      // where all of it goes on
    struct Part {                     // the hips, or a foot, on the way there: from where it stood, between two moments
        Standing from;
        Real since = 0, over = 0;     // (s; over 0: it is there)
        Real way(Real now) const;     // 0 .. 1
        struct Held {                 // a foot that stays just so until it goes, whatever its clip does with it: the body is on it
            Vec3 ankle;
            Quat turned;
        };
        std::optional<Held> held;
    };
    Part hips;
    std::vector<Part> feet;           // per LimbRig::limbs; empty: no step was ever taken
    Real lift = 0;                    // how high a foot goes on its way
    Real floor = 0;                   // how high the floor is there, over the one it began on: whoever stands it on the ground adds
                                      // this last (it fell off something, or onto it)

    bool moved() const { return to.by.lengthSquared() > 0 || to.turn != 0 || !feet.empty(); }
    bool under(Real now) const;       // a step is under way
    Real landed(size_t limb) const { return limb < feet.size() ? feet[limb].since + feet[limb].over : Real(0); }
};

// From `now` it steps to where its movement goes on as `to` has it: `first` of the legs at once, the others after it, each in
// `over` seconds, and the hips with them all. `pose`: what its clip has now. `holds`: the others are held until they go.
void stepTo(Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, const Pose& pose, const Standing& to, size_t first, Real now, Real over,
            bool holds = false);
// The clip's pose moved to where that has got to at `now`. Hips that would be out of reach of a foot come down.
void standAt(const Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, Real now, Pose& pose);
// ...and where that has the hips, which the clip has at `clip`
Vec3 hipsAt(const Footwork& footwork, const Vec3& clip, Real now);
// The whole pose moved so: turned about the origin, and slid
void moveBy(const Standing& by, const LimbRig& rig, const Skeleton& skeleton, Pose& pose);
// Every foot brought to where `where` has it, as that turns it
void feetAs(const Pose& where, const LimbRig& rig, const Skeleton& skeleton, Pose& pose);

// It stands as in `is`, and from `now` goes on with what its clip has (`clip`): from there, first one foot and then the other in
// `over` seconds each, and turning by no more than `turns` radians to face the way the clip does.
void joinAt(Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, const Pose& is, const Pose& clip, Real turns, Real now, Real over);
// It steps on the spot, turning by `by` (radians), and goes on with what its clip has so
void turnBy(Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, const Pose& clip, Real by, Real now, Real over);
// It steps on the spot, turning by `turns` at most, if it does not yet face the way its clip does. True: it does so now.
bool turnBack(Footwork& footwork, const LimbRig& rig, const Skeleton& skeleton, const Pose& clip, Real turns, Real now, Real over);

}  // namespace anim
}  // namespace engine

#endif
