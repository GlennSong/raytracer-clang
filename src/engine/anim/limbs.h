#ifndef RAYTRACER_ENGINE_ANIM_LIMBS_H
#define RAYTRACER_ENGINE_ANIM_LIMBS_H

#include "rig_roles.h"
#include "skeleton.h"

#include <vector>

namespace engine {
namespace anim {

struct SkinnedMesh;

// LIMITS AND REACHES (ADR-0825): the arms and legs of a finished pose, kept from bending the wrong way and put where they
// have to be -- feet on the ground there is, a hand on a thing. Everything here is in the skeleton's own space, and the
// numbers are rigs.lua's (`rigs.limbs`, RigTable::limbs and stance). A pose that needs nothing done comes out bit for bit
// as it went in.

// A place on the body, fixed to one of its bones
struct BodyPoint {
    int joint = -1;
    Vec3 at;                          // in the joint's space
    Vec3 in(const std::vector<Mat4>& bones) const { return bones[static_cast<size_t>(joint)].transformPoint(at); }
};

struct Limb {
    int upper = -1, lower = -1, end = -1;
    bool leg = false;
    Vec3 hinge;                       // at rest: the lower half folds about it, from straight
    Real least = 0, most = PI;        // how far (radians; below 0: past straight)
    std::vector<BodyPoint> sole;      // a leg's: what it stands on, on its foot and toes
    BodyPoint palm;                   // an arm's: the middle of its palm...
    Vec3 palmOut;                     // ...and the way that faces, in the hand's space
};

struct LimbRig {
    std::vector<Limb> limbs;          // rigs.lua's order, without those the body lacks
    int hips = -1;
    std::vector<Quat> rest;           // per joint, its turn at rest
    Real leg = 0;                     // from the hip to the ground (the file's metres)
    Real opens = 0;                   // the furthest its clothes let the thighs apart (radians; 0: as far as the hips do)
    std::vector<int> skirt;           // the joints of what it wears round its thighs (character_kit.h, `with_thighs`)
};
// `meshes`: the skin, in the skeleton's rest pose, from which the soles and palms are read
LimbRig limbRig(const RigTable& table, const RoleMap& roles, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes);

// How far a limb is folded (radians; below 0: past straight)
Real limbFold(const LimbRig& rig, const Limb& limb, const std::vector<Mat4>& bones, const std::vector<Quat>& turns);
// Every elbow and knee back inside its limits
void limitFolds(const LimbRig& rig, const Skeleton& skeleton, Pose& pose, const std::vector<char>& asleep = {});
// Bends the limb so that its wrist or ankle is at `end`, or as near as it reaches. The knee or elbow keeps to the side it is
// on, and the hand or foot keeps the way it is turned.
void bringEnd(const LimbRig& rig, const Limb& limb, const Skeleton& skeleton, const Vec3& end, Pose& pose);
// The parts those are made of. Where a joint is; turned until it is turned `to`; slid by so much, with all that hangs from it
Vec3 placeOf(const std::vector<Mat4>& bones, int joint);
// The frame whose x is `x`, and whose z is as near `z` as that lets it be: a bone and its hinge, say
Quat hingedFrame(const Vec3& x, const Vec3& z);
void turnTo(const Skeleton& skeleton, int joint, const Quat& to, Pose& pose);
void slideJoint(const Skeleton& skeleton, int joint, const Vec3& by, Pose& pose);
// How far the hips could go up (below 0: must come down) before that leg would not reach with its ankle at `goal`
Real legRoom(const Limb& limb, const std::vector<Mat4>& bones, const Vec3& goal);
// The lowest point of a leg's sole
Real soleHeight(const Limb& leg, const std::vector<Mat4>& bones);

// THE GROUND UNDER ONE FOOT: a flat piece of it, through `at`
struct Footing {
    bool found = false;
    Vec3 at, out{0, 1, 0};            // out: up out of the ground
    Real under(const Vec3& p) const { return at.y - (out.x * (p.x - at.x) + out.z * (p.z - at.z)) / out.y; }
};
// What a standing character carries from one moment to the next, so that a step up takes time
struct Stance {
    Real last = -1;                   // the moment it was last moved on (-1: never)
    std::vector<Real> rise;           // per limb: the ground under it, above the ground the clip was made on
    std::vector<Vec3> out;
};
// Where to look for the ground: under the middle of each leg's heel and toes (two a leg, in the rig's order)
std::vector<Vec3> footProbes(const LimbRig& rig, const std::vector<Mat4>& bones);
// Stands the pose on that ground. `ground`: one a probe. A foot is as far above it as the clip has it above the flat, lies
// along it when it is down, and the hips come down as far as the lower foot needs. On flat ground nothing changes.
void standOn(const StanceRules& rules, const LimbRig& rig, const Skeleton& skeleton, const std::vector<Footing>& ground, Real now,
             Stance& stance, Pose& pose);

// Puts an arm's palm on `at`, facing into the thing whose surface looks `out`, or as near as it reaches; `weight` 0 .. 1 is
// how far it goes. Returns how much of the arm's length it takes to be there: over 1, it is out of reach.
Real layHand(const LimbRig& rig, const Limb& arm, const Skeleton& skeleton, const Vec3& at, const Vec3& out, Real weight, Pose& pose);

// The skirt of `was` goes with the thighs from where they are there to where they are in `pose`: more towards the hem, each
// side with its own leg, and nowhere nearer to a thigh than it was, so no skin comes through.
void carrySkirt(const LimbRig& rig, const Skeleton& skeleton, const Pose& was, Pose& pose);

}  // namespace anim
}  // namespace engine

#endif
