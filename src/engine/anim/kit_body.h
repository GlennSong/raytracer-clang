#ifndef RAYTRACER_ENGINE_ANIM_KIT_BODY_H
#define RAYTRACER_ENGINE_ANIM_KIT_BODY_H

#include "../block_body.h"
#include "character_kit.h"

#include <array>
#include <vector>

namespace engine {
namespace anim {

// A KIT PERSON WORN OVER THE BLOCK POSE (ADR-0765): the engine's moves (a climb, a swim, a seat, a ragdoll) say where a
// person's ten blocks are (block_body.h); this puts a character kit's skeleton there and skins its mesh. A free limb
// takes the blocks' directions. A HELD one -- a hand on a hold or a wheel, a foot on a pedal -- is solved again with the
// kit's own bones so it lands on the very point, since the kit's arms are shorter and hang from lower down.
// Or a CLIP plays on the skeleton (`played`), and any two poses, from whichever, are blended between.
class KitBody {
public:
    // which of the person is drawn: all; all but the head (the eye is in it); one arm (the first-person
    // view: slimmer, since it is seen from 0.3 m)
    enum Show { Whole, Headless, LeftArm, RightArm, kShows };
    struct Held {
        bool hand[2] = {false, false};   // left, right: that block arm's end is a grip
        bool feet = false;               // the block legs' ends are where the soles stand (pedals)
        bool hip = false;                // the hip is a seat's: the body may not shift to reach
    };
    // Each joint's move from the bind pose (in the person's metres) to the world: a turn and a shift.
    struct Move {
        Quat turn = Quat::identity();
        Vec3 shift;
        Vec3 operator()(const Vec3& p) const { return turn.rotate(p) + shift; }
    };
    struct Posed {
        std::vector<Move> joints;   // the skeleton's order
        Real size = 1;              // the kit file's metres to the person's
    };

    // Dress `person` from the kit. False (and nothing drawn) without the kit or that body.
    bool make(const CharacterKit& kit, const KitPerson& person);
    bool valid() const { return made_; }

    // The skeleton where the blocks are. `scale` is the block pose's (1: a 1.8 m person).
    Posed pose(const std::array<PartTransform, BlockBody::kParts>& blocks, Real scale, const Held& held) const;
    // One arm alone, hung from `shoulder` on a body facing as `facing`, its grip on `grip`; the elbow bends about
    // `hinge` (LimbSolve::hingeAxis). Out of reach, the shoulder comes along (it is out of the first-person view).
    Posed armOnly(int side, const Vec3& shoulder, const Quat& facing, const Vec3& grip, const Vec3& hinge, Real scale) const;

    // THE SKELETON WHERE A CLIP HAS IT (ADR-0766): `locals` in the kit file's frame, stood with the ground under it at
    // `feet`, turned `facing`.
    Posed played(const Pose& locals, const Vec3& feet, const Quat& facing, Real scale) const;
    // The legs' swing (and the arms', half as much more) carried `by` times as far from where `about` has them: a longer
    // stride than the clip's own.
    Pose strided(Pose locals, const Pose& about, Real by) const;
    // KNEES BENT: the hips `down` metres lower and the back leant `lean` radians forward, the feet staying where they are.
    void crouch(Posed& p, Real down, Real lean) const;
    // One arm put out to `point` (its palm there, or the arm straight toward it), whatever else the body does.
    void reach(Posed& p, int side, const Vec3& point) const;
    // From one posed skeleton to another, joint by joint in its parent's frame, so the bones keep their lengths between.
    Posed blend(const Posed& from, const Posed& to, Real k) const;
    static Posed moved(Posed p, const Vec3& by);

    // The skin over a posed skeleton, its vertices from `origin`.
    RenderMesh mesh(const Posed& posed, Show show, const Vec3& origin) const;

    Vec3 hip(const Posed& posed) const;               // midway between the hip joints
    Vec3 grip(const Posed& posed, int side) const;    // the middle of the palm
    Vec3 wrist(const Posed& posed, int side) const;
    Vec3 sole(const Posed& posed, int side) const;    // under the ankle
    Real cuff() const { return cuff_; }               // the first-person arm's half thickness at the wrist (a 1.8 m person's)

private:
    struct Limb {
        int upper = -1, lower = -1, end = -1, toe = -1;
        Vec3 root, mid, tip;          // the bind's joints, in the 1.8 m person's metres
        Real a = 0, b = 0;            // the two bones
        Real past = 0;                // the grip past the wrist, the sole past the ankle
        Quat upperFrame, lowerFrame;  // the bind's limb frames (x the hinge, -y down the bone: poseBlocks')
    };
    Move limbMove(const Quat& bindFrame, const Vec3& hinge, const Vec3& dir, const Vec3& bindJoint, const Vec3& at) const;
    void setLimb(Posed& p, int limb, Real scale, const Vec3& upperDir, const Vec3& lowerDir, const Vec3& hinge) const;
    void aimLimb(Posed& p, int limb, Real scale, const Vec3& end, const Vec3& hinge) const;

    Skeleton skeleton_;
    std::vector<Mat4> bindWorld_;
    std::vector<Vec3> bindAt_;        // the bind's joints, in the 1.8 m person's metres
    std::array<SkinnedMesh, kShows> skins_;
    std::array<Limb, BlockBody::kLimbs> limbs_;   // ArmL, ArmR, LegL, LegR
    int neck_ = -1, head_ = -1;
    Vec3 hip_, neckAt_, headAt_;
    Real cuff_ = 0.03;
    bool made_ = false;
    Real fit_ = 1;                    // the kit file's metres to a 1.8 m person's
};

}  // namespace anim
}  // namespace engine

#endif
