#ifndef RAYTRACER_ENGINE_ANIM_SOLID_BODY_H
#define RAYTRACER_ENGINE_ANIM_SOLID_BODY_H

#include "limbs.h"
#include "rig_roles.h"
#include "skeleton.h"

#include <string>
#include <vector>

namespace engine {
namespace anim {

struct SkinnedMesh;

// THE BODY AS SOLID PIECES (`rigs.solids`, ADR-0827), each hanging from another by a joint that goes only so far. They serve
// twice: hair and skirts lie on them and are pushed by them, and when the body goes limp they are what falls. The physics is
// PhysicsWorld's; loose_physics.h joins the two.
struct SolidPiece {
    std::string role;
    int joint = -1;                   // it moves with this one, and its space is that one's
    int parent = -1;                  // the piece it hangs from, listed before it; -1: none (the hips)
    std::vector<Vec3> skin;           // the closed shape round these is the piece (the file's metres)
    Real share = 0;                   // of the body's weight
    bool bare = false;                // hair and skirts do not meet it

    // How far its joint goes, from the middle of its range. Two frames: x the way the piece points, z what it goes ahead about.
    // At the middle they are one and the same.
    Quat own;                         // in its joint's space
    Quat middle;                      // in its parent's joint's space
    Real ahead = 0, aside = 0, round = 0;   // radians, either way: about z, about y, about x
    Real stiff = 0;                   // what it takes to move it when the body is limp (N m)
    Real strong = 0;                  // the most its muscles pull with (N m; ADR-0828)
};

struct SolidBody {
    std::vector<SolidPiece> pieces;
    RigTable::Muscles muscles;
    Real tall = 0;                    // how tall it stands (the file's metres)
    Real weight = 0;                  // kg at the file's size; it goes with the square of the size
    int find(const std::string& role) const;   // -1: none
};

// `tall`: how tall the body stands (the file's metres). `without`: one a joint, 1: not of the body (LooseParts::joints: a skirt
// is not what is under it).
SolidBody solidBody(const RigTable& table, const RoleMap& roles, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes,
                    const LimbRig& limbs, Real tall, const std::vector<char>& without);

// How far a piece's joint is from the middle of its range, with its own joint and its parent's turned so
struct JointBend {
    Real ahead = 0, aside = 0, round = 0;   // radians
};
JointBend jointBend(const SolidPiece& piece, const Quat& parent, const Quat& own);
// The most by which that is past what the joint does, about any of the three; 0 or less: it is inside
Real pastLimit(const SolidPiece& piece, const JointBend& bend);
// `own` as near as the joint lets it be
Quat withinRange(const SolidPiece& piece, const Quat& parent, const Quat& own);
// The same piece with its joint's range grown to take that bend in, on the side it is on: a recorded movement goes further than
// the table says a joint does, and a body that is let go there must not snap back
SolidPiece reaching(SolidPiece piece, const Quat& parent, const Quat& own);

}  // namespace anim
}  // namespace engine

#endif
