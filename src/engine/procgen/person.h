#ifndef RAYTRACER_ENGINE_PROCGEN_PERSON_H
#define RAYTRACER_ENGINE_PROCGEN_PERSON_H

#include "../../renderer/renderer.h"
#include "../../rt_math.h"

namespace engine {

// THE STANDING PERSON: the city's walkers' body (citysim buildPersonMesh, the walk cycle's poses), here in the engine
// so anything can stand one -- a scale reference (Glenn, 2026-10-18, of the scale lab's box figure: "why not use one of
// the agent models?"; Lua mesh.person) as much as a crowd. Six vertex-coloured boxes -- head, torso, two legs, two
// arms -- proportioned to a 1.8 m body, CENTRED at mid-height (y in [-0.9, 0.9]), facing +Z. `swing` pitches the
// limbs about the hip and shoulder (radians; legs opposed, arms counter-swinging), `outfit` picks the clothes.
struct PersonOutfit { Vec3 shirt, pants, skin; };
// The outfits: personOutfitTotal() of them, the last the PLAYER's (a red jacket no walker is dealt).
int personOutfitTotal();
const PersonOutfit& personOutfit(int outfit);   // (any int: wrapped round)
RenderMesh buildStandingPerson(Real swing, int outfit);

struct BodyPose;
// THE JOINTED PERSON (engine/block_body.h): the same body with knees and elbows, posed -- the torso and head as
// blocks, each limb one skinned tube bent at its fold. About the pose's position (give it the origin for a mesh
// centred like the one above).
RenderMesh buildPosedPerson(const BodyPose& pose, int outfit);
RenderMesh buildPosedPerson(const BodyPose& pose, const PersonOutfit& outfit);
// THE STRIDE with knees and elbows, for a walk cycle's `swing` (buildStandingPerson's: radians, + the L leg back):
// legs opposed and arms counter-swinging as there, the trailing leg's knee folding as it pushes off, the arms'
// elbows soft and bending as they come forward.
BodyPose walkBodyPose(Real swing);
// LYING ON ITS BACK (sunbathing, a lounger): the pose in the standing body frame -- turned onto its back about x
// (front up, head toward -z) it lies with its back on the ground. kLiePoses of them, so a beach is not a row of
// planks: hands behind the head with a knee up, arms at the sides, an arm over the eyes with the other knee up.
constexpr int kLiePoses = 3;
BodyPose lieBodyPose(int variant);   // (any int: wrapped round)

// THE WALK CYCLE, one for everyone who walks (the city's walkers and the player's body): the stride advances with the
// body's REAL horizontal speed, so the legs move exactly as fast as the ground goes by, and below kWalkAnimMinSpeed
// the phase holds and the body stands -- a held body never moonwalks. The walkers bake kWalkPoses poses of it and
// hop between them; the player's body is posed every step at its exact swing.
// (16, not 6: six held each pose for ~0.18 s at a walk -- 14 frames at 76 fps -- and two of the six are the legs-
// together crossing, so a walker read as stand, stride, stand, stride: the "flicker" Glenn saw, #406)
constexpr int kWalkPoses = 16;            // baked poses per stride cycle (pose 0 stands)
constexpr Real kMaxSwing = 0.55;          // peak limb pitch (radians, ~32 deg)
constexpr Real kStrideLength = 1.5;       // metres per full walk cycle
constexpr Real kWalkAnimMinSpeed = 0.3;   // below this the body stands
// Advance `stridePhase` (kept wrapped to [0,1)) by the distance walked this tick; false while the body stands.
bool advanceStride(Real& stridePhase, Real speed, Real dt);
// The limb swing at a phase of the stride (radians, for walkBodyPose), and the one baked into pose `pose`.
Real strideSwing(Real stridePhase);
Real walkPoseSwing(int pose);
// Advance the stride and return the baked pose to draw (0 standing).
int walkPoseIndex(Real& stridePhase, Real speed, Real dt);

}  // namespace engine

#endif
