#ifndef RAYTRACER_APPS_CITYSIM_CITY_MESHES_H
#define RAYTRACER_APPS_CITYSIM_CITY_MESHES_H

#include <string>
#include <vector>
#include "../../renderer/renderer.h"   // RenderMesh, RenderMaterial
#include "city_sim.h"                  // VehicleType, Agent::State, fleet table
#include "../../engine/procgen/person.h"   // the walk cycle

namespace citysim {

// Procedural meshes + materials for the citysim render bridge: everything here
// is pure construction (vertex-coloured boxes, flat widget geometry, material
// constants) with no ECS or sim-state dependency.

// A simple articulated PERSON (device ask: "people should look like people"):
// ten vertex-coloured boxes — head, torso, and each limb in two at the knee or
// elbow (engine::buildPosedPerson / walkBodyPose) — centred like the old walker
// box (y in [-0.9, 0.9], facing +Z). `swing` pitches the limbs about hip/shoulder
// pivots (radians; legs opposed, arms counter-swing; the trailing knee folds), so a small
// set of these meshes IS the walk cycle — walkers hop between shared pose
// meshes by walk phase, no skeleton needed. `outfit` picks a deterministic
// shirt/pants/skin combination.
engine::RenderMesh buildPersonMesh(engine::Real swing, int outfit, engine::Real headScale = 1);   // (headScale: a child's, BodyPose::headScale)

// THE KIT PEOPLE (ADR-0685, #407 step 1e): a walker drawn from the low-poly character kit (assets/characters/lowpoly,
// anim/character_kit.h) instead of the ten boxes: the person dealt from the kit by `outfit` (the same outfit, the same
// person), of body type `body` (kKitAdult / kKitChild / kKitElder), posed by the kit's clips and skinned on the CPU,
// then framed like the boxes -- y in [-0.9, 0.9] (scaled to 1.8 m whatever the body type's own height: the walker's
// body scale sets the height, the type the proportions), facing +Z. Pose 0 stands (the "stand" clip); poses 1 ..
// kWalkPoses are points through the "walk" clip's stride. No kit (missing or broken): the ten boxes, logged once.
enum KitBody { kKitAdult = 0, kKitChild = 1, kKitElder = 2 };
// THE IDLES (ADR-0686, ADR-0687): after the walk's poses, kKitIdlePoses points through each loop on the spot a
// person plays (a chat role's `idle` in activities.lua, the kit's `idles.wait` in character.lua), kKitIdleClips of
// them at most -- slots handed out by name as they are first asked for. Then THE RUN: kKitRunPoses points through
// the "run" clip's stride, for anyone moving faster than kKitRunFrom.
constexpr int kKitIdleClips = 8;
constexpr int kKitIdlePoses = 16;
constexpr int kKitRunPoses = 16;
constexpr int kKitFirstRunPose = 1 + engine::kWalkPoses + kKitIdleClips * kKitIdlePoses;
constexpr int kKitPoses = kKitFirstRunPose + kKitRunPoses;
constexpr engine::Real kKitRunFrom = 2.2;   // m/s: a brisk walk tops out near 2; a jog is 2.8
engine::RenderMesh buildKitPersonMesh(int outfit, int pose, int body);
// The pose for `seconds` into idle clip `clip` (looping), or 0 (stand) when the kit lacks it or the slots are full.
int kitIdlePose(const std::string& clip, engine::Real seconds, int body);
// ONE LOOP AFTER ANOTHER from `clips` (each the same length, starting and ending on the stand): the turn `seconds`
// falls in, its clip picked by `who` and the turn (a name listed twice, twice as often), and the pose in it.
int kitIdlePose(const std::vector<std::string>& clips, engine::Real seconds, int body, uint32_t who);
// The kit's loops for a person stood still on its own (character.lua `idles.wait`); null without a kit or the set.
const std::vector<std::string>* kitWaitIdles();
// Advance the stride like walkPoseIndex, but 0 only while standing: walking runs through poses 1 .. kWalkPoses,
// and over kKitRunFrom (when the body's run stride `runStride` is known) the run's kKitFirstRunPose ...
// STANDING IS EARNED (Glenn, 2026-12-11: "the people still flicker"): a walker whose speed dips under the walking
// threshold for a tick or two -- easing round someone, a group shuffling -- holds the stride pose it was in; only after
// kKitStandAfter seconds still does it stand (arms down: a different shape, so swapping every tick read as flicker).
// `stillFor` is the walker's own clock of that.
constexpr engine::Real kKitStandAfter = 0.5;
// `stride`: the metres one walk cycle covers for this walker as drawn (kitStrideLength x its body scale), so the
// feet keep pace with the ground; `runStride` the same for the run (0: never runs).
int kitPoseIndex(engine::Real& stridePhase, engine::Real& stillFor, engine::Real speed, engine::Real dt,
                 engine::Real stride = engine::kStrideLength, engine::Real runStride = 0);
// The body type's standing height in the kit's file (metres), and the distance its walk (run) clip's cycle covers,
// in the drawn 1.8 m person's metres (scale by the walker's body scale); the run's 0 when the kit has none.
engine::Real kitBodyHeight(int body);
engine::Real kitStrideLength(int body);
engine::Real kitRunStrideLength(int body);

// Outfits a WALKER may be dealt (deterministic per walker). The table holds one
// extra slot past this count — the player's fixed, distinctive outfit
// (playerOutfit()) — so walkers dealing `hash % personOutfitCount()` can never
// dress like the player.
int personOutfitCount();
// The same person SITTING (the furniture library, M5): the SAE manikin the bus riders use, posed for a bench or a
// chair -- seat height 0.45, upright back, hands in the lap -- in `outfit`'s colours. ORIGIN IS THE HIP, facing
// +Z: put the hip on the seat.
// THE KIT PEOPLE AT REST (#407, ADR-0686): the same person as the walker (outfit + body, KitBody) posed by the kit's
// "sit", "sit_ground" and "lie_N" clips, framed to the same contracts as the boxes they replace (no kit: the boxes).
engine::RenderMesh buildSeatedPersonMesh(int outfit, int body = 0);
// Sitting on the ground (origin at the hip, kGroundSitHip above the grass). LYING DOWN (buildLyingPersonMesh): one of
// engine::lieBodyPose's poses, centred like the standing body, to be turned onto its back -- its middle kLieHalfDepth
// above the grass.
constexpr engine::Real kGroundSitHip = 0.10;
constexpr engine::Real kLieHalfDepth = 0.13;
engine::RenderMesh buildGroundSittingPersonMesh(int outfit, int body = 0);
engine::RenderMesh buildLyingPersonMesh(int outfit, int variant, int body = 0);
int playerOutfit();

// The shared walk cycle (one for everyone who walks: the walkers and the player's body) is the engine's,
// procgen/person.h; the walkers bake its poses.
using engine::kMaxSwing;
using engine::kStrideLength;
using engine::kWalkAnimMinSpeed;
using engine::kWalkPoses;
using engine::walkPoseIndex;
using engine::walkPoseSwing;

// A ground-PROJECTED ring of unit outer radius: a flat glowing band lying just
// above the pavement, like painted road markings — always visible from any
// camera the way lane paint is (regular depth, no reliance on an overlay depth
// state). Wide enough (20% of radius) to read at street-view distance.
// Instanced with scale (radius, 1, radius).
engine::RenderMesh ringXZ(engine::Real innerFrac = 0.80, int segs = 40);

// A flat arrow along +Z from the origin to z=1 (a shaft + a head), facing +Y —
// the debug trajectory vector. Instanced with scale (width, 1, length) + yaw.
engine::RenderMesh arrowXZ();

// A flat ground strip: a unit quad along +Z (x in [-0.5, 0.5], z in [0, 1]),
// facing +Y — the debug navgraph lane line. Instanced with scale
// (width, 1, length) + yaw.
engine::RenderMesh stripXZ();

// A ground-facing OUTLINE wedge of unit radius centred on +Z: the two straight
// edges from the origin plus the arc between them, built from thin quads (band
// ~4% of radius) like ringXZ's band so it draws with the same widgetMaterial
// technique — the debug vision-cone view. The half-angle is baked into the
// mesh; instanced with scale (range, 1, range) + yaw.
engine::RenderMesh wedgeXZ(engine::Real halfAngleRad, int segs = 12);

// Materials the citysim instance groups draw with (hue mostly carried in each
// mesh's vertex colours).
engine::RenderMaterial carMaterial();
engine::RenderMaterial pedMaterial();
// The colour a separately drawn signal lens is lit: a head's arrow, green, or amber in its change to red (ADR-0456).
enum class LensColour : uint8_t { Green, Amber };
constexpr int kLensColourCount = 2;
engine::RenderMaterial signalMaterial(LensColour c);       // emissive lit lens
engine::RenderMaterial signalPostMaterial();               // pole/arm/head assembly
engine::RenderMaterial widgetMaterial(engine::Vec3 color); // debug ground paint

// Traffic-light semantics (user-requested): GREEN = going, RED = stopped,
// AMBER = braking/avoiding, violet = turning, teal = following a leader.
engine::Vec3 stateColor(Agent::State s);

}  // namespace citysim

#endif
