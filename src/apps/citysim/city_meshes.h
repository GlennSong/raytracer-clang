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
// person), of body type `body` (kKitAdult / kKitChild / kKitElder), framed like the boxes -- y in [-0.9, 0.9] (scaled
// to 1.8 m whatever the body type's own height: the walker's body scale sets the height, the type the proportions),
// facing +Z. No kit (missing or broken): the ten boxes, logged once.
enum KitBody { kKitAdult = 0, kKitChild = 1, kKitElder = 2 };
bool kitAvailable();
// POSED ON THE GPU (ADR-0691, #407 step 2): the person in its bind pose, each vertex's joints and weights in its
// texcoord (anim::packSkinInfluences), in the kit file's frame -- the framing is in the clips' frames (kitClipFrames).
engine::RenderMesh buildKitSkinMesh(int outfit, int body);
// A clip sampled for the GPU at kKitClipRate: its frames (Renderer::kCrowdJoints joints each, the body's framing
// folded in) appended to `frames`, `out` saying where they are. False without the kit or the clip.
constexpr engine::Real kKitClipRate = 30;
bool kitClipFrames(int body, const std::string& clip, std::vector<float>& frames, engine::Renderer::CrowdClip& out);
engine::Real kitClipDuration(int body, const std::string& clip);   // 0 without it
// The same person posed on the CPU, `seconds` into `clip` (looping): the tests' measure, and what a walker wears with
// no GPU crowd (a few poses a clip, kKitCpuPoses).
constexpr int kKitCpuPoses = 16;
engine::RenderMesh buildKitPersonMesh(int outfit, int body, const std::string& clip, engine::Real seconds);
// WHAT A PERSON PLAYS: a clip by name and how far into it (seconds, wrapped into the clip)
struct KitClipTime {
    std::string clip;
    engine::Real seconds = 0;
};
// THE IDLES (ADR-0686, ADR-0687): loops on the spot a person plays (a chat role's `idle` in activities.lua, the kit's
// `idles.wait` in character.lua). ONE LOOP AFTER ANOTHER from `clips` (each the same length, starting and ending on the
// stand): the turn `seconds` falls in, its clip picked by `who` and the turn (a name listed twice, twice as often),
// and the time in it. An empty clip when the kit has none of them.
KitClipTime kitIdleClip(const std::vector<std::string>& clips, engine::Real seconds, int body, uint32_t who);
// The kit's loops for a person stood still on its own (character.lua `idles.wait`); null without a kit or the set.
const std::vector<std::string>* kitWaitIdles();
// THE STRIDE: the walk clip run by the distance walked (`stride` metres a cycle: kitStrideLength x the body scale, so
// the feet keep pace with the ground), and over kKitRunFrom the run (its own `runStride`; 0: never runs). The stride
// phase is shared, so a walker breaking into a run keeps its feet where they were in the cycle.
// STANDING IS EARNED (Glenn, 2026-12-11: "the people still flicker"): a walker whose speed dips under the walking
// threshold for a tick or two -- easing round someone, a group shuffling -- holds the stride it was in; only after
// kKitStandAfter seconds still does it stand, and then false (the caller picks the stand or a loop). `stillFor` is the
// walker's own clock of that.
constexpr engine::Real kKitRunFrom = 2.2;   // m/s: a brisk walk tops out near 2; a jog is 2.8
constexpr engine::Real kKitStandAfter = 0.5;
bool kitStride(engine::Real& stridePhase, engine::Real& stillFor, engine::Real speed, engine::Real dt, int body,
               engine::Real stride, engine::Real runStride, KitClipTime& out);
// ONE PERSON'S PLAYING (ADR-0691): the clip it plays and its time (unwrapped: it only ever runs on), and the clip it is
// fading out of over kKitBlend seconds (held where it was left) -- the GPU blends the two
constexpr engine::Real kKitBlend = 0.25;
struct KitAnim {
    int clip = -1;            // kitClipId
    engine::Real t = 0;
    int from = -1;            // fading out (-1: none)
    engine::Real fromT = 0;
    engine::Real fade = 1;    // the playing clip's weight over the one fading out
};
int kitClipId(const std::string& clip);          // a number a clip name keeps for the run (from 0, as first asked)
const std::string& kitClipName(int id);
// Play `want` this step: on in the clip it plays (its time moved to `want`'s, the short way round its `duration`), or
// a fade into it from what played.
void kitAnimTo(KitAnim& a, const KitClipTime& want, engine::Real duration, engine::Real dt);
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
// The same person IN A VEHICLE (ADR-0711): posed by `clip` -- "drive" at a car's or a bus's wheel, "ride" astride a
// motorbike, "sit" in a passenger's seat -- with the ORIGIN ON THE HIP POINT (midway between the hip joints), facing
// +Z: a vehicle's seats are hip points. (Every figure in a vehicle; the SAE manikin they used to be is the no-kit box.)
engine::RenderMesh buildVehicleSeatedPersonMesh(int outfit, int body, const char* clip);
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
