#ifndef RAYTRACER_ENGINE_ANIM_KIT_PLAY_H
#define RAYTRACER_ENGINE_ANIM_KIT_PLAY_H

#include "character_kit.h"

#include <cstdint>
#include <string>
#include <vector>

namespace engine {
namespace anim {

// WHAT A KIT PERSON PLAYS (ADR-0691, ADR-0766): which clip of the people's kit and when, for the crowd (posed on the GPU)
// and the player (posed on the CPU, KitBody) alike. `body` is a body type.
enum KitBodyType { kKitAdult = 0, kKitChild = 1, kKitElder = 2 };
bool kitAvailable();
Real kitClipDuration(int body, const std::string& clip);   // 0 without it
// WHAT A PERSON PLAYS: a clip by name and how far into it (seconds, wrapped into the clip)
struct KitClipTime {
    std::string clip;
    Real seconds = 0;
};
// THE IDLES (ADR-0686, ADR-0687): loops on the spot a person plays (a chat role's `idle` in activities.lua, the kit's
// `idles.wait` in character.lua). ONE LOOP AFTER ANOTHER from `clips` (each the same length, starting and ending on the
// stand): the turn `seconds` falls in, its clip picked by `who` and the turn (a name listed twice, twice as often),
// and the time in it. An empty clip when the kit has none of them.
KitClipTime kitIdleClip(const std::vector<std::string>& clips, Real seconds, int body, uint32_t who);
// The kit's loops for a person stood still on its own (character.lua `idles.wait`); null without a kit or the set.
const std::vector<std::string>* kitWaitIdles();
// THE STRIDE: the walk clip run by the distance walked (`stride` metres a cycle: kitStrideLength x the body scale, so
// the feet keep pace with the ground), and over kKitRunFrom the run (its own `runStride`; 0: never runs). The stride
// phase is shared, so a walker breaking into a run keeps its feet where they were in the cycle.
// STANDING IS EARNED (Glenn, 2026-12-11: "the people still flicker"): a walker whose speed dips under the walking
// threshold for a tick or two -- easing round someone, a group shuffling -- holds the stride it was in; only after
// kKitStandAfter seconds still does it stand, and then false (the caller picks the stand or a loop). `stillFor` is the
// walker's own clock of that.
constexpr Real kKitRunFrom = 2.2;   // m/s: a brisk walk tops out near 2; a jog is 2.8
constexpr Real kKitStandAfter = 0.5;
bool kitStride(Real& stridePhase, Real& stillFor, Real speed, Real dt, int body,
               Real stride, Real runStride, KitClipTime& out, Real standAfter = kKitStandAfter);
// ONE PERSON'S PLAYING (ADR-0691): the clip it plays and its time (unwrapped: it only ever runs on), and the clip it is
// fading out of over kKitBlend seconds (held where it was left) -- the GPU blends the two
constexpr Real kKitBlend = 0.25;
struct KitAnim {
    int clip = -1;            // kitClipId
    Real t = 0;
    int from = -1;            // fading out (-1: none)
    Real fromT = 0;
    Real fade = 1;            // the playing clip's weight over the one fading out
    Real hard = 0;            // running: how much of it is the sprint, 0..1 (the player's; the crowd only jogs)
};
int kitClipId(const std::string& clip);          // a number a clip name keeps for the run (from 0, as first asked)
const std::string& kitClipName(int id);
// Play `want` this step: on in the clip it plays (its time moved to `want`'s, the short way round its `duration`), or
// a fade into it from what played.
void kitAnimTo(KitAnim& a, const KitClipTime& want, Real duration, Real dt);
// The body type's standing height in the kit's file (metres), and the distance its walk (run) clip's cycle covers,
// in the drawn 1.8 m person's metres (scale by the walker's body scale); the run's 0 when the kit has none.
Real kitBodyHeight(int body);
Real kitStrideLength(int body);
Real kitRunStrideLength(int body);
Real kitSprintStrideLength(int body);
// How far through a jump (jump, leap) a body is, 0 the take-off .. 1 reaching for the ground, by its speed up (m/s).
Real kitJumpShare(Real up);
const char* kitBodyName(int body);
int kitBodyIndex(const std::string& name);   // (an unknown one: the adult)
// The skeleton as `a` has it: its clip, over the one it is fading out of.
Pose kitAnimPose(int body, const KitAnim& a);

}  // namespace anim
}  // namespace engine

#endif
