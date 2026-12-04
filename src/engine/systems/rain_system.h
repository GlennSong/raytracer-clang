#ifndef RAYTRACER_ENGINE_RAIN_SYSTEM_H
#define RAYTRACER_ENGINE_RAIN_SYSTEM_H

#include "../system.h"
#include "../audio/audio_engine.h"
#include "../../proc_rng.h"

#include <array>

namespace engine {

class PhysicsSystem;

// THE RAIN SEEN AND HEARD round the camera (ADR-0618, #377 step 7), by the rain falling there (Renderer::rainAtCamera:
// the weather's, or the `rain` command's). It decides nothing about the weather; it shows what WeatherSimSystem says.
//
// SEEN, near and far. NEAR: one ParticleEmitter of the `rain` effect (particles.lua) kept just over the camera, a
// little ahead of it and upwind, its rate from the rain and the effect's life (the count grows as the rain's square
// root: ~700 thin streaks at a 10 mm/h storm, ~1,400 at 40). The drops slant with the wind. FAR: the rain sheets, three
// open cylinders round the camera (5, 11 and 24 m) on which the shader draws fine falling streaks (rain.glsl), denser
// the harder it rains and fainter with distance -- the view filled with rain for no particles at all. Neither shows
// under cover: the drops are `open_sky` and the sheets are surface RainSheet, so the shader reads the rain map at each
// pixel -- exact at an awning's edge, no query asked. And SPLASHES (`rain_splash`) where drops strike: points round
// the camera, each found by a ray down from above -- the first thing the rain meets, a roof, an awning, the street --
// held to the sea's surface over the sea.
//
// HEARD: three looping beds (sfx::rain, tuned against CC0 recordings: CREDITS.md), not placed (the rain is all round):
// the street in the rain, the patter on a roof over your head, and the drips once it has stopped and things are still
// wet. Under cover (the player's Wetness.covered, the rain map's answer at their head) the roof's patter comes up and
// the street drops back; in a building or a car, the roof only, quieter. Two street beds, a drizzle's and a storm's,
// crossfaded by the rain.
class RainSystem : public System {
public:
    explicit RainSystem(PhysicsSystem* physics = nullptr) : physics_(physics) {}
    void onStart(FrameContext& ctx) override;
    void update(FrameContext& ctx) override;
    void onStop(FrameContext& ctx) override;

    // How many drops are kept in the air at `mmH`, and splashes a second -- the one rule, for the system and its test.
    static double dropsAloft(double mmH);
    static double splashesPerSecond(double mmH);

    static constexpr double kDropFall = 8.0;    // m/s: a raindrop's terminal speed (a 2 mm drop: ~6.5, 4 mm: ~8.8)
    static constexpr double kSplashRing = 14.0; // m round the camera: beyond, a splash is too small to see
    static constexpr int kSheets = 3;           // the far rain's cylinders

private:
    void sound(FrameContext& ctx, double rain, double dt);
    void makeSheets(FrameContext& ctx);

    PhysicsSystem* physics_;
    Entity emitter_;
    std::array<Entity, kSheets> sheets_{};
    MeshHandle sheetMesh_;
    bool haveSheetMesh_ = false;
    double splashDue_ = 0.0;
    ProcRng rng_{0x7261696eu};   // where the splashes land
    struct Stats { int frames = 0; long rays = 0; double rayMs = 0.0, ms = 0.0; } stats_;   // (RT_DUMP_STATS)
    // the beds: street (drizzle), street (storm), roof, drips
    enum Bed { StreetLight = 0, StreetStorm, Roof, Drips, BedCount };
    bool ready_ = false;
    std::array<AudioClipHandle, BedCount> clip_{};
    std::array<AudioVoiceHandle, BedCount> voice_{};
    std::array<double, BedCount> gain_{};
};

}  // namespace engine

#endif
