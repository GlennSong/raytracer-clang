#ifndef RAYTRACER_ENGINE_RAIN_SYSTEM_H
#define RAYTRACER_ENGINE_RAIN_SYSTEM_H

#include "../system.h"
#include "../audio/audio_engine.h"
#include "../control/control_commands.h"
#include "../../proc_rng.h"
#include "../sky/wetness.h"

#include <array>

namespace engine {

class PhysicsSystem;

// THE RAIN SEEN AND HEARD round the camera (ADR-0618, #377 step 7), by the rain falling there (Renderer::rainAtCamera:
// the weather's, or the `rain` command's). It decides nothing about the weather; it shows what WeatherSimSystem says.
//
// SEEN, near and far. NEAR: one ParticleEmitter of the `rain` effect (particles.lua) kept just over the camera, a
// little ahead of it and upwind, its rate from the rain and the effect's life. How many, how big and how fast they fall
// by how hard it rains is wetness.lua's `rain` (ADR-0633): a drizzle's few small slow drops to a downpour's ~1,500.
// The drops slant with the wind. FAR: the rain sheets, four open cylinders round the camera (4 to 22 m) on which the
// shader draws fine falling streaks (rain.glsl), denser the harder it rains and fainter with distance -- the view
// filled with rain for no particles at all. Neither shows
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
    static double splashesPerSecond(double mmH);
    // the falling rain's look (wetness.lua `rain`; the defaults without scripting)
    static const RainLook& look();

    static constexpr int kSheets = 4;           // the far rain's cylinders

private:
    void sound(FrameContext& ctx, double rain, double dt);
    void makeSheets(FrameContext& ctx);

    PhysicsSystem* physics_;
    Entity emitter_;
    std::array<Entity, kSheets> sheets_{};
    MeshHandle sheetMesh_;
    bool haveSheetMesh_ = false;
    double splashDue_ = 0.0;
    double aloft_ = 0.0;   // near drops kept in the air now
    std::vector<std::pair<Vec3, Vec3>> roofBoxes_;   // (scratch: the moving bodies near by, for their roofs' splashes)
    std::vector<uint32_t> roofIds_, carBodies_;   // (scratch, PhysicsBodyId: their bodies; the cars' own, drawn taller than them)
    double sinceRain_ = 1e9;   // real seconds since it rained at the camera (the drips' fade)
    double outside_ = 1.0;   // 1 out in the weather .. 0 in a building, a train, a car (#377 review 5: eased)
    double fallM_ = 0.0;
    // which parts are drawn (`rainparts`, or RT_RAIN_SHEETS/ENDS/MARKS/VEIL=0 at start): to price each one alone
    bool sheetsOn_ = true, endsOn_ = true, marksOn_ = true, veilOn_ = true;
    ControlCommands::Binding partsCmd_;   // how far the rain has fallen (m, on the frame's clock, wrapped): the far streaks' fall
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
