#ifndef RAYTRACER_ENGINE_SEA_SPRAY_SYSTEM_H
#define RAYTRACER_ENGINE_SEA_SPRAY_SYSTEM_H

#include "../system.h"
#include "../../proc_rng.h"

namespace engine {

// SPRAY OFF THE WHITECAPS (ADR-0619, #377): in a strong wind the crest of a breaking wave is torn off as spray and
// blown downwind. Each frame a few points of open sea round the camera (more of them ahead, where the view is) are
// asked how white they are as drawn -- seaWhitecapAt, the very whitecaps the shader draws (sea_caps.glsl), from the
// same wind clock and state map -- and where a cap is breaking hard, a `sea_spray` burst (particles.lua) rises from
// the wave's surface there (seaSurfaceWaveAt) and is carried downwind. None in a breeze: the spray comes in between
// 7 and 14 m/s at the camera (Beaufort 4 to 7), and grows with the wind. A level without a sea costs nothing.
class SeaSpraySystem : public System {
public:
    void update(FrameContext& ctx) override;

    static constexpr int kSamplesPerFrame = 24;
    static constexpr double kRange = 90.0;        // m: the points' disc...
    static constexpr double kAhead = 30.0;        // ...centred this far ahead of the camera
    static constexpr float kBreaking = 0.35f;     // a cap whiter than this throws spray
    static constexpr int kMaxBurstsPerFrame = 2;
    // how strong a wind tears spray off (m/s): from, to the most
    static constexpr double kWindFrom = 7.0, kWindFull = 14.0;

    int burstsLastFrame() const { return bursts_; }

private:
    ProcRng rng_{0x73707279u};
    int bursts_ = 0;
};

}  // namespace engine

#endif
