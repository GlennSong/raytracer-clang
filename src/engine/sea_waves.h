#ifndef RAYTRACER_ENGINE_SEA_WAVES_H
#define RAYTRACER_ENGINE_SEA_WAVES_H

// THE SEA'S HEIGHT ON THE CPU (ADR-0632): the very text the GPU runs, shaders/vulkan/sea_waves.glsl, included
// through the few stand-ins for GLSL it uses (glsl_shared.h, with the other shared texts). Floats on purpose, as the
// GPU's: the swimmer and the drawn sea agree to rounding. Change the waves in that file; nothing here.

#include "glsl_shared.h"

namespace engine {
namespace sea_glsl = glsl;   // (the stand-ins and the shared text: glsl_shared.h)

// The sea's height above its still level at (x, z), and its slope, at wave time `t` (s), the island's wind heading
// (dirX, dirZ, unit) and the heights' multiplier `amp`
struct SeaWaveSample {
    float height, slopeX, slopeZ;
};
inline float seaWaveAmp(float openHeight, float depth) { return sea_glsl::seaWaveAmp(openHeight, depth); }
inline SeaWaveSample seaWaveAt(double x, double z, double t, float dirX, float dirZ, float amp) {
    const sea_glsl::vec3 h = sea_glsl::seaWaves(sea_glsl::vec2(static_cast<float>(x), static_cast<float>(z)), static_cast<float>(t),
                                                sea_glsl::vec2(dirX, dirZ), amp);
    return SeaWaveSample{h.x, h.y, h.z};
}

}  // namespace engine

#endif
