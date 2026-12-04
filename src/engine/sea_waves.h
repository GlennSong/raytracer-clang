#ifndef RAYTRACER_ENGINE_SEA_WAVES_H
#define RAYTRACER_ENGINE_SEA_WAVES_H

// THE SEA'S HEIGHT ON THE CPU (ADR-0632): the very text the GPU runs, shaders/vulkan/sea_waves.glsl, included here
// through the few stand-ins for GLSL it uses. Floats on purpose, as the GPU's: the swimmer and the drawn sea agree to
// rounding. Change the waves in that file; nothing here.

#include <cmath>

namespace engine {
namespace sea_glsl {

struct vec2 {
    float x, y;
    vec2(float a, float b) : x(a), y(b) {}
};
struct vec3 {
    float x, y, z;
    vec3(float a, float b, float c) : x(a), y(b), z(c) {}
};
inline vec3 operator+(const vec3& a, const vec3& b) { return vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
inline float dot(const vec2& a, const vec2& b) { return a.x * b.x + a.y * b.y; }
inline float sin(float v) { return std::sin(v); }
inline float cos(float v) { return std::cos(v); }
inline float sqrt(float v) { return std::sqrt(v); }
inline float pow(float a, float b) { return std::pow(a, b); }
inline float min(float a, float b) { return a < b ? a : b; }
inline float max(float a, float b) { return a > b ? a : b; }
inline float clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

#define SEA_INLINE inline
#include "../../shaders/vulkan/sea_waves.glsl"
#undef SEA_INLINE

}  // namespace sea_glsl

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
