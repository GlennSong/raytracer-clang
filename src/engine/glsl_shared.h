#ifndef RAYTRACER_ENGINE_GLSL_SHARED_H
#define RAYTRACER_ENGINE_GLSL_SHARED_H

// SHARED TEXT ON THE CPU (ADR-0632, ADR-0619): the few shader files written in the subset GLSL and C++ share, included
// here through stand-ins for the GLSL they use, so the CPU runs exactly the text the GPU runs:
//   shaders/vulkan/noise2.glsl     the value noise (hash21, vnoise2, fbm2)
//   shaders/vulkan/sea_waves.glsl  the sea's height (seaWaves, seaWaveAmp): the swimmer rides the drawn sea
//   shaders/vulkan/sea_caps.glsl   the sea's wave trains' phases and its whitecaps: the spray rises where they break
//   shaders/vulkan/lamp_shadows.glsl  a lamp's falloff, the lamp shadows' pick ranking and their mask's slots (ADR-0667)
//   shaders/vulkan/local_exposure.glsl  how far bright and dark parts of the picture are turned down and up (ADR-0812)
// Floats on purpose, as the GPU's. Change those files, not this one; a stand-in added here is for the subset they
// may use (each file's header says which).

#include <cmath>
#include <cstdint>
#include <cstring>

namespace engine {
namespace glsl {

using uint = std::uint32_t;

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
inline float exp(float v) { return std::exp(v); }
inline float exp2(float v) { return std::exp2(v); }
inline float tanh(float v) { return std::tanh(v); }
inline float sqrt(float v) { return std::sqrt(v); }
inline float pow(float a, float b) { return std::pow(a, b); }
inline float floor(float v) { return std::floor(v); }
inline float fract(float v) { return v - std::floor(v); }
inline float min(float a, float b) { return a < b ? a : b; }
inline float max(float a, float b) { return a > b ? a : b; }
inline float clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float smoothstep(float e0, float e1, float v) {
    const float t = clamp((v - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
inline uint floatBitsToUint(float f) {
    uint u;
    std::memcpy(&u, &f, sizeof u);
    return u;
}

#define SHARED_INLINE inline
#define SEA_INLINE inline
#include "../../shaders/vulkan/noise2.glsl"
#include "../../shaders/vulkan/sea_waves.glsl"
#include "../../shaders/vulkan/sea_caps.glsl"
#include "../../shaders/vulkan/lamp_shadows.glsl"
#include "../../shaders/vulkan/local_exposure.glsl"
#undef SEA_INLINE
#undef SHARED_INLINE

}  // namespace glsl
}  // namespace engine

#endif
