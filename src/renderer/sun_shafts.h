#ifndef RAYTRACER_RENDERER_SUN_SHAFTS_H
#define RAYTRACER_RENDERER_SUN_SHAFTS_H

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "renderer.h"

namespace engine {

constexpr float kShaftsOutside = 0.4f;   // how far outside the picture the sun still throws them (sun_shafts.glsl kOutside)

// THE SHAFTS OF LIGHT's strength this frame (ADR-0814; shaders/vulkan/sun_shafts.glsl), for both backends: `asked` the
// level's (bloomParams.shafts), times the mist there is to show them, the share of the sun the weather leaves a sharp beam
// (none under a closed deck) and the sun's height, gone as it sets. RT_SUN_SHAFTS=0 none, another number in place of the level's.
inline float sunShaftStrength(const PhysicalSkyFrame& sky, float asked) {
    constexpr float kWhole = 2.0f;
    constexpr float kMist = 3.4e-5f;           // extinction /m of a slightly hazy day, where a beam is whole
    constexpr float kLeast = 0.35f, kMost = 1.3f;
    constexpr double kLowSun = 0.05;           // the sine of the height it is whole from (as the sun's rays, ADR-0798)
    static const char* env = std::getenv("RT_SUN_SHAFTS");
    if (env) asked = static_cast<float>(std::atof(env));
    if (!sky.enabled || !sky.lightIsSun || sky.lightDir.y <= 0.0 || asked <= 0.0f) return 0.0f;
    const float mist = std::clamp(std::sqrt(sky.mieExtinction / kMist), kLeast, kMost);
    const float high = static_cast<float>(std::min(1.0, sky.lightDir.y / kLowSun));
    return asked * kWhole * mist * high * std::clamp(sky.lightSharp, 0.0f, 1.0f);
}

}  // namespace engine

#endif
