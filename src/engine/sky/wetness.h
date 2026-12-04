#ifndef RAYTRACER_ENGINE_SKY_WETNESS_H
#define RAYTRACER_ENGINE_SKY_WETNESS_H

// SURFACE WETNESS (ADR-0613, #377 step 3): how wet the ground and everything on it is, 0 dry .. 1 soaked, for an
// area -- one number a cell of the weather simulation (WeatherSim::wet), not one an object. It rises while it rains
// (the rain's mm against what a surface holds) and falls as the water evaporates: faster in sun and wind and warmth,
// slower in humid air. The renderer reads the camera's cell and the rain map (ADR-0612) says which points the rain
// reached: under a roof stays dry. The numbers are wetness.lua's.

#include <algorithm>
#include <cmath>

namespace engine {

// filling and drying (wetness.lua `soak_mm`, `dry`)
struct WetDrying {
    float soakMm = 0.6f;       // mm of water a surface holds when soaked (more runs off)
    float baseMmH = 0.32f;     // mm an hour evaporating in still dry air at 15 C in the dark (Dalton's law's scale)
    float windPerMs = 0.15f;   // ...times 1 + this per m/s of wind
    float sun = 2.0f;          // ...times 1 + this in full sun (under a clear sky at noon)
    float doublePerC = 10.0f;  // ...doubling every this many degrees warmer (the water's vapour pressure)
};

// mm an hour evaporating: in `sunlight` 0..1 (the sun's height x the sky's clearness), wind m/s, air C, relative
// humidity 0..1. None at or below freezing (the water stays as it is; ice is for snow, later).
inline float evaporationMmH(const WetDrying& d, float sunlight, float windMs, float airC, float humidity) {
    if (airC <= 0.0f) return 0.0f;
    const float dryAir = std::clamp(1.0f - humidity, 0.0f, 1.0f);
    const float warmth = std::exp2((airC - 15.0f) / std::max(1.0f, d.doublePerC));
    return d.baseMmH * dryAir * (1.0f + d.windPerMs * std::max(0.0f, windMs)) *
           (1.0f + d.sun * std::clamp(sunlight, 0.0f, 1.0f)) * warmth;
}

// the wetness `dtS` seconds on: the rain fills what the surface holds, the air takes it back, 0..1
inline float wetnessAfter(float wet, float rainMmH, float evaporation, double dtS, const WetDrying& d) {
    const double perHour = (static_cast<double>(rainMmH) - evaporation) / std::max(0.01f, d.soakMm);
    return static_cast<float>(std::clamp(wet + perHour * dtS / 3600.0, 0.0, 1.0));
}

// A PERSON'S WETNESS (ADR-0616): the one rule for the city's people (CitySim::stepWetness) and the player
// (WeatherSimSystem). Out in the rain and not covered, they soak at the rain against `soakMm`; out of it they dry --
// within the hour indoors or riding, slower outside.
struct PersonWetRules {
    float soakMm = 1.5f;        // mm of rain that soaks someone through
    float dryIndoorsH = 0.75f;  // hours to dry indoors (or riding)
    float dryOutdoorsH = 2.0f;  // ...and outdoors out of the rain
};
// `inside`: indoors or riding; `covered`: out of doors but under a roof, an awning, a shelter or a tree
inline float personWetAfter(float wet, float rainMmH, bool inside, bool covered, double dtS, const PersonWetRules& r) {
    if (inside) return static_cast<float>(std::max(0.0, wet - dtS / (std::max(0.01f, r.dryIndoorsH) * 3600.0)));
    if (covered || rainMmH <= 0.0f) return static_cast<float>(std::max(0.0, wet - dtS / (std::max(0.01f, r.dryOutdoorsH) * 3600.0)));
    return static_cast<float>(std::min(1.0, wet + rainMmH * dtS / (std::max(0.05f, r.soakMm) * 3600.0)));
}

}  // namespace engine

#endif
