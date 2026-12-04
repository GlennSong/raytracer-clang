#ifndef RAYTRACER_ENGINE_SKY_WETNESS_H
#define RAYTRACER_ENGINE_SKY_WETNESS_H

// SURFACE WETNESS (ADR-0613, #377 step 3): how wet the ground and everything on it is, 0 dry .. 1 soaked, for an
// area -- one number a cell of the weather simulation (WeatherSim::wet), not one an object. It rises while it rains
// (the rain's mm against what a surface holds) and falls as the water evaporates: faster in sun and wind and warmth,
// slower in humid air. The renderer reads the camera's cell and the rain map (ADR-0612) says which points the rain
// reached: under a roof stays dry. The numbers are wetness.lua's.

#include <algorithm>
#include <cmath>
#include <vector>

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

// HOW THE RAIN LOOKS BY HOW HARD IT RAINS (ADR-0633; wetness.lua `rain`): a drizzle is fine, slow, faint drops, a
// downpour big fast bright ones. The curve is the data's points, by mm an hour; this only reads it, linearly between
// them (held at the ends). RainSystem reads it once a frame at the rain at the camera, for the near drops, and hands the
// same values to the renderer for the far rain's sheets (rain.glsl) -- one curve, read once.
struct RainDrops {
    float mmH = 0.0f;
    float fallMs = 8.0f;     // m/s: how fast the drops fall (a drop's terminal speed: ~4 for a drizzle's, ~9 a downpour's)
    float size = 1.0f;       // x the near drops' size (particles.lua `rain`)
    float length = 1.0f;     // x the far streaks' length (the eye's blur of a fall)
    float bright = 1.0f;     // x the far streaks' brightness
    float density = 0.5f;    // the share of the far rain's cells holding a streak
    float aloft = 1600.0f;   // near drops kept in the air round the camera
};
struct RainLook {
    std::vector<RainDrops> drops;   // by mm/h, ascending
    float carry = 0.8f;             // the share of the wind's speed a falling drop is carried at...
    float carryMaxMs = 12.0f;       // ...at most this (m/s)
    float slantMax = 1.2f;          // the far streaks' slant at most (m across per m down: 1.2 is ~50 degrees)
    float endJitter = 0.15f;        // a far streak ends up to this share of its distance above the ground under it
};
inline RainDrops rainDropsAt(const RainLook& look, float mmH) {
    RainDrops out;
    if (look.drops.empty()) return out;
    if (mmH <= look.drops.front().mmH) { out = look.drops.front(); }
    else if (mmH >= look.drops.back().mmH) { out = look.drops.back(); }
    else {
        for (std::size_t i = 1; i < look.drops.size(); ++i) {
            const RainDrops& a = look.drops[i - 1];
            const RainDrops& b = look.drops[i];
            if (mmH > b.mmH) continue;
            const float t = (mmH - a.mmH) / std::max(1e-6f, b.mmH - a.mmH);
            auto lerp = [t](float x, float y) { return x + (y - x) * t; };
            out.fallMs = lerp(a.fallMs, b.fallMs);
            out.size = lerp(a.size, b.size);
            out.length = lerp(a.length, b.length);
            out.bright = lerp(a.bright, b.bright);
            out.density = lerp(a.density, b.density);
            out.aloft = lerp(a.aloft, b.aloft);
            break;
        }
    }
    out.mmH = mmH;
    if (mmH <= 0.0f) out.aloft = 0.0f;
    return out;
}

}  // namespace engine

#endif
