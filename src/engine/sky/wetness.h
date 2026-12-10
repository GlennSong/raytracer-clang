#ifndef RAYTRACER_ENGINE_SKY_WETNESS_H
#define RAYTRACER_ENGINE_SKY_WETNESS_H

// SURFACE WETNESS (ADR-0613, #377 step 3): how wet the ground and everything on it is, 0 dry .. 1 soaked, for an
// area -- one number a cell of the weather simulation (WeatherSim::wet), not one an object. It rises while it rains
// (the rain's mm against what a surface holds) and falls as the water evaporates: faster in sun and wind and warmth,
// slower in humid air. The renderer reads the camera's cell and the rain map (ADR-0612) says which points the rain
// reached: under a roof stays dry. The numbers are wetness.lua's.

#include "../../rt_math.h"   // Vec3, Quat (rainHiddenAt)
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
    // PUDDLES FILL LATER AND SLOWER (ADR-0634): the water past a soaked surface's runs into its dips and gutters --
    // mm more of rain to fill them (wetness.lua puddles `fill_mm`), drying as the surface does but from deeper water
    float puddleFillMm = 4.0f;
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

// the puddles `dtS` seconds on (ADR-0634), 0 none .. 1 as big as they get: only the rain a soaked surface can no
// longer hold fills them (the wetness's last share: the rain beyond the film runs off into the dips), the air takes them
// back over their own depth -- so they come after the film and go after it
inline float puddleAfter(float puddle, float wet, float rainMmH, float evaporation, double dtS, const WetDrying& d) {
    const double runoff = static_cast<double>(rainMmH) * std::clamp((wet - 0.9f) / 0.1f, 0.0f, 1.0f);
    const double perHour = (runoff - evaporation) / std::max(0.05f, d.puddleFillMm);
    return static_cast<float>(std::clamp(puddle + perHour * dtS / 3600.0, 0.0, 1.0));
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
    // THE AIR THICK WITH RAIN (ADR-0634): the falling drops' extinction, per km, at `hazePerKm` x (mm/h)^hazePower
    // [rain's extinction law: ~0.25 R^0.63 /km, visibility 3.9 / it -- ~12 km in a drizzle, ~1.5 km at 40 mm/h]
    float hazePerKm = 0.25f, hazePower = 0.63f;
    // A STORM BUILDS (ADR-0634; Glenn: "the rain and wetness should increase over time"): the rain falling rises to a
    // new, heavier rate over this many seconds of weather -- a drizzle first, then the downpour; it eases off at once
    float onsetS = 300.0f;
    // RAIN FOLLOWS THE CLOUD OVERHEAD (ADR-0636; Glenn: "heavy rain under a sunny sky looks wrong"): under thin or no
    // cloud at most a sun shower; harder needs thick grey cloud, the most rising from `sunShowerMmH` at a cover of
    // `thickFrom` to `heaviestMmH` at `thickFull`
    float sunShowerMmH = 1.0f, thickFrom = 0.5f, thickFull = 0.85f, heaviestMmH = 100.0f;
    // CLOUD AND RAIN HERE (ADR-0636: the panel's and the `cloud`/`rain` hooks'): held over a disc this wide round the
    // camera, eased back to the weather's over `hereFadeS` of weather when let go
    float hereRadiusM = 1500.0f, hereFadeS = 120.0f;
    // DRIPS (#377 review 7): heard only under something that drips (cover over the listener: eaves, an awning, a tree),
    // as the rain eases off and for `dripsFadeS` real seconds after it stops, fading out
    float dripsFadeS = 40.0f;
    // SPLASHES (#377 review 9; Glenn: more in heavy rain "without blowing the frame rate"): drops striking, a second a m^2
    // within `splashNearM` of the camera, `splashPerM2At10` at 10 mm/h, rising as mm/h ^ `splashPower`; a quarter as
    // dense out to `splashRingM`. Each frame casts at most `splashRaysPerFrame` rays for the ground's and lays at most
    // `splashRoofsPerFrame` on the tops of the cars and people near by; a splash grows with the rain, up to `splashSizeMost`
    float splashPerM2At10 = 1.3f, splashPower = 0.8f, splashNearM = 6.0f, splashRingM = 14.0f, splashSizeMost = 1.6f;
    int splashRaysPerFrame = 40, splashRoofsPerFrame = 24;
    float splashRoofSize = 1.6f;   // x a roof's splash on top of that (the shots: at street distance they were specks)
};
// drops striking a second per m^2 near the camera at `mmH`
inline double splashesPerM2(const RainLook& look, double mmH) {
    return mmH <= 0.0 ? 0.0 : look.splashPerM2At10 * std::pow(mmH / 10.0, static_cast<double>(look.splashPower));
}
// ...over the whole ring (the near disc, and a quarter as dense to the ring's edge)
inline double splashesPerSecondAt(const RainLook& look, double mmH) {
    const double near = 3.14159265358979 * look.splashNearM * look.splashNearM;
    const double ring = 3.14159265358979 * (look.splashRingM * look.splashRingM - look.splashNearM * look.splashNearM);
    return splashesPerM2(look, mmH) * (near + 0.25 * std::max(0.0, ring));
}
// a splash's size, x particles.lua's: a drizzle's small, a downpour's big
inline double splashSize(const RainLook& look, double mmH) {
    return std::clamp(std::sqrt(std::max(0.0, mmH) / 10.0), 0.6, static_cast<double>(look.splashSizeMost));
}
// WHETHER THE RAIN IS HIDDEN (#377, RainSystem): the camera's eye inside the cabin it rides in (a train's, a car's: its
// box, `cabin` false when there is none), or -- with no cabin -- the listener in a building. Riding with the eye outside
// (third person) the rain still falls round it.
inline bool rainHiddenAt(const Vec3& eye, bool cabin, const Vec3& centre, const Quat& orientation, const Vec3& halfExtent,
                         bool inBuilding) {
    if (!cabin) return inBuilding;
    const Vec3 local = orientation.conjugate().rotate(eye - centre);
    return std::fabs(local.x) <= halfExtent.x && std::fabs(local.y) <= halfExtent.y && std::fabs(local.z) <= halfExtent.z;
}
// how loud the drips are, 0..1 (RainSystem's drip bed): under cover, out of a building or a car, the wetter the more,
// most as the rain eases and for a short while after it stops, then gone -- not for the hour the ground stays wet
inline float dripsLevel(const RainLook& look, float rainMmH, float wet, bool covered, bool enclosed, double sinceRainS) {
    if (!covered || enclosed) return 0.0f;
    const float easing = 1.0f - std::clamp(rainMmH / 1.5f, 0.0f, 1.0f);   // (a downpour drowns them)
    const float after = rainMmH > 0.0f ? 1.0f
                                       : 1.0f - static_cast<float>(std::clamp(sinceRainS / std::max(1.0f, look.dripsFadeS), 0.0, 1.0));
    return std::clamp(wet, 0.0f, 1.0f) * easing * after;
}
// the most rain (mm/h) that can fall under `cover` (0..1) of cloud: a sun shower under thin cloud, a downpour under thick
inline float rainCapByCloud(const RainLook& look, float cover) {
    const float t = std::clamp((cover - look.thickFrom) / std::max(1e-3f, look.thickFull - look.thickFrom), 0.0f, 1.0f);
    return look.sunShowerMmH + (look.heaviestMmH - look.sunShowerMmH) * t * t * (3.0f - 2.0f * t);
}
// ...and the cloud `mmH` of rain needs over it: none past a sun shower, else the cover the cap reaches it at
inline float cloudForRain(const RainLook& look, float mmH) {
    if (mmH <= look.sunShowerMmH) return 0.0f;
    float lo = look.thickFrom, hi = look.thickFull;
    for (int k = 0; k < 24; ++k) {
        const float mid = 0.5f * (lo + hi);
        (rainCapByCloud(look, mid) < mmH ? lo : hi) = mid;
    }
    return hi;
}
// the rain rate `dtS` seconds on, rising toward `target` over the onset (at the target's rate a second / onsetS),
// falling to it at once
inline float rainOnsetAfter(float now, float target, double dtS, const RainLook& look) {
    if (target <= now) return target;
    return static_cast<float>(std::min<double>(target, now + target * dtS / std::max(1.0f, look.onsetS)));
}
// the rain's extinction (per m) at `mmH`: added to the air's grey (Mie) scattering and extinction, so the far streets
// and towers fade into grey as hard as it rains (DayNightSystem; the aerial perspective, ADR-0370)
inline float rainHazePerM(const RainLook& look, float mmH) {
    return mmH > 0.0f ? 1e-3f * look.hazePerKm * std::pow(mmH, look.hazePower) : 0.0f;
}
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
