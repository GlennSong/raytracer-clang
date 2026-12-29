#ifndef RAYTRACER_ENGINE_WEATHER_CYCLE_H
#define RAYTRACER_ENGINE_WEATHER_CYCLE_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace engine {

// Sky WEATHER over the volumetric cloud deck (Glenn: "most of the time the
// clouds shouldn't be that dramatic unless there's a storm"). Four states,
// each a target point in the deck's knob space plus a sun dimmer. The states
// ride the SAME volumetrics: the weather map's cells (sky/cloud_map.h, ADR-0386)
// are laid from the eased cover, so EASING between targets grows or thins the
// clouds there — a front arriving, not a sky crossfade. The old
// default deck (coverage .5, density 1.0) is the Storm entry, correctly
// labeled at last; Fair is the everyday sky.
//
// Pure and window-free (the DayNightCycle idiom): DayNightSystem owns one,
// eases it per fixed step, and copies the live values onto its cloud knobs
// and sun intensity. Unit-tested headless in tests/test_weather_cycle.cpp.

// Ordered mild -> severe; the auto walk only ever steps to a neighbor, so a
// clear noon never jump-cuts to a thunderhead.
enum class WeatherKind : int { Clear = 0, Fair = 1, Overcast = 2, Storm = 3 };

// THE HIGH CLOUDS (ADR-0797): the share of the sky under each kind, 0..1 -- cirrus (hairs), the veil (cirrostratus, a
// milky sheet with a halo round the sun) and ripples (cirrocumulus, a mackerel sky)
struct HighClouds {
    float cirrus = 0.35f, veil = 0.0f, ripples = 0.0f;
};

// A state's TARGETS: the weather data's (assets/scripts/clouds.lua `weathers`, ADR-0388; sky/cloud_book.cpp), where
// a new kind of weather's numbers belong. The defaults below are fair's -- what every state is without clouds.lua.
struct WeatherTargets {
    // the share of the sky under cloud: the weather map's (ADR-0386) -- it was the share of a noise field over a
    // threshold, which read heavier than its number (fair's 0.32 filled the sky)
    float coverage = 0.22f;
    float density = 0.45f;    // optical thickness (Beer term) — dark bases at 1.0
    float scale = 1.10f;      // noise domain scale — bigger cells for heavy decks
    float sunScale = 1.00f;   // multiplier on the sun's intensity (kills shadows too)
    // An overcast sky is a giant diffuser: LESS direct light, MORE ambient,
    // and shadows nearly gone. Dimming only the sun (the first cut) kept
    // clear-sky contrast at lower brightness — "the lighting under the
    // clouds is still very harsh". ambientScale raises the fill; shadowSoften
    // fades the artistic shadow response toward shadowless.
    float ambientScale = 1.05f;   // multiplier on the level's ambient fill
    float shadowSoften = 0.08f;   // 0 = authored shadows, 1 = fully diffuse (no shadow)
    // The CLOUD TYPES the weather's map spreads over (ADR-0336; 0 stratus, 1/3 stratocumulus, 2/3 cumulus, 1
    // cumulonimbus): easing between states morphs the types too -- a front's puffs flatten into a deck.
    float typeLo = 0.47f, typeHi = 0.75f;
    // THE WIND the state blows (ADR-0337, wind.h): m/s at 10 m, and how squally
    float windSpeed = 6.0f, windGust = 0.35f;
    // THE SIMULATION's air (ADR-0390, sky/weather_sim.h): the humidity the sea gives it, the inversion's height (m),
    // how strongly sunlit land convects, and the large-scale lift (a front)
    float humidity = 0.80f, inversion = 2000.0f, convection = 1.0f, lift = 0.0f;
    // THE FRONT's DECK (ADR-0637): the least cloud the simulation keeps over land and sea alike, at any hour -- a
    // storm is a front, not an afternoon's convection (0: none, the cloud the air makes)
    float deck = 0.0f;
    // ...and THE MOST it lets form, whatever the land and the air would make (ADR-0809): a clear state's 0, so clear is clear
    float mostCloud = 1.0f;
    // THE RAIN (ADR-0611, sky/weather_sim.h): mm an hour where the simulation's cloud is whole, and the cloud a cell
    // must have before any falls (fair's: none)
    float rainRate = 0.0f, rainCover = 0.8f;
    // LIGHTNING (ADR-0635): strikes a minute round the camera (a storm's; none in plain rain)
    float lightningPerMin = 0.0f;
    // THE HIGH CLOUDS it holds, from the least to the most (ADR-0797): where between them the sky stands is the hour's
    // (highCloudPick), so two clear days do not have one sky
    HighClouds highLeast, highMost;
    // THE MIST (ADR-0798): how much of a light a kilometre of the air near the ground takes, over the clear air's own
    // (extinction /km), from the least to the most: the hour's (mistPick), and thickest about dawn (mistAt)
    float mistLeast = 0.0f, mistMost = 0.0f;
};

// THE AIR TEMPERATURE's hour (ADR-0611; airTemperature below)
struct AirTemperature {
    float meanC = 15.0f, swingC = 0.0f;
};

// THE WEATHER NOW, for the systems that follow it (WeatherSimSystem; rain and sound to come): DayNightSystem publishes
// it each step on the Wind's entity, its targets eased. `active` false: the weather is off (the level's own sky).
struct WeatherNow {
    WeatherTargets live;
    HighClouds high;          // the high clouds now (ADR-0797)
    bool active = false;
    WeatherKind kind = WeatherKind::Fair;   // the state it is in or easing to
    // THE AIR (ADR-0611): the hour's temperature (where it is: temperatureHereC with the simulation's cloud and the
    // ground's height), and the island's rain and temperature on the whole -- the means over the simulation's land,
    // WeatherSimSystem's (0 rain, the sea-level temperature, before it has stepped)
    AirTemperature air;
    float rainMmH = 0.0f, temperatureC = 15.0f;
    bool meansIn = false;   // (the simulation has put its means in)
    // how many times the weather has been SNAPPED to a state (`weather storm now`, a level's restore): the simulation
    // settles its field afresh when this changes (ADR-0634), rather than drifting toward the new state for hours
    uint32_t snaps = 0;
};

// The state's targets, from the weather data (clouds.lua; sky/cloud_book.cpp)
WeatherTargets weatherTargets(WeatherKind k);

inline const char* weatherKindName(WeatherKind k) {
    switch (k) {
        case WeatherKind::Clear:    return "clear";
        case WeatherKind::Overcast: return "overcast";
        case WeatherKind::Storm:    return "storm";
        case WeatherKind::Fair:     break;
    }
    return "fair";
}

inline bool weatherKindFromName(const std::string& name, WeatherKind& out) {
    if (name == "clear")    { out = WeatherKind::Clear;    return true; }
    if (name == "fair")     { out = WeatherKind::Fair;     return true; }
    if (name == "overcast") { out = WeatherKind::Overcast; return true; }
    if (name == "storm")    { out = WeatherKind::Storm;    return true; }
    return false;
}

// splitmix32 — the deterministic roll for the auto walk. Seeded per step so a
// fixed (seed, step) pair always rolls the same weather: replays replay.
// TODAY'S WEATHER (Glenn: "the city doesn't seem to have clear days, cloudy
// days, days in between"): the state a day starts in, from the level's seed
// and the day of year — clear three days in ten, fair four, overcast two,
// a storm one in twelve. The auto walk then steps from there every few
// hours. Deterministic, so a level's calendar is the same every launch.
inline WeatherKind weatherForDay(uint32_t seed, int dayOfYear);
inline uint32_t weatherHash(uint32_t seed, uint32_t step) {
    uint32_t x = seed * 0x9E3779B9u + step * 0x85EBCA6Bu;
    x ^= x >> 16; x *= 0x21F0AAADu;
    x ^= x >> 15; x *= 0x735A2D97u;
    x ^= x >> 15;
    return x;
}

// THE MIST by the hour (0..24): the night's cooled, damp air holds it until the sun has warmed the ground
inline float mistAt(float mist, double hour) {
    constexpr double kThickest = 6.5, kSpread = 1.5, kDawn = 2.0;   // the hour, how long about it, how much more
    const double t = (hour - kThickest) / kSpread;
    return static_cast<float>(mist * (1.0 + kDawn * std::exp(-t * t)));
}

// WHERE BETWEEN ITS LEAST AND MOST something of the sky stands at `hours` (the in-world clock since year one), 0..1: a
// slow wander of its own (`kind`), a new roll every kWanderHours eased into the next. By the seed and the hour alone: a
// replay has the same sky.
inline float skyWander(uint32_t seed, uint32_t kind, double hours) {
    constexpr double kWanderHours = 7.0;
    const double t = hours / kWanderHours, whole = std::floor(t);
    const float f = static_cast<float>(t - whole), ease = f * f * (3.0f - 2.0f * f);
    const uint32_t step = static_cast<uint32_t>(static_cast<int64_t>(whole));
    const auto roll = [&](uint32_t s) { return static_cast<float>(weatherHash(seed + kind, s) >> 8) / 16777216.0f; };
    return roll(step) + (roll(step + 1u) - roll(step)) * ease;
}
// ONE KIND LEADS (ADR-0809): the ripples stand only as far as the hairs stand back, so a sky is a mackerel sky or a sky of
// wisps and passes from one to the other, never both at their fullest
inline HighClouds highCloudPick(uint32_t seed, double hours) {
    constexpr float kRipplesWhole = 0.3f, kRipplesGone = 0.6f;   // the hairs' standing
    const float cirrus = skyWander(seed, 0xC1D0u, hours);
    const float room = std::min(1.0f, std::max(0.0f, (kRipplesGone - cirrus) / (kRipplesGone - kRipplesWhole)));
    return {cirrus, skyWander(seed, 0xC1D1u, hours), skyWander(seed, 0xC1D2u, hours) * room};
}
// ...and the mist, squared: most mornings have a little, now and then one has a lot
inline float mistPick(uint32_t seed, double hours) {
    const float w = skyWander(seed, 0xC1D3u, hours);
    return w * w;
}
inline HighClouds highCloudsBetween(const HighClouds& a, const HighClouds& b, const HighClouds& t) {
    return {a.cirrus + (b.cirrus - a.cirrus) * t.cirrus, a.veil + (b.veil - a.veil) * t.veil,
            a.ripples + (b.ripples - a.ripples) * t.ripples};
}

// A PLACE'S CLIMATE (ADR-0340): the odds of each state (clear, fair, overcast, storm; any scale) in midsummer and in
// midwinter, blended by the day of the year (cosine, coldest about 15 January in the north, flipped south of the
// equator); where the prevailing wind comes FROM (compass degrees, north 0, east 90); and a scale on the weather's wind
// (a windy coast, a sheltered valley). The default is the old fixed odds all year (30 / 42 / 20 / 8), a south-westerly.
// A level's "dayNight": {"climate": {...}} sets it.
struct WeatherClimate {
    float summer[4] = {36.0f, 50.0f, 24.0f, 10.0f};
    float winter[4] = {36.0f, 50.0f, 24.0f, 10.0f};
    float prevailingFromDeg = 225.0f;
    float windScale = 1.0f;
    // THE AIR'S WARMTH (ADR-0611): the day's mean at sea level in midsummer and in midwinter (blended by the day of the
    // year as the odds are), and the day's swing from its coolest, near dawn, to its warmest, mid-afternoon, under a
    // clear sky. A level's climate sets them ("summerMeanC", "winterMeanC", "dayRangeC"). [~ estimates: a mild coast]
    float summerMeanC = 22.0f, winterMeanC = 10.0f, dayRangeC = 8.0f;
};

// THE AIR TEMPERATURE (ADR-0611): the hour's, from the climate, the day of the year, the latitude and the hour --
// `meanC` the day's mean at sea level, `swingC` the hour's way from it under a clear sky (+ in the afternoon, - before
// dawn). Where it is: cloud holds the swing back (a grey day stays near the mean, a cloudy night does not cool), and
// the air is 6.5 degrees cooler a kilometre up (the standard lapse rate). Feels like: the wind chills cold air (the
// North American wind chill index, Environment Canada, for air at 10 C or under and wind over 4.8 km/h).
inline AirTemperature airTemperature(const WeatherClimate& c, int dayOfYear, double latitudeDeg, double hours) {
    const double w = 0.5 + 0.5 * std::cos((dayOfYear - 15) * 6.283185307179586 / 365.25);   // 1 midwinter (north)
    const double wint = latitudeDeg < 0.0 ? 1.0 - w : w;
    AirTemperature a;
    a.meanC = static_cast<float>(c.summerMeanC + (c.winterMeanC - c.summerMeanC) * wint);
    a.swingC = static_cast<float>(0.5 * c.dayRangeC * std::cos((hours - 15.0) * 6.283185307179586 / 24.0));
    return a;
}
inline float temperatureHereC(const AirTemperature& a, float cloud, float heightM) {
    const float held = 1.0f - 0.6f * std::clamp(cloud, 0.0f, 1.0f);
    return a.meanC + a.swingC * held - 0.0065f * std::max(0.0f, heightM);
}
// THE HEAT INDEX (ADR-0728): how hot air of `airC` at relative humidity `rh` (0..1) feels -- the US National Weather
// Service's regression (Rothfusz 1990, in Fahrenheit), with Steadman's simple form below 80 F. The air itself below
// 26.7 C (80 F), where humidity hardly matters to how warm it feels.
inline float heatIndexC(float airC, float rh) {
    if (airC < 26.7f) return airC;
    const float T = airC * 1.8f + 32.0f, R = std::clamp(rh, 0.0f, 1.0f) * 100.0f;
    float hi = 0.5f * (T + 61.0f + (T - 68.0f) * 1.2f + R * 0.094f);
    if ((hi + T) * 0.5f >= 80.0f)
        hi = -42.379f + 2.04901523f * T + 10.14333127f * R - 0.22475541f * T * R - 0.00683783f * T * T -
             0.05481717f * R * R + 0.00122874f * T * T * R + 0.00085282f * T * R * R - 0.00000199f * T * T * R * R;
    return std::max(airC, (hi - 32.0f) / 1.8f);
}
// How warm it feels: the wind chilling cold air (below), the humidity heating hot air (ADR-0728; `rh` < 0: not known)
inline float feelsLikeC(float airC, float windMs, float rh = -1.0f) {
    if (rh >= 0.0f && airC >= 26.7f) return heatIndexC(airC, rh);
    const float kmh = windMs * 3.6f;
    if (airC > 10.0f || kmh <= 4.8f) return airC;
    const float v = std::pow(kmh, 0.16f);
    return 13.12f + 0.6215f * airC - 11.37f * v + 0.3965f * airC * v;
}

// The state a DAY opens with: the seed, the year and the day picked through the climate's odds for that day
inline WeatherKind weatherForDay(uint32_t seed, int dayOfYear, int year, const WeatherClimate& c, double latitudeDeg) {
    const double w = 0.5 + 0.5 * std::cos((dayOfYear - 15) * 6.283185307179586 / 365.25);   // 1 midwinter (north)
    const double wint = latitudeDeg < 0.0 ? 1.0 - w : w;
    double odds[4], sum = 0.0;
    for (int i = 0; i < 4; ++i) {
        odds[i] = std::max(0.0, c.summer[i] + (c.winter[i] - c.summer[i]) * wint);
        sum += odds[i];
    }
    if (sum <= 0.0) return WeatherKind::Fair;
    const uint32_t step = static_cast<uint32_t>(year) * 400u + static_cast<uint32_t>(dayOfYear) + 1000u;
    double r = (weatherHash(seed ^ 0xA5A5u, step) % 100000u) / 100000.0 * sum;
    for (int i = 0; i < 4; ++i) {
        if (r < odds[i]) return static_cast<WeatherKind>(i);
        r -= odds[i];
    }
    return WeatherKind::Storm;
}

// The walk within a day is seeded by the day too, so a given day's weather is the same every time it is lived
inline uint32_t weatherDaySeed(uint32_t seed, int dayOfYear, int year) {
    return weatherHash(seed ^ 0x51ED27u, static_cast<uint32_t>(year) * 400u + static_cast<uint32_t>(dayOfYear));
}

inline WeatherKind weatherForDay(uint32_t seed, int dayOfYear) {
    const uint32_t r = weatherHash(seed ^ 0xA5A5u, static_cast<uint32_t>(dayOfYear) + 1000u) % 120u;
    if (r < 36u) return WeatherKind::Clear;      // 30 %
    if (r < 86u) return WeatherKind::Fair;       // 42 %
    if (r < 110u) return WeatherKind::Overcast;  // 20 %
    return WeatherKind::Storm;                   // 8 %
}

struct WeatherCycle {
    WeatherKind state = WeatherKind::Fair;
    uint32_t snaps = 0;   // snap()s so far (WeatherNow::snaps: the simulation re-settles on a change, ADR-0634)

    // Live (eased) values — what the renderer shows THIS frame.
    float coverage = 0.22f;
    float density  = 0.45f;
    float scale    = 1.10f;
    float sunScale = 1.00f;
    float ambientScale = 1.05f;
    float shadowSoften = 0.08f;
    float typeLo = 0.47f, typeHi = 0.75f;
    float windSpeed = 6.0f, windGust = 0.35f;
    float humidity = 0.80f, inversion = 2000.0f, convection = 1.0f, lift = 0.0f;
    float rainRate = 0.0f, rainCover = 0.8f;
    float lightningPerMin = 0.0f;
    float deck = 0.0f;   // (ADR-0637)
    float mostCloud = 1.0f;   // (ADR-0809)
    float mist = 0.0f;   // (ADR-0798)
    HighClouds high;                             // (ADR-0797) eased like the rest: in well before a front has crossed
    HighClouds highPick{0.5f, 0.5f, 0.5f};       // the hour's (highCloudPick), set by whoever keeps the clock
    float mistPick = 0.25f;                      // ...and the mist's

    bool autoMode = false;
    double sinceStepHours = 0.0;   // in-world hours since the last auto roll
    uint32_t autoSteps = 0;        // roll counter — the hash's step input

    static constexpr double kAutoHours = 4.0;    // in-world hours between rolls
    // Exponential approach: ~63% of the gap closes per tau of sim time, so a
    // front takes a couple of minutes to fully arrive instead of popping.
    static constexpr double kTauSeconds = 40.0;

    void ease(double dtSeconds) {
        const WeatherTargets t = weatherTargets(state);
        const float a =
            static_cast<float>(1.0 - std::exp(-dtSeconds / kTauSeconds));
        coverage += (t.coverage - coverage) * a;
        density  += (t.density  - density)  * a;
        scale    += (t.scale    - scale)    * a;
        sunScale += (t.sunScale - sunScale) * a;
        ambientScale += (t.ambientScale - ambientScale) * a;
        shadowSoften += (t.shadowSoften - shadowSoften) * a;
        typeLo += (t.typeLo - typeLo) * a;
        typeHi += (t.typeHi - typeHi) * a;
        windSpeed += (t.windSpeed - windSpeed) * a;
        windGust += (t.windGust - windGust) * a;
        humidity += (t.humidity - humidity) * a;
        inversion += (t.inversion - inversion) * a;
        convection += (t.convection - convection) * a;
        lift += (t.lift - lift) * a;
        rainRate += (t.rainRate - rainRate) * a;
        rainCover += (t.rainCover - rainCover) * a;
        lightningPerMin += (t.lightningPerMin - lightningPerMin) * a;
        deck += (t.deck - deck) * a;
        mostCloud += (t.mostCloud - mostCloud) * a;
        mist += (t.mistLeast + (t.mistMost - t.mistLeast) * mistPick - mist) * a;
        high = highCloudsBetween(high, highCloudsBetween(t.highLeast, t.highMost, highPick), {a, a, a});
    }
    // the live values as targets (WeatherNow)
    WeatherTargets live() const {
        WeatherTargets t;
        t.coverage = coverage; t.density = density; t.scale = scale; t.sunScale = sunScale;
        t.ambientScale = ambientScale; t.shadowSoften = shadowSoften; t.typeLo = typeLo; t.typeHi = typeHi;
        t.windSpeed = windSpeed; t.windGust = windGust;
        t.humidity = humidity; t.inversion = inversion; t.convection = convection; t.lift = lift;
        t.rainRate = rainRate; t.rainCover = rainCover;
        t.lightningPerMin = lightningPerMin;
        t.deck = deck;
        t.mostCloud = mostCloud;
        t.mistLeast = t.mistMost = mist;
        t.highLeast = t.highMost = high;
        return t;
    }

    // Jump straight to the state's targets (state restore at level start —
    // yesterday's storm shouldn't fade in from today's clear boot).
    void snap() {
        ++snaps;
        const WeatherTargets t = weatherTargets(state);
        coverage = t.coverage;
        density  = t.density;
        scale    = t.scale;
        sunScale = t.sunScale;
        ambientScale = t.ambientScale;
        shadowSoften = t.shadowSoften;
        typeLo = t.typeLo;
        typeHi = t.typeHi;
        windSpeed = t.windSpeed;
        windGust = t.windGust;
        humidity = t.humidity;
        inversion = t.inversion;
        convection = t.convection;
        lift = t.lift;
        rainRate = t.rainRate;
        rainCover = t.rainCover;
        lightningPerMin = t.lightningPerMin;
        deck = t.deck;
        mostCloud = t.mostCloud;
        mist = t.mistLeast + (t.mistMost - t.mistLeast) * mistPick;
        high = highCloudsBetween(t.highLeast, t.highMost, highPick);
    }

    // Advance the auto clock by in-world hours. At each kAutoHours boundary:
    // half stay, a quarter step milder, a quarter step harsher — clamped at
    // the chain's ends, one neighbor at most.
    void advanceAuto(double hours, uint32_t seed) {
        if (!autoMode) return;
        sinceStepHours += hours;
        while (sinceStepHours >= kAutoHours) {
            sinceStepHours -= kAutoHours;
            const uint32_t roll = weatherHash(seed, ++autoSteps) & 3u;
            int s = static_cast<int>(state);
            if (roll == 2u) s = std::max(0, s - 1);
            else if (roll == 3u) s = std::min(3, s + 1);
            state = static_cast<WeatherKind>(s);
        }
    }
};

}  // namespace engine

#endif
