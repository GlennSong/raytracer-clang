// SURFACES IN THE RAIN (ADR-0613/0614; engine/sky/wetness.h, WeatherSim::wet, wetness.lua): the ground soaks in
// minutes of rain, dries over an hour or so on a mild breezy afternoon and much slower on a still humid night, not
// at all in a frost; on a fair day it stays exactly dry; the data reads.
#include "test_framework.h"

#include "../src/engine/sky/wetness.h"
#include "../src/engine/sky/weather_sim.h"
#include "../src/engine/scripting/wetness_lua.h"
#include "../src/engine/script_assets.h"

#include <cmath>
#include <cstdio>

using namespace engine;

namespace {
// minutes from `wet` until it is under `until`, stepping a minute at a time (-1: not within a day)
double minutesToDry(const WetDrying& d, float evaporation, float wet = 1.0f, float until = 0.05f) {
    for (int m = 0; m < 24 * 60; ++m) {
        if (wet < until) return m;
        wet = wetnessAfter(wet, 0.0f, evaporation, 60.0, d);
    }
    return -1.0;
}
}  // namespace

TEST_CASE(wetness_soaks_in_minutes_of_rain_and_dries_by_the_weather) {
    const WetDrying d = wetBook().drying;
    CHECK(wetBook().loaded);
    // soaking: moderate rain (3 mm/h) soaks the ground in about a quarter of an hour; a drizzle (0.5) takes longer
    float wet = 0.0f;
    int minutes = 0;
    while (wet < 0.99f && minutes < 600) { wet = wetnessAfter(wet, 3.0f, evaporationMmH(d, 0.0f, 3.0f, 12.0f, 0.95f), 60.0, d); ++minutes; }
    std::printf("    [wet] soaked by 3 mm/h in %d min\n", minutes);
    CHECK(minutes >= 5 && minutes <= 25);
    // drying, a soaked street to nearly dry:
    const double afternoon = minutesToDry(d, evaporationMmH(d, 0.8f, 5.0f, 18.0f, 0.65f));   // mild, breezy, sunny
    const double night = minutesToDry(d, evaporationMmH(d, 0.0f, 1.0f, 10.0f, 0.9f));       // still, humid, dark
    const double frost = minutesToDry(d, evaporationMmH(d, 0.0f, 1.0f, -2.0f, 0.8f));
    std::printf("    [wet] dried: a breezy sunny afternoon %.0f min, a still humid night %.0f min, a frost %.0f\n",
                afternoon, night, frost);
    CHECK(afternoon >= 30.0 && afternoon <= 120.0);
    CHECK(night < 0.0 || night > 4.0 * afternoon);
    CHECK(frost < 0.0);
    // each of sun, wind, warmth and dry air hastens it
    const float base = evaporationMmH(d, 0.3f, 3.0f, 12.0f, 0.8f);
    CHECK(evaporationMmH(d, 0.9f, 3.0f, 12.0f, 0.8f) > base);
    CHECK(evaporationMmH(d, 0.3f, 8.0f, 12.0f, 0.8f) > base);
    CHECK(evaporationMmH(d, 0.3f, 3.0f, 22.0f, 0.8f) > base);
    CHECK(evaporationMmH(d, 0.3f, 3.0f, 12.0f, 0.5f) > base);
    CHECK(evaporationMmH(d, 0.3f, 3.0f, 12.0f, 1.0f) == 0.0f);
    // it stays 0..1
    CHECK(wetnessAfter(0.9f, 50.0f, 0.0f, 3600.0, d) == 1.0f);
    CHECK(wetnessAfter(0.1f, 0.0f, 5.0f, 3600.0, d) == 0.0f);
}

namespace {
HeightRaster island() {
    return rasterizeHeights(
        [](double x, double z) { return 1400.0 * std::max(0.0, 1.0 - std::hypot(x, z) / 12000.0) - 50.0 * (std::hypot(x, z) > 12000.0); },
        -32000.0, -32000.0, 64000.0, 256);
}
WeatherSimInputs afternoon() {
    WeatherSimInputs in;
    in.windX = 1.0f;
    in.windSpeed = 6.0f;
    in.sunUp = 0.9f;
    in.air.meanC = 16.0f;
    in.air.swingC = 3.0f;
    in.drying = wetBook().drying;
    return in;
}
float meanWet(const WeatherSim& s) {
    double sum = 0.0;
    std::size_t n = 0;
    for (std::size_t k = 0; k < s.wet().size(); ++k)
        if (s.land()[k] > 0.5f) { sum += s.wet()[k]; ++n; }
    return n ? static_cast<float>(sum / n) : 0.0f;
}
}  // namespace

// THE WEATHER'S GROUND (ADR-0613): a fair day leaves it exactly dry; a storm wets the land where it rains; once the
// storm passes, a sunny afternoon dries it again
TEST_CASE(weather_sim_the_ground_wets_in_a_storm_and_dries_after) {
    WeatherSim s;
    s.init(island(), 0.0, 128);
    WeatherSimInputs fair = afternoon();
    s.settle(fair);
    for (float w : s.wet()) CHECK(w == 0.0f);
    WeatherSimInputs storm = fair;
    storm.weather.humidity = 0.95f;
    storm.weather.lift = 0.20f;
    storm.weather.convection = 1.6f;
    storm.weather.inversion = 9000.0f;
    storm.weather.rainRate = 10.0f;
    storm.weather.rainCover = 0.6f;
    storm.dt = 2.0 * 3600.0;
    s.step(storm);
    const float wetStorm = meanWet(s);
    float wettest = 0.0f;
    for (std::size_t k = 0; k < s.wet().size(); ++k) {
        CHECK(s.wet()[k] >= 0.0f && s.wet()[k] <= 1.0f);
        if (s.rain()[k] > 1.0f) wettest = std::max(wettest, s.wet()[k]);
    }
    fair.dt = 3.0 * 3600.0;
    s.step(fair);
    const float wetAfter = meanWet(s);
    std::printf("    [wet] the island's land: %.3f in the storm, %.3f three sunny hours after\n", wetStorm, wetAfter);
    CHECK(wettest > 0.95f);          // where it pours the ground is soaked
    CHECK(wetStorm > 0.3f);
    CHECK(wetAfter < 0.5f * wetStorm);
}

// THE DATA (wetness.lua): the shipped file reads, a bad value or an unknown surface is refused
TEST_CASE(wetness_lua_reads_and_refuses_what_is_wrong) {
    WetBook book;
    std::string err;
    CHECK(loadWetnessSource(loadScriptCode("wetness.lua", ""), book, &err));
    CHECK(book.loaded);
    CHECK(book.look.porosity[static_cast<int>(RenderMaterial::Surface::Brick)] > 0.5f);
    CHECK(book.look.porosity[static_cast<int>(RenderMaterial::Surface::TerrainLayers)] ==
          book.look.porosity[static_cast<int>(RenderMaterial::Surface::TerrainGround)]);
    CHECK(book.look.glass == 0.0f && book.look.metal == 0.0f);
    WetBook bad;
    // a lawn keeps little of the film (it soaks in), a street all of it
    CHECK(book.look.film[static_cast<int>(RenderMaterial::Surface::TerrainLayers)] < 0.5f);
    CHECK(book.look.film[static_cast<int>(RenderMaterial::Surface::Asphalt)] == 1.0f);
    CHECK(!loadWetnessSource("return { porosity = {}, film = { lawn = 0.5 } }", bad, &err));
    // puddles (ADR-0615): the streets and pavements hold them, the lawns and walls do not; a bad table is refused
    CHECK(book.look.puddle[static_cast<int>(RenderMaterial::Surface::RoadMarkings)] > 0.0f);
    CHECK(book.look.puddle[static_cast<int>(RenderMaterial::Surface::Pavement)] > 0.0f);
    CHECK(book.look.puddle[static_cast<int>(RenderMaterial::Surface::TerrainLayers)] == 0.0f);
    CHECK(book.look.puddle[static_cast<int>(RenderMaterial::Surface::Brick)] == 0.0f);
    CHECK(book.look.puddleStart > 0.5f && book.look.puddleStart < 1.0f);
    CHECK(!loadWetnessSource("return { porosity = {}, puddles = { start = 1.0 } }", bad, &err));
    CHECK(!loadWetnessSource("return { porosity = {}, puddles = { by_surface = { lawn = 1 } } }", bad, &err));
    CHECK(!loadWetnessSource("return { porosity = { brick = 1.5 } }", bad, &err));
    CHECK(!loadWetnessSource("return { porosity = { granite = 0.5 } }", bad, &err));
    CHECK(!loadWetnessSource("return { soak_mm = 0, porosity = {} }", bad, &err));
    CHECK(!bad.loaded);
}

// A PERSON'S WETNESS ON THE INSTANCE'S BOTTOM ROW (ADR-0616) is data, never geometry: with it set (and a lamp mask
// beside it), the instance's centre, scale, world box and the ray-traced scene's 3x4 transform are exactly as without.
// (The bus board's stretched triangles came from a lamp mask on this row read as a transform.)
TEST_CASE(a_wet_value_on_the_bottom_row_moves_no_bounds_and_no_ray_transform) {
    Mat4 clean = Mat4::translate(12.5, 3.0, -40.0) * Mat4::rotateY(0.7) * Mat4::scale(1.2, 1.1, 0.9);
    Mat4 wet = clean;
    wet.m[3][2] = 0.85;   // a person, soaked
    wet.m[3][0] = 3.0;    // ...and a lamp mask beside it (as a car carries)
    const Vec3 p(0.3, 0.9, -0.2), lo(-0.4, 0.0, -0.3), hi(0.4, 1.8, 0.3);
    const Vec3 c0 = instanceCentre(clean, p), c1 = instanceCentre(wet, p);
    CHECK(c0.x == c1.x && c0.y == c1.y && c0.z == c1.z);
    CHECK(instanceScale(clean) == instanceScale(wet));
    Vec3 a0, b0, a1, b1;
    transformedAABB(clean, lo, hi, a0, b0);
    transformedAABB(wet, lo, hi, a1, b1);
    CHECK(a0.x == a1.x && a0.y == a1.y && a0.z == a1.z && b0.x == b1.x && b0.y == b1.y && b0.z == b1.z);
    float r0[12], r1[12];
    Renderer::rayTransformRows(clean, r0);
    Renderer::rayTransformRows(wet, r1);
    bool same = true;
    for (int i = 0; i < 12; ++i) same = same && r0[i] == r1[i];
    CHECK(same);
}

TEST_CASE(the_rain_looks_as_hard_as_it_rains) {
    // ADR-0633: wetness.lua's `rain` -- the drops by how hard it rains, one curve read for the near drops and the far
    // rain alike (rainDropsAt: linear between the data's points, held at the ends)
    WetBook book;
    std::string err;
    CHECK(loadWetnessSource(loadScriptCode("wetness.lua", ""), book, &err));
    const RainLook& r = book.rain;
    CHECK(r.drops.size() >= 2);
    const RainDrops drizzle = rainDropsAt(r, 1.5f), moderate = rainDropsAt(r, 7.0f), downpour = rainDropsAt(r, 40.0f);
    std::printf("    [rain look] 1.5 mm/h: fall %.1f m/s, size %.2f, length %.2f, bright %.2f, density %.2f, %0.f aloft\n",
                drizzle.fallMs, drizzle.size, drizzle.length, drizzle.bright, drizzle.density, drizzle.aloft);
    std::printf("    [rain look] 7 mm/h:   fall %.1f m/s, size %.2f, length %.2f, bright %.2f, density %.2f, %0.f aloft\n",
                moderate.fallMs, moderate.size, moderate.length, moderate.bright, moderate.density, moderate.aloft);
    std::printf("    [rain look] 40 mm/h:  fall %.1f m/s, size %.2f, length %.2f, bright %.2f, density %.2f, %0.f aloft\n",
                downpour.fallMs, downpour.size, downpour.length, downpour.bright, downpour.density, downpour.aloft);
    // a drizzle, a moderate rain and a downpour each look their own: slower, smaller, shorter, fainter, fewer
    for (const auto& [lo, hi] : {std::pair{drizzle, moderate}, std::pair{moderate, downpour}}) {
        CHECK(lo.fallMs < hi.fallMs && lo.size < hi.size && lo.length < hi.length);
        CHECK(lo.bright < hi.bright && lo.density < hi.density && lo.aloft < hi.aloft);
    }
    CHECK(downpour.density > 2.5f * drizzle.density);   // (a downpour's far rain several times as thick)
    // between two points: linear; past the ends: held; dry: nothing aloft
    const RainDrops& a = r.drops[0];
    const RainDrops& b = r.drops[1];
    const RainDrops mid = rainDropsAt(r, 0.5f * (a.mmH + b.mmH));
    CHECK_APPROX(mid.fallMs, 0.5f * (a.fallMs + b.fallMs), 1e-4f);
    CHECK_APPROX(rainDropsAt(r, 500.0f).fallMs, r.drops.back().fallMs, 1e-6f);
    CHECK(rainDropsAt(r, 0.0f).aloft == 0.0f);
    // the wind: carried at a share of it, a slant the far rain may take at a 10+ m/s wind (Glenn: it should lean)
    CHECK(r.carry > 0.0f && r.carryMaxMs >= 10.0f && r.slantMax >= 1.0f);
    // a curve out of order, or a drop out of range, does not read
    WetBook bad;
    CHECK(!loadWetnessSource("return { porosity = {}, rain = { drops = { { mm_h = 5 }, { mm_h = 2 } } } }", bad, &err));
    CHECK(!loadWetnessSource("return { porosity = {}, rain = { drops = { { mm_h = 5, bright = 3 } } } }", bad, &err));
}

