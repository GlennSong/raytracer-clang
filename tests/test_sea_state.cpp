// THE SEA STATE (ADR-0621, procgen/sea_state.h): the fetch is the distance upwind to land, the sea develops along it as
// JONSWAP has it, the lee of a shore is calmer than the sea the wind brings in from the open ocean, and the surf's
// period follows the wind.
#include "test_framework.h"
#include "../src/engine/procgen/sea_state.h"

#include <algorithm>
#include <cmath>

using namespace engine;

namespace {
// land west of x = 0 (the ground above the sea), the sea east of it, over [-2000, 2000]^2
SeaMap halfIsland() {
    WaterMeshParams wp;
    wp.lo = Vec2(-2000, -2000);
    wp.hi = Vec2(2000, 2000);
    wp.cell = 20.0;
    return buildSeaMap([](double x, double) { return x < 0.0 ? 5.0 : -20.0; }, wp);
}
}  // namespace

TEST_CASE(the_sea_develops_with_its_fetch_as_jonswap_has_it) {
    CHECK(seaDevelopment(6.0, -1.0) == 1.0f);                  // the open ocean: fully developed
    CHECK(seaDevelopment(0.0, 1000.0) == 0.0f);                // no wind, no sea
    // gF/U^2 = 9.81 * 30000 / 36 = 8175: 0.0016 * 90.4 / 0.2433 = 0.595
    CHECK_APPROX(seaDevelopment(6.0, 30000.0), 0.5946f, 1e-3f);
    CHECK(seaDevelopment(6.0, 100.0) < seaDevelopment(6.0, 1000.0));
    CHECK(seaDevelopment(6.0, 1000.0) < seaDevelopment(6.0, 10000.0));
    CHECK(seaDevelopment(6.0, 1e6) == 1.0f);                   // (85 km does it at 6 m/s)
    CHECK(seaDevelopment(16.0, 10000.0) < seaDevelopment(6.0, 10000.0));   // a gale needs more room
}

TEST_CASE(the_fetch_runs_upwind_to_the_land_and_the_lee_is_calmer) {
    const SeaMap map = halfIsland();
    SeaStateParams p;
    p.maxFetch = 3000.0;
    p.fetchStep = 10.0;
    // an offshore wind (blowing east, off the land): 1 km out, the wind has crossed 1 km of sea
    const double f = seaFetch(map, 1000.0, 0.0, 1.0, 0.0, p);
    CHECK(f > 960.0 && f < 1050.0);   // (the coast's cells are wet a cell inland: any corner below the sea)
    CHECK(seaFetch(map, -500.0, 0.0, 1.0, 0.0, p) == 0.0);     // on the land
    // an onshore wind (blowing west, in from the open sea past the map's edge): no land upwind
    CHECK(seaFetch(map, 1000.0, 0.0, -1.0, 0.0, p) < 0.0);
    // the map: the lee near the shore calmer than farther out; the onshore sea developed everywhere
    p.size = 32;
    const std::vector<float> off = bakeSeaState(map, [](double, double, float& u, float& v) { u = 8.0f; v = 0.0f; }, p);
    const std::vector<float> on = bakeSeaState(map, [](double, double, float& u, float& v) { u = -8.0f; v = 0.0f; }, p);
    CHECK(off.size() == 32u * 32u * 4u);
    auto at = [&](const std::vector<float>& m, int i, int ch) { return m[(static_cast<std::size_t>(16) * 32 + i) * 4 + ch]; };
    // texel i spans x from -2010 + i * 4020 / 32: i = 17 is ~130 m off the shore, i = 30 ~1.8 km
    CHECK(at(off, 17, 1) < at(off, 30, 1));
    CHECK(at(off, 17, 1) < 0.5f);
    CHECK(at(on, 17, 1) == 1.0f && at(on, 30, 1) == 1.0f);
    CHECK_APPROX(at(off, 30, 0), 8.0f, 1e-4f);                 // the wind's speed
    CHECK_APPROX(at(on, 30, 2), static_cast<float>(seaWaveHeight(8.0, 1.0, p)), 1e-5f);   // the open sea's wave height (ADR-0632)
    CHECK(at(off, 17, 2) < at(off, 30, 2));                    // ...lower in the lee
    CHECK_APPROX(at(off, 30, 3), static_cast<float>(3.0 * surfPeriod(8.0, p)), 1e-3f);   // the breakers' spacing
}

TEST_CASE(the_surf_period_follows_the_wind) {
    const SeaStateParams p;
    CHECK_APPROX(surfPeriod(6.0, p), 8.0, 1e-9);               // as authored
    CHECK(surfPeriod(16.0, p) > surfPeriod(6.0, p));
    CHECK(surfPeriod(3.0, p) < surfPeriod(6.0, p));
    CHECK(surfPeriod(0.0, p) == p.surfPeriodMin);
    CHECK(surfPeriod(100.0, p) == p.surfPeriodMax);
}

// THE SEA'S BODY COLOUR BY THE SKY (ADR-0630): the sun's blue under a fair sky, the grey-green under an overcast, near
// black in a storm, blended over the cover and the rain
TEST_CASE(the_sea_takes_the_colour_of_its_sky) {
    SeaSurface s;
    float c[3];
    seaBodyColor(s, 0.2f, 0.0f, c);                             // fair: the level's own
    for (int k = 0; k < 3; ++k) CHECK_APPROX(c[k], s.clearColor[k], 1e-6f);
    seaBodyColor(s, 0.95f, 1.5f, c);                            // overcast, its drizzle well short of a storm's
    for (int k = 0; k < 3; ++k) CHECK_APPROX(c[k], s.overcastColor[k], 1e-6f);
    seaBodyColor(s, 1.0f, 10.0f, c);                            // a storm
    for (int k = 0; k < 3; ++k) CHECK_APPROX(c[k], s.stormColor[k], 1e-6f);
    float mid[3];
    seaBodyColor(s, 0.65f, 0.0f, mid);                          // between: a blend, inside the two
    for (int k = 0; k < 3; ++k)
        CHECK(mid[k] >= std::min(s.clearColor[k], s.overcastColor[k]) - 1e-6f && mid[k] <= std::max(s.clearColor[k], s.overcastColor[k]) + 1e-6f);
    // the storm the darkest
    const float lum = 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2];
    CHECK(lum < 0.2126f * s.overcastColor[0] + 0.7152f * s.overcastColor[1] + 0.0722f * s.overcastColor[2]);
}
