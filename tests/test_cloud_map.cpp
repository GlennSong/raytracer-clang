// THE WEATHER MAP THAT PLACES THE CLOUDS (ADR-0386; engine/sky/cloud_map.h, assets/scripts/clouds.lua): the book
// reads, the coverage the weather asks for is the sky's share under cloud on every seed, an overcast closes into a
// deck, and a cell's fate never depends on the map's window (two bakes agree where they meet).
#include "test_framework.h"

#include "../src/engine/scripting/clouds_lua.h"
#include "../src/engine/sky/cloud_map.h"
#include "../src/engine/sky/lightning.h"
#include "../src/renderer/high_cloud_noise.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

using namespace engine;

namespace {
std::string readCloudsFile() {
    std::ifstream f(std::string(RT_SOURCE_DIR) + "/assets/scripts/clouds.lua");
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}
// the shipped book on a smaller map (40 km, 78 m texels: the same texel, a quarter of the bake)
CloudBook labBook() {
    CloudBook b;
    std::string err;
    if (!loadCloudsSource(readCloudsFile(), b, &err)) return b;
    b.mapExtent = 40000.0f;
    b.mapSize = 512;
    return b;
}
float coverOf(const CloudBook& b, float coverage, float lo, float hi, uint32_t seed) {
    CloudMapInputs in;
    in.coverage = coverage;
    in.typeLo = lo;
    in.typeHi = hi;
    in.seed = seed;
    CloudMapImage m;
    bakeCloudMap(b, in, m);
    return cloudMapCover(m);
}
}  // namespace

TEST_CASE(clouds_lua_reads_four_types_mild_to_severe) {
    CloudBook b;
    std::string err;
    CHECK(loadCloudsSource(readCloudsFile(), b, &err));
    CHECK(err.empty());
    CHECK(b.loaded);
    CHECK(b.types[0].name == "stratus" && b.types[3].name == "cumulonimbus");
    for (const CloudTypeSpec& t : b.types) CHECK(t.top > t.base && t.radiusMax >= t.radiusMin);
    CHECK(b.types[3].top > b.types[2].top);   // the towers stand tallest
    CHECK(!loadCloudsSource("return { types = { {}, {} } }", b, &err));
    CHECK(!loadCloudsSource("return { types = { { base = 900, top = 500 }, {}, {}, {} } }", b, &err));
}

TEST_CASE(clouds_lua_reads_the_weathers_mild_to_severe) {
    CloudBook b;
    std::string err;
    CHECK(loadCloudsSource(readCloudsFile(), b, &err));
    // (WeatherKind's order: clear, fair, overcast, storm)
    CHECK(b.weathers[0].coverage < b.weathers[1].coverage && b.weathers[1].coverage < b.weathers[2].coverage);
    CHECK(b.weathers[3].sunScale < b.weathers[1].sunScale);
    CHECK(b.weathers[1].typeLo < b.weathers[1].typeHi);
    // the book in use is clouds.lua's: the weather walks its numbers
    CHECK(cloudBook().loaded);
    CHECK(weatherTargets(WeatherKind::Fair).coverage == b.weathers[1].coverage);
    // a state missing, or a field, does not read
    CHECK(!loadCloudsSource("return { types = { {}, {}, {}, {} }, weathers = { clear = {} } }", b, &err));
}

TEST_CASE(cloud_type_weights_spread_the_range) {
    const std::array<float, 4> one = cloudTypeWeights(2.0f / 3.0f, 2.0f / 3.0f);
    CHECK(one[2] == 1.0f);
    const std::array<float, 4> fair = cloudTypeWeights(0.40f, 0.75f);   // stratocumulus to cumulus
    CHECK(fair[0] == 0.0f && fair[3] == 0.0f);
    CHECK(fair[1] > 0.0f && fair[2] > fair[1]);
    CHECK(std::fabs(fair[0] + fair[1] + fair[2] + fair[3] - 1.0f) < 1e-5f);
}

TEST_CASE(cloud_map_cover_is_what_the_weather_asks_on_every_seed) {
    const CloudBook b = labBook();
    CHECK(b.loaded);
    // clear, fair, broken: the share of the sky under cloud within a few points of the asked, seed after seed
    const float asks[3] = {0.05f, 0.22f, 0.45f};
    for (float ask : asks)
        for (uint32_t seed = 1; seed <= 6; ++seed) {
            const float got = coverOf(b, ask, 0.40f, 0.75f, seed);
            CHECK(std::fabs(got - ask) < 0.05f + 0.25f * ask);
        }
    // none asked, none there
    CHECK(coverOf(b, 0.0f, 0.40f, 0.75f, 3) == 0.0f);
}

TEST_CASE(cloud_map_overcast_closes_into_a_deck) {
    const CloudBook b = labBook();
    const float got = coverOf(b, 0.85f, 0.0f, 0.40f, 7);   // stratus to stratocumulus
    CHECK(got > 0.75f);
}

// NO CLOUD ENDS IN A CLIFF (ADR-0796; Glenn: "the cloud when they are really thick or really tall start to look weird and
// blocky"): under a sky of every type at once, how thick the cloud stands changes from one texel to the next by a slope,
// not by a whole tower. (Before, the widest footprint won outright: a low deck cut a 9 km tower off in one texel.)
TEST_CASE(cloud_map_tops_slope_where_a_tower_meets_a_deck) {
    const CloudBook b = labBook();
    CloudMapInputs in;
    in.coverage = 0.92f;
    in.typeLo = 0.0f;
    in.typeHi = 1.0f;
    CloudMapImage m;
    bakeCloudMap(b, in, m);
    auto thick = [&](int i, int j) {   // metres, as the march reads it (clouds_march.glsl clCellSpan)
        const uint8_t* p = &m.rgba[(static_cast<std::size_t>(j) * m.size + i) * 4];
        const float a = p[1] / 255.0f * 3.0f;
        const std::size_t k = std::min<std::size_t>(2, static_cast<std::size_t>(a));
        const float h0 = b.types[k].top - b.types[k].base, h1 = b.types[k + 1].top - b.types[k + 1].base;
        return (h0 + (h1 - h0) * (a - static_cast<float>(k))) * (p[2] / 255.0f);
    };
    const float cliff = 2000.0f;   // over one 78 m texel
    int cliffs = 0;
    float tallest = 0.0f;
    for (int j = 0; j < m.size; ++j)
        for (int i = 0; i + 1 < m.size; ++i) {
            tallest = std::max(tallest, thick(i, j));
            if (std::fabs(thick(i + 1, j) - thick(i, j)) > cliff) ++cliffs;
        }
    CHECK(tallest > 5000.0f);   // (there are towers to look at)
    if (cliffs > m.size * m.size / 10000) std::printf("cloud map: %d cliffs\n", cliffs);
    CHECK(cliffs <= m.size * m.size / 10000);
}

TEST_CASE(cloud_map_bakes_agree_where_they_meet) {
    const CloudBook b = labBook();
    CloudMapInputs in;
    in.coverage = 0.3f;
    in.seed = 11;
    CloudMapImage a, c;
    bakeCloudMap(b, in, a);
    in.centreX = 9000.0;   // the camera drifted 9 km: the same air, another window
    in.centreZ = -4500.0;
    bakeCloudMap(b, in, c);
    const double texel = b.mapExtent / b.mapSize;
    const int di = static_cast<int>(std::lround((c.originX - a.originX) / texel));
    const int dj = static_cast<int>(std::lround((c.originZ - a.originZ) / texel));
    int same = 0, compared = 0;
    for (int j = 0; j < c.size; j += 7)
        for (int i = 0; i < c.size; i += 7) {
            const int ai = i + di, aj = j + dj;
            if (ai < 0 || aj < 0 || ai >= a.size || aj >= a.size) continue;
            ++compared;
            const std::size_t pa = (static_cast<std::size_t>(aj) * a.size + ai) * 4, pc = (static_cast<std::size_t>(j) * c.size + i) * 4;
            if (a.rgba[pa] == c.rgba[pc] && a.rgba[pa + 1] == c.rgba[pc + 1]) ++same;
        }
    CHECK(compared > 1000);
    CHECK(same == compared);
    // ...and another seed is another sky
    in.seed = 12;
    CloudMapImage d;
    bakeCloudMap(b, in, d);
    CHECK(d.rgba != c.rgba);
}

// LIGHTNING (ADR-0635; sky/lightning.h, clouds.lua `lightning`): a storm strikes, plain rain does not; how often is the
// data's; a flash rises fast and is gone in a fraction of a second; thunder takes the distance over 343 m/s; the bolt
// runs from the cloud base to where it struck, jagged and forking.
TEST_CASE(a_storm_strikes_and_its_thunder_follows_at_the_speed_of_sound) {
    CloudBook b;
    std::string err;
    CHECK(loadCloudsSource(readCloudsFile(), b, &err));
    // the rate: the storm's, none in the others
    CHECK(b.weathers[3].lightningPerMin > 0.0f);
    for (int k = 0; k < 3; ++k) CHECK(b.weathers[static_cast<std::size_t>(k)].lightningPerMin == 0.0f);
    const CloudBook::Lightning& L = b.lightning;
    ProcRng rng(7);
    // Poisson at the storm's rate: about that many strikes a minute over an hour, and none at 0
    double t = 0.0;
    int n = 0;
    while ((t += lightningWait(b.weathers[3].lightningPerMin, rng)) < 3600.0) ++n;
    std::printf("    [lightning] %d strikes in an hour at %.1f a minute\n", n, b.weathers[3].lightningPerMin);
    CHECK(std::fabs(n / 60.0 - b.weathers[3].lightningPerMin) < 0.25 * b.weathers[3].lightningPerMin);
    CHECK(lightningWait(0.0, rng) > 1e20);
    // where: in the ring round the camera
    for (int k = 0; k < 200; ++k) {
        const LightningStrike s = lightningStrike(L, Vec3(100, 20, -50), 0.0, rng);
        const double d = std::hypot(s.ground.x - 100.0, s.ground.z + 50.0);
        CHECK(d >= L.nearM - 1e-6 && d <= L.farM + 1e-6 && std::fabs(d - s.distance) < 1e-6);
        CHECK(s.strokes >= 1 + L.restrikesMin && s.strokes <= 1 + L.restrikesMax);
    }
    // the flash: at its brightest within milliseconds, gone (under 1 %) by its end, nothing before
    CHECK(lightningFlash(L, 1, -0.01) == 0.0);
    CHECK(lightningFlash(L, 1, 0.003) > 0.9);
    CHECK(lightningFlash(L, 3, lightningFlashEnds(L, 3)) < 0.01);
    // the thunder: 3.43 km, 10 s
    CHECK(std::fabs(thunderDelay(3430.0) - 10.0) < 1e-9);
    // the bolt: from the cloud base down to the strike point, jagged, forking (over many seeds), its forks thinner
    int forks = 0;
    for (uint32_t seed = 1; seed <= 20; ++seed) {
        const Vec3 g(500, 10, 800);
        const LightningBolt bolt = lightningBolt(L, g, 10.0 + L.cloudBaseM, seed);
        CHECK(static_cast<int>(bolt.a.size()) >= L.segments);
        CHECK(std::fabs(bolt.a[0].y - (10.0 + L.cloudBaseM)) < 1e-6);                     // from the cloud base
        const Vec3& end = bolt.b[static_cast<std::size_t>(L.segments - 1)];
        CHECK((end - g).length() < 1e-6);                                                  // ...to where it struck
        double side = 0.0;
        for (int i = 0; i < L.segments; ++i) side = std::max(side, std::hypot(bolt.a[i].x - g.x, bolt.a[i].z - g.z));
        CHECK(side > 1.0);                                                                 // jagged, not a ruler line
        for (std::size_t i = static_cast<std::size_t>(L.segments); i < bolt.a.size(); ++i) CHECK(bolt.w[i] < 1.0f);
        forks += static_cast<int>(bolt.a.size()) - L.segments;
    }
    CHECK(forks > 0);
}

// A BOLT SEEN FAR (#377 shots: a strike 3 km off was a hairline under a pixel): never thinner than clouds.lua's min_px on
// screen, its own width near, and brighter toward far_m
TEST_CASE(a_far_bolt_stays_a_bright_line_on_screen) {
    const CloudBook::Lightning& L = cloudBook().lightning;
    const double pixelRad = 60.0 * 0.017453292519943295 / 1080.0;   // (a 60-degree view, 1080 rows)
    CHECK(boltWidthAt(L, 1.0, 300.0, pixelRad) == L.widthM);          // near: its own
    const double far = boltWidthAt(L, 1.0, 6000.0, pixelRad);
    CHECK(far / (6000.0 * pixelRad) >= L.minPx - 1e-9);               // far: at least min_px pixels across
    CHECK(boltWidthAt(L, 0.5, 6000.0, pixelRad) == far);              // (a fork as wide as the channel once both are at the floor)
    CHECK(boltGlowAt(L, L.nearM) == L.glow);
    CHECK(std::fabs(boltGlowAt(L, L.farM) - L.glow * L.farGlow) < 1e-6);
    CHECK(boltGlowAt(L, 3000.0) > L.glow && boltGlowAt(L, 3000.0) < L.glow * L.farGlow);
}

// THE FLASH ON THE RAIN (#377: a strike behind a downpour's haze must still be seen): the rain round the camera is lit
// by it, as its light at the camera's distance -- nearer brighter, none between strokes
TEST_CASE(a_flash_lights_the_rain_round_the_camera) {
    const CloudBook::Lightning& L = cloudBook().lightning;
    const double lux = 20000.0;
    CHECK(flashOnRain(L, 0.0, 1000.0, lux) == 0.0);
    const double near = flashOnRain(L, 1.0, 1000.0, lux), far = flashOnRain(L, 1.0, 3000.0, lux);
    std::printf("    [flash on the rain] 1 km %.3f, 3 km %.3f (light units)\n", near, far);
    CHECK(near > far && far > 0.0);
    CHECK(std::fabs(near / far - 9.0) < 1e-6);                         // (as the square of the distance)
    CHECK(flashOnRain(L, 1.0, 10.0, lux) == flashOnRain(L, 1.0, 300.0, lux));   // (the channel at least 300 m off)
}

// THE HIGH CLOUDS (ADR-0797): the map's A is the high air's moisture, spread so that a cloud asked to cover a share of
// the sky finds about that share of it moist enough -- whatever the share, with no rebake
TEST_CASE(cloud_map_high_air_gives_any_cover_its_share) {
    const CloudBook b = labBook();
    constexpr float kWithin = 0.15f;   // (of the sky: a 40 km map holds few of its patches)
    for (float ask : {0.2f, 0.5f, 0.8f}) {
        double got = 0.0;
        constexpr uint32_t kSeeds = 6;
        for (uint32_t seed = 1; seed <= kSeeds; ++seed) {
            CloudMapInputs in;
            in.seed = seed;
            CloudMapImage m;
            bakeCloudMap(b, in, m);
            std::size_t over = 0;
            for (std::size_t i = 3; i < m.rgba.size(); i += 4) over += m.rgba[i] >= (1.0f - ask) * 255.0f;
            got += static_cast<double>(over) / (m.rgba.size() / 4) / kSeeds;
        }
        CHECK(std::fabs(got - ask) < kWithin);
    }
}

// Their patterns tile: the picture's last column runs on into its first no more abruptly than any two neighbours do
TEST_CASE(high_cloud_patterns_tile_and_are_used_in_full) {
    constexpr int n = 256;
    const std::vector<uint8_t> px = cloudnoise::bakeHighClouds(n, 7);
    CHECK(px.size() == static_cast<std::size_t>(n) * n * 4);
    CHECK(px == cloudnoise::bakeHighClouds(n, 7));   // (the same every time)
    for (int c = 0; c < 3; ++c) {
        auto at = [&](int i, int j) { return static_cast<int>(px[(static_cast<std::size_t>(j) * n + i) * 4 + c]); };
        double seamX = 0.0, seamY = 0.0, insideX = 0.0, insideY = 0.0;
        int least = 255, most = 0;
        for (int k = 0; k < n; ++k) {
            seamX += std::abs(at(n - 1, k) - at(0, k));
            seamY += std::abs(at(k, n - 1) - at(k, 0));
            for (int i = 0; i + 1 < n; ++i) {
                insideX += std::abs(at(i, k) - at(i + 1, k)) / double(n - 1);
                insideY += std::abs(at(k, i) - at(k, i + 1)) / double(n - 1);
                least = std::min(least, at(i, k));
                most = std::max(most, at(i, k));
            }
        }
        CHECK(seamX < 2.0 * insideX);
        CHECK(seamY < 2.0 * insideY);
        CHECK(least == 0 && most == 255);
    }
}
