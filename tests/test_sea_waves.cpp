// THE SEA'S HEIGHT (ADR-0632, shaders/vulkan/sea_waves.glsl through engine/sea_waves.h): the one wave function the GPU
// lifts the sea by, run here as the very same text -- checked against an independent double-precision sum of the
// three trains, so a change to the C++ stand-ins that bent the shared text would show; the shoaling and breaking; the
// height by the wind as data; and the sea's height a swimmer reads.
#include "test_framework.h"
#include "../src/engine/sea_waves.h"
#include "../src/engine/procgen/sea_state.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>

using namespace engine;

namespace {
// the reference: the same three trains, written out again in doubles
void reference(double x, double z, double t, double wx, double wz, double amp, double& h, double& sx, double& sz) {
    const double a0x = 0.980, a0z = 0.199;
    const double rc = wx * a0x + wz * a0z, rs = a0x * wz - a0z * wx;
    const double tr[3][6] = {{0.980, 0.199, 58.0, 6.5, 0.24, 0.0}, {0.845, 0.535, 47.0, 5.8, 0.18, 1.7}, {0.827, -0.562, 21.0, 3.8, 0.08, 4.1}};
    h = sx = sz = 0.0;
    for (const auto& q : tr) {
        const double dx = q[0] * rc - q[1] * rs, dz = q[0] * rs + q[1] * rc;
        const double k = 2.0 * M_PI / q[2];
        const double ph = k * (x * dx + z * dz) - k * q[3] * t + q[5];
        h += q[4] * amp * std::sin(ph);
        sx += q[4] * amp * k * std::cos(ph) * dx;
        sz += q[4] * amp * k * std::cos(ph) * dz;
    }
}
}  // namespace

TEST_CASE(the_shared_wave_text_matches_its_reference) {
    const double pts[][5] = {{0, 0, 0, 1, 0}, {123.4, -56.7, 3.2, 0.6, 0.8}, {-5700, 2660, 1234.5, -0.906, 0.423}, {9000, 9000, 8000, 0, -1}};
    for (const auto& q : pts) {
        double h, sx, sz;
        reference(q[0], q[1], q[2], q[3], q[4], 1.7, h, sx, sz);
        const SeaWaveSample s = seaWaveAt(q[0], q[1], q[2], static_cast<float>(q[3]), static_cast<float>(q[4]), 1.7f);
        // (floats, as the GPU's: positions in the thousands of metres cost a few mm of phase)
        CHECK_APPROX(s.height, h, 0.01);
        CHECK_APPROX(s.slopeX, sx, 0.002);
        CHECK_APPROX(s.slopeZ, sz, 0.002);
    }
    // the slope is the height's own gradient (finite differences of the shared text)
    const double e = 0.05;
    const SeaWaveSample c = seaWaveAt(10, 20, 5, 1, 0, 1), px = seaWaveAt(10 + e, 20, 5, 1, 0, 1), pz = seaWaveAt(10, 20 + e, 5, 1, 0, 1);
    CHECK_APPROX((px.height - c.height) / e, c.slopeX, 0.01);
    CHECK_APPROX((pz.height - c.height) / e, c.slopeZ, 0.01);
}

TEST_CASE(waves_shoal_and_break_in_the_shallows) {
    CHECK_APPROX(seaWaveAmp(1.0f, 100.0f), 1.0f, 1e-6f);             // deep: as they are
    CHECK(seaWaveAmp(1.0f, 6.0f) > 1.0f);                            // coming in: taller (Green's law)
    CHECK_APPROX(seaWaveAmp(1.0f, 6.0f), std::pow(30.0f / 6.0f, 0.25f), 1e-5f);
    CHECK_APPROX(seaWaveAmp(3.0f, 2.0f), 0.78f * 2.0f, 1e-6f);       // broken: no taller than 0.78 of the water
    CHECK(seaWaveAmp(2.0f, 0.0f) == 0.0f);                           // the beach: none
    CHECK(seaWaveAmp(2.0f, -1.0f) == 0.0f);
}

TEST_CASE(the_waves_height_follows_the_wind_as_data) {
    SeaStateParams p;
    CHECK_APPROX(seaWaveHeight(0.0, 1.0, p), 0.0, 1e-9);             // glassy in a calm
    CHECK_APPROX(seaWaveHeight(6.0, 1.0, p), 1.0, 1e-9);             // about a metre in a moderate breeze
    CHECK(seaWaveHeight(16.0, 1.0, p) >= 3.0 && seaWaveHeight(22.0, 1.0, p) <= 4.5);   // 3-4 m in a storm
    CHECK_APPROX(seaWaveHeight(16.0, 0.3, p), 0.3 * seaWaveHeight(16.0, 1.0, p), 1e-9);   // a bay: less
    CHECK_APPROX(seaWaveHeight(8.0, 1.0, p), 1.45, 1e-9);            // between the curve's points, linearly
    p.heightScale = 0.5;
    CHECK_APPROX(seaWaveHeight(6.0, 1.0, p), 0.5, 1e-9);
}

TEST_CASE(a_swimmer_rides_the_drawn_sea) {
    // a sea map: deep water everywhere, a shelf rising to the west
    WaterMeshParams wp;
    wp.lo = Vec2(-500, -500);
    wp.hi = Vec2(500, 500);
    wp.cell = 10.0;
    SeaSurface s;
    s.map = std::make_shared<const SeaMap>(buildSeaMap([](double x, double) { return x < -400 ? 1.0 : -std::min(40.0, 0.1 * (x + 400)); }, wp));
    s.params.size = 16;
    CHECK(seaSurfaceWaveAt(s, 0, 0).height == 0.0f);                 // no state map yet: flat
    // a state map of a 2 m open sea everywhere
    auto st = std::make_shared<std::vector<float>>(16 * 16 * 4, 0.0f);
    for (int i = 0; i < 16 * 16; ++i) (*st)[static_cast<std::size_t>(i) * 4 + 2] = 2.0f;
    s.state = st;
    s.waveTime = 12.5;
    s.windX = 1.0f;
    s.windZ = 0.0f;
    const SeaWavePoint deep = seaSurfaceWaveAt(s, 300, 40);
    const SeaWaveSample want = seaWaveAt(300, 40, 12.5, 1, 0, seaWaveAmp(2.0f, s.map->depthAt(300, 40)));
    CHECK_APPROX(deep.height, want.height, 1e-6f);
    CHECK_APPROX(deep.slopeX, want.slopeX, 1e-6f);
    // the height a hull samples at several points stays within the waves' reach, and is 0 on the beach
    float hi = 0.0f;
    for (int k = 0; k < 50; ++k) hi = std::max(hi, std::fabs(seaSurfaceWaveAt(s, -350 + 13.0 * k, 17.0 * k - 400).height));
    CHECK(hi > 0.1f && hi <= 2.0f * 1.6f * 0.5f + 1e-3f);
    CHECK(seaSurfaceWaveAt(s, -450, 0).height == 0.0f);
}

TEST_CASE(the_whitecaps_the_cpu_reads_are_the_drawn_ones) {
    // ADR-0619: the whitecaps are shared text (sea_caps.glsl, with noise2.glsl's noise): the CPU's spray rises where the
    // GPU draws a cap breaking. Here: the text runs on the CPU, the noise is the GPU's hash (a value worked out by hand
    // from its constants), and the caps follow the wind and the sea's development as ADR-0621 says
    using namespace glsl;
    {   // hash21(1, 2), by hand: the floats' bits, the constants, the shifts
        uint32_t a, b;
        const float fa = 1.0f, fb = 2.0f;
        std::memcpy(&a, &fa, 4);
        std::memcpy(&b, &fb, 4);
        uint32_t h = a * 0x85EBCA6Bu ^ b * 0xC2B2AE35u;
        h = (h ^ (h >> 13)) * 0x27D4EB2Du;
        h ^= h >> 15;
        CHECK(hash21(1.0f, 2.0f) == static_cast<float>(h >> 8) * (1.0f / 16777216.0f));
    }
    const vec2 wd(0.94f, 0.34f);
    for (int i = 0; i < 4; ++i) {   // a train's heading, turned to the wind, stays a unit vector
        const vec2 d = seaTrainDir(i, vec2(0.94f / std::hypot(0.94f, 0.34f), 0.34f / std::hypot(0.94f, 0.34f)));
        CHECK_APPROX(std::hypot(d.x, d.y), 1.0f, 1e-3f);   // (the headings as authored: unit to 4 places)
    }
    auto share = [&](float wind, float dev) {   // the share of open sea white (cap > 0.35) over 2,000 points and times
        int white = 0;
        for (int k = 0; k < 2000; ++k)
            white += seaWhitecap(vec2(37.0f * k, 11.0f * k - 500.0f), 0.71f * k, wd, wind, dev) > 0.35f;
        return white / 2000.0;
    };
    const double calm = share(2.0f, 1.0f), breeze = share(6.0f, 1.0f), gale = share(16.0f, 1.0f), young = share(16.0f, 0.1f);
    std::printf("    [caps] white: a calm %.3f, a breeze %.3f, a gale %.3f, a gale over a young sea %.3f\n", calm, breeze, gale, young);
    CHECK(calm == 0.0);                    // none below 2.5 m/s
    CHECK(young == 0.0);                   // nor on a sea the wind has not raised
    CHECK(breeze > 0.0 && gale > 2.0 * breeze);   // a few in a breeze, many in a gale
    // seaWhitecapAt: the state map's wind and development where the GPU reads them, faded in the shallows as drawn
    WaterMeshParams wp;
    wp.lo = Vec2(-500, -500);
    wp.hi = Vec2(500, 500);
    wp.cell = 10.0;
    SeaSurface s;
    s.map = std::make_shared<const SeaMap>(buildSeaMap([](double x, double) { return x < -400 ? 1.0 : -std::min(40.0, 0.1 * (x + 400)); }, wp));
    s.params.size = 16;
    auto st = std::make_shared<std::vector<float>>(16 * 16 * 4, 0.0f);
    for (int i = 0; i < 16 * 16; ++i) { (*st)[static_cast<std::size_t>(i) * 4] = 16.0f; (*st)[static_cast<std::size_t>(i) * 4 + 1] = 1.0f; }
    s.state = st;
    int deepWhite = 0, matched = 0;
    for (int k = 0; k < 400; ++k) {
        const double x = 100.0 + 0.9 * k, z = 3.1 * k - 300.0;
        const float t = 0.37f * k;
        const float at = seaWhitecapAt(s, x, z, t, 0.94f, 0.34f, 0.0f);
        const float l = std::hypot(0.94f + 1e-5f, 0.34f);
        const float want = seaWhitecap(vec2(static_cast<float>(x), static_cast<float>(z)), t, vec2((0.94f + 1e-5f) / l, 0.34f / l),
                                       16.0f, 1.0f) * 0.75f;   // (40 m deep there: no shallows' fade)
        matched += std::fabs(at - want) < 1e-4f;
        deepWhite += at > 0.35f;
    }
    CHECK(matched == 400);
    CHECK(deepWhite > 0);
    CHECK(seaWhitecapAt(s, -450, 0, 1.0f, 0.94f, 0.34f, 0.0f) == 0.0f);   // on the beach: none
}
