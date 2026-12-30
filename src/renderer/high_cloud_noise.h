// THE HIGH CLOUDS' PATTERNS (ADR-0797, 0809): one tiling picture the march reads as a flat sheet 9 km up (clouds_march.glsl
// clCirrus). High ice cloud is thin and far away, so it has no depth to march; what tells its kinds apart is pattern:
//   R  HAIRS (cirrus): soft torn haze with threads drawn through it along the wind, not strokes on a clear sky
//   G  RIPPLES (cirrocumulus, the mackerel sky): soft grains crossed by waves, in torn sheets
//   B  VEIL (cirrostratus): broad and soft, faintly drawn out along the wind
//   A  unused
// x runs along the flow (the shader lays it along the sweep). Every noise wraps, so the picture tiles. Deterministic,
// cached beside the clouds' other noise. Shared by both renderers.
#pragma once

#include "cloud_noise.h"

namespace cloudnoise {

constexpr int kHighSize = 1024;

namespace high_detail {
// One channel, before it is made bytes
using Plane = std::vector<float>;

template <typename Fn>
Plane plane(int n, Fn&& at) {
    Plane p(static_cast<size_t>(n) * n);
    parallelSlices(n, [&](int j0, int j1) {
        for (int j = j0; j < j1; ++j)
            for (int i = 0; i < n; ++i) p[static_cast<size_t>(j) * n + i] = at((i + 0.5f) / n, (j + 0.5f) / n);
    });
    return p;
}
// Flat noise with its own number of cells each way, so it can be drawn out along x and still tile: cloud_noise.h's
// perlin wraps every axis alike. `fx`, `fy` cells across the picture; about -1..1.
inline float drawnNoise(float u, float v, int fx, int fy, uint32_t seed) {
    const float px = u * fx, py = v * fy;
    const int X = static_cast<int>(std::floor(px)), Y = static_cast<int>(std::floor(py));
    const float x = px - X, y = py - Y, eu = pfade(x), ev = pfade(y);
    float c[2][2];
    for (int j = 0; j < 2; ++j)
        for (int i = 0; i < 2; ++i) {
            const float a = (hash3(wrapi(X + i, fx), wrapi(Y + j, fy), 0, seed) >> 8) * (6.2831853f / 16777216.0f);
            c[j][i] = std::cos(a) * (x - i) + std::sin(a) * (y - j);
        }
    const float near = c[0][0] + eu * (c[0][1] - c[0][0]), far = c[1][0] + eu * (c[1][1] - c[1][0]);
    constexpr float kUnit = 1.5f;       // (a gradient noise in two dimensions reaches about 0.7)
    return kUnit * (near + ev * (far - near));
}
// ...in octaves, each twice as fine and `gain` as strong as the last
inline float drawnFbm(float u, float v, int fx, int fy, int octaves, float gain, uint32_t seed) {
    float sum = 0.0f, amp = 1.0f, norm = 0.0f;
    for (int o = 0; o < octaves; ++o, fx *= 2, fy *= 2, amp *= gain) {
        sum += amp * drawnNoise(u, v, fx, fy, seed + 7919u * o);
        norm += amp;
    }
    return sum / norm;
}
// Stretched so its darkest and brightest hundredths reach 0 and 1
inline void stretch(Plane& p) {
    Plane s = p;
    const size_t lo = s.size() / 100, hi = s.size() - 1 - lo;
    std::nth_element(s.begin(), s.begin() + lo, s.end());
    const float a = s[lo];
    std::nth_element(s.begin(), s.begin() + hi, s.end());
    const float b = std::max(s[hi], a + 1e-6f);
    for (float& v : p) v = clamp01((v - a) / (b - a));
}
}  // namespace high_detail

inline std::vector<uint8_t> bakeHighClouds(int n, uint32_t seed) {
    using namespace high_detail;
    // THE WIND: where the air at a place came from. Long bends, small eddies: every pattern is read through it, so
    // hairs, tears and veil all follow the same air.
    struct From { float u, v; };
    const auto wind = [&](float u, float v) {
        return From{u + 0.05f * drawnFbm(u, v, 3, 3, 3, 0.5f, seed ^ 0xA01U),
                    v + 0.13f * drawnFbm(u, v, 2, 3, 2, 0.5f, seed ^ 0xA02U) + 0.018f * drawnFbm(u, v, 5, 8, 4, 0.55f, seed ^ 0xA03U)};
    };
    // CIRRUS is a soft body first: where the ice is, and how deep
    Plane body = plane(n, [&](float u, float v) {
        const From f = wind(u, v);
        return drawnFbm(f.u, f.v, 2, 6, 6, 0.56f, seed ^ 0xA11U);
    });
    // ...with threads in it, drawn out along the wind: a few broad, more fine
    Plane threads = plane(n, [&](float u, float v) {
        const From f = wind(u, v);
        return 0.55f * drawnFbm(f.u, f.v, 4, 18, 2, 0.6f, seed ^ 0xA21U) + 0.30f * drawnFbm(f.u, f.v, 7, 56, 2, 0.6f, seed ^ 0xA22U) +
               0.15f * drawnFbm(f.u, f.v, 16, 200, 1, 0.6f, seed ^ 0xA23U);
    });
    // ...and torn a little every way: threads alone look like combed hair
    Plane tears = plane(n, [&](float u, float v) {
        const From f = wind(u, v);
        return drawnFbm(f.u, f.v, 9, 16, 5, 0.6f, seed ^ 0xA31U);
    });
    stretch(body);
    stretch(threads);
    stretch(tears);
    constexpr float kClear = 0.18f;     // the share of the body's range that is open sky
    constexpr float kThick = 2.0f;      // the deepest ice's optical depth, before its threads and tears
    Plane hairs(body.size());
    for (size_t i = 0; i < hairs.size(); ++i) {
        const float deep = clamp01((body[i] - kClear) / (1.0f - kClear));
        hairs[i] = 1.0f - std::exp(-kThick * deep * deep * (0.30f + 0.80f * threads[i]) * (0.45f + 0.75f * tears[i]));
    }
    stretch(hairs);

    // THE RIPPLES: soft grains, crossed by waves that bend with them, in torn sheets
    constexpr int kWaves = 64;          // across the picture
    constexpr float kRowBend = 5.0f;    // how much more the rows wander than the grains
    Plane ripples = plane(n, [&](float u, float v) {
        const float du = 0.020f * drawnFbm(u, v, 4, 4, 3, 0.5f, seed ^ 0xB01U), dv = 0.020f * drawnFbm(u, v, 4, 4, 3, 0.5f, seed ^ 0xB02U);
        const float grain = 0.5f + 0.9f * drawnFbm(u + du, v + dv, 170, 120, 2, 0.45f, seed ^ 0xB03U);
        const float wave = 0.5f + 0.5f * std::cos(6.2831853f * kWaves * (u + kRowBend * du));
        const float sheet = clamp01(1.4f * (0.40f + drawnFbm(u + du, v + dv, 3, 5, 5, 0.55f, seed ^ 0xB04U)));
        return sheet * sheet * clamp01(0.35f + 0.65f * grain) * (0.62f + 0.38f * wave);
    });
    stretch(ripples);

    Plane veil = plane(n, [&](float u, float v) {
        const From f = wind(u, v);
        return drawnFbm(f.u, f.v, 3, 6, 5, 0.5f, seed ^ 0xC01U);
    });
    stretch(veil);

    std::vector<uint8_t> out(static_cast<size_t>(n) * n * 4);
    for (size_t i = 0; i < hairs.size(); ++i) {
        out[i * 4 + 0] = toByte(hairs[i]);
        out[i * 4 + 1] = toByte(ripples[i]);
        out[i * 4 + 2] = toByte(veil[i]);
        out[i * 4 + 3] = 255;
    }
    return out;
}

// The cached picture, or bake and cache it. A change to the bake above changes the tag.
inline std::vector<uint8_t> highClouds() {
    constexpr uint32_t kSeed = 0x510adb15u;
    char desc[64];
    std::snprintf(desc, sizeof desc, "high-clouds-v3|%d|%08x", kHighSize, kSeed);
    const std::string path = cachePath(desc);
    std::vector<uint8_t> px;
    const size_t bytes = static_cast<size_t>(kHighSize) * kHighSize * 4;
    if (readCached(path, {{&px, bytes}})) return px;
    px = bakeHighClouds(kHighSize, kSeed);
    writeCached(path, {&px});
    return px;
}

}  // namespace cloudnoise
