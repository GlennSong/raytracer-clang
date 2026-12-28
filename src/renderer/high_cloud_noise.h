// THE HIGH CLOUDS' PATTERNS (ADR-0797): one tiling picture the march reads as a flat sheet 9 km up (clouds_march.glsl
// clCirrus). High ice cloud is thin and far away, so it has no depth to march; what tells its kinds apart is pattern:
//   R  HAIRS (cirrus): ice falling out of small heads and drawn into long tails by the wind. Each texel gathers the
//      heads upwind of it along a bending flow, the near ones most: a head with its tail fading behind it, every hair
//      following the same bends. Broad strands and fine ones together, so their spacing varies.
//   G  RIPPLES (cirrocumulus, the mackerel sky): rows of small grains, the rows bending, in patches
//   B  VEIL (cirrostratus): broad and soft, faintly drawn out along the flow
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
// Between texels, wrapping; x and y in texels
inline float read(const Plane& p, int n, float x, float y) {
    x -= 0.5f; y -= 0.5f;
    const int x0 = static_cast<int>(std::floor(x)), y0 = static_cast<int>(std::floor(y));
    const float ax = x - x0, ay = y - y0;
    const auto at = [&](int i, int j) { return p[static_cast<size_t>(wrapi(j, n)) * n + wrapi(i, n)]; };
    return (at(x0, y0) * (1 - ax) + at(x0 + 1, y0) * ax) * (1 - ay) + (at(x0, y0 + 1) * (1 - ax) + at(x0 + 1, y0 + 1) * ax) * ay;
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
    // THE FLOW's heading at each texel, off the x axis (radians): slow bends
    constexpr float kBend = 2.4f;
    const Plane heading = plane(n, [&](float u, float v) { return kBend * (perlinFbm(u, v, 0.37f, 2, 3, seed) - 0.5f); });
    // THE TAILS: `heads` gathered upwind along the flow, fading over `tail` of the picture's width -- and coming in over
    // a few texels at the head, so a hair starts soft, not cut off
    const auto drawn = [&](const Plane& heads, float tail) {
        constexpr float kStride = 1.5f;     // texels
        constexpr float kTails = 3.0f;      // followed this many fadings back
        constexpr float kHead = 0.45f;      // the head's own softness, a share of the tail
        const int steps = static_cast<int>(kTails * tail * n / kStride);
        return plane(n, [&](float u, float v) {
            float x = u * n, y = v * n, sum = 0.0f;
            for (int s = 0; s < steps; ++s) {
                const float back = static_cast<float>(s) * kStride / (tail * n);
                sum += read(heads, n, x, y) * std::exp(-back) * (1.0f - std::exp(-back / kHead));
                const float a = read(heading, n, x, y);
                x -= std::cos(a) * kStride;
                y -= std::sin(a) * kStride;
            }
            return sum;
        });
    };
    // heads `freq` across the picture, only the strongest `share` of the noise
    const auto headsAt = [&](int freq, float from, uint32_t salt) {
        return plane(n, [&, freq, from, salt](float u, float v) {
            const float h = clamp01((perlin(u * freq, v * freq, 0.5f, freq, seed ^ salt) - from) / (1.0f - from));
            // (in bunches: a tuft's hairs start together)
            const float bunch = clamp01(3.0f * (perlinFbm(u, v, 0.81f, 9, 2, seed ^ salt ^ 0x5bU) - 0.42f));
            return h * bunch;
        });
    };
    Plane soft = drawn(headsAt(30, 0.1f, 0xA33U), 0.22f), broad = drawn(headsAt(96, 0.1f, 0xA11U), 0.20f),
          fine = drawn(headsAt(300, 0.0f, 0xA22U), 0.12f);
    stretch(soft);
    stretch(broad);
    stretch(fine);
    // (the soft body they lie in, so a tuft is a wisp with hairs in it and not a row of strokes)
    Plane hairs(broad.size());
    for (size_t i = 0; i < hairs.size(); ++i) hairs[i] = (0.3f + 0.7f * soft[i]) * (0.15f * soft[i] + 0.50f * broad[i] + 0.45f * fine[i]);
    stretch(hairs);

    // THE RIPPLES: waves across the flow, broken into grains
    constexpr int kWaves = 52;          // across the picture
    constexpr float kRowBend = 20.0f;   // how far the rows wander, in waves
    Plane ripples = plane(n, [&](float u, float v) {
        const float bend = kRowBend * (perlinFbm(u, v, 0.13f, 3, 3, seed ^ 0xB01U) - 0.5f);
        const float wave = 0.5f + 0.5f * std::cos(6.2831853f * (kWaves * u + bend));
        // (the rows come and go: here plain grains, there drawn up in lines)
        const float rows = clamp01(2.2f * (perlinFbm(u, v, 0.91f, 6, 2, seed ^ 0xB04U) - 0.3f));
        const float grain = 1.0f - std::min(1.0f, worleyDist(u * 90, v * 90, 0.5f, 90, seed ^ 0xB02U));
        const float patch = clamp01(2.6f * (perlinFbm(u, v, 0.57f, 4, 3, seed ^ 0xB03U) - 0.33f));
        return patch * clamp01(1.25f * grain * (1.0f - 0.6f * rows * (1.0f - wave)) - 0.15f);
    });
    stretch(ripples);

    Plane veil = drawn(plane(n, [&](float u, float v) { return perlinFbm(u, v, 0.29f, 5, 5, seed ^ 0xC01U); }), 0.04f);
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
    std::snprintf(desc, sizeof desc, "high-clouds-v2|%d|%08x", kHighSize, kSeed);
    const std::string path = cachePath(desc);
    std::vector<uint8_t> px;
    const size_t bytes = static_cast<size_t>(kHighSize) * kHighSize * 4;
    if (readCached(path, {{&px, bytes}})) return px;
    px = bakeHighClouds(kHighSize, kSeed);
    writeCached(path, {&px});
    return px;
}

}  // namespace cloudnoise
