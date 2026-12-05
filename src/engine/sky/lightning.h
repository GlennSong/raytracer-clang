#ifndef RAYTRACER_ENGINE_SKY_LIGHTNING_H
#define RAYTRACER_ENGINE_SKY_LIGHTNING_H

// LIGHTNING (ADR-0635): when a storm's strikes come, where, how a flash rises and falls, how long its thunder takes,
// and the bolt's shape -- pure, from clouds.lua's numbers (CloudBook::Lightning, each weather state's `lightning` rate)
// and a seed, so the tests hold them. LightningSystem plays them: the flash's light, the bolt, the clouds lit from
// inside, the thunder.

#include "cloud_book.h"
#include "../../proc_rng.h"
#include "../../rt_math.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace engine {

constexpr double kSpeedOfSound = 343.0;   // m/s, in air at 20 C: thunder's delay is the strike's distance over it

// One strike: where (the ground under the bolt), how far from the camera, its strokes down the one channel
struct LightningStrike {
    Vec3 ground;          // where the bolt meets the ground
    double distance = 0;  // from the camera, m
    double at = 0;        // when it struck (s, the system's clock)
    int strokes = 1;      // the return strokes: the first and its restrikes
    uint32_t seed = 1;    // its bolt's shape, its thunder's variant
};

// The wait to the next strike at `perMin` strikes a minute (Poisson: exponential gaps); none at 0
inline double lightningWait(double perMin, ProcRng& rng) {
    if (perMin <= 0.0) return 1e30;
    ProcUniform<double> u(1e-9, 1.0);
    return -std::log(u(rng)) * 60.0 / perMin;
}

// Where it strikes: evenly over the ring near_m..far_m round the camera (as many per square kilometre anywhere)
inline LightningStrike lightningStrike(const CloudBook::Lightning& L, const Vec3& camera, double now, ProcRng& rng) {
    ProcUniform<double> u(0.0, 1.0);
    const double n2 = L.nearM * L.nearM, f2 = L.farM * L.farM;
    const double r = std::sqrt(n2 + u(rng) * (f2 - n2)), a = TAU * u(rng);
    LightningStrike s;
    s.ground = Vec3(camera.x + r * std::cos(a), camera.y, camera.z + r * std::sin(a));
    s.distance = r;
    s.at = now;
    s.strokes = 1 + L.restrikesMin + static_cast<int>(u(rng) * (L.restrikesMax - L.restrikesMin + 1) * 0.999);
    s.seed = static_cast<uint32_t>(u(rng) * 4294967295.0) | 1u;
    return s;
}

// The flash's light, 0..1 of its brightest, `t` s after the strike: each stroke rises in ~2 ms and falls over
// flash_s, gap_s after the last; the restrikes a little weaker
inline double lightningFlash(const CloudBook::Lightning& L, int strokes, double t) {
    double v = 0.0;
    for (int k = 0; k < strokes; ++k) {
        const double tk = t - k * L.gapS;
        if (tk < 0.0) break;
        const double rise = std::min(1.0, tk / 0.002);
        v = std::max(v, rise * std::exp(-tk / std::max(1e-3f, L.flashS)) * (k == 0 ? 1.0 : 0.75));
    }
    return v;
}
inline double lightningFlashEnds(const CloudBook::Lightning& L, int strokes) {
    return (strokes - 1) * L.gapS + 5.0 * L.flashS;   // (past this the flash is under 1 % of its brightest)
}

// When its thunder reaches the camera: the distance over the speed of sound (a strike 3.4 km off: 10 s)
inline double thunderDelay(double distanceM) { return distanceM / kSpeedOfSound; }

// THE BOLT: a jagged channel from the cloud base down to the ground, forking. `segments` steps down; each steps
// sideways by up to `jag` of its length; at each, with chance `branch`, a fork leaves and runs `branch_length` of the
// height still below, jagging the same way, ending in the air. Lines (pairs of points) in world space; the main
// channel's first. Seeded: the same strike, the same bolt.
// A BOLT SEEN FAR (#377): a segment's width at `distanceM` from the eye -- its own (width_m x its share), or `minPx`
// pixels at a pixel's angular size `pixelRad` if that is wider -- and the bolt's glow there, x 1 near to `farGlow` at
// far_m (the way the eye's and a camera's blur keep a distant channel a bright line, not a hairline under a pixel)
inline double boltWidthAt(const CloudBook::Lightning& L, double share, double distanceM, double pixelRad) {
    return std::max(static_cast<double>(L.widthM) * share, static_cast<double>(L.minPx) * pixelRad * std::max(0.0, distanceM));
}
inline double boltGlowAt(const CloudBook::Lightning& L, double distanceM) {
    const double t = std::clamp((distanceM - L.nearM) / std::max(1.0f, L.farM - L.nearM), 0.0, 1.0);
    return L.glow * (1.0 + (L.farGlow - 1.0) * t);
}

// THE FLASH ON THE RAIN round the camera (#377), in the renderer's light units: the channel's light at the eye's
// distance (I / d^2, the channel at least 300 m off), x the rain's glow -- the many drops scattering it about
inline double flashOnRain(const CloudBook::Lightning& L, double flash, double distanceM, double luxPerUnit) {
    const double d = std::max(300.0, distanceM);
    return flash > 0.01 ? L.candela * flash / luxPerUnit / (d * d) * L.rainGlow : 0.0;
}

struct LightningBolt {
    std::vector<Vec3> a, b;   // segment i runs a[i] -> b[i]
    std::vector<float> w;     // its width share (the main channel 1, a fork thinner)
};
inline LightningBolt lightningBolt(const CloudBook::Lightning& L, const Vec3& ground, double cloudBaseY, uint32_t seed) {
    LightningBolt bolt;
    ProcRng rng(seed);
    ProcUniform<double> u(-1.0, 1.0), u01(0.0, 1.0);
    const double height = std::max(10.0, cloudBaseY - ground.y);
    const double step = height / std::max(2, L.segments);
    // the main channel: top to the ground, wandering, pinned to the strike point at the bottom
    std::vector<Vec3> pts;
    Vec3 p(ground.x, cloudBaseY, ground.z);
    pts.push_back(p);
    for (int i = 1; i <= L.segments; ++i) {
        // (each step down its even share, give or take; the wander sideways pulled back toward the strike point as it
        //  nears the ground, so the channel lands where it struck)
        const double toGo = static_cast<double>(L.segments - i) / static_cast<double>(L.segments);
        const double y = cloudBaseY - height * static_cast<double>(i) / L.segments + 0.3 * step * u(rng);
        Vec3 q(p.x + u(rng) * L.jag * step, std::max(ground.y, y), p.z + u(rng) * L.jag * step);
        q.x = ground.x + (q.x - ground.x) * std::min(1.0, 4.0 * toGo);
        q.z = ground.z + (q.z - ground.z) * std::min(1.0, 4.0 * toGo);
        if (i == L.segments) q = ground;
        pts.push_back(q);
        p = q;
    }
    for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
        bolt.a.push_back(pts[k]);
        bolt.b.push_back(pts[k + 1]);
        bolt.w.push_back(1.0f);
    }
    // the forks
    for (std::size_t k = 1; k + 2 < pts.size(); ++k) {
        if (u01(rng) >= L.branch) continue;
        const double below = pts[k].y - ground.y;
        const int n = std::max(1, static_cast<int>(below * L.branchLength / step));
        Vec3 f = pts[k];
        const double sideX = u(rng), sideZ = u(rng);
        for (int i = 0; i < n; ++i) {
            const Vec3 g(f.x + (0.5 * sideX + u(rng) * L.jag) * step, f.y - step * (0.5 + 0.5 * u01(rng)),
                         f.z + (0.5 * sideZ + u(rng) * L.jag) * step);
            bolt.a.push_back(f);
            bolt.b.push_back(g);
            bolt.w.push_back(0.45f * (1.0f - static_cast<float>(i) / static_cast<float>(n)) + 0.15f);
            f = g;
            if (f.y <= ground.y + step) break;
        }
    }
    return bolt;
}

}  // namespace engine

#endif
