#include "sea_state.h"

#include <algorithm>
#include <cmath>

namespace engine {

namespace {
constexpr double kG = 9.81;
constexpr double kJonswap = 0.0016;     // gH/U^2 per (gF/U^2)^(1/2)
constexpr double kDeveloped = 0.2433;   // gH/U^2, fully developed (Pierson-Moskowitz)

bool landAt(const SeaMap& m, double x, double z) {
    const int i = static_cast<int>(std::floor((x - m.lo.x) / m.cell)), j = static_cast<int>(std::floor((z - m.lo.y) / m.cell));
    if (i < 0 || j < 0 || i >= m.nx || j >= m.nz) return false;   // past the map: the open sea
    return !m.wetAt(i, j);
}
}  // namespace

float seaDevelopment(double u, double fetch) {
    if (fetch < 0.0) return 1.0f;
    if (u < 0.1) return 0.0f;
    const double gf = kG * std::max(fetch, 0.0) / (u * u);
    return static_cast<float>(std::min(kJonswap * std::sqrt(gf) / kDeveloped, 1.0));
}

double seaFetch(const SeaMap& map, double x, double z, double dirX, double dirZ, const SeaStateParams& p) {
    if (landAt(map, x, z)) return 0.0;
    const double step = std::max(p.fetchStep, 1.0);
    for (double d = step; d <= p.maxFetch; d += step)
        if (landAt(map, x - dirX * d, z - dirZ * d)) return d;
    return -1.0;
}

double surfPeriod(double u, const SeaStateParams& p) {
    const double k = std::sqrt(std::max(u, 0.0) / std::max(p.refWind, 0.1));
    return std::clamp(p.surfPeriod * k, p.surfPeriodMin, p.surfPeriodMax);
}

std::vector<float> bakeSeaState(const SeaMap& map, const WindField& wind, const SeaStateParams& p) {
    std::vector<float> out;
    if (map.empty() || !wind || p.size < 2) return out;
    const int n = p.size;
    out.resize(static_cast<std::size_t>(n) * n * 4);
    const double ox = map.lo.x - 0.5 * map.cell, oz = map.lo.y - 0.5 * map.cell;
    const double ex = (map.nx + 1) * map.cell, ez = (map.nz + 1) * map.cell;
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const double x = ox + (i + 0.5) * ex / n, z = oz + (j + 0.5) * ez / n;
            float u = 0.0f, v = 0.0f;
            wind(x, z, u, v);
            const double s = std::hypot(static_cast<double>(u), static_cast<double>(v));
            const double dx = s > 1e-3 ? u / s : 1.0, dz = s > 1e-3 ? v / s : 0.0;
            const double f = seaFetch(map, x, z, dx, dz, p);
            float* px = &out[(static_cast<std::size_t>(j) * n + i) * 4];
            px[0] = static_cast<float>(s);
            px[1] = seaDevelopment(s, f);
            px[2] = f < 0.0 ? 1e3f : static_cast<float>(f / 1000.0);
            px[3] = static_cast<float>(p.surfSpacingPerSecond * surfPeriod(s, p));
        }
    return out;
}

void seaBodyColor(const SeaSurface& s, float cover, float rainMmH, float out[3]) {
    auto smooth = [](float a, float b, float x) {
        const float t = std::clamp((x - a) / std::max(b - a, 1e-6f), 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    };
    const float storm = smooth(s.stormRain[0], s.stormRain[1], rainMmH);
    const float overcast = smooth(s.overcastCover[0], s.overcastCover[1], cover) * (1.0f - storm);
    const float clear = 1.0f - storm - overcast;
    for (int k = 0; k < 3; ++k) out[k] = clear * s.clearColor[k] + overcast * s.overcastColor[k] + storm * s.stormColor[k];
}

}  // namespace engine
