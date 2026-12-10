#include "sea_state.h"
#include "../sea_waves.h"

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

double seaWaveHeight(double u, double dev, const SeaStateParams& p) {
    const std::vector<double>& w = p.waveWind;
    const std::vector<double>& h = p.waveHeight;
    if (w.empty() || w.size() != h.size()) return 0.0;
    double open = h.back();
    if (u <= w.front()) open = h.front();
    else
        for (std::size_t i = 1; i < w.size(); ++i)
            if (u <= w[i]) { open = h[i - 1] + (h[i] - h[i - 1]) * (u - w[i - 1]) / std::max(w[i] - w[i - 1], 1e-9); break; }
    return open * std::clamp(dev, 0.0, 1.0) * p.heightScale;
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
            px[2] = static_cast<float>(seaWaveHeight(s, px[1], p));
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

namespace {
bool haveState(const SeaSurface& s) {
    return s.map && s.state && !s.map->empty() &&
           static_cast<int>(s.state->size()) >= s.params.size * s.params.size * 4 && s.params.size >= 2;
}
// channel `c` of the state map at (x, z): over the sea map's texture square, bilinear with texel centres as the GPU
// samples it (clamped)
double stateAt(const SeaSurface& s, double x, double z, int c) {
    const SeaMap& m = *s.map;
    const int n = s.params.size;
    const double ox = m.lo.x - 0.5 * m.cell, oz = m.lo.y - 0.5 * m.cell;
    const double fx = std::clamp((x - ox) / ((m.nx + 1) * m.cell) * n - 0.5, 0.0, n - 1.0);
    const double fz = std::clamp((z - oz) / ((m.nz + 1) * m.cell) * n - 0.5, 0.0, n - 1.0);
    const int i = std::min(static_cast<int>(fx), n - 2), j = std::min(static_cast<int>(fz), n - 2);
    const double tx = fx - i, tz = fz - j;
    auto at = [&](int a, int b) { return (*s.state)[(static_cast<std::size_t>(b) * n + a) * 4 + static_cast<std::size_t>(c)]; };
    return (at(i, j) * (1 - tx) + at(i + 1, j) * tx) * (1 - tz) + (at(i, j + 1) * (1 - tx) + at(i + 1, j + 1) * tx) * tz;
}
}  // namespace

float seaWhitecapAt(const SeaSurface& s, double x, double z, float clock, float windDirX, float windDirZ,
                    float windMs) {
    if (!s.map || s.map->empty()) return 0.0f;
    // the wind and the development where the GPU reads them: the state map's r and g, or with none the one wind over a
    // developed sea (mesh.frag seaWind / gSeaDev)
    float u = windMs, dev = 1.0f;
    if (haveState(s)) {
        u = static_cast<float>(stateAt(s, x, z, 0));
        dev = static_cast<float>(stateAt(s, x, z, 1));
    }
    // the heading as the GPU's: normalize(wind1.xz + (1e-5, 0))
    const float hx = windDirX + 1e-5f, hz = windDirZ, hl = std::sqrt(hx * hx + hz * hz);
    if (hl <= 0.0f) return 0.0f;
    const float cap = glsl::seaWhitecap(glsl::vec2(static_cast<float>(x), static_cast<float>(z)), clock,
                                        glsl::vec2(hx / hl, hz / hl), u, std::clamp(dev, 0.0f, 1.0f));
    const double depth = s.map->depthAt(x, z);
    return cap * static_cast<float>(std::clamp(depth / 8.0, 0.0, 1.0)) * 0.75f;   // (surfWater's fade in the shallows)
}

SeaWavePoint seaSurfaceWaveAt(const SeaSurface& s, double x, double z) {
    SeaWavePoint out;
    if (!haveState(s)) return out;
    const SeaMap& m = *s.map;
    const double open = stateAt(s, x, z, 2);
    const float amp = seaWaveAmp(static_cast<float>(open), m.depthAt(x, z));
    const SeaWaveSample w = seaWaveAt(x, z, s.waveTime, s.windX, s.windZ, amp);
    out.height = w.height;
    out.slopeX = w.slopeX;
    out.slopeZ = w.slopeZ;
    return out;
}

}  // namespace engine
