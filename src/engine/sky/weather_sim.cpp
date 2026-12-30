#include "weather_sim.h"

#include "../../rt_math.h"   // smoothstep, bilinearGrid
#include <algorithm>
#include <cmath>

namespace engine {

namespace {
// THE SCALES (each the physical one it stands for, tuned against the satellite references: test_weather_sim)
constexpr double kWindRelax = 2400.0;      // s: the wind returns to the prevailing one (the free air above steering it)
constexpr double kBreeze = 1.2e-4;         // 1/s of convergence a unit of heating draws in (a sea breeze: ~2-4 m/s)
constexpr double kConvergenceLift = 1500.0;   // lift per 1/s of convergence (1e-4: 0.15)
constexpr double kSlopeLift = 0.5;         // lift per m/s the wind climbs (0.3 m/s up a slope: 0.15)
constexpr double kHeatLift = 0.6;          // lift per unit of heating (sunlit high ground: ~0.6)
constexpr double kSeaMoisten = 3.0 * 3600.0;   // s: the sea brings the air to its humidity
constexpr double kLandDry = 8.0 * 3600.0;      // s: ...and the land dries it toward its own (drier) share
constexpr double kLandShare = 0.88;        // the land's humidity, a share of the sea's
constexpr double kLiftMoisture = 0.30;     // how much a unit of lift brings the air nearer saturation (rising, it cools)
constexpr double kSaturation = 0.91;       // the humidity (with the lift's help) a cloud forms past
constexpr double kCondense = 600.0;        // s: a cloud forms...
constexpr double kEvaporate = 1500.0;      // ...and goes, slower: carried downwind meanwhile (the plumes)
// THE RAIN (ADR-0611): how fast falling rain dries the air, per mm an hour (a heavy shower of ~10 mm/h takes a fifth
// of the humidity's headroom an hour) [~ estimate]
constexpr double kRainDry = 0.02 / 3600.0;
constexpr int kPressureSweeps = 30;        // pressure sweeps a sub-step (warm-started; red-black SOR)
constexpr double kOverRelax = 1.9;         // the over-relaxation (1: plain Gauss-Seidel)
}  // namespace

void WeatherSim::init(const HeightRaster& terrain, double seaLevel, int n) {
    n_ = std::max(16, n);
    originX_ = terrain.originX;
    originZ_ = terrain.originZ;
    cell_ = terrain.extent / n_;
    const std::size_t count = static_cast<std::size_t>(n_) * n_;
    h_.assign(count, 0.0f);
    land_.assign(count, 0.0f);
    double lowest = 1e30;
    if (seaLevel < -1e29)
        for (float v : terrain.height) lowest = std::min(lowest, static_cast<double>(v));
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const double x = originX_ + (i + 0.5) * cell_, z = originZ_ + (j + 0.5) * cell_;
            const double g = terrain.empty() ? (seaLevel < -1e29 ? 0.0 : seaLevel - 1.0) : terrain.at(x, z);
            const double sea = seaLevel < -1e29 ? lowest : seaLevel;
            h_[at(i, j)] = static_cast<float>(std::max(0.0, g - sea));
            land_[at(i, j)] = seaLevel < -1e29 || g > seaLevel ? 1.0f : 0.0f;
        }
    u_.assign(count, 0.0f);
    v_.assign(count, 0.0f);
    q_.assign(count, 0.8f);
    c_.assign(count, 0.0f);
    lift_.assign(count, 0.0f);
    conv_.assign(count, 0.0f);
    r_.assign(count, 0.0f);
    w_.assign(count, 0.0f);
    pud_.assign(count, 0.0f);
    p_.assign(count, 0.0f);
    div_.assign(count, 0.0f);
    tmp_.assign(count, 0.0f);
    tmp2_.assign(count, 0.0f);
}

float WeatherSim::sample(const std::vector<float>& f, double x, double z) const {
    if (n_ <= 0 || f.empty()) return 0.0f;
    // (the values sit at the cells' middles)
    return static_cast<float>(bilinearGrid(n_, n_, (x - originX_) / cell_ - 0.5, (z - originZ_) / cell_ - 0.5,
                                           [&](int i, int j) { return static_cast<Real>(f[at(i, j)]); }));
}

// Semi-Lagrangian: each cell takes what was upwind of it `dt` ago (bilinear; the grid's edge clamps)
void WeatherSim::advect(std::vector<float>& f, const std::vector<float>& u, const std::vector<float>& v, double dt,
                        std::vector<float>& tmp) const {
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            tmp[at(i, j)] = static_cast<float>(bilinearGrid(n_, n_, i - u[at(i, j)] * dt / cell_, j - v[at(i, j)] * dt / cell_,
                                                            [&](int a, int b) { return static_cast<Real>(f[at(a, b)]); }));
        }
    f.swap(tmp);
}

void WeatherSim::step(const WeatherSimInputs& in) {
    if (n_ <= 0 || in.dt <= 0.0) return;
    // sub-steps the wind crosses at most a cell in (and no longer than two minutes: the relaxations' resolution)
    const double fastest = std::max(1.0, static_cast<double>(in.windSpeed) * 1.5 + 4.0);
    const double most = std::min(120.0, 0.9 * cell_ / fastest);
    const int steps = std::max(1, static_cast<int>(std::ceil(in.dt / most)));
    for (int s = 0; s < steps; ++s) subStep(in, in.dt / steps);
}

void WeatherSim::settle(const WeatherSimInputs& in, double seconds) {
    WeatherSimInputs s = in;
    s.dt = seconds;
    step(s);
}

void WeatherSim::settleAir(const WeatherSimInputs& in, double seconds) {
    const std::vector<float> wet = w_, puddles = pud_;
    settle(in, seconds);
    w_ = wet;
    pud_ = puddles;
}

void WeatherSim::subStep(const WeatherSimInputs& in, double dt) {
    const WeatherSimWeather& w = in.weather;
    const double U0 = in.windX * in.windSpeed, V0 = in.windZ * in.windSpeed;
    const double day = std::max(0.0, static_cast<double>(in.sunUp));
    const double night = std::clamp(-static_cast<double>(in.sunUp) * 3.0, 0.0, 1.0);
    const double inv = w.inversion;

    // THE HEATING: sunlit land, more on high ground; by night the land cools under the sea's warmth
    double meanHeat = 0.0;
    for (std::size_t k = 0; k < h_.size(); ++k) {
        const double high = std::clamp(h_[k] / 1200.0, 0.0, 1.0);
        const double heat = w.convection * (land_[k] * (day * (0.35 + 0.65 * high) - 0.3 * night) + (1.0 - land_[k]) * 0.15 * night);
        tmp2_[k] = static_cast<float>(heat);
        meanHeat += heat;
    }
    meanHeat /= static_cast<double>(h_.size());

    // THE WIND: back toward the prevailing one; carried by itself; the far edge is the free air
    const double relax = std::min(1.0, dt / kWindRelax);
    for (std::size_t k = 0; k < u_.size(); ++k) {
        u_[k] += static_cast<float>((U0 - u_[k]) * relax);
        v_[k] += static_cast<float>((V0 - v_[k]) * relax);
    }
    uOld_ = u_;   // (the member's room, kept: no allocation a sub-step)
    advect(u_, uOld_, v_, dt, tmp_);
    advect(v_, uOld_, v_, dt, tmp_);
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i)
            if (i < 2 || j < 2 || i >= n_ - 2 || j >= n_ - 2) {
                u_[at(i, j)] = static_cast<float>(U0);
                v_[at(i, j)] = static_cast<float>(V0);
            }
    // ...made to converge where the heating asks (the projection: grad^2 p = div u - the asked divergence)
    const double inv2c = 1.0 / (2.0 * cell_);
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const int il = std::max(i - 1, 0), ir = std::min(i + 1, n_ - 1), jd = std::max(j - 1, 0), ju = std::min(j + 1, n_ - 1);
            const double d = (u_[at(ir, j)] - u_[at(il, j)]) * inv2c + (v_[at(i, ju)] - v_[at(i, jd)]) * inv2c;
            div_[at(i, j)] = static_cast<float>(d + kBreeze * (tmp2_[at(i, j)] - meanHeat));
        }
    const double c2 = cell_ * cell_;
    // red-black over-relaxed Gauss-Seidel, in place: 30 sweeps of it sit within 0.01 of the converged cover, where 30 of
    // Jacobi's (the first solve) were up to 0.3 off over the island -- a long-range pressure that had not spread yet
    for (int it = 0; it < kPressureSweeps; ++it)
        for (int colour = 0; colour < 2; ++colour)
            for (int j = 0; j < n_; ++j)
                for (int i = (j + colour) & 1; i < n_; i += 2) {
                    const int il = std::max(i - 1, 0), ir = std::min(i + 1, n_ - 1), jd = std::max(j - 1, 0), ju = std::min(j + 1, n_ - 1);
                    const double gs = (p_[at(il, j)] + p_[at(ir, j)] + p_[at(i, jd)] + p_[at(i, ju)] - div_[at(i, j)] * c2) * 0.25;
                    p_[at(i, j)] = static_cast<float>(p_[at(i, j)] + kOverRelax * (gs - p_[at(i, j)]));
                }
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const int il = std::max(i - 1, 0), ir = std::min(i + 1, n_ - 1), jd = std::max(j - 1, 0), ju = std::min(j + 1, n_ - 1);
            u_[at(i, j)] -= static_cast<float>((p_[at(ir, j)] - p_[at(il, j)]) * inv2c);
            v_[at(i, j)] -= static_cast<float>((p_[at(i, ju)] - p_[at(i, jd)]) * inv2c);
            // ground standing above the inversion is a wall: the air goes round it
            const double wall = smoothstep(inv - 250.0, inv + 250.0, h_[at(i, j)]);
            u_[at(i, j)] *= static_cast<float>(1.0 - wall);
            v_[at(i, j)] *= static_cast<float>(1.0 - wall);
        }

    // THE LIFT: the convergence, the wind up the slope (down it: sinking), the heating, the weather's own
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const int il = std::max(i - 1, 0), ir = std::min(i + 1, n_ - 1), jd = std::max(j - 1, 0), ju = std::min(j + 1, n_ - 1);
            const std::size_t k = at(i, j);
            const double d = (u_[at(ir, j)] - u_[at(il, j)]) * inv2c + (v_[at(i, ju)] - v_[at(i, jd)]) * inv2c;
            const double dhx = (h_[at(ir, j)] - h_[at(il, j)]) * inv2c, dhz = (h_[at(i, ju)] - h_[at(i, jd)]) * inv2c;
            const double conv = -d * kConvergenceLift;
            const double slope = (u_[k] * dhx + v_[k] * dhz) * kSlopeLift;
            const double heat = std::max(0.0, static_cast<double>(tmp2_[k])) * kHeatLift;
            // (the outer ring is the free air the grid opens on: pinned to the prevailing wind, its convergence is the
            // pinning's, not the weather's -- it lifted false cloud along the grid's edges)
            const bool ring = i < 4 || j < 4 || i >= n_ - 4 || j >= n_ - 4;
            lift_[k] = static_cast<float>(std::clamp((ring ? 0.0 : conv + slope) + heat + w.lift, -1.0, 2.0));
            conv_[k] = static_cast<float>(std::clamp(heat * 1.4 + std::max(0.0, conv), 0.0, 1.0));
        }

    // THE MOISTURE: carried; the sea moistens the air toward its humidity, the land dries it toward a share of it
    advect(q_, u_, v_, dt, tmp_);
    for (std::size_t k = 0; k < q_.size(); ++k) {
        const double target = land_[k] > 0.5f ? w.humidity * kLandShare : w.humidity;
        const double tau = land_[k] > 0.5f ? kLandDry : kSeaMoisten;
        q_[k] += static_cast<float>((target - q_[k]) * std::min(1.0, dt / tau));
    }

    // THE CLOUD: where the lifted air saturates, and none where the ground stands above the inversion; carried
    for (std::size_t k = 0; k < c_.size(); ++k) {
        const double sat = q_[k] + kLiftMoisture * lift_[k] - kSaturation;
        const double above = smoothstep(inv - 250.0, inv + 250.0, h_[k]);
        // (a front's deck, ADR-0637: at least that much cloud, over land and sea, by day and night; and never
        //  more than the weather lets form, ADR-0809: a clear day has none, over a mountain either)
        const double want = std::min(std::max(smoothstep(0.0, 0.12, sat), static_cast<double>(w.deck)),
                                     static_cast<double>(w.mostCloud)) * (1.0 - above);
        const double tau = want > c_[k] ? kCondense : kEvaporate;
        c_[k] += static_cast<float>((want - c_[k]) * std::min(1.0, dt / tau));
        // THE RAIN out of it: thick cloud past the weather's cover, in saturated air; the falling rain dries the air
        const double thick = smoothstep(static_cast<double>(w.rainCover), 1.0, static_cast<double>(c_[k]));
        // (under a front's deck the air is saturated: it rains wherever the cloud is thick, ADR-0637)
        r_[k] = static_cast<float>(w.rainRate * thick * std::max(smoothstep(-0.02, 0.05, sat), static_cast<double>(w.deck)));
        // CLOUD AND RAIN HERE (ADR-0636): the panel's or the hooks' disc, the cover held up and the rain held, eased
        // in at its edge and by its strength (letting go eases it back to the weather's)
        if (in.here.strength > 0.0f) {
            const double hx = originX_ + (static_cast<double>(k % static_cast<std::size_t>(n_)) + 0.5) * cell_ - in.here.x;
            const double hz = originZ_ + (static_cast<double>(k / static_cast<std::size_t>(n_)) + 0.5) * cell_ - in.here.z;
            const double wgt = in.here.strength * smoothstep(in.here.radius, 0.6 * in.here.radius, std::sqrt(hx * hx + hz * hz));
            if (wgt > 0.0) {
                if (in.here.cover >= 0.0f) c_[k] = static_cast<float>(c_[k] + (std::max(c_[k], in.here.cover) - c_[k]) * wgt);
                if (in.here.rainMmH >= 0.0f) r_[k] = static_cast<float>(r_[k] + (in.here.rainMmH - r_[k]) * wgt);
            }
        }
        // RAIN FOLLOWS THE CLOUD OVERHEAD (ADR-0636): no more than the cloud over the cell lets fall -- a sun shower
        // under thin cloud, a downpour only under thick
        r_[k] = std::min(r_[k], rainCapByCloud(in.rainCap, c_[k]));
        q_[k] = static_cast<float>(std::max(0.0, q_[k] - r_[k] * kRainDry * dt));
        // THE GROUND'S WETNESS (ADR-0613): the rain fills it; sun through the cloud, wind and warmth in dry air
        // empty it. Dry ground in no rain is left alone (0 stays 0: fair weather costs nothing and changes nothing).
        if (r_[k] > 0.0f || w_[k] > 0.0f || pud_[k] > 0.0f) {
            const float sunlight = static_cast<float>(day) * (1.0f - 0.7f * c_[k]);
            const float wind = std::sqrt(u_[k] * u_[k] + v_[k] * v_[k]);
            const float airC = temperatureHereC(in.air, c_[k], h_[k]);
            const float e = evaporationMmH(in.drying, sunlight, wind, airC, q_[k]);
            w_[k] = wetnessAfter(w_[k], r_[k], e, dt, in.drying);
            pud_[k] = puddleAfter(pud_[k], w_[k], r_[k], e, dt, in.drying);
        }
    }
    advect(c_, u_, v_, dt, tmp_);
    // (and again under the cloud as the wind has carried it: the rain stays where it fell, the cloud moved on -- the
    //  field handed over never rains past the cloud over it, ADR-0636)
    for (std::size_t k = 0; k < r_.size(); ++k) r_[k] = std::min(r_[k], rainCapByCloud(in.rainCap, c_[k]));
}

double WeatherSim::frontPassedAt(double x, double z, double progress, float windX, float windZ, double edgeM) const {
    // the line runs across the wind; it starts upwind of the whole grid and ends downwind of it, its edge included
    const double wl = std::max(1e-6, std::hypot(static_cast<double>(windX), static_cast<double>(windZ)));
    const double wx = windX / wl, wz = windZ / wl;
    const double cx = originX_ + 0.5 * n_ * cell_, cz = originZ_ + 0.5 * n_ * cell_;
    const double half = 0.5 * n_ * cell_ * (std::fabs(wx) + std::fabs(wz));   // (the grid's reach along the wind)
    const double s = (x - cx) * wx + (z - cz) * wz;                             // where (x, z) lies along it
    const double line = -half + std::clamp(progress, 0.0, 1.0) * (2.0 * half + edgeM);
    return smoothstep(line, line - edgeM, s);   // (upwind of the line: passed)
}

WeatherSim WeatherSim::frontBetween(const WeatherSim& from, const WeatherSim& to, double progress, float windX, float windZ,
                                    double edgeM) {
    WeatherSim out = to;
    if (from.n_ != to.n_ || from.c_.size() != to.c_.size()) return out;
    out.w_ = from.w_;
    out.pud_ = from.pud_;
    for (int j = 0; j < out.n_; ++j)
        for (int i = 0; i < out.n_; ++i) {
            const std::size_t k = out.at(i, j);
            const double x = out.originX_ + (i + 0.5) * out.cell_, z = out.originZ_ + (j + 0.5) * out.cell_;
            const float t = static_cast<float>(out.frontPassedAt(x, z, progress, windX, windZ, edgeM));
            out.c_[k] = from.c_[k] + (to.c_[k] - from.c_[k]) * t;
            out.conv_[k] = from.conv_[k] + (to.conv_[k] - from.conv_[k]) * t;
            out.r_[k] = from.r_[k] + (to.r_[k] - from.r_[k]) * t;
            out.q_[k] = from.q_[k] + (to.q_[k] - from.q_[k]) * t;
            out.lift_[k] = from.lift_[k] + (to.lift_[k] - from.lift_[k]) * t;
        }
    return out;
}

}  // namespace engine
