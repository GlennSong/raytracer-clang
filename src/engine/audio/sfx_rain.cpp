// RAIN (ADR-0618): the street in the rain, the patter on a roof over your head, the drips after; and THUNDER
// (ADR-0635). Pure (parameters, seed) -> PCM like the rest of sfx.h, seamless loops by construction (every drop wraps round the loop, the beds are
// circular bands). Tuned against two recordings by their spectra (CREDITS.md): the street's energy spread wide with
// its middle near 1.8 kHz, the veranda's heaped in 250-1000 Hz with its middle near 1.5 kHz and little above 4 kHz.

#include "sfx.h"
#include "sfx_dsp.h"

#include <algorithm>
#include <cmath>
#include "../../proc_rng.h"

namespace engine {
namespace sfx {

using namespace dsp;

namespace {

// DROPS STRIKING: Poisson arrivals at `perSecond`, each a short ring at a pitch between loHz and hiHz (log-uniform:
// the surface and the drop ringing together) mixed with a click of noise, decaying over decayMin..decayMax s. Their
// loudness follows a power law -- most drops are far, a few land at your feet. Wrapped round the loop.
std::vector<double> dropLayer(size_t count, double rate, ProcRng& rng, double perSecond, double loHz, double hiHz,
                              double decayMin, double decayMax, double click) {
    ProcUniform<double> u01(0.0, 1.0), uni(-1.0, 1.0);
    ProcExponential<double> gap(perSecond);
    std::vector<double> acc(count, 0.0);
    const double seconds = static_cast<double>(count) / rate;
    for (double t0 = gap(rng); t0 < seconds; t0 += gap(rng)) {
        const double f = loHz * std::pow(hiHz / loHz, u01(rng));
        const double d = decayMin + (decayMax - decayMin) * u01(rng);
        const double amp = std::pow(u01(rng), 2.5) * (u01(rng) < 0.5 ? -1.0 : 1.0);
        const auto start = static_cast<size_t>(t0 * rate) % count;
        const auto len = static_cast<size_t>(std::min(0.08, 5.0 * d) * rate);
        const double ph = TAU * u01(rng);
        for (size_t k = 0; k < len; ++k) {
            const double t = static_cast<double>(k) / rate;
            const double on = std::min(1.0, t / 0.0004);   // (0.4 ms: a strike, not a digital step)
            const double e = std::exp(-t / d);
            acc[(start + k) % count] += amp * on * e * ((1.0 - click) * std::sin(TAU * f * t + ph) + click * uni(rng) * e);
        }
    }
    double s = 0;
    for (double x : acc) s += x * x;
    const double rms = std::sqrt(s / std::max<size_t>(1, count));
    if (rms > 1e-12) for (double& x : acc) x /= rms;
    return acc;
}

// A circular one-pole low-pass (two passes round the loop: the state at the seam is the settled one).
void circLowPass(std::vector<double>& x, double rate, double hz) {
    const double a = 1.0 - std::exp(-TAU * hz / rate);
    double y = 0;
    for (int pass = 0; pass < 2; ++pass)
        for (double& v : x) { y += a * (v - y); if (pass == 1) v = y; }
}

}  // namespace

std::vector<float> rain(RainSurface surface, double heavy, uint32_t sampleRate, uint32_t seed) {
    heavy = std::clamp(heavy, 0.0, 1.0);
    const double rate = static_cast<double>(sampleRate);
    const auto count = static_cast<size_t>(rate * 6.0);
    ProcRng rng(seed * 2891336453u + 7u + static_cast<uint32_t>(surface) * 101u);
    ProcUniform<double> uni(-1.0, 1.0);
    std::vector<double> white(count);
    for (double& w : white) w = uni(rng);
    std::vector<double> mix(count, 0.0);
    switch (surface) {
        case RainSurface::Open: {
            // the near drops on the street (a bright tick each), the rain further off as a wide hiss, a low wash of
            // it falling on everything round, and small bubbles in the puddles (1.2-3 mm: 1-2.7 kHz)
            const std::vector<double> near = dropLayer(count, rate, rng, 250.0 + 2200.0 * heavy, 500.0, 5000.0,
                                                       0.0008, 0.0035, 0.4);
            const std::vector<double> hiss = circBand(white, rate, 350.0, 7000.0);
            std::vector<double> white2(count);
            for (double& w : white2) w = uni(rng);
            const std::vector<double> wash = circBand(white2, rate, 90.0, 500.0);
            const std::vector<double> puddle = bubbleLayer(count, rate, rng, 30.0 + 120.0 * heavy, 1.2, 0.0012, 0.003, 0.0);
            const std::vector<double> swell = circEnvelope(count, rng, 2, 7, 3);
            for (size_t i = 0; i < count; ++i) {
                const double sw = 1.0 + 0.10 * swell[i] / 2.0;
                mix[i] = (0.55 - 0.15 * heavy) * near[i] + (0.25 + 0.45 * heavy) * hiss[i] * sw +
                         (0.32 + 0.18 * heavy) * wash[i] * sw + 0.22 * puddle[i];
            }
            circLowPass(mix, rate, 9000.0);   // (the recording has next to nothing over 8 kHz: air takes it)
            break;
        }
        case RainSurface::Roof: {
            // the roof struck over your head: each drop a tap that rings the sheet (280-1800 Hz, 4-12 ms), the patter
            // dense and even, a few brighter ticks off its edge, the whole heard through the roof -- little top
            const std::vector<double> taps = dropLayer(count, rate, rng, 220.0 + 1500.0 * heavy, 280.0, 1800.0,
                                                       0.004, 0.012, 0.25);
            const std::vector<double> ticks = dropLayer(count, rate, rng, 80.0 + 300.0 * heavy, 1500.0, 6000.0,
                                                        0.0008, 0.002, 0.6);
            const std::vector<double> bed = circBand(white, rate, 250.0, 1600.0);
            for (size_t i = 0; i < count; ++i)
                mix[i] = 0.75 * taps[i] + 0.30 * ticks[i] + (0.15 + 0.30 * heavy) * bed[i];
            circLowPass(mix, rate, 10000.0);
            break;
        }
        case RainSurface::Drips: {
            // after the rain: drops off the eaves and the leaves, a few a second, each a plink into a puddle (a
            // 1.5-5 mm bubble: 0.65-2.2 kHz) or a tick on the paving; nothing between them but a faint trickle
            const std::vector<double> plinks = bubbleLayer(count, rate, rng, 2.5, 1.0, 0.0015, 0.005, 0.0);
            const std::vector<double> ticks = dropLayer(count, rate, rng, 1.5, 900.0, 3500.0, 0.001, 0.003, 0.5);
            const std::vector<double> trickle = circBand(white, rate, 600.0, 3000.0);
            for (size_t i = 0; i < count; ++i) mix[i] = 0.7 * plinks[i] + 0.35 * ticks[i] + 0.02 * trickle[i];
            break;
        }
    }
    std::vector<float> out(count);
    for (size_t i = 0; i < count; ++i) out[i] = static_cast<float>(std::tanh(0.35 * mix[i]));
    normalizeTo(out, 0.6f);
    return out;
}

std::vector<float> thunder(bool near, uint32_t sampleRate, uint32_t seed) {
    // A clap is the channel's sound arriving from all along its kilometres, the nearest first: a NEAR strike's opens
    // with the tearing crack (impulses from the closest metres, broadband), a boom, then the rumble rolling as the
    // farther stretches arrive; a FAR one's crack has gone in the air, its rumble rises slowly and is darker
    const double rate = static_cast<double>(sampleRate);
    const double seconds = near ? 5.5 : 7.0;
    const auto count = static_cast<size_t>(rate * seconds);
    ProcRng rng(seed * 2654435761u + (near ? 17u : 29u));
    ProcUniform<double> uni(-1.0, 1.0), u01(0.0, 1.0);
    std::vector<double> white(count), white2(count);
    for (double& w : white) w = uni(rng);
    for (double& w : white2) w = uni(rng);
    // the rumble: low noise, rolling -- its loudness a few slow swells (the channel's stretches arriving)
    std::vector<double> rumble = circBand(white, rate, near ? 30.0 : 25.0, near ? 450.0 : 340.0);
    std::vector<double> mid = circBand(white2, rate, 250.0, 1500.0);
    const std::vector<double> roll = circEnvelope(count, rng, 2, 9, 5);
    std::vector<double> out(count, 0.0);
    const double rise = near ? 0.03 : 0.7 + 0.4 * u01(rng);     // s: the rumble's swell to its loudest
    const double decay = near ? 1.6 : 2.4;                       // s: and its fall
    for (size_t i = 0; i < count; ++i) {
        const double t = static_cast<double>(i) / rate;
        const double env = (t < rise ? std::pow(t / rise, near ? 1.0 : 2.0) : std::exp(-(t - rise) / decay)) *
                           (1.0 + 0.45 * roll[i] / 2.5) * (1.0 - std::min(1.0, std::max(0.0, (t - seconds + 0.4) / 0.4)));
        out[i] = env * (rumble[i] + (near ? 0.32 : 0.17) * mid[i]);
    }
    if (near) {
        // the CRACK: a tearing run of impulses over its first ~0.25 s -- each a short broadband burst -- over a BOOM
        // (a deep thump, ~50 Hz, falling over half a second)
        const int bursts = 10 + static_cast<int>(8 * u01(rng));
        for (int k = 0; k < bursts; ++k) {
            const double at = 0.25 * std::pow(u01(rng), 1.6);
            const double amp = (0.6 + 0.4 * u01(rng)) * (1.0 - 0.6 * at / 0.25) * 2.2;
            const auto i0 = static_cast<size_t>(at * rate);
            const auto len = static_cast<size_t>((0.004 + 0.012 * u01(rng)) * rate);
            double lpY = 0.0;
            const double a = 1.0 - std::exp(-TAU * (1200.0 + 2500.0 * u01(rng)) / rate);
            for (size_t j = 0; j < len && i0 + j < count; ++j) {
                lpY += a * (uni(rng) - lpY);
                out[i0 + j] += amp * lpY * std::exp(-static_cast<double>(j) / (0.3 * static_cast<double>(len)));
            }
        }
        const double f0 = 45.0 + 15.0 * u01(rng);
        for (size_t i = 0; i < count && i < static_cast<size_t>(1.2 * rate); ++i) {
            const double t = static_cast<double>(i) / rate;
            out[i] += 1.6 * std::sin(TAU * f0 * t * (1.0 - 0.15 * t)) * std::exp(-t / 0.45) * std::min(1.0, t / 0.006);
        }
    }
    std::vector<float> f(count);
    for (size_t i = 0; i < count; ++i) f[i] = static_cast<float>(std::tanh(0.45 * out[i]));
    normalizeTo(f, 0.8f);
    return f;
}

}  // namespace sfx
}  // namespace engine
