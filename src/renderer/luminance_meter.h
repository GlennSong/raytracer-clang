#ifndef RAYTRACER_RENDERER_LUMINANCE_METER_H
#define RAYTRACER_RENDERER_LUMINANCE_METER_H

// THE FRAME'S BRIGHTNESS, METERED (ADR-0368, auto exposure): each backend's compute pass counts the drawn frame's pixels
// into a histogram of log2 luminance (lum_histogram.comp on Vulkan, luminanceHistogram on Metal). What the bins mean,
// and what the exposure takes from them, is here once for both, so the same picture exposes the same on either.
// Header-only, so Objective-C++ (metal_renderer.mm) can include it as it is.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace engine {

struct LuminanceMeter {
    static constexpr int BINS = 64;
    static constexpr float LOG2_MIN = -14.0f, LOG2_RANGE = 22.0f;   // of the pre-exposed frame: 2^-14 .. 2^8
    static constexpr int STRIDE = 4;                                // every 4th pixel, each way
    static constexpr double HIGHLIGHT_SHARE = 0.97;                 // the brightest 3% are the highlights (ADR-0378)

    // ...and how bright the brightest few are, by these shares of the frame: a city's lights seen from outside it are far
    // under 3% of the picture, yet they are what the eye is drawn to (ADR-0802)
    static constexpr std::array<double, 4> LIGHT_SHARES = {0.01, 0.003, 0.001, 0.0003};

    static constexpr double binCentre(int bin) { return LOG2_MIN + (bin + 0.5) * (static_cast<double>(LOG2_RANGE) / BINS); }
    // a middle pixel's extra weight, in 16ths (ADR-0643: Renderer::meterCentre)
    static int centreWeight16(float centre) { return static_cast<int>(std::lround(std::clamp(centre, 0.0f, 15.0f) * 16.0f)); }
};

struct LuminanceReading {
    float meanLog2 = 0.0f;        // the middle of the frame's average, in scene units
    float highlightLog2 = 0.0f;   // where the highlights begin
    std::array<float, LuminanceMeter::LIGHT_SHARES.size()> lightsLog2{};   // where the brightest LIGHT_SHARES begin
};

// The reading of one frame's histogram: the mean log2 luminance between the shares `low` and `high` of its pixels (the
// darkest and the brightest left out), and its highlights, both taken back out of the exposure the frame was drawn with.
// False where nothing was counted.
inline bool readLuminance(const uint32_t* bins, float low, float high, float preExposure, LuminanceReading& out) {
    uint64_t total = 0;
    for (int i = 0; i < LuminanceMeter::BINS; ++i) total += bins[i];
    if (total == 0 || preExposure <= 0.0f) return false;
    low = std::clamp(low, 0.0f, 0.99f);
    high = std::clamp(high, low + 0.01f, 1.0f);
    const double from = static_cast<double>(low) * static_cast<double>(total);
    const double to = static_cast<double>(high) * static_cast<double>(total);
    const double exposed = std::log2(static_cast<double>(preExposure));
    double seen = 0.0, sum = 0.0, weight = 0.0;
    int highlight = -1;
    std::array<int, LuminanceMeter::LIGHT_SHARES.size()> lights;
    lights.fill(-1);
    for (int i = 0; i < LuminanceMeter::BINS; ++i) {
        const double upTo = seen + bins[i];
        const double inside = std::min(upTo, to) - std::max(seen, from);
        if (inside > 0.0) {
            sum += LuminanceMeter::binCentre(i) * inside;
            weight += inside;
        }
        if (highlight < 0 && upTo >= LuminanceMeter::HIGHLIGHT_SHARE * static_cast<double>(total)) highlight = i;
        for (std::size_t k = 0; k < lights.size(); ++k)
            if (lights[k] < 0 && upTo >= (1.0 - LuminanceMeter::LIGHT_SHARES[k]) * static_cast<double>(total)) lights[k] = i;
        seen = upTo;
    }
    if (weight <= 0.0) return false;
    out.meanLog2 = static_cast<float>(sum / weight - exposed);
    out.highlightLog2 = static_cast<float>(LuminanceMeter::binCentre(highlight) - exposed);
    for (std::size_t k = 0; k < lights.size(); ++k) out.lightsLog2[k] = static_cast<float>(LuminanceMeter::binCentre(lights[k]) - exposed);
    return true;
}

}  // namespace engine

#endif
