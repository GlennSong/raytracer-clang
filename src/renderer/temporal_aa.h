// TEMPORAL ANTI-ALIASING, its CPU half (ADR-0661; plan ~/.claude/plans/temporal-aa-upscaling.md), and what the upscaler's
// presets mean (ADR-0664). Backend-neutral: Vulkan's own resolve, FSR 2 and DLSS use it, and so does Metal's MetalFX.
//
// What it does: each frame the camera is shifted by a fraction of a pixel (the JITTER), a different shift each frame, so
// over a few frames every pixel has been sampled at several points inside itself. The resolve pass (taa.frag) blends
// each new frame into the frames before it (the HISTORY), which turns the stair-stepped edges and the shimmer of thin
// things into the average over the pixel's area: anti-aliasing. To read the history at the right place after the camera
// moved it needs the REPROJECTION: where a point seen at a pixel now was on the screen last frame.
#pragma once

#include "../rt_math.h"
#include "renderer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace engine {

// The jitter repeats every kTaaPhases frames: the first eight points of the Halton (2, 3) sequence, an even spread of
// offsets over the pixel that no short run of frames clumps (a low-discrepancy sequence).
constexpr uint32_t kTaaPhases = 8;

// The radical inverse of `index` in `base`: index's digits mirrored behind the point (Halton's sequence).
inline double haltonRadicalInverse(uint32_t index, uint32_t base) {
    double f = 1.0, r = 0.0;
    while (index > 0) {
        f /= base;
        r += f * static_cast<double>(index % base);
        index /= base;
    }
    return r;
}

// This frame's jitter in pixels, each in (-0.5, 0.5): Halton points 1..kTaaPhases (point 0 is the corner, 0, 0).
inline void taaJitterPixels(uint64_t frame, double& x, double& y) {
    const uint32_t i = static_cast<uint32_t>(frame % kTaaPhases) + 1u;
    x = haltonRadicalInverse(i, 2) - 0.5;
    y = haltonRadicalInverse(i, 3) - 0.5;
}

// The matrix that shifts clip space by (dx, dy) in normalised device coordinates (-1..1 across the screen): put in front
// of a projection, every point lands that much to the side after the divide by w, perspective or orthographic alike.
inline Mat4 taaJitterMatrix(double ndcX, double ndcY) {
    Mat4 j;
    j.m[0][3] = ndcX;
    j.m[1][3] = ndcY;
    return j;
}

// THE REPROJECTION: the matrix taking this frame's un-jittered clip position of a pixel (its device x, y, its depth, 1)
// to last frame's clip position, prev * inverse(cur), worked in double so the far-off world origin costs no precision.
// When the two view-projections are bit-equal (a still camera) it is exactly the identity, so the motion the resolve
// works out is exactly zero and the history is read at its own texel: no drift, no blur creeping in.
inline Mat4 taaReprojection(const Mat4& prevViewProj, const Mat4& curViewProj) {
    if (std::memcmp(prevViewProj.m, curViewProj.m, sizeof(prevViewProj.m)) == 0) return Mat4();
    return prevViewProj * curViewProj.inverse();
}

// A CAMERA CUT the history must not survive, seen from the camera alone: it moved more than `maxMove` metres in one
// frame (a teleport, a switch to another camera; the fastest car is under 2 m a frame at 30 fps), or its lens changed
// (field of view, projection, near or far plane). The explicit resets (Renderer::resetTemporalHistory) cover the rest.
inline bool taaCameraCut(const CameraState& prev, const CameraState& cur, double maxMove) {
    const Vec3 d = cur.position - prev.position;
    if (d.x * d.x + d.y * d.y + d.z * d.z > maxMove * maxMove) return true;
    return prev.projection != cur.projection || prev.fovDegrees != cur.fovDegrees || prev.orthoHeight != cur.orthoHeight ||
           prev.nearPlane != cur.nearPlane || prev.farPlane != cur.farPlane;
}

// THE GUARDS' PULLS (ADR-0663): how far the reactive mask, the open sky and disocclusion pull a pixel toward the new
// frame -- one table for the resolve and for an upscaler's reactive input. RT_TAA_REACTIVE / _SKY / _DISOCC tune.
inline const std::array<float, 3>& taaGuardPulls() {
    static const std::array<float, 3> pulls = [] {
        auto envPull = [](const char* name, float dflt) {
            const char* e = std::getenv(name);
            return e ? std::clamp(static_cast<float>(std::atof(e)), 0.0f, 1.0f) : dflt;
        };
        return std::array<float, 3>{envPull("RT_TAA_REACTIVE", 0.6f), envPull("RT_TAA_SKY", 0.5f), envPull("RT_TAA_DISOCC", 0.8f)};
    }();
    return pulls;
}

// HOW BIG EACH UPSCALING PRESET DRAWS THE SCENE (Renderer::upscaleMode), as a share of the window's side: FSR 2's ratios
// -- quality 1.5, balanced 1.7, performance 2 (ADR-0664); DLSS's three at the same shares, DLAA at the window's size.
inline float upscaleRenderShare(int mode) {
    constexpr float kShare[8] = {1.0f, 1.0f / 1.5f, 1.0f / 1.7f, 0.5f, 1.0f / 1.5f, 1.0f / 1.7f, 0.5f, 1.0f};
    return kShare[std::clamp(mode, 0, 7)];
}
// ...one side of it in pixels
inline int upscaleRenderSide(int displaySide, int mode) {
    return std::max(1, static_cast<int>(std::lround(static_cast<double>(displaySide) * upscaleRenderShare(mode))));
}

// The mip bias that keeps the textures as sharp as at the window's size: log2(render / display) - 1, FSR 2's guidance
// and Apple's for MetalFX alike (-1.58 at quality). RT_FSR_LODBIAS sets another for the A/B.
inline float upscaleMipBias(int renderSide, int displaySide) {
    if (const char* e = std::getenv("RT_FSR_LODBIAS")) return static_cast<float>(std::atof(e));
    return static_cast<float>(std::log2(static_cast<double>(renderSide) / std::max(1, displaySide)) - 1.0);
}

// An upscaler's jitter, in render pixels: the same Halton points, as many as eight for each window pixel a render pixel
// covers (8 x (display / render)^2: 8 at the window's size, 18 at quality, 32 at performance).
inline void upscaleJitterPixels(uint64_t frame, int renderSide, int displaySide, double& x, double& y) {
    const double ratio = static_cast<double>(displaySide) / std::max(1, renderSide);
    const uint64_t phases = static_cast<uint64_t>(std::max(8.0, std::ceil(8.0 * ratio * ratio)));
    const uint32_t i = static_cast<uint32_t>(frame % phases) + 1u;
    x = haltonRadicalInverse(i, 2) - 0.5;
    y = haltonRadicalInverse(i, 3) - 0.5;
}

}  // namespace engine
