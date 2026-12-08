// TEMPORAL ANTI-ALIASING, its CPU half (ADR-0661; plan ~/.claude/plans/temporal-aa-upscaling.md). Backend-neutral: the
// Vulkan renderer uses it today, Metal will when it catches up.
//
// What it does: each frame the camera is shifted by a fraction of a pixel (the JITTER), a different shift each frame, so
// over a few frames every pixel has been sampled at several points inside itself. The resolve pass (taa.frag) blends
// each new frame into the frames before it (the HISTORY), which turns the stair-stepped edges and the shimmer of thin
// things into the average over the pixel's area: anti-aliasing. To read the history at the right place after the camera
// moved it needs the REPROJECTION: where a point seen at a pixel now was on the screen last frame.
#pragma once

#include "../rt_math.h"
#include "renderer.h"

#include <cmath>
#include <cstdint>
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

}  // namespace engine
