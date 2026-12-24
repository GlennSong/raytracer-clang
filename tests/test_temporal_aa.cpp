// TEMPORAL ANTI-ALIASING's CPU half (ADR-0661): the jitter is an even spread inside the pixel, a still camera's
// reprojection is exactly the identity (zero motion: the history read at its own texel), and a moved camera's maps a
// point where the previous view-projection put it.

#include "test_framework.h"
#include "../src/renderer/temporal_aa.h"
#include <cmath>

using namespace engine;

TEST_CASE(taa_jitter_spreads_inside_the_pixel_and_repeats) {
    double sx = 0, sy = 0;
    for (uint64_t f = 0; f < kTaaPhases; ++f) {
        double x, y;
        taaJitterPixels(f, x, y);
        CHECK(x > -0.5 && x < 0.5);
        CHECK(y > -0.5 && y < 0.5);
        sx += x;
        sy += y;
        double x2, y2;
        taaJitterPixels(f + kTaaPhases, x2, y2);   // (the sequence repeats)
        CHECK(x == x2 && y == y2);
        for (uint64_t g = 0; g < f; ++g) {   // (no two phases at one point)
            double gx, gy;
            taaJitterPixels(g, gx, gy);
            CHECK(gx != x || gy != y);
        }
    }
    // centred: the average over a turn is within a sixteenth of a pixel of the pixel's middle
    CHECK(std::fabs(sx / kTaaPhases) < 1.0 / 16.0);
    CHECK(std::fabs(sy / kTaaPhases) < 1.0 / 16.0);
    // the first is Halton (2, 3) point 1: (1/2, 1/3) less a half
    double x0, y0;
    taaJitterPixels(0, x0, y0);
    CHECK(std::fabs(x0 - 0.0) < 1e-12 && std::fabs(y0 - (1.0 / 3.0 - 0.5)) < 1e-12);
}

TEST_CASE(taa_still_camera_reprojects_by_exactly_nothing) {
    const Mat4 view = Mat4::lookAt(Vec3(-4057.9, 14.54, -439.58), Vec3(-4050.0, 13.0, -430.0), Vec3(0, 1, 0));
    const Mat4 proj = Mat4::perspective(60.0 * 3.14159265358979 / 180.0, 16.0 / 9.0, 0.1, 20000.0);
    const Mat4 vp = proj * view;
    const Mat4 r = taaReprojection(vp, vp);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) CHECK(r.m[i][j] == (i == j ? 1.0 : 0.0));   // bit-exact identity
}

TEST_CASE(taa_moved_camera_reprojects_to_where_the_last_view_saw_the_point) {
    const Mat4 proj = Mat4::perspective(60.0 * 3.14159265358979 / 180.0, 16.0 / 9.0, 0.1, 20000.0);
    const Mat4 prev = proj * Mat4::lookAt(Vec3(-4057.9, 14.54, -439.58), Vec3(-4050.0, 13.0, -430.0), Vec3(0, 1, 0));
    const Mat4 cur = proj * Mat4::lookAt(Vec3(-4057.5, 14.54, -439.2), Vec3(-4049.0, 13.2, -430.0), Vec3(0, 1, 0));
    const Mat4 r = taaReprojection(prev, cur);
    const Vec3 world(-4052.0, 13.5, -433.0);
    auto clip = [](const Mat4& m, const Vec3& p, double out[4]) {
        const double v[4] = {p.x, p.y, p.z, 1.0};
        for (int i = 0; i < 4; ++i) out[i] = m.m[i][0] * v[0] + m.m[i][1] * v[1] + m.m[i][2] * v[2] + m.m[i][3] * v[3];
    };
    double c[4], pc[4];
    clip(cur, world, c);
    clip(prev, world, pc);
    const double ndc[4] = {c[0] / c[3], c[1] / c[3], c[2] / c[3], 1.0};   // what the resolve has: device x, y, depth
    double back[4];
    for (int i = 0; i < 4; ++i) back[i] = r.m[i][0] * ndc[0] + r.m[i][1] * ndc[1] + r.m[i][2] * ndc[2] + r.m[i][3] * ndc[3];
    CHECK(std::fabs(back[0] / back[3] - pc[0] / pc[3]) < 1e-9);
    CHECK(std::fabs(back[1] / back[3] - pc[1] / pc[3]) < 1e-9);
}

TEST_CASE(taa_jitter_matrix_shifts_every_point_by_the_same_device_amount) {
    const Mat4 proj = Mat4::perspective(60.0 * 3.14159265358979 / 180.0, 16.0 / 9.0, 0.1, 20000.0);
    const Mat4 j = taaJitterMatrix(0.002, -0.001) * proj;
    for (double z : {-0.5, -10.0, -900.0}) {
        const double v[4] = {0.3, -0.2, z, 1.0};
        double a[4], b[4];
        for (int i = 0; i < 4; ++i) {
            a[i] = proj.m[i][0] * v[0] + proj.m[i][1] * v[1] + proj.m[i][2] * v[2] + proj.m[i][3] * v[3];
            b[i] = j.m[i][0] * v[0] + j.m[i][1] * v[1] + j.m[i][2] * v[2] + j.m[i][3] * v[3];
        }
        CHECK(std::fabs(b[0] / b[3] - a[0] / a[3] - 0.002) < 1e-12);
        CHECK(std::fabs(b[1] / b[3] - a[1] / a[3] + 0.001) < 1e-12);
        CHECK(b[2] / b[3] == a[2] / a[3]);   // (the depth untouched)
    }
}

TEST_CASE(taa_camera_cut_is_a_jump_or_a_new_lens) {
    CameraState a;
    a.position = Vec3(0, 2, 0);
    CameraState b = a;
    b.position = Vec3(1.5, 2, 0);   // a fast car's frame
    CHECK(!taaCameraCut(a, b, 25.0));
    b.position = Vec3(400, 2, 0);   // a teleport
    CHECK(taaCameraCut(a, b, 25.0));
    b = a;
    b.fovDegrees = 40.0f;           // a zoom
    CHECK(taaCameraCut(a, b, 25.0));
}

TEST_CASE(upscale_presets_say_how_big_the_scene_is_drawn) {
    CHECK(upscaleRenderSide(1920, 0) == 1920);   // (native)
    CHECK(upscaleRenderSide(1920, 1) == 1280);   // (quality: two thirds)
    CHECK(upscaleRenderSide(1920, 3) == 960);    // (performance: half)
    CHECK(upscaleRenderSide(1920, 4) == upscaleRenderSide(1920, 1));
    CHECK(upscaleRenderSide(1920, 7) == 1920);   // (DLAA)
    CHECK(upscaleRenderSide(1, 3) >= 1);
}

TEST_CASE(upscale_jitter_has_eight_points_for_each_window_pixel) {
    double ax, ay, bx, by;
    upscaleJitterPixels(3, 1920, 1920, ax, ay);   // at the window's size it is the resolve's own jitter
    taaJitterPixels(3, bx, by);
    CHECK(ax == bx && ay == by);
    upscaleJitterPixels(0, 960, 1920, ax, ay);    // at half size it repeats after 32 frames, not before
    for (uint64_t f = 1; f <= 32; ++f) {
        upscaleJitterPixels(f, 960, 1920, bx, by);
        CHECK(bx > -0.5 && bx < 0.5 && by > -0.5 && by < 0.5);
        CHECK((ax == bx && ay == by) == (f == 32));
    }
}
