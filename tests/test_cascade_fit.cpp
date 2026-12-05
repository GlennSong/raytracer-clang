#include "test_framework.h"

#include "../src/renderer/cascade_fit.h"

using namespace engine;

// The shared cascaded-shadow fit (cascade_fit.h) — the math all render
// backends use. Invariants, not golden values: split monotonicity, slice
// coverage by the fitted box, texel snapping, and camera-centered stability.

namespace {
CascadeFitInput makeInput() {
    CascadeFitInput in;
    Real aspect = 16.0 / 9.0;
    Mat4 proj = Mat4::perspective(60.0 * M_PI / 180.0, aspect, 0.1, 500.0);
    Mat4 view = Mat4::lookAt(Vec3(10, 5, 20), Vec3(0, 0, 0), Vec3(0, 1, 0));
    in.camViewProj = proj * view;
    in.cameraEye = Vec3(10, 5, 20);
    in.sunDir = normalize(Vec3(0.4, 0.8, 0.3));
    in.camNear = 0.1;
    in.camFar = 500.0;
    in.shadowDistance = 150.0;
    in.splitLambda = 0.5;
    in.cascadeCount = 4;
    in.shadowMapSize = 2048;
    return in;
}
}  // namespace

TEST_CASE(cascade_fit_splits_monotonic_and_bounded) {
    CascadeFit fits[4];
    CascadeFitInput in = makeInput();
    int n = computeCascadeFits(in, fits);
    CHECK(n == 4);
    Real prev = in.camNear;
    for (int c = 0; c < n; ++c) {
        CHECK(fits[c].splitFar > prev);         // strictly increasing
        CHECK(fits[c].radius > 0);
        prev = fits[c].splitFar;
    }
    CHECK_APPROX(fits[n - 1].splitFar, in.shadowDistance, 1e-6);
    // Count clamping.
    in.cascadeCount = 9;
    CHECK(computeCascadeFits(in, fits) == 4);
    in.cascadeCount = 0;
    CHECK(computeCascadeFits(in, fits) == 1);
}

TEST_CASE(cascade_fit_box_covers_its_slice) {
    // Every slice corner must land inside its cascade's ortho box in light
    // space (that is what guarantees the receiver is shadow-mapped). Recompute
    // the slice corners independently from the public camera matrix.
    CascadeFit fits[4];
    CascadeFitInput in = makeInput();
    int n = computeCascadeFits(in, fits);
    Mat4 invVP = in.camViewProj.inverse();
    auto corner = [&](Real x, Real y, Real z) { return invVP.transformPoint(Vec3(x, y, z)); };
    Real prevFar = in.camNear;
    for (int c = 0; c < n; ++c) {
        Real fN = (prevFar - in.camNear) / (in.camFar - in.camNear);
        Real fF = (fits[c].splitFar - in.camNear) / (in.camFar - in.camNear);
        prevFar = fits[c].splitFar;
        for (int k = 0; k < 4; ++k) {
            Real xs[4] = {-1, 1, 1, -1}, ys[4] = {-1, -1, 1, 1};
            Vec3 nc = corner(xs[k], ys[k], 0), fc = corner(xs[k], ys[k], 1);
            for (Real t : {fN, fF}) {
                Vec3 p = nc + (fc - nc) * t;
                Vec3 ls = fits[c].lightView.transformPoint(p);
                // Inside the XY extents (the fitted sphere guarantees it; snap
                // shifts the box by at most one texel).
                Real slack = fits[c].radius * 2.0 / in.shadowMapSize + 1e-6;
                CHECK(std::abs(ls.x) <= fits[c].radius + slack);
                CHECK(std::abs(ls.y) <= fits[c].radius + slack);
            }
        }
    }
}

TEST_CASE(cascade_fit_center_is_texel_snapped) {
    CascadeFit fits[4];
    CascadeFitInput in = makeInput();
    int n = computeCascadeFits(in, fits);
    for (int c = 0; c < n; ++c) {
        Real texel = fits[c].radius * 2.0 / in.shadowMapSize;
        Vec3 ls = fits[c].lightView.transformPoint(fits[c].center);
        // The snapped center sits at the light-space origin of its own view
        // (lookAt targets it), so snapping shows up as: the ORIGINAL camera eye
        // maps within one texel of a whole-texel grid point.
        Vec3 eyeLS = fits[c].lightView.transformPoint(in.cameraEye);
        Real fx = std::abs(eyeLS.x - std::round(eyeLS.x / texel) * texel);
        Real fy = std::abs(eyeLS.y - std::round(eyeLS.y / texel) * texel);
        CHECK(fx <= texel * 0.5 + 1e-9);
        CHECK(fy <= texel * 0.5 + 1e-9);
        CHECK(std::abs(ls.x) < 1e-6);   // center is the view target
        CHECK(std::abs(ls.y) < 1e-6);
    }
}

TEST_CASE(cascade_fit_is_look_direction_invariant) {
    // The camera-centered fit's whole point (see the header): turning the
    // camera in place must not change any cascade's radius, and the box center
    // may shift only by texel snapping (sub-texel world distance).
    CascadeFit a[4], b[4];
    CascadeFitInput in = makeInput();
    int n = computeCascadeFits(in, a);
    Mat4 proj = Mat4::perspective(60.0 * M_PI / 180.0, 16.0 / 9.0, 0.1, 500.0);
    Mat4 turned = proj * Mat4::lookAt(in.cameraEye, in.cameraEye + Vec3(-1, 0, -1), Vec3(0, 1, 0));
    in.camViewProj = turned;
    CHECK(computeCascadeFits(in, b) == n);
    for (int c = 0; c < n; ++c) {
        CHECK_APPROX(a[c].radius, b[c].radius, 1e-9);
        Real texel = a[c].radius * 2.0 / 2048.0;
        CHECK((a[c].center - b[c].center).length() <= texel * 1.5);
    }
}

TEST_CASE(cascade_reach_takes_what_can_shadow_the_box) {
    // sphereInCascade (ADR-0580, ADR-0581), the test each cascade's casters pass: within the box's sides as the sun
    // sees them, at any height toward the sun, not wholly past the box's far end (the box alone: no receivers' slab)
    CascadeFit fits[4];
    CascadeFitInput in = makeInput();
    in.receiverSlabs = false;
    const int n = computeCascadeFits(in, fits);
    const CascadeFit& near = fits[0];
    const CascadeFit& far = fits[n - 1];
    CHECK(sphereInCascade(near, near.center, 0.5));                              // at the box's middle
    CHECK(sphereInCascade(near, near.center + in.sunDir * 2000.0, 0.5));        // far up toward the sun
    // the far end is `radius` down-sun of the centre (the light's eye stands farDepth - radius up-sun of it)
    CHECK(!sphereInCascade(near, near.center - in.sunDir * (near.radius + 1.0), 0.5));
    CHECK(sphereInCascade(near, near.center - in.sunDir * (near.radius - 1.0), 0.5));
    CHECK(sphereInAnyCascade(fits, n, near.center + in.sunDir * 2000.0, 0.5));
    // across the light: a side's direction in world space (lightView's x axis), just past the edge and just touching
    const Mat4 inv = near.lightView.inverse();
    const Vec3 side = inv.transformPoint(Vec3(1, 0, 0)) - inv.transformPoint(Vec3(0, 0, 0));
    CHECK(!sphereInCascade(near, near.center + side * (near.radius + 2.0), 1.0));
    CHECK(sphereInCascade(near, near.center + side * (near.radius + 0.5), 1.0));
    // the near box's out-of-reach point is inside the far one's (they share the camera's centre)
    CHECK(sphereInCascade(far, near.center + side * (near.radius + 2.0), 1.0));
    CHECK(!sphereInCascade(far, far.center + side * (far.radius * 3.0), 1.0));
}

namespace {
// a camera at head height looking down -z, three cascades to 150 m, the sun toward `sun`
int slabFits(const Vec3& sun, CascadeFit fits[4]) {
    CascadeFitInput in;
    const Vec3 eye(0, 2, 0);
    in.camViewProj = Mat4::perspective(60.0 * M_PI / 180.0, 16.0 / 9.0, 0.1, 2000.0) * Mat4::lookAt(eye, Vec3(0, 2, -10), Vec3(0, 1, 0));
    in.cameraEye = eye;
    in.sunDir = normalize(sun);
    in.camFar = 2000.0;
    in.shadowDistance = 150.0;
    in.splitLambda = 0.6;
    in.cascadeCount = 3;
    in.normalBias = 0.05;
    in.pcfRadius = 1.0;
    return computeCascadeFits(in, fits);
}
}  // namespace

TEST_CASE(cascade_slab_keeps_only_what_shadows_its_receivers) {
    // ADR-0582: a caster goes into a cascade only when its shadow can land where something reads that cascade --
    // the view depths from where the cascade before begins to blend into it to its own split; the first has no near
    // end (a probe texel behind the camera reads it)
    CascadeFit fits[4];
    const int n = slabFits(Vec3(0.05, 1.0, 0.05), fits);   // the sun nearly overhead
    CHECK(n == 3);
    CHECK(fits[0].receiverNear < -1e30);
    CHECK(fits[1].receiverNear > 0.0 && fits[1].receiverNear < fits[0].splitFar);
    CHECK(fits[2].receiverNear > fits[0].splitFar && fits[2].receiverNear < fits[1].splitFar);
    // just behind the camera: the first cascade keeps it (the probes behind the camera read the first)
    CHECK(sphereInCascade(fits[0], Vec3(0, 2, 6), 2.0));
    CHECK(!sphereInCascade(fits[1], Vec3(0, 2, 6), 2.0));
    // a 4 m box 40 m behind the camera, inside both far boxes: its shadow falls behind the camera, so they drop it
    const Vec3 behind(0, 4, 40);
    CHECK(!sphereInCascade(fits[1], behind, 4.0));
    CHECK(!sphereInCascade(fits[2], behind, 4.0));
    // a box ahead, inside the far cascade's slab: kept there
    const Vec3 ahead(0, 4, -(fits[1].splitFar + fits[2].splitFar) * 0.5);
    CHECK(sphereInCascade(fits[2], ahead, 4.0));
    // with the slabs off it is the box alone: the box behind is back in the far cascade
    CascadeFit open = fits[2];
    open.slab = false;
    CHECK(sphereInCascade(open, behind, 4.0));

    // a low sun BEHIND the camera, shining the way it looks: a tall caster behind the camera throws a long shadow
    // forward, into the far cascade's slab -- kept
    const int m = slabFits(Vec3(0.0, 0.25, 1.0), fits);   // toward the sun: +z, behind the camera; about 14 degrees up
    CHECK(m == 3);
    const Vec3 tower(0, 20, 30);
    CHECK(sphereInCascade(fits[2], tower, 20.0));
    // ...while with that sun ahead (shining back at the camera) the same caster's shadow runs away behind it: dropped
    slabFits(Vec3(0.0, 0.25, -1.0), fits);
    CHECK(!sphereInCascade(fits[2], tower, 20.0));
}

TEST_CASE(the_widest_cascade_box_holds_the_others) {
    // ADR-0583: a sphere outside the last cascade's box is outside every cascade (sphereOutsideAllCascades, the shadow
    // lists' one test for the many far members). Over many cameras, suns and spheres: none that some cascade takes is
    // called outside them all, and the far ones are.
    uint32_t seed = 777;
    auto rnd = [&]() { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 16777216.0; };
    int taken = 0, outside = 0;
    for (int t = 0; t < 200; ++t) {
        const Vec3 eye((rnd() - 0.5) * 4000, 2 + rnd() * 80, (rnd() - 0.5) * 4000);
        const Vec3 look = eye + Vec3(rnd() - 0.5, (rnd() - 0.5) * 0.6, rnd() - 0.5);
        Vec3 sun(rnd() - 0.5, 0.05 + rnd(), rnd() - 0.5);
        if (t % 20 == 0) sun = Vec3(0.001, 1, 0);   // (straight up: the fit's other up vector)
        CascadeFitInput in;
        in.camViewProj = Mat4::perspective(0.6 + rnd(), 16.0 / 9.0, 0.1, 3000.0) * Mat4::lookAt(eye, look, Vec3(0, 1, 0));
        in.cameraEye = eye;
        in.sunDir = normalize(sun);
        in.camFar = 3000.0;
        in.shadowDistance = 60.0 + rnd() * 200.0;
        in.cascadeCount = 1 + t % 4;
        in.normalBias = 0.05;
        CascadeFit fits[4];
        const int n = computeCascadeFits(in, fits);
        for (int k = 0; k < 200; ++k) {
            const Real spread = (k % 4 == 0) ? 3000.0 : 400.0;
            const Vec3 c = eye + Vec3((rnd() - 0.5) * spread, (rnd() - 0.5) * 200.0, (rnd() - 0.5) * spread);
            const Real r = rnd() * 20.0;
            bool any = false;
            for (int i = 0; i < n; ++i) any = any || sphereInCascade(fits[i], c, r);
            const bool out = sphereOutsideAllCascades(fits, n, c, r);
            if (any) { ++taken; CHECK(!out); }
            if (out) ++outside;
            CHECK(sphereInAnyCascade(fits, n, c, r) == any);
        }
    }
    CHECK(taken > 1000);
    CHECK(outside > 1000);
}

// THE RAIN MAP'S BOX (ADR-0612): straight down round the camera, its centre on a 16 m grid -- the same box for every
// camera within a step (drawn again only when it moves one), the camera's ground in the middle of the map, a roof above
// it nearer the eye than the ground, and the map's +y north (-z)
TEST_CASE(rain_fit_looks_straight_down_round_the_camera_on_a_grid) {
    Vec3 a, b, c;
    const CascadeFit f1 = computeRainFit(Vec3(103.0, 20.0, -55.0), 160.0, 16.0, 600.0, 600.0, &a);
    computeRainFit(Vec3(100.0, 25.0, -50.0), 160.0, 16.0, 600.0, 600.0, &b);
    computeRainFit(Vec3(121.0, 20.0, -55.0), 160.0, 16.0, 600.0, 600.0, &c);
    CHECK(std::fabs(a.x - 96.0) < 1e-9 && std::fabs(a.z + 48.0) < 1e-9);
    CHECK(std::fabs(b.x - a.x) < 1e-9 && std::fabs(b.z - a.z) < 1e-9);   // (within a step: the same square)
    CHECK(std::fabs(c.x - 128.0) < 1e-9);                                 // (a step on: the next)
    auto ndc = [&](const Vec3& p) { return f1.viewProj.transformPoint(p); };   // (orthographic: w is 1)
    const Vec3 ground = ndc(Vec3(96.0, 0.0, -48.0)), roof = ndc(Vec3(96.0, 30.0, -48.0)), north = ndc(Vec3(96.0, 0.0, -100.0));
    CHECK(std::fabs(ground.x) < 1e-6 && std::fabs(ground.y) < 1e-6);
    CHECK(roof.z < ground.z);   // (the roof nearer the eye above: the first thing the rain meets)
    CHECK(ground.z > 0.0 && ground.z < 1.0);
    CHECK(north.y > 0.0);
    Vec3 p;
    CHECK(sphereInCascadeBox(f1, Vec3(96.0 + 150.0, 0.0, -48.0), 5.0, p));
    CHECK(!sphereInCascadeBox(f1, Vec3(96.0 + 200.0, 0.0, -48.0), 5.0, p));
}

// ...(#377 review 2, 3) the camera's height alone never moves the box (it is on the grid too: the map was redrawn nearly
// every frame), and on a map of whole texels the step is a whole number of them, so the cover's edges never slide
TEST_CASE(rain_fit_steps_by_whole_texels_and_holds_through_the_cameras_height) {
    Vec3 a, b, c;
    computeRainFit(Vec3(103.0, 20.0, -55.0), 160.0, 16.0, 600.0, 600.0, &a, 2048);
    computeRainFit(Vec3(103.0, 21.7, -55.0), 160.0, 16.0, 600.0, 600.0, &b, 2048);   // (a jump, a stair: the same box)
    CHECK((a - b).length() < 1e-9);
    const double texel = 320.0 / 2048.0;
    for (double x = -400.0; x < 400.0; x += 7.3) {
        computeRainFit(Vec3(x, 20.0, x * 0.7), 160.0, 16.0, 600.0, 600.0, &c, 2048);
        const double ix = c.x / texel, iz = c.z / texel;
        CHECK(std::fabs(ix - std::round(ix)) < 1e-6 && std::fabs(iz - std::round(iz)) < 1e-6);
    }
    // (the step: 102 texels, 15.94 m -- the nearest whole number to the asked 16 m)
    computeRainFit(Vec3(0.0, 0.0, 0.0), 160.0, 16.0, 600.0, 600.0, &a, 2048);
    computeRainFit(Vec3(15.0, 0.0, 0.0), 160.0, 16.0, 600.0, 600.0, &b, 2048);
    CHECK(std::fabs(b.x - 102.0 * texel) < 1e-9);
}
