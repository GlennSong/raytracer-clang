#ifndef RAYTRACER_RENDERER_CASCADE_FIT_H
#define RAYTRACER_RENDERER_CASCADE_FIT_H

// Cascaded-shadow-map fit: slice the camera frustum into depth bands and fit a
// texel-snapped, camera-centered orthographic light box to each. Pure math —
// no graphics-API types — shared by the render backends so the (previously
// triplicated) logic lives, and is unit-tested, exactly once. Header-only so
// Objective-C++ (metal_renderer.mm) can include it as-is.
//
// Conventions (ADR-0017 shadows; see also each backend's AGENTS.md):
// - CAMERA-CENTERED fit, not slice-centroid: the covered region depends only on
//   the camera position — never the look direction — so shadows don't pop or
//   shimmer as you turn. The cost is ~2x the minimal box extent; deliberate.
// - Radius is quantized and the light-space center is snapped to shadow-map
//   texels, so a moving camera slides the box in whole-texel steps.
// - The NDC depth range is a parameter: WebGPU/Metal use standard-Z (near 0,
//   far 1); the Vulkan backend uses reverse-Z (near 1, far 0).

#include "../rt_math.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace engine {

// One fitted cascade — everything a backend needs to render and cull it.
struct CascadeFit {
    Mat4 viewProj;     // lightProj * lightView: upload for the shadow pass
    Mat4 lightView;    // light view alone: in its space the box XY is ±radius
    Vec3 center;       // snapped world-space box center (probe/cull anchor)
    Real radius = 0;   // orthographic half-extent
    Real splitFar = 0; // view-space far depth of the slice (cascade selection)
    Real farDepth = 0; // the box's far end: metres from the light's eye along the light (lightView's -z)
    // THE RECEIVERS' SLAB (ADR-0582): the view depths whose points read this cascade -- the scene's pixels and the
    // probes' texels alike pick their cascade by view depth from the frame's camera (lighting_common.glsl
    // computeShadow), so cascade 0 has no near end (a probe texel behind the camera reads it) and each later one starts
    // where the one before begins to blend into it. Widened by the receivers' own reach (the normal bias, the filter's
    // texels). `slab` false: every depth (RT_NO_SHADOW_SLAB=1, the A/B).
    bool slab = false;
    Vec3 eye, forward, toSun;   // the camera's eye and the way it looks (view depth = dot(p - eye, forward)); the sun
    Real receiverNear = 0, receiverFar = 0;
    // A BOX OF ITS OWN (#377 review 1): the rain map's, carried after the cascades in a reach list -- not one of their
    // nested boxes, asked on its own (sphereInAnyCascade)
    bool own = false;
};

// The share of a cascade's depth range, at its far end, over which it blends into the next (computeShadow): the
// one value, handed to the shaders in the globals (ADR-0582) and used by the receivers' slabs above.
constexpr Real kCascadeBlendBand = 0.15;

struct CascadeFitInput {
    Mat4 camViewProj;          // camera view-projection to slice
    Vec3 cameraEye;            // fit anchor (see camera-centered note above)
    Vec3 sunDir;               // normalized direction from the scene TOWARD the sun
    Real camNear = 0.1;
    Real camFar = 1000.0;
    Real shadowDistance = 150; // furthest shadowed view depth
    Real splitLambda = 0.5;    // 0 = uniform splits, 1 = logarithmic
    int cascadeCount = 4;      // clamped to [1, 4]
    int shadowMapSize = 2048;  // texel-snap granularity
    Real ndcNearZ = 0.0;       // NDC depth of the near plane (Vulkan reverse-Z: 1)
    Real ndcFarZ = 1.0;        // NDC depth of the far plane  (Vulkan reverse-Z: 0)
    // the receivers' slabs (ADR-0582): on, and how far a receiver reads past its own point -- the normal bias (m) and
    // the filter's radius (texels; one more is added)
    bool receiverSlabs = true;
    Real normalBias = 0;
    Real pcfRadius = 1;
};

// Fills out[0..count) and returns count (the clamped cascade total).
inline int computeCascadeFits(const CascadeFitInput& in, CascadeFit out[4]) {
    const int cc = std::max(1, std::min(in.cascadeCount, 4));
    const Real shadowDist =
        std::max(std::min(in.shadowDistance, in.camFar), in.camNear * 2.0);

    const Vec3 up = std::abs(in.sunDir.y) > 0.99 ? Vec3(0, 0, 1) : Vec3(0, 1, 0);
    const Mat4 invVP = in.camViewProj.inverse();
    auto corner = [&](Real x, Real y, Real z) { return invVP.transformPoint(Vec3(x, y, z)); };
    const Vec3 nearC[4] = {corner(-1, -1, in.ndcNearZ), corner(1, -1, in.ndcNearZ),
                           corner(1, 1, in.ndcNearZ), corner(-1, 1, in.ndcNearZ)};
    const Vec3 farC[4] = {corner(-1, -1, in.ndcFarZ), corner(1, -1, in.ndcFarZ),
                          corner(1, 1, in.ndcFarZ), corner(-1, 1, in.ndcFarZ)};

    // the way the camera looks: from the near plane's middle to the far plane's
    Vec3 nearMid(0, 0, 0), farMid(0, 0, 0);
    for (int k = 0; k < 4; ++k) { nearMid = nearMid + nearC[k] * 0.25; farMid = farMid + farC[k] * 0.25; }
    const Vec3 forward = normalize(farMid - nearMid);

    Real prevFar = in.camNear;
    Real splitBefore = 0, splitBeforeThat = 0;   // (the shader's: the first cascade's range starts at depth 0)
    for (int c = 0; c < cc; ++c) {
        // Practical split scheme: blend uniform and logarithmic by splitLambda.
        Real f = Real(c + 1) / Real(cc);
        Real uni = in.camNear + (shadowDist - in.camNear) * f;
        Real lg = in.camNear * std::pow(shadowDist / in.camNear, f);
        Real zFar = in.splitLambda * lg + (1.0 - in.splitLambda) * uni;
        Real zNear = prevFar;
        prevFar = zFar;

        // Slice corners by lerping the near->far frustum edges.
        Real fN = (zNear - in.camNear) / (in.camFar - in.camNear);
        Real fF = (zFar - in.camNear) / (in.camFar - in.camNear);
        Vec3 corners[8];
        for (int k = 0; k < 4; ++k) {
            corners[k] = nearC[k] + (farC[k] - nearC[k]) * fN;
            corners[k + 4] = nearC[k] + (farC[k] - nearC[k]) * fF;
        }

        // Camera-centered sphere over the slice; quantized so the radius (and
        // with it texelWorld) doesn't jitter frame to frame.
        Vec3 center = in.cameraEye;
        Real radius = 0.01;
        for (const Vec3& p : corners) radius = std::max(radius, (p - center).length());
        radius = std::ceil(radius * 16.0) / 16.0;

        // Pull the light back past the sphere so tall casters above the box
        // still register; snap the center to whole shadow-map texels.
        Real pullback = radius + 50.0;
        Real texelWorld = (radius * 2.0) / static_cast<Real>(in.shadowMapSize);
        Mat4 lightView = Mat4::lookAt(center + in.sunDir * pullback, center, up);
        Vec3 centerLS = lightView.transformPoint(center);
        centerLS.x = std::round(centerLS.x / texelWorld) * texelWorld;
        centerLS.y = std::round(centerLS.y / texelWorld) * texelWorld;
        Vec3 snapped = lightView.inverse().transformPoint(centerLS);

        lightView = Mat4::lookAt(snapped + in.sunDir * pullback, snapped, up);
        Mat4 lightProj = Mat4::orthographic(radius * 2.0, 1.0, 0.1, pullback + radius);

        out[c].viewProj = lightProj * lightView;
        out[c].lightView = lightView;
        out[c].center = snapped;
        out[c].radius = radius;
        out[c].splitFar = zFar;
        out[c].farDepth = pullback + radius;
        out[c].slab = in.receiverSlabs;
        out[c].eye = in.cameraEye;
        out[c].forward = forward;
        out[c].toSun = in.sunDir;
        const Real reach = in.normalBias + (in.pcfRadius + 1.0) * texelWorld;
        out[c].receiverNear = c == 0 ? -std::numeric_limits<Real>::infinity()
                                     : splitBefore - kCascadeBlendBand * (splitBefore - splitBeforeThat) - reach;
        out[c].receiverFar = zFar + reach;
        splitBeforeThat = splitBefore;
        splitBefore = zFar;
    }
    return cc;
}

// THE RAIN MAP'S BOX's size (ADR-0612): a square this far each way round the camera, its grid step, and how far its eye
// stands over the camera and its reach below -- `above` is "the sky over here": what the rain map sees first from it is
// what the rain reaches, and the splashes' rays start there too (RainSystem, #377)
constexpr Real kRainMapRadius = 160.0, kRainMapStep = 16.0, kRainMapAbove = 600.0, kRainMapBelow = 600.0;
// where a ray down from the sky over (x, z) starts and how far it reaches: from the rain map's top over the camera's eye
// to `below` under it (a splash's: the first thing it meets is what the rain strikes -- a tower's roof, not the floor
// of the office the camera stands in)
inline void rainSkyRay(const Vec3& eye, Real x, Real z, Real below, Vec3& from, Vec3& dirAndLength) {
    from = Vec3(x, eye.y + kRainMapAbove, z);
    dirAndLength = Vec3(0.0, -(kRainMapAbove + below), 0.0);
}

// THE RAIN MAP'S BOX (ADR-0612, #377 step 2): the shadow-map machinery pointed straight down -- a square `radius` each
// way round the camera, its centre snapped to a `step` grid (so the map is drawn again only when the camera has moved
// a step, and nothing in it shimmers between), its eye `above` metres over the camera looking down, reaching `below`
// metres under it. What it sees first from the sky is what the rain reaches; under a roof, an awning or a canopy a point
// is covered. No receivers' slab: every depth reads it. `snapped` (out) is the grid point, to know when it moved.
// ...(#377 review 2, 3) the height on the same grid as the ground (the camera's own height moved the box -- and redrew the
// map -- nearly every frame), and with `mapTexels` the map's texels across, the step a whole number of them (16 m was
// 102.4 texels: every step slid the cover's edges by part of a texel, and they shimmered)
inline CascadeFit computeRainFit(const Vec3& cameraEye, Real radius, Real step, Real above, Real below, Vec3* snapped = nullptr,
                                 int mapTexels = 0) {
    Real s = std::max<Real>(step, 1e-3);
    if (mapTexels > 0) {
        const Real texel = 2.0 * radius / mapTexels;
        s = std::max<Real>(1.0, std::round(s / texel)) * texel;
    }
    const Vec3 centre(std::round(cameraEye.x / s) * s, std::round(cameraEye.y / s) * s, std::round(cameraEye.z / s) * s);
    const Vec3 eye = centre + Vec3(0, above, 0);
    // (looking down -y, its up the world's -z: the map's +y is north, as a top-down map reads)
    const Mat4 lightView = Mat4::lookAt(eye, centre, Vec3(0, 0, -1));
    const Mat4 lightProj = Mat4::orthographic(radius * 2.0, 1.0, 0.1, above + below);
    CascadeFit f;
    f.viewProj = lightProj * lightView;
    f.lightView = lightView;
    f.center = centre;
    f.radius = radius;
    f.splitFar = 0;
    f.farDepth = above + below;
    f.slab = false;
    f.eye = cameraEye;
    f.forward = Vec3(0, -1, 0);
    f.toSun = Vec3(0, 1, 0);
    if (snapped) *snapped = centre;
    return f;
}

// THE CASCADE'S REACH (ADR-0580, ADR-0581): a sphere can throw a shadow into the cascade when it lies within the box's
// sides as the sun sees them, at any height toward the sun (the shadow pass clamps a caster past the light's near end
// onto it), and not wholly past the box's far end (there it could only write the empty depth). The box's x and y run
// +-radius in lightView's space, its depth along -z.
// ...and (ADR-0582) when its shadow can land on a point that reads this cascade: the line down-sun from the sphere, to
// the box's far end, crosses view depths dot(c - eye, forward) - t dot(toSun, forward), a straight run; it must meet the
// receivers' slab.
// ...the box part alone, and the point in lightView's space (`p`) for the rest.
inline bool sphereInCascadeBox(const CascadeFit& fit, const Vec3& centre, Real sphereRadius, Vec3& p) {
    p = fit.lightView.transformPoint(centre);
    return std::abs(p.x) <= fit.radius + sphereRadius && std::abs(p.y) <= fit.radius + sphereRadius &&
           -p.z - sphereRadius <= fit.farDepth;
}
inline bool sphereInCascade(const CascadeFit& fit, const Vec3& centre, Real sphereRadius) {
    Vec3 p;
    if (!sphereInCascadeBox(fit, centre, sphereRadius, p)) return false;
    if (!fit.slab) return true;
    const Real depth = dot(centre - fit.eye, fit.forward);
    const Real along = dot(fit.toSun, fit.forward);
    const Real run = std::max<Real>(0.0, fit.farDepth + p.z + sphereRadius);   // down-sun from its nearest point
    const Real lo = std::min(depth, depth - along * run) - sphereRadius;
    const Real hi = std::max(depth, depth - along * run) + sphereRadius;
    return hi >= fit.receiverNear && lo <= fit.receiverFar;
}

// THE WIDEST BOX HOLDS THE OTHERS (ADR-0583): the boxes share the camera's centre (each snapped to its own texels,
// under one of the widest's), grow outward and run deeper down-sun, so a sphere outside the last cascade's box is outside
// every cascade's -- one test for the many far ones instead of one per cascade. (The receivers' slabs do not nest --
// the first cascade's has no near end -- so it is the box that is asked, never the whole reach.)
inline bool sphereOutsideAllCascades(const CascadeFit* fits, int count, const Vec3& centre, Real sphereRadius) {
    Vec3 p;
    return count <= 0 || !sphereInCascadeBox(fits[count - 1], centre, sphereRadius, p);
}

// ...and in any of `count` cascades: everything this frame's sun shadows can take from -- the casters' volume, the union
// of the cascades' boxes run out toward the sun (ADR-0581)
// ...and (#377 review 1) any boxes of their own after them (`own`: the rain map's), each asked alone -- so what the rain
// map must see behind or beside the camera, or at night with no sun, is drawn for it
inline bool sphereInAnyCascade(const CascadeFit* fits, int count, const Vec3& centre, Real sphereRadius) {
    Vec3 p;
    while (count > 0 && fits[count - 1].own) {
        if (sphereInCascadeBox(fits[count - 1], centre, sphereRadius, p)) return true;
        --count;
    }
    if (sphereOutsideAllCascades(fits, count, centre, sphereRadius)) return false;
    for (int c = count - 1; c >= 0; --c)   // (the widest first: it takes nearly everything)
        if (sphereInCascade(fits[c], centre, sphereRadius)) return true;
    return false;
}

}  // namespace engine

#endif
