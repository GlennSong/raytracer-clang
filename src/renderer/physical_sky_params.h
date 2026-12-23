#ifndef RAYTRACER_RENDERER_PHYSICAL_SKY_PARAMS_H
#define RAYTRACER_RENDERER_PHYSICAL_SKY_PARAMS_H

// WHAT THE PHYSICAL SKY'S PASSES ARE GIVEN (ADR-0367, 0370, 0371): the sizes of the pictures they draw, and the numbers
// each pass reads, filled in from the frame's PhysicalSkyFrame. One copy for every backend; Vulkan hands these structs
// over as push constants, Metal as small buffers, and both shaders read them in this order.
// Header-only, so Objective-C++ (metal_renderer.mm) can include it as it is.

#include "renderer.h"

#include <cstdlib>

namespace engine {

struct PhysicalSkySizes {
    static constexpr uint32_t VIEW_W = 192, VIEW_H = 108;      // the sky view: the whole dome from the camera's height
    static constexpr uint32_t CUBE = 128;                      // the sky as a cubemap, one face's side
    static constexpr uint32_t CUBE_SOURCE_MIPS = 8;            // ...its plain halvings, which the blurring reads
    static constexpr uint32_t CUBE_ROUGH_MIPS = 6;             // ...and the blurred ones, roughness 0 .. 1
    static constexpr uint32_t AERIAL = 32;                     // the air in front of things: 32 x 32 tiles, 32 distances
    static constexpr float AERIAL_FAR = 120000.0f;             // the last of those distances (m)
};

// sky_view.comp
struct SkyViewParams {
    float planet[4];     // x ground radius, y top radius, z camera height (m), w Mie g
    float rayleigh[4];   // rgb scattering /m, w scale height
    float mie[4];        // x scattering, y extinction /m, z scale height
    float sun[4];        // xyz toward the active light, w its illuminance above the air (units)
    float moon[4];       // the other light, likewise
    float ground[4];     // rgb albedo
    float ozone[4];      // rgb absorption /m at its peak
};
static_assert(sizeof(SkyViewParams) == 112, "the sky view's push constants");

// aerial_volume.comp
struct AerialVolumeParams {
    float planet[4];     // as above
    float rayleigh[4];
    float mie[4];        // w the volume's far distance (m)
    float sun[4];
    float ozone[4];      // w the air's density scale (RT_AERIAL)
    float camRight[4];   // the view's right, scaled by the half-width of the picture one metre ahead
    float camUp[4];      // the view's up, by its half-height
    float camForward[4];
};
static_assert(sizeof(AerialVolumeParams) == 128, "the aerial volume's push constants");

namespace sky_params_detail {
inline void set(float (&d)[4], const Vec3& v, float w) {
    d[0] = static_cast<float>(v.x); d[1] = static_cast<float>(v.y); d[2] = static_cast<float>(v.z); d[3] = w;
}
}  // namespace sky_params_detail

inline SkyViewParams skyViewParams(const PhysicalSkyFrame& f) {
    using sky_params_detail::set;
    SkyViewParams p{};
    p.planet[0] = f.groundRadius; p.planet[1] = f.topRadius; p.planet[2] = f.cameraHeight; p.planet[3] = f.mieG;
    set(p.rayleigh, f.rayleigh, f.rayleighHeight);
    p.mie[0] = f.mieScatter; p.mie[1] = f.mieExtinction; p.mie[2] = f.mieHeight;
    set(p.sun, f.lightDir, f.lightTop);
    set(p.moon, f.otherDir, f.otherTop);
    set(p.ground, f.groundAlbedo, 0.0f);
    set(p.ozone, f.ozone, 0.0f);
    return p;
}

// RT_AERIAL=<x> scales the air's density between the camera and what it sees (1 the real air; an A/B)
inline float aerialDensityScale() {
    static const float scale = [] { const char* e = std::getenv("RT_AERIAL"); return e ? static_cast<float>(std::atof(e)) : 1.0f; }();
    return scale;
}

// `right` and `up` already scaled to the picture's edge (AerialVolumeParams::camRight, camUp)
inline AerialVolumeParams aerialVolumeParams(const PhysicalSkyFrame& f, const Vec3& right, const Vec3& up, const Vec3& forward) {
    using sky_params_detail::set;
    AerialVolumeParams p{};
    p.planet[0] = f.groundRadius; p.planet[1] = f.topRadius; p.planet[2] = f.cameraHeight; p.planet[3] = f.mieG;
    set(p.rayleigh, f.rayleigh, f.rayleighHeight);
    p.mie[0] = f.mieScatter; p.mie[1] = f.mieExtinction; p.mie[2] = f.mieHeight; p.mie[3] = PhysicalSkySizes::AERIAL_FAR;
    set(p.sun, f.lightDir, f.lightTop);
    set(p.ozone, f.ozone, aerialDensityScale());
    set(p.camRight, right, 0.0f);
    set(p.camUp, up, 0.0f);
    set(p.camForward, forward, 0.0f);
    return p;
}

// PRE-EXPOSURE (ADR-0366): the scene passes draw with the frame's exposure already in, so a night street's tiny units and
// a noon sky's large ones both sit where a half float is fine. RT_PREEXPOSE=0: the composite applies it instead (the A/B).
inline bool preExposureOn() {
    static const bool on = [] { const char* e = std::getenv("RT_PREEXPOSE"); return !(e && e[0] == '0' && e[1] == '\0'); }();
    return on;
}

}  // namespace engine

#endif
