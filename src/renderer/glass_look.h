#ifndef RAYTRACER_RENDERER_GLASS_LOOK_H
#define RAYTRACER_RENDERER_GLASS_LOOK_H

// What a frame's glass needs beyond its material, worked out once for every render backend: how panes are drawn, how
// strongly a facade's glass reflects, and the box round the viewer whose windows mirror the room instead of the sky.
// Header-only, so Objective-C++ (metal_renderer.mm) can include it as it is.

#include "renderer.h"

#include <cmath>
#include <cstdlib>
#include <string>

namespace engine {

struct GlassLook {
    // 1: glass is a filter -- it lets the view through and adds its reflection. RT_GLASS=old: the older tinted pane (0);
    // RT_GLASS=none: no panes at all (2), the picture a pane is measured against.
    float mode = 1.0f;
    // Facade glass (metallic 0.9, roughness 0.08) reflects this many times its tint. RT_GLASS_REFLECT=1 for the old
    // glass. (3 was chosen when the reflections were the sky's alone; with the probes' and the rays' sharp street in it,
    // Glenn, 2026-11-08: "a bit overpowering on the buildings that reflect/raytrace them")
    float facadeReflect = 2.0f;
    // The viewer's enclosure (SceneLighting::viewerBox*): A xyz the centre, w half along its axis u (0: out in the
    // open); B xy the axis u (x, z), z half across it, w half up. And the ceiling over them (0: none).
    float boxA[4] = {0, 0, 0, 0};
    float boxB[4] = {1, 0, 0, 0};
    float ceilingY = 0.0f;
};

inline GlassLook glassLook(const SceneLighting& lighting) {
    static const float mode = [] {
        const char* e = std::getenv("RT_GLASS");
        return !e ? 1.0f : std::string(e) == "old" ? 0.0f : std::string(e) == "none" ? 2.0f : 1.0f;
    }();
    static const float reflect = [] {
        const char* e = std::getenv("RT_GLASS_REFLECT");
        const float v = e ? static_cast<float>(std::atof(e)) : 0.0f;
        return v > 0.0f ? v : GlassLook{}.facadeReflect;
    }();
    GlassLook g;
    g.mode = mode;
    g.facadeReflect = reflect;
    const Vec3 u = lighting.viewerBoxAxisU;
    const Real length = std::sqrt(u.x * u.x + u.z * u.z);
    const bool box = lighting.viewerBoxValid && length > 1e-6;
    g.boxA[0] = static_cast<float>(lighting.viewerBoxCentre.x);
    g.boxA[1] = static_cast<float>(lighting.viewerBoxCentre.y);
    g.boxA[2] = static_cast<float>(lighting.viewerBoxCentre.z);
    if (box) {
        g.boxA[3] = static_cast<float>(lighting.viewerBoxHalf.x);
        g.boxB[0] = static_cast<float>(u.x / length);
        g.boxB[1] = static_cast<float>(u.z / length);
    }
    g.boxB[2] = static_cast<float>(lighting.viewerBoxHalf.z);
    g.boxB[3] = static_cast<float>(lighting.viewerBoxHalf.y);
    g.ceilingY = lighting.viewerCeilingY;
    return g;
}

}  // namespace engine

#endif
