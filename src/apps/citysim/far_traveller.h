#ifndef RAYTRACER_CITYSIM_FAR_TRAVELLER_H
#define RAYTRACER_CITYSIM_FAR_TRAVELLER_H

// WHERE A FAR TRAVELLER IS, on the CPU: the rule shaders/vulkan/crowd.comp (`placeAt`, `main`) and
// shaders/metal/crowd.metal place the far crowd by, for a renderer with no GPU crowd (Renderer::supportsGpuCrowd) --
// change one, change them all. The records, links and
// routes are the ones the GPU crowd is fed (Renderer::CrowdAgent, setCrowdLinks, setCrowdRoutes).

#include "../../renderer/renderer.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace citysim {

// The traveller's model matrix at sim second `now`, its middle `yOffset` above the walk; false if it is not drawn (not
// live, no route, or arrived). `links`: 6 floats a link (from xyz, to xyz). `routes`: 2 uints an entry (the link, the
// running distance at its start as float bits).
inline bool farTravellerModel(const engine::Renderer::CrowdAgent& a, const std::vector<float>& links,
                              const std::vector<uint32_t>& routes, float now, float yOffset, engine::Mat4& out) {
    if (!(a.live & 1u) || a.routeLen == 0) return false;
    const auto runAt = [&](uint32_t e) {
        float f;
        std::memcpy(&f, &routes[static_cast<std::size_t>(e) * 2 + 1], sizeof f);
        return f;
    };
    const auto linkAt = [&](uint32_t e) { return &links[static_cast<std::size_t>(routes[static_cast<std::size_t>(e) * 2]) * 6]; };
    const float d = a.dist0 + a.speed * std::max(now - a.t0, 0.0f);
    const uint32_t last = a.routeOff + a.routeLen - 1;
    const float* end = linkAt(last);
    if (d >= runAt(last) + std::hypot(end[3] - end[0], end[5] - end[2])) return false;   // arrived
    uint32_t lo = a.routeOff, hi = last;   // the last entry whose running distance is <= d
    while (lo < hi) {
        const uint32_t mid = (lo + hi + 1) / 2;
        if (runAt(mid) <= d) lo = mid; else hi = mid - 1;
    }
    const float* l = linkAt(lo);
    const float dx = l[3] - l[0], dz = l[5] - l[2];
    const float len = std::max(std::hypot(dx, dz), 1e-4f);
    const float ux = dx / len, uz = dz / len;
    const float t = std::clamp((d - runAt(lo)) / len, 0.0f, 1.0f);
    // +Z along the way, +X to its right, +Y up; set off sideways to its side of the walk
    out = engine::Mat4();
    out.m[0][0] = uz;  out.m[0][2] = ux;
    out.m[2][0] = -ux; out.m[2][2] = uz;
    out.m[0][3] = l[0] + dx * t + uz * a.side;
    out.m[1][3] = l[1] + (l[4] - l[1]) * t + yOffset;
    out.m[2][3] = l[2] + dz * t - ux * a.side;
    return true;
}

}  // namespace citysim

#endif
