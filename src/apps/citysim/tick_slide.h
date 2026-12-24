#ifndef RAYTRACER_CITYSIM_TICK_SLIDE_H
#define RAYTRACER_CITYSIM_TICK_SLIDE_H

// THE SLIDE ALONG THE SIM'S TICK: the one rule for drawing a person between two of the city sim's ticks (it moves them
// only when it ticks, 30 Hz on the island). Drawn at a fraction `t` (0..1) of the tick, from where they were as it began
// to where they are; a placement of kTickSlideSnap or more snaps there instead of sliding. CityRenderSystem::
// drawnAgentPos uses it for the walker entities; shaders/vulkan/crowd.comp (`posed`) and
// shaders/metal/crowd.metal are copies of tickSlidePos and tickSlideYaw for the posed walkers (ADR-0528) -- change one,
// change them all.

#include "../../rt_math.h"   // Vec2, Real, PI

#include <algorithm>
#include <cmath>

namespace citysim {

constexpr engine::Real kTickSlideSnap = 8.0;   // m: a placement this far snaps, never slides

// how far through the tick: the seconds since it began over its period, held to 0..1
inline engine::Real tickSlideFraction(engine::Real sinceTick, engine::Real period) {
    return period > 0.0 ? std::clamp(sinceTick / period, engine::Real(0), engine::Real(1)) : engine::Real(1);
}
inline bool tickSlideSnaps(engine::Vec2 from, engine::Vec2 to) {
    const engine::Vec2 d = to - from;
    return d.x * d.x + d.y * d.y >= kTickSlideSnap * kTickSlideSnap;
}
inline engine::Vec2 tickSlidePos(engine::Vec2 from, engine::Vec2 to, engine::Real t) { return from + (to - from) * t; }
// the heading's yaw (atan2(x, y), as the walkers are posed), turned the short way round
inline engine::Real tickSlideYaw(engine::Real yawFrom, engine::Real yawTo, engine::Real t) {
    engine::Real dy = yawTo - yawFrom;
    while (dy > engine::PI) dy -= 2 * engine::PI;
    while (dy < -engine::PI) dy += 2 * engine::PI;
    return yawFrom + dy * t;
}

}  // namespace citysim

#endif
