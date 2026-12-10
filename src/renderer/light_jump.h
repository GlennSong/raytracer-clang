// THE LIGHT JUMPED (ADR-0644): did the sun or the moon move more than `maxDeg` between one frame and the next? Only a
// skip of the clock does that -- a `daynight` jump, a night slept through, a save loaded: even the fastest day the
// engine runs moves the sun a fraction of a degree a frame. The light probes (ADR-0627) then gather afresh, as they do
// after a debug view (ADR-0628), instead of carrying the old hour's light for a minute through their hysteresis and
// their bounces off each other.
#pragma once

#include <cmath>

namespace engine {

inline bool lightJumped(const float prevSun[3], const float sun[3], const float prevMoon[3], const float moon[3], float maxDeg) {
    const auto angleDeg = [](const float* a, const float* b) {
        const double la = std::sqrt(double(a[0]) * a[0] + double(a[1]) * a[1] + double(a[2]) * a[2]);
        const double lb = std::sqrt(double(b[0]) * b[0] + double(b[1]) * b[1] + double(b[2]) * b[2]);
        if (la < 1e-9 || lb < 1e-9) return 0.0;
        const double c = (double(a[0]) * b[0] + double(a[1]) * b[1] + double(a[2]) * b[2]) / (la * lb);
        return std::acos(std::fmax(-1.0, std::fmin(1.0, c))) * 180.0 / 3.14159265358979;
    };
    return angleDeg(prevSun, sun) > maxDeg || angleDeg(prevMoon, moon) > maxDeg;
}

}  // namespace engine
