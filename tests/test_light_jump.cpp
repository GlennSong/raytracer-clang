// THE LIGHT JUMPED (ADR-0644): a skip of the clock moves the sun or the moon past the threshold in one frame, the day
// running at any speed the engine runs it does not.

#include "test_framework.h"
#include "../src/renderer/light_jump.h"
#include <cmath>

using namespace engine;

TEST_CASE(light_jump_sees_a_clock_skip_and_not_a_running_day) {
    const auto dir = [](double elevDeg, float out[3]) {
        const double e = elevDeg * 3.14159265358979 / 180.0;
        out[0] = static_cast<float>(std::cos(e)); out[1] = static_cast<float>(std::sin(e)); out[2] = 0.0f;
    };
    float a[3], b[3], m[3];
    dir(30.0, m);
    // a fast day (a 24-minute day: 0.25 deg a second) at 30 fps: well under the threshold, every frame
    dir(40.0, a); dir(40.0 + 0.25 / 30.0, b);
    CHECK(!lightJumped(a, b, m, m, 3.0f));
    // `daynight 21.5` from 14:00: the sun from 50 deg up to under the horizon in one frame
    dir(50.0, a); dir(-30.0, b);
    CHECK(lightJumped(a, b, m, m, 3.0f));
    // ...or only the moon jumps (the night skipped through: the moon's own direction)
    float m2[3];
    dir(70.0, m2);
    CHECK(lightJumped(a, a, m, m2, 3.0f));
    // no direction yet (zeros): no jump
    const float z[3] = {0, 0, 0};
    CHECK(!lightJumped(z, a, z, m, 3.0f));
}
