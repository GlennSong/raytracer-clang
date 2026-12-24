// WHERE A FRAME'S GPU TIME GOES (src/renderer/gpu_pass_times.h): passes that overlap share the time, a frame is not
// charged for the one before it, and the shares add up to the time the GPU was busy.

#include "test_framework.h"
#include "../src/renderer/gpu_pass_times.h"

#include <cmath>

using namespace engine;

namespace {
constexpr uint64_t MS = 1000000;   // in the spans' nanoseconds
using Part = GpuSpan::Part;
bool near(double a, double b) { return std::abs(a - b) < 1e-9; }
}

TEST_CASE(gpu_pass_times_share_what_overlaps_and_leave_out_the_idle) {
    GpuPassTimes t;
    // the scene's triangles are sorted while the shadows' pixels are drawn; the GPU rests from 10 to 14
    t.addFrame({{"shadows", Part::PIXELS, 1 * MS, 5 * MS},
                {"scene", Part::VERTEX, 3 * MS, 5 * MS},
                {"scene", Part::PIXELS, 5 * MS, 10 * MS},
                {"bloom", Part::WHOLE, 14 * MS, 15 * MS}});
    CHECK(t.rows().size() == 3);
    CHECK(near(t.rows()[0].shareMs, 3.0));    // 2 alone, half of the 2 it shared
    CHECK(near(t.rows()[1].shareMs, 6.0));
    CHECK(near(t.rows()[2].shareMs, 1.0));
    CHECK(near(t.busyMs(), 10.0));
    CHECK(near(t.rows()[1].vertexMs, 2.0));   // each part whole, whatever ran beside it
    CHECK(near(t.rows()[1].pixelsMs, 5.0));
}

TEST_CASE(gpu_pass_times_do_not_count_the_frame_before_twice) {
    GpuPassTimes t;
    t.addFrame({{"scene", Part::PIXELS, 1 * MS, 10 * MS}});
    t.restart();
    t.addFrame({{"shadows", Part::VERTEX, 6 * MS, 12 * MS}, {"scene", Part::PIXELS, 12 * MS, 20 * MS}});
    CHECK(t.frames() == 1);
    CHECK(near(t.busyMs(), 10.0));            // from 10, where the last frame ended, to 20
    CHECK(near(t.rows()[0].shareMs, 2.0));
}

TEST_CASE(gpu_pass_times_skip_a_timestamp_that_was_not_taken) {
    GpuPassTimes t;
    t.addFrame({{"prepass", Part::VERTEX, 0, 0},
                {"prepass", Part::PIXELS, 2 * MS, ~0ull},
                {"scene", Part::PIXELS, 2 * MS, 4 * MS}});
    CHECK(near(t.busyMs(), 2.0));
    CHECK(near(t.rows()[0].shareMs, 0.0));
}
