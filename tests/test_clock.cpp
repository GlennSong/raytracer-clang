#include "test_framework.h"

#include "../src/engine/clock.h"

using namespace engine;  // namespace migration (ADR-0015)

namespace {
constexpr double STEP = 1.0 / 60.0;
constexpr double EPS = 1e-9;
}

TEST_CASE(clock_accumulates_into_steps) {
    SimClock clock(STEP);

    // Less than one step: no step runs, time accumulates into alpha.
    CHECK(clock.advance(STEP * 0.5) == 0);
    CHECK_APPROX(clock.interpolationAlpha(), 0.5, 1e-6);

    // Crossing the threshold runs exactly one step and keeps the remainder.
    CHECK(clock.advance(STEP * 0.75) == 1);
    CHECK_APPROX(clock.interpolationAlpha(), 0.25, 1e-6);
}

TEST_CASE(clock_runs_multiple_steps) {
    SimClock clock(STEP);
    CHECK(clock.advance(STEP * 3) == 3);
    CHECK_APPROX(clock.simulatedTime(), STEP * 3, 1e-9);
}

TEST_CASE(clock_time_scale_speeds_up) {
    SimClock clock(STEP);
    clock.setTimeScale(2.0);
    // Real delta of one step at 2x advances two simulated steps.
    CHECK(clock.advance(STEP) == 2);
}

TEST_CASE(clock_pause_runs_no_steps) {
    SimClock clock(STEP);
    clock.setTimeScale(0.0);
    CHECK(clock.paused());
    CHECK(clock.advance(STEP * 10) == 0);
    CHECK_APPROX(clock.simulatedTime(), 0, EPS);
}

TEST_CASE(clock_negative_time_scale_clamped) {
    SimClock clock(STEP);
    clock.setTimeScale(-5.0);
    CHECK_APPROX(clock.timeScale(), 0, EPS);
    CHECK(clock.paused());
}

TEST_CASE(clock_spiral_of_death_guard) {
    SimClock clock(STEP);
    // A huge real delta is clamped (MAX_FRAME_SECONDS) and capped at
    // MAX_STEPS_PER_ADVANCE, so it never tries to run hundreds of steps.
    int steps = clock.advance(1000.0);
    CHECK(steps <= 8);
    CHECK(steps > 0);
}

// THE CATCH-UP CAP: a slow frame runs at most kDefaultCatchUpSteps steps at speed 1 and lets simulated time fall behind
// (counted, and read as a time dilation); sped up, the cap is times the speed, under the hard cap of 8
TEST_CASE(clock_catch_up_cap_lets_a_slow_frame_fall_behind) {
    SimClock clock(STEP);
    CHECK(clock.stepCap() == kDefaultCatchUpSteps);
    // a frame of 5.5 steps: 3 run, the 2 whole steps behind are dropped, the half step left is the interpolation
    CHECK(clock.advance(STEP * 5.5) == 3);
    CHECK(clock.droppedBacklog());
    CHECK(clock.droppedBacklogCount() == 1);
    CHECK_APPROX(clock.interpolationAlpha(), 0.5, 1e-6);
    CHECK_APPROX(clock.takeDilation(), 3.0 / 5.5, 1e-6);
    // a frame that keeps up drops nothing
    CHECK(clock.advance(STEP * 1.6) == 2);
    CHECK(!clock.droppedBacklog());
    CHECK(clock.droppedBacklogCount() == 1);
    // sped up: 3 x 2 = 6 steps; at 16 the hard cap, 8
    clock.setTimeScale(2.0);
    CHECK(clock.stepCap() == 6);
    clock.setTimeScale(16.0);
    CHECK(clock.stepCap() == 8);
    clock.setTimeScale(1.0);
    clock.setCatchUpSteps(0);   // (below 1 is 1)
    CHECK(clock.catchUpSteps() == 1);
}

TEST_CASE(clock_set_fixed_step_rejects_nonpositive) {
    SimClock clock(STEP);
    clock.setFixedStep(0.0);
    CHECK_APPROX(clock.fixedStep(), STEP, EPS);
    clock.setFixedStep(-1.0);
    CHECK_APPROX(clock.fixedStep(), STEP, EPS);
    clock.setFixedStep(1.0 / 30.0);
    CHECK_APPROX(clock.fixedStep(), 1.0 / 30.0, EPS);
}

TEST_CASE(clock_pause_switch_and_single_step) {
    SimClock clock(1.0 / 60.0);

    // Pause is its own switch, independent of the speed knob — a shell's
    // Pause button and a system's setTimeScale(speed) don't fight.
    clock.setPaused(true);
    clock.setTimeScale(1.0);
    CHECK(clock.paused());
    CHECK(clock.advance(1.0) == 0);          // time stands still
    CHECK_APPROX(clock.simulatedTime(), 0.0, 1e-12);

    // While paused, a requested step runs exactly one fixed step, fully
    // rendered (alpha 1), and does not repeat.
    clock.requestStep();
    CHECK(clock.advance(0.016) == 1);
    CHECK_APPROX(clock.simulatedTime(), 1.0 / 60.0, 1e-12);
    CHECK_APPROX(clock.interpolationAlpha(), 1.0, 1e-12);
    CHECK(clock.advance(0.016) == 0);

    // Unpausing resumes normal accumulation.
    clock.setPaused(false);
    CHECK(!clock.paused());
    CHECK(clock.advance(2.0 / 60.0) == 2);

    // A stale step request from the paused era never fires while running.
    clock.requestStep();
    clock.advance(0.0);
    clock.setPaused(true);
    CHECK(clock.advance(1.0) == 0);
}
