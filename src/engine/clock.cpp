#include "clock.h"

#include <algorithm>
#include <cmath>

namespace engine {

SimClock::SimClock(double fixedStepSeconds)
    : fixedStepSeconds(fixedStepSeconds > 0.0 ? fixedStepSeconds : kDefaultFixedStep),
      scale(1.0), accumulator(0.0), alpha(0.0), simTime(0.0) {}

int SimClock::advance(double realDeltaSeconds) {
    if (realDeltaSeconds < 0.0) realDeltaSeconds = 0.0;
    if (realDeltaSeconds > MAX_FRAME_SECONDS) realDeltaSeconds = MAX_FRAME_SECONDS;

    if (paused()) {
        // Time stands still (the accumulator neither grows nor drains, so
        // the interpolation alpha freezes the frame where it is) — unless a
        // single step was requested, which advances exactly one fixed step
        // and renders it fully (alpha 1).
        if (stepRequested) {
            stepRequested = false;
            simTime += fixedStepSeconds;
            alpha = 1.0;
            return 1;
        }
        return 0;
    }
    stepRequested = false;   // running normally: nothing pending

    accumulator += realDeltaSeconds * scale;
    wantedSeconds += realDeltaSeconds * scale;

    const int cap = stepCap();
    int steps = 0;
    while (accumulator >= fixedStepSeconds && steps < cap) {
        accumulator -= fixedStepSeconds;
        simTime += fixedStepSeconds;
        steps++;
    }
    steppedSeconds += steps * fixedStepSeconds;

    // Hit the cap with whole steps still pending: drop them rather than carry
    // lag into the next frame forever (the part of a step left is kept: it is
    // the frame's interpolation).
    backlogDropped = false;
    if (steps == cap && accumulator >= fixedStepSeconds) {
        accumulator = std::fmod(accumulator, fixedStepSeconds);
        backlogDropped = true;
        backlogDrops++;
    }

    alpha = accumulator / fixedStepSeconds;
    return steps;
}

int SimClock::stepCap() const {
    const double wanted = std::ceil(static_cast<double>(catchUpLimit) * std::max(1.0, scale));
    return static_cast<int>(std::min(static_cast<double>(MAX_STEPS_PER_ADVANCE), wanted));
}

double SimClock::takeDilation() {
    const double d = wantedSeconds > 0.0 ? steppedSeconds / wantedSeconds : 1.0;
    wantedSeconds = steppedSeconds = 0.0;
    return d;
}

void SimClock::setTimeScale(double newScale) {
    scale = std::max(0.0, newScale);
}

void SimClock::setFixedStep(double seconds) {
    if (seconds > 0.0) fixedStepSeconds = seconds;
}

}  // namespace engine

