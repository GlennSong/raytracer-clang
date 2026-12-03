#ifndef RAYTRACER_ENGINE_CLOCK_H
#define RAYTRACER_ENGINE_CLOCK_H

namespace engine {

// Decouples a fixed-timestep simulation from a variable frame rate.
//
// Each frame, feed the real elapsed seconds to advance(); it returns how many
// fixed steps the simulation should run now. Render between steps using
// interpolationAlpha() so motion stays smooth regardless of frame rate.
//
// timeScale changes how fast simulated time passes relative to real time
// without changing the step size, so accuracy is unaffected when you speed up,
// slow down, or pause. (Shrinking the step instead would change integration
// behaviour and cost more per simulated second — that knob is setFixedStep,
// for trading accuracy against performance, not for changing speed.)
// THE ENGINE'S STEP (#172): the fixed step every simulation runs on unless the `fixedTimestep` setting says otherwise.
// Code inside a frame asks the clock (ctx.clock.fixedStep()); this is for what runs outside one -- a world of its own
// (PhysicsWorld::launchAccel), or a value held before the first step.
inline constexpr double kDefaultFixedStep = 1.0 / 60.0;
// THE CATCH-UP CAP (ADR-0527; the `fixedStepCatchUp` setting): at most this many fixed steps a frame at
// normal speed (times the speed when sped up, never past the hard cap). A frame slower than that lets simulated time fall
// behind real time instead of running ever more steps -- the spiral where the steps make the frame slow, and the slow
// frame asks for more steps (Saltwood: 3.5 steps of ~13 ms a frame, 16-18 fps).
inline constexpr int kDefaultCatchUpSteps = 3;

class SimClock {
public:
    explicit SimClock(double fixedStepSeconds = kDefaultFixedStep);

    // Returns the number of fixed steps to run this frame.
    int advance(double realDeltaSeconds);

    double interpolationAlpha() const { return alpha; }
    double simulatedTime() const { return simTime; }

    void setTimeScale(double scale);
    double timeScale() const { return scale; }

    // Pause is its own switch, orthogonal to timeScale, so any owner (the
    // Space key via DevControlSystem, the editor shell's Pause button) can
    // flip it without fighting whoever drives the speed. timeScale 0 still
    // reads as paused for callers that only know the old knob.
    void setPaused(bool paused) { isPaused = paused; }
    bool paused() const { return isPaused || scale == 0.0; }
    // Run exactly one fixed step on the next advance() while paused — the
    // frame-step debugging control.
    void requestStep() { stepRequested = true; }

    void setFixedStep(double seconds);
    double fixedStep() const { return fixedStepSeconds; }
    // The catch-up cap (kDefaultCatchUpSteps): steps a frame at speed 1; below 1 is taken as 1.
    void setCatchUpSteps(int steps) { catchUpLimit = steps < 1 ? 1 : steps; }
    int catchUpSteps() const { return catchUpLimit; }
    // The steps a frame may run now: the catch-up cap times the speed (rounded up), never past the hard cap.
    int stepCap() const;
    // TIME DILATION: simulated over real (scaled) seconds since the last call, 1 when the sim kept up; what the catch-up
    // cap dropped, for the [stats] line. Reading it starts a new window.
    double takeDilation();

    // Stall telemetry (rubber-band diagnosis): true when the last advance()
    // hit the step cap and dropped backlog — sim time fell behind (a slow frame under the catch-up cap) or visibly
    // jumped (a stall past MAX_FRAME_SECONDS).
    bool droppedBacklog() const { return backlogDropped; }
    unsigned long long droppedBacklogCount() const { return backlogDrops; }

private:
    double fixedStepSeconds;
    double scale;
    double accumulator;
    double alpha;
    double simTime;
    bool isPaused = false;
    bool stepRequested = false;
    bool backlogDropped = false;
    unsigned long long backlogDrops = 0;
    int catchUpLimit = kDefaultCatchUpSteps;
    double wantedSeconds = 0.0, steppedSeconds = 0.0;   // the dilation window: scaled real time asked for, stepped

    // After a long stall (debugger pause, window drag) the accumulator must not
    // grow without bound, or the sim tries to "catch up" forever — the spiral
    // of death. Clamp the real delta and cap steps per frame (the hard cap; the catch-up cap is under it).
    static constexpr double MAX_FRAME_SECONDS = 0.25;
    static constexpr int MAX_STEPS_PER_ADVANCE = 8;
};


}  // namespace engine

#endif
