#ifndef RAYTRACER_ENGINE_SYSTEM_H
#define RAYTRACER_ENGINE_SYSTEM_H

#include "world.h"
#include "clock.h"
#include "audio/audio_engine.h"
#include "debug_draw.h"
#include "event_bus.h"
#include "input/input_map.h"
#include "input/player_input.h"
#include "xr/xr_state.h"
#include "../renderer/renderer.h"
#include "lights/light_board.h"
#include "../renderer/window.h"
#include "../renderer/settings.h"
#include "../job_system.h"
#include <vector>
#include <memory>
#include <string>

namespace engine {

class AssetManager;
class FrameStats;
class ControlCommands;

// End-of-frame request to swap the active app state (e.g. the editor's Play
// button, the game's Stop). Application pops the current state and pushes
// `next` after applyPending — states never touch the stack directly.
class AppState;
struct StateTransition {
    std::unique_ptr<AppState> next;

    // Special members live in application.cpp, where AppState is complete —
    // this header is included from places that never see app_state.h.
    StateTransition();
    ~StateTransition();
    void replaceWith(std::unique_ptr<AppState> state);
    bool pending() const { return next != nullptr; }
};

// Shared "what to render this frame" resource. Systems that produce view data
// (camera, lighting, exposure) write it; the render system reads it. A minimal
// stand-in for the resource concept a full ECS will formalize later.
struct RenderView {
    CameraState camera;
    SceneLighting lighting;
    // WHERE THE LIGHTS ARE (ADR-0362): the producers publish on their channels, LightSystem picks the frame's
    // lights into it, RenderSystem draws with them
    LightBoard lights;
    // the reflection probes near the camera and this frame's captures (ADR-0374: ProbeSystem -> RenderSystem)
    ProbeBoard probes;
    // The placed camera the view is rendered through, if any (invalid when the
    // editor controllers drive it). Lets the render system hide that entity's
    // gizmo — you don't draw the camera you are inside of.
    Entity activeCameraEntity;
    // THE VIEW IS THE PLAYER'S OWN EYE (#388): the fly camera pinned to the player (CameraSystem), no placed camera, no
    // chase rig, no free camera, no spectate or possess view. What is drawn only for the player's own first-person
    // view (the arms) asks this, not where the camera happens to stand.
    bool playerEye = false;
    // Explicit per-eye matrices when a headset drives the view, produced by
    // XrCameraSystem (which also rewrites `camera` to follow the head, so
    // culling/audio/Lua stay coherent). Inactive by default.
    XrRenderInfo xr;
};

// Services and per-frame data handed to every system hook. Field validity by
// phase: frameDelta in update(), interpolation in render(), clock.fixedStep()
// in fixedUpdate().
struct FrameContext {
    World& world;
    Renderer& renderer;
    AssetManager& assets;      // owns GPU mesh lifetime (ROADMAP 3.1)
    RenderView& view;
    SimClock& clock;
    Settings& settings;
    JobSystem& jobs;           // shared thread pool (ADR-0014): physics today
    EventBus& events;          // typed pub/sub (ADR-0066): publish now, or
                               // enqueue for the post-fixed-step dispatch
    DebugDraw& debug;          // immediate-mode debug lines (ADR-0067),
                               // drawn on top by DebugDrawSystem
    AudioEngine& audio;        // sealed miniaudio engine (ADR-0069); prefer
                               // PlaySound events over direct play() calls
    FrameStats& stats;         // the frame ledger (ADR-0077): per-phase times,
                               // history ring, CSV capture — read-mostly; only
                               // Application writes timings
    const InputState& input;   // polled continuous snapshot (mouse, raw keys)
    InputMap& actions;         // global/system actions (quit, pause): keyboard
    PlayerInputs& players;     // per-player gameplay input (see player_input.h)
    XrState& xr;               // headset state for this frame (engine/xr/);
                               // xr.active is false everywhere but headsets
    int framebufferWidth;
    int framebufferHeight;
    // Logical window size — mouse coordinates live in this space (it differs
    // from the framebuffer by the DPI scale on retina displays).
    int windowWidth;
    int windowHeight;
    double frameDelta;
    double interpolation;
    bool& quit;
    StateTransition& transition;   // end-of-frame state swap (editor <-> play)
    // The backtick debug overlay is up. Systems with always-registered debug
    // panels (Debug > Cameras) draw them only then, so plain play looks like
    // the shipped game.
    bool debugOverlayActive = false;
    // Which fixed step of THIS frame is running (0-based) and how many run in
    // total. The fixed loop can run several steps per frame when catching up,
    // and work whose only consumer is the RENDERER (pose bakes) is wasted on
    // every step but the last. Trailing + defaulted so the existing positional
    // aggregate initialisers keep compiling, and so a system stepped directly
    // by a test still reads as "the single, final step".
    int fixedStepIndex = 0;
    int fixedStepCount = 1;
    // The control channel's command table (ADR-0253), for systems and scripts that add verbs of their own.
    // Null in a context a test builds without one.
    ControlCommands* commands = nullptr;
};

// WHAT A FRAME RUNS ON (ADR-0292, #117 item 17): every owner a FrameContext refers to, named once by one
// constructor, and the one place a context is built from them (context()). The app builds its frames here
// (Application::makeContext), and so does a rig that drives the systems without a window (test_player_trace) -- so
// a field added to FrameContext is set for both, and leaving an owner out is a compile error, not a silent null.
struct FrameOwners {
    FrameOwners(World& world, Renderer& renderer, AssetManager& assets, RenderView& view, SimClock& clock,
                Settings& settings, JobSystem& jobs, EventBus& events, DebugDraw& debug, AudioEngine& audio,
                FrameStats& stats, const InputState& input, InputMap& actions, PlayerInputs& players, XrState& xr,
                bool& quit, StateTransition& transition, ControlCommands* commands)
        : world(world), renderer(renderer), assets(assets), view(view), clock(clock), settings(settings), jobs(jobs),
          events(events), debug(debug), audio(audio), stats(stats), input(input), actions(actions), players(players),
          xr(xr), quit(quit), transition(transition), commands(commands) {}

    // This frame's context: the framebuffer's and the window's size, the step, the blend between fixed steps.
    FrameContext context(int framebufferWidth, int framebufferHeight, int windowWidth, int windowHeight,
                         double frameDelta, double interpolation, bool debugOverlayActive) const {
        FrameContext c{world, renderer, assets, view, clock, settings, jobs, events, debug, audio, stats,
                       input, actions, players, xr, framebufferWidth, framebufferHeight, windowWidth, windowHeight,
                       frameDelta, interpolation, quit, transition, debugOverlayActive};
        c.commands = commands;
        return c;
    }

    World& world;
    Renderer& renderer;
    AssetManager& assets;
    RenderView& view;
    SimClock& clock;
    Settings& settings;
    JobSystem& jobs;
    EventBus& events;
    DebugDraw& debug;
    AudioEngine& audio;
    FrameStats& stats;
    const InputState& input;
    InputMap& actions;
    PlayerInputs& players;
    XrState& xr;
    bool& quit;
    StateTransition& transition;
    ControlCommands* commands;
};

// The conditions a frame capture was taken under, as a one-line
// `key=value` string for the capture's header (see FrameStats::startCapture).
// Defined once (application.cpp) and used by every place that starts a
// capture, so two captures always describe themselves the same way.
std::string describeCaptureContext(const FrameContext& ctx);

// A unit of engine behaviour, ticked by Application each frame. Override only
// the hooks you need; all default to no-ops. The interface is deliberately
// independent of the entity-storage model, so it survives the move to an ECS.
class System {
public:
    virtual ~System() = default;

    virtual void onStart(FrameContext&) {}
    virtual void onEvent(const Event&, FrameContext&) {}
    virtual void update(FrameContext&) {}
    virtual void fixedUpdate(FrameContext&) {}
    virtual void render(FrameContext&) {}
    virtual void onStop(FrameContext&) {}
};


}  // namespace engine

#endif
