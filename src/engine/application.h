#ifndef RAYTRACER_ENGINE_APPLICATION_H
#define RAYTRACER_ENGINE_APPLICATION_H

#include "system.h"
#include "state_stack.h"
#include "world.h"
#include "xr/xr_backend.h"
#include "clock.h"
#include "control/control_channel.h"
#include "control/control_commands.h"
#include "frame_stats.h"
#include "pass_cost.h"
#include "asset_manager.h"
#include "audio/audio_engine.h"
#include "mesh_uploader.h"
#include "../renderer/renderer.h"
#include "../renderer/window.h"
#include "../renderer/settings.h"
#include "field_report.h"
#include <memory>
#include <string>
#include <vector>
#include <utility>

namespace engine {

// Owns the window, renderer, world, clock, and the set of Systems, and drives
// the fixed-timestep frame loop that ticks them. Pure mechanism: all
// game-specific behaviour lives in Systems and the scene built into world().
class Application {
public:
    struct Config {
        int width = 1024;
        int height = 1024;
        std::string title = "Application";
        std::string settingsFile = "settings.json";

        // How the audio engine opens (ADR-0069). Auto probes for a real output
        // device and falls back to the null backend if opening one FAILS.
        //
        // That fallback cannot save a host where opening one HANGS: on visionOS
        // AURemoteIO deadlocks unless the app has configured and activated an
        // AVAudioSession first, and CoreAudio aborts the process after its RPC
        // timeout — there is no failure to catch. Such a host passes Null until
        // it does that setup, which is why this is the host's choice and not a
        // constant inside Application.
        AudioBackendMode audio = AudioBackendMode::Auto;
    };

    Application();
    ~Application();

    // The host chooses the window implementation: createPlatformWindow()
    // (GLFW) for the standalone runtime, a HostedWindow for embedding inside
    // an application shell (the Qt editor). Keeping the choice host-side
    // keeps engine_core free of any windowing-library linkage.
    bool initialize(const Config& config, std::unique_ptr<Window> appWindow);

    // The standalone loop: begin(); while (running()) runFrame(); end().
    void run();

    // Host-driven mode (editor): same lifecycle, one frame at a time.
    void begin();        // states' onStart + draw-callback hookup
    void runFrame();     // one full frame: events, update, fixed steps, render
    bool running() const;
    void end();          // states' onStop, settings persistence, shutdowns

    void pushState(std::unique_ptr<AppState> state);
    void popState();

    // Shell-initiated state swap (the editor's toolbar Play/Stop, opening a
    // different level): same deferred pop-then-push as in-engine requests.
    void requestState(std::unique_ptr<AppState> state) {
        transitionRequest.replaceWith(std::move(state));
    }

    World& world() { return worldState; }
    Renderer& renderer() { return *rendererPtr; }
    AssetManager& assets() { return *assetManager; }
    RenderView& renderView() { return view; }
    Window& windowRef() { return *window; }
    Settings& settings() { return settingsStore; }
    // The control channel's verbs: systems and Lua scripts add their own here (ADR-0253).
    // Handlers assume an initialized Application (many touch the renderer or the window).
    ControlCommands& commands() { return commandTable; }
    // Absolute path settings were loaded from (Config::settingsFile) — hosts
    // whose working directory is not the settings directory (the visionOS app
    // saves to Documents) must save back to THIS path, not a relative name.
    const std::string& settingsFilePath() const { return settingsFile; }
    EventBus& events() { return eventBus; }
    DebugDraw& debugDraw() { return debugLines; }
    AudioEngine& audio() { return audioEngine; }
    // The simulation clock, exposed so an editor shell can drive pause /
    // single-step transport controls during play (same switch Space toggles).
    SimClock& simClock() { return clock; }
    // The frame ledger (ADR-0077). Hosts without ImGui — the visionOS panel —
    // read summarize()/lastFrame() here; any host may start a CSV capture.
    FrameStats& stats() { return frameStats; }

    // The control channel (ADR-0078): a local socket the MCP server / nc can
    // drive — camera, screenshots, overlays, sim clock, reload. The host that
    // wants it calls this once before run(); `reloadFactory` rebuilds the
    // current mode's state for the `reload` command (only the host holds the
    // state ctor args, same reason requestState exists). RT_CONTROL=0 is the
    // kill-switch. Returns false when the socket could not start.
    bool enableControlChannel(
        std::function<std::unique_ptr<AppState>()> reloadFactory);

private:
    void pumpControlChannel();
    std::string handleControlCommand(const std::string& line);   // the socket's front door: one line in, one out
    void registerControlCommands();   // application_commands.cpp: the built-in verbs (ADR-0253)
    void registerConnectionVerbs();
    void registerCameraVerbs();
    void registerSkyVerbs();
    void registerPlayerVerbs();
    void registerPossessionVerbs();
    void registerCityVerbs();
    void registerGroundVerbs();
    void registerEngineVerbs();
    void registerEventVerbs();
    void setDebugOverlay(bool on);   // the grave key's push/pop, callable
    // FIELD REPORTS (field_report.h, application_report.cpp): F9 dumps the frame, asks the facts, then opens the
    // note box over the frozen world; Save writes the folder (and files the issue when asked).
    void stepFieldReport();          // once per frame, after the states' update
    void startFieldReport(const std::string& headlessNote = "", bool headless = false);
    void openFieldReport();
    void closeFieldReport();
    void drawFieldReportToast(const FrameContext& ctx);
    void reconcileFramebuffer();
    void renderFrame();
    FrameContext makeContext();

    std::unique_ptr<Window> window;
    std::unique_ptr<Renderer> rendererPtr;
    // The asset manager drives the renderer through a seam adapter; both are
    // created in initialize() once the renderer exists, and destroyed (reverse
    // order) before it. ~AssetManager is trivial — GPU teardown is the
    // renderer's job at shutdown — so the order is safe regardless.
    std::unique_ptr<RendererMeshUploader> meshUploader;
    std::unique_ptr<AssetManager> assetManager;
    World worldState;
    SimClock clock;
    FrameStats frameStats;
    // Interval (seconds) between LOG_INFO frame summaries, 0 = off. Set from
    // RT_FRAME_STATS_LOG for hosts where only a console is visible (device
    // logs on visionOS, headless runs).
    double statsLogInterval = 0.0;
    double statsLogTimer = 0.0;
    // Previous frame's monotonic upload totals, so the ledger can record
    // per-frame resource creation as a delta (see runFrame).
    uint64_t prevMeshUploads = 0;
    uint64_t prevTextureUploads = 0;
    // RT_FRAME_STATS path, held until the first frame so the capture header
    // can record the real framebuffer size (see runFrame).
    std::string pendingCapturePath;
    // Unattended pass-cost sweep (RT_PASS_SWEEP). Lives here, not in the debug
    // overlay, because it resizes the WINDOW — and because the overlay system
    // only exists while the backtick overlay is open, which an automated run
    // cannot rely on.
    PassSweep passSweep;
    Settings settingsStore;
    // The one shared thread pool (ADR-0014): the process's (sharedJobs, ADR-0288), so the frame's jobs and the
    // level load's procgen passes share one set of threads. It outlives the app (a function-local static), so a
    // system (e.g. physics) may hold work referencing it. On the web build (ADR-0058) it is synchronous: 0 workers,
    // parallelFor/run execute inline on the caller.
    JobSystem& jobs = sharedJobs();
    EventBus eventBus;
    DebugDraw debugLines;
    AudioEngine audioEngine;
    InputMap inputMap;
    KeyCode pendingTapRelease_ = KeyCode::Unknown;   // `tap`: release next frame
    std::string pendingTap_, pendingHold_;   // a KeyTapRequest's key / a KeyHoldRequest's "key seconds", for the frame loop
    // THE INPUT LOCK (RT_INPUT_LOCK=1, `input lock|unlock`): the window's keyboard, mouse and gamepads are not heard -- a
    // scripted run's camera and player move only by the control channel (`tap` and `hold` still go through), so a hand
    // on the mouse in its window cannot turn the view between a script's shots. The HUD says so.
    bool inputLocked_ = false;
    InputState lockedInput_{};   // (what the frame sees of the window's input while locked: nothing held, nothing moved)
    EventBus::Subscription onTap_, onHold_;
    std::vector<std::pair<KeyCode, double>> heldKeys_;   // `hold`: sim seconds left
    double heldMouseLeft_ = 0;                           // `hold MouseLeft <s>`: the fire button, sim seconds left
    std::string burstPrefix_;   // `shots`: every frame dumped to <prefix>_NNN.png
    int burstLeft_ = 0, burstIndex_ = 0;
    bool keyClashChecked_ = false;
    PlayerInputs playerInputs;
    // Headset state (engine/xr/). `xr` is the renderer's backend or null;
    // `xrState` is refreshed at the top of every runFrame and handed to all
    // systems through FrameContext. Inert (active=false) without a headset.
    XrBackend* xr = nullptr;
    XrState xrState;
    std::vector<XrInputEvent> xrInputScratch;  // per-frame drain buffer
    double xrPinchSeconds = 0.0;               // current pinch hold duration
    RenderView view;
    // Every socket verb, by name (ADR-0253). Declared before the state stack so it outlives the systems: a
    // system or script that added verbs removes them as it goes.
    ControlCommands commandTable;
    StateStack stateStack;
    bool debugOverlayActive = false;
    ControlChannel controlChannel;   // ADR-0078; inert unless the host enables
    std::function<std::unique_ptr<AppState>()> controlReloadFactory;
    // `watch <event>` (ADR-0253): each named event the socket's client asked to see, posted to it as it happens.
    // A watch belongs to one connection and ends when another takes the socket.
    struct EventWatch {
        std::string name;
        EventBus::SubscriptionId id;
        uint64_t client;
    };
    std::vector<EventWatch> eventWatches;
    uint64_t frameCounter = 0;       // monotonic, for the channel's `info`

    std::string settingsFile;
    int framebufferWidth = 0;
    int framebufferHeight = 0;
    double frameDelta = 0.0;
    double interpolation = 0.0;
    bool quit = false;
    StateTransition transitionRequest;

    enum class ReportPhase { Idle, Capturing, Open };
    ReportPhase reportPhase_ = ReportPhase::Idle;
    FieldReport report_;              // the one being made
    int reportFrames_ = 0;            // frames since the press, while the shot lands
    long long reportShotSize_ = -1;   // the shot's size last frame: written when it stops growing
    bool reportClosing_ = false;      // the box said Save or Cancel: close it next frame
    bool reportSave_ = false;
    bool reportHeadless_ = false;     // the `report` verb: no box, saved as soon as the shot lands
    std::vector<std::string> reportStaged_;   // the "after" verbs this press staged (ground? x z): only they are read back
    std::string reportToast_;         // "Report saved ..." for a few seconds after
    double reportToastLeft_ = 0;
};


}  // namespace engine

#endif
