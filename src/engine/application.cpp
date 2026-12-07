#include "components.h"                 // CityMap (citymap)
#ifdef RT_ENABLE_IMGUI
#include <imgui.h>                       // clip/clip?: the debug UI clipboard from the socket
#endif
#include "procgen/city/city_svg.h"     // the layered city map
#include "procgen/city/building_records.h"   // `lot?`: what is actually here
#include "application.h"
#include "event_types.h"
#include "states/debug_overlay_state.h"
#include "systems/debug_overlay_system.h"   // static settings<->renderer mapping (control `render`)
#include "../log.h"
#include "engine/bundle/bundle.h"
#include "engine/bundle/bake.h"
#include "../profile.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <chrono>

namespace engine {

std::string describeCaptureContext(const FrameContext& ctx) {
    // Resolution first: it is the single biggest lever on a GPU-bound frame
    // (a Retina framebuffer is 4x its logical window), and it was the first
    // thing we could not reconstruct when two captures disagreed by 2x.
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "framebuffer=%dx%d window=%dx%d megapixels=%.2f "
                  "ssao=%d ssr=%d bloom=%d probes=%d envmap=%d prepass=%d "
                  "shadow_cascades=%d shadow_distance=%.0f tonemap=%d "
                  "target_fps=%d fixed_step=%.4f",
                  ctx.framebufferWidth, ctx.framebufferHeight,
                  ctx.windowWidth, ctx.windowHeight,
                  ctx.framebufferWidth * ctx.framebufferHeight / 1.0e6,
                  ctx.renderer.ssaoEnabled ? 1 : 0,
                  ctx.renderer.ssrEnabled ? 1 : 0,
                  ctx.renderer.bloomEnabled ? 1 : 0,
                  ctx.renderer.reflectionProbesEnabled ? 1 : 0,
                  ctx.renderer.environmentMapEnabled ? 1 : 0,
                  ctx.renderer.depthPrepassEnabled ? 1 : 0,
                  ctx.renderer.shadowParams.cascadeCount,
                  static_cast<double>(ctx.renderer.shadowParams.distance),
                  ctx.renderer.tonemapOperator,
                  ctx.renderer.targetFps,
                  ctx.clock.fixedStep());
    return std::string(buf);
}

StateTransition::StateTransition() = default;
StateTransition::~StateTransition() = default;
void StateTransition::replaceWith(std::unique_ptr<AppState> state) {
    next = std::move(state);
}

Application::Application() {
    describeEngineEvents(eventBus);
    onTap_ = eventBus.listen<KeyTapRequest>([this](const KeyTapRequest& r) { pendingTap_ = r.key; });
    onHold_ = eventBus.listen<KeyHoldRequest>([this](const KeyHoldRequest& r) {
        pendingHold_ = r.key + " " + std::to_string(r.seconds);
    });
    registerControlCommands();
    inputLocked_ = std::getenv("RT_INPUT_LOCK") && std::getenv("RT_INPUT_LOCK")[0] == '1';   // (the input lock)
}
Application::~Application() = default;

bool Application::initialize(const Config& config,
                             std::unique_ptr<Window> appWindow) {
    settingsFile = config.settingsFile;
    settingsStore.load(settingsFile);
    {   // who we are (ADR-0084 build identity): logs, `info`, bundle manifests
        const engine::bundle::EngineIdentity id = engine::bundle::engineIdentity();
        LOG_INFO << "engine " << id.version << " (" << id.buildType << ", " << id.compiler << ", " << id.platform << ", Real " << id.realBytes << " bytes)";
    }

    int winWidth = static_cast<int>(settingsStore.getDouble("windowWidth", config.width));
    int winHeight = static_cast<int>(settingsStore.getDouble("windowHeight", config.height));

    window = std::move(appWindow);
    if (!window || !window->initialize(winWidth, winHeight, config.title))
        return false;

    window->getFramebufferSize(framebufferWidth, framebufferHeight);

    rendererPtr = Renderer::create();
    // Hand over the windowing seam before initialize() so a backend that builds
    // its own surface from it (Vulkan; the native handle is null on Linux) can.
    // The Metal/Null backends ignore this (ADR-0057).
    rendererPtr->setWindow(window.get());
    if (!rendererPtr->initialize(window->nativeWindowHandle(),
                                 framebufferWidth, framebufferHeight)) {
        return false;
    }

    // Headset backend, if this renderer owns one (visionOS Metal). Null
    // everywhere else, which keeps xrState.active false and XR inert.
    xr = rendererPtr->xrBackend();

    // Debug UI (ADR-0011): renderer creates the ImGui context, then the window
    // attaches its platform backend. Both no-ops without RT_ENABLE_IMGUI.
    // The asset manager owns GPU mesh lifetime, driving the renderer through
    // the seam adapter (ROADMAP 3.1). Created here, once the renderer exists.
    meshUploader = std::make_unique<RendererMeshUploader>(*rendererPtr);
    assetManager = std::make_unique<AssetManager>(*meshUploader);

    rendererPtr->initDebugUi(window->nativeWindowHandle());
    window->initDebugUi();

    // Audio is best-effort: a build without RT_ENABLE_AUDIO, or a machine
    // with no device, degrades to silence (ADR-0069) — never a failed boot.
    // The host picks the mode (see Config::audio); Auto is the desktop default. RT_AUDIO=null runs the mixer on the
    // null device: a probe viewer makes every sound without playing them through the speakers of whoever is at the box.
    const char* audioEnv = std::getenv("RT_AUDIO");
    audioEngine.initialize(audioEnv && std::string(audioEnv) == "null" ? AudioBackendMode::Null : config.audio);

    clock.setFixedStep(settingsStore.getDouble("fixedTimestep", kDefaultFixedStep));
    clock.setCatchUpSteps(static_cast<int>(settingsStore.getDouble("fixedStepCatchUp", kDefaultCatchUpSteps)));
    if (const char* c = std::getenv("RT_CATCH_UP")) clock.setCatchUpSteps(std::atoi(c));   // (a run's own, unsaved)

    // Frame-ledger capture without a UI (ADR-0077): RT_FRAME_STATS=<path.csv>
    // records every frame from boot; RT_FRAME_STATS_LOG=<seconds> prints a
    // periodic summary line — the capture path on hosts where only a console
    // is reachable (visionOS device logs, headless soaks). Same env-var
    // convention as RT_DEBUG_VIEW / RT_FRAME_DUMP.
    // Deferred to the first frame so the capture header records the REAL
    // framebuffer size and pass config, not the pre-resize guesses.
    if (const char* capturePath = std::getenv("RT_FRAME_STATS"))
        pendingCapturePath = capturePath;
    // Unattended pass-cost sweep: measure every post pass at several window
    // sizes and quit, so a ranking needs one command and no interaction (and
    // none of the mistakes a manual procedure invites).
    if (const char* sweepPath = std::getenv("RT_PASS_SWEEP"))
        passSweep.begin(sweepPath);
    if (const char* logEvery = std::getenv("RT_FRAME_STATS_LOG")) {
        statsLogInterval = std::atof(logEvery);
        if (statsLogInterval <= 0.0) statsLogInterval = 5.0;
    }
    return true;
}

void Application::pushState(std::unique_ptr<AppState> state) {
    stateStack.pushState(std::move(state));
}

void Application::popState() {
    stateStack.popState();
}

FrameContext Application::makeContext() {
    int winW = 0, winH = 0;
    window->getSize(winW, winH);
    return FrameOwners(worldState, *rendererPtr, *assetManager, view, clock, settingsStore, jobs, eventBus, debugLines,
                       audioEngine, frameStats, inputLocked_ ? lockedInput_ : window->getInput(), inputMap, playerInputs, xrState, quit,
                       transitionRequest, &commandTable)
        .context(framebufferWidth, framebufferHeight, winW, winH, frameDelta, interpolation, debugOverlayActive);
}

void Application::reconcileFramebuffer() {
    int w, h;
    window->getFramebufferSize(w, h);
    if (w != framebufferWidth || h != framebufferHeight) {
        framebufferWidth = w;
        framebufferHeight = h;
        rendererPtr->resize(w, h);
    }
}

void Application::renderFrame() {
    RT_PROFILE_ZONE_NAMED("render");
    reconcileFramebuffer();
    FrameContext ctx = makeContext();
    // Three brackets, because "render is slow" was never actionable (ADR-0077):
    // acquire is renderer.beginFrame() (on Metal it BLOCKS while the GPU is
    // behind), encode is the world walk, submit builds the pass graph's command
    // buffers (on Vulkan it also holds the fence wait + image acquire). See FramePhase.
    {
        RT_PROFILE_ZONE_NAMED("acquire");
        frameStats.beginPhase(FramePhase::RenderAcquire);
        rendererPtr->beginFrame();
        frameStats.endPhase(FramePhase::RenderAcquire);
    }
    {
        RT_PROFILE_ZONE_NAMED("encode");
        frameStats.beginPhase(FramePhase::RenderEncode);
        stateStack.forEachRenderable([&](AppState& state) { state.render(ctx); });
        drawFieldReportToast(ctx);
        frameStats.endPhase(FramePhase::RenderEncode);
    }
    {
        RT_PROFILE_ZONE_NAMED("submit");
        frameStats.beginPhase(FramePhase::RenderSubmit);
        rendererPtr->endFrame();
        frameStats.endPhase(FramePhase::RenderSubmit);
    }
    // RT_DUMP_STATS=1: periodic frame COMPOSITION report on stderr — draw calls,
    // instances, triangles, shadow casters, capacity overflow. Kept alongside
    // the phase ledger above because the two answer different questions: the
    // ledger says WHERE the time went, this says WHAT was submitted. (It is
    // what found CityWalkerSystem eating 10 of 13 ms in the P8.2 round.)
    static const bool dumpStats = std::getenv("RT_DUMP_STATS") != nullptr;
    if (dumpStats) {
        static int frames = 0;
        static double accum = 0.0;
        accum += frameDelta;
        if (++frames % 120 == 0) {
            const RenderStats rs = rendererPtr->getRenderStats();
            LOG_INFO << "[stats] " << (frames / accum) << " fps ("
                     << (accum / frames * 1000.0) << " ms) draws "
                     << rs.drawCalls << " (inst " << rs.instancedDrawCalls
                     << ") instances " << rs.totalInstances << " tris "
                     << rs.trianglesDrawn / 1000000.0 << "M shadowcasters "
                     << rs.shadowCasters << " (terrain " << rs.shadowTerrainNodes
                     << ") prepass " << rs.prepassDraws << " overflow i"
                     << rs.instanceOverflow << "/s" << rs.shadowOverflow
                     << "/f" << rs.foliageOverflow;
            frames = 0;
            accum = 0.0;
        }
    }
}

void Application::begin() {
    {
        FrameContext ctx = makeContext();
        stateStack.onStart(ctx);
    }
#ifdef RT_DEV_TOOLS
    // F9: a field report (field_report.h). Bound here, not by a state's system, so every mode has it.
    if (!inputMap.bindButtonByName("report", settingsStore.getString("bind.report", "")))
        inputMap.bindButton("report", KeyCode::F9);
#endif
    // Render through the window so it keeps painting during a modal resize,
    // when pollEvents blocks and the loop is suspended. (Hosted windows
    // ignore this — the host paints by calling runFrame.)
    window->setDrawCallback([this]() { renderFrame(); });
}

bool Application::running() const {
    return !window->shouldClose() && !quit;
}

void Application::runFrame() {
    frameStats.beginFrame();
    // Bracketed because it is OS/driver code we don't control and a real
    // capture caught a 307 ms frame whose named phases summed to 30 ms —
    // whatever stalled it lived outside every bracket (ADR-0077).
    frameStats.beginPhase(FramePhase::Poll);
    window->pollEvents();
    frameDelta = window->getDeltaTime();
    reconcileFramebuffer();
    frameStats.endPhase(FramePhase::Poll);

    if (!pendingCapturePath.empty()) {
        FrameContext ctx = makeContext();
        const std::string context = describeCaptureContext(ctx);
        if (frameStats.startCapture(pendingCapturePath, context))
            LOG_INFO("frame stats capture -> %s (%s)",
                     pendingCapturePath.c_str(), context.c_str());
        else
            LOG_WARN("frame stats capture failed to open %s",
                     pendingCapturePath.c_str());
        pendingCapturePath.clear();
    }
    // Control channel (ADR-0078): apply externally staged commands HERE, at
    // the top of the frame on the main thread — the one place Settings,
    // Renderer, SimClock, the overlay stack, and transitionRequest are all
    // legally touchable (the socket thread only buffers; ADR-0072 staging).
    pumpControlChannel();
    debugLines.update(frameDelta);   // age timed debug shapes (ADR-0067)

    // Headset pose for this frame, BEFORE any system updates: camera writers
    // (XrCameraSystem) must see the pose the user's head will have when the
    // frame is displayed, not last frame's. Inert when no backend exists.
    if (xr) {
        if (!xr->beginFrame(xrState)) xrState.active = false;
    } else {
        xrState.active = false;
    }

    {
        RT_PROFILE_ZONE_NAMED("update");
        frameStats.beginPhase(FramePhase::Update);
        FrameContext ctx = makeContext();
        inputMap.beginFrame();
        playerInputs.beginFrame();
        // A focused debug-UI text field owns the keys this frame: what is
        // typed there is text, never an action (a ',' in the Teleport paste
        // box was halving the sim speed).
        inputMap.setTextInputCaptured(window->getInput().uiWantsKeyboard);
        // A SCRIPTED KEY (`tap <Key>`): a press this frame, the release the
        // next, fed through the same processEvent a real keyboard uses. It
        // exists because F was "fixed" four times today through side doors
        // (verbs that bypass the key) while the key itself -- the thing Glenn
        // actually presses -- went untested, and then a context gate was put in
        // front of it that no test exercised.
        {
            const std::string tapName = pendingTap_;
            if (!tapName.empty()) {
                pendingTap_.clear();
                const KeyCode k = keyCodeFromName(tapName);
                if (k != KeyCode::Unknown) {
                    Event down(EventType::KeyPressed);
                    down.key = k;
                    inputMap.processEvent(down);
                    pendingTapRelease_ = k;
                }
            } else if (pendingTapRelease_ != KeyCode::Unknown) {
                Event up(EventType::KeyReleased);
                up.key = pendingTapRelease_;
                inputMap.processEvent(up);
                pendingTapRelease_ = KeyCode::Unknown;
            }
            // `shots <prefix> <n>`: n CONSECUTIVE frames, one dump each -- a motion artifact (the sky's
            // wobble while driving, #59) lives between frames, and a `shot` every 250 ms cannot see it.
            if (burstLeft_ > 0 && rendererPtr) {
                char name[32];
                std::snprintf(name, sizeof name, "_%03d.png", burstIndex_++);
                rendererPtr->requestFrameDump(burstPrefix_ + name);
                --burstLeft_;
            }
            // `hold <Key> <seconds>`: the same real path, held down (throttle,
            // steering) until its sim-time runs out -- so a probe can DRIVE.
            const std::string holdReq = pendingHold_;
            if (!holdReq.empty()) {
                pendingHold_.clear();
                char name[32] = {0};
                double secs = 0.0;
                if (std::sscanf(holdReq.c_str(), "%31s %lf", name, &secs) == 2 && std::string(name) == "MouseLeft") {
                    Event down(EventType::MouseButtonPressed);   // the fire button (the gun, the grapple)
                    down.button = MouseButton::Left;
                    inputMap.processEvent(down);
                    heldMouseLeft_ = secs;
                } else if (std::sscanf(holdReq.c_str(), "%31s %lf", name, &secs) == 2) {
                    const KeyCode k = keyCodeFromName(name);
                    if (k != KeyCode::Unknown) {
                        Event down(EventType::KeyPressed);
                        down.key = k;
                        inputMap.processEvent(down);
                        heldKeys_.push_back({k, secs});
                    }
                }
            }
            if (heldMouseLeft_ > 0) {
                heldMouseLeft_ -= frameDelta * clock.timeScale();
                if (heldMouseLeft_ <= 0) {
                    Event up(EventType::MouseButtonReleased);
                    up.button = MouseButton::Left;
                    inputMap.processEvent(up);
                }
            }
            for (std::size_t i = 0; i < heldKeys_.size();) {
                heldKeys_[i].second -= frameDelta * clock.timeScale();
                if (heldKeys_[i].second <= 0.0) {
                    Event up(EventType::KeyReleased);
                    up.key = heldKeys_[i].first;
                    inputMap.processEvent(up);
                    heldKeys_.erase(heldKeys_.begin() + static_cast<std::ptrdiff_t>(i));
                } else {
                    ++i;
                }
            }
        }
        // ONE KEY, TWO JOBS, SAME MODE: said once, loudly. The car picker shipped
        // on , and . -- already the sim slower/faster keys -- and Glenn's first
        // pick ran the world at 8x. `keys?` would have said so; nobody asked it.
        if (!keyClashChecked_ && frameCounter > 2) {
            keyClashChecked_ = true;
            for (const std::string& c : inputMap.collisions()) LOG_WARN << "[input] key clash: " << c;
        }
        rendererPtr->inputLockedBadge = inputLocked_;
        for (const Event& event : window->getEvents()) {
            // (the input lock: the keys, the mouse and the pads are not heard; the window's own events still are)
            if (inputLocked_ && (event.type == EventType::KeyPressed || event.type == EventType::KeyReleased ||
                                 event.type == EventType::MouseButtonPressed || event.type == EventType::MouseButtonReleased ||
                                 event.type == EventType::MouseMoved || event.type == EventType::MouseScrolled))
                continue;
            inputMap.processEvent(event);
            playerInputs.routeEvent(event);
            if (event.type == EventType::WindowCloseRequested) quit = true;

            // Backtick toggles debug overlay
            if (event.type == EventType::KeyPressed
                && event.key == KeyCode::GraveAccent
                && !event.repeat
                && reportPhase_ == ReportPhase::Idle) {   // the report box sits on top of the stack: it closes itself
                setDebugOverlay(!debugOverlayActive);
            } else {
                stateStack.onEvent(event, ctx);
            }
        }
        // XR spatial input: drain the backend's thread-safe queue, fold the
        // gaze ray + pinch edges into xrState, and re-issue pinch as XrButton
        // events through the exact same routing as window events — game code
        // binds "player_teleport" to XrButton::Pinch like any key.
        if (xr) {
            xrState.pinchBegan = false;
            xrState.pinchEnded = false;
            xrInputScratch.clear();
            xr->pollInput(xrInputScratch);
            for (const XrInputEvent& e : xrInputScratch) {
                xrState.gazeValid = true;
                xrState.gazeOrigin = e.rayOrigin;
                xrState.gazeDir = e.rayDir;
                Event ev(EventType::XrButtonPressed);
                ev.xrButton = XrButton::Pinch;
                switch (e.kind) {
                    case XrInputEvent::Kind::PinchBegan:
                        xrState.pinchHeld = true;
                        xrState.pinchBegan = true;
                        xrPinchSeconds = 0.0;
                        break;
                    case XrInputEvent::Kind::PinchMoved:
                        continue;   // ray already captured above; no edge
                    case XrInputEvent::Kind::PinchEnded:
                        xrState.pinchHeld = false;
                        xrState.pinchEnded = true;   // a REAL release edge
                        ev.type = EventType::XrButtonReleased;
                        break;
                    case XrInputEvent::Kind::PinchCancelled:
                        xrState.pinchHeld = false;   // clears held state, but
                        ev.type = EventType::XrButtonReleased;  // no pinchEnded:
                        break;                        // gameplay ignores cancels
                }
                inputMap.processEvent(ev);
                playerInputs.routeEvent(ev);
                stateStack.onEvent(ev, ctx);
            }
            if (xrState.pinchHeld) xrPinchSeconds += frameDelta;
            xrState.pinchHeldSeconds = xrPinchSeconds;
        }
        if (!inputLocked_) playerInputs.updateGamepads(window->getGamepads());
        // (the lock: the pad as if unplugged -- its buttons release cleanly, its sticks rest)
        inputMap.updateGamepad(inputLocked_ ? GamepadState{} : window->getGamepads()[0]);
        // ...and a scripted `hold` stays held whatever the window did (losing focus lets go of everything)
        for (const auto& held : heldKeys_) inputMap.keepHeldKey(held.first);
        if (heldMouseLeft_ > 0) inputMap.keepHeldMouse(MouseButton::Left);
#ifdef RT_ENABLE_IMGUI
        // ...and the debug UI hears neither the mouse nor the keys while locked
        if (ImGui::GetCurrentContext() != nullptr) {
            ImGuiIO& io = ImGui::GetIO();
            const ImGuiConfigFlags lockFlags = ImGuiConfigFlags_NoMouse | ImGuiConfigFlags_NoKeyboard;
            io.ConfigFlags = inputLocked_ ? (io.ConfigFlags | lockFlags) : (io.ConfigFlags & ~lockFlags);
        }
#endif
        stateStack.forEachActive([&](AppState& state) { state.update(ctx); });
        stepFieldReport();   // F9 (field_report.h)
        frameStats.endPhase(FramePhase::Update);
    }

    int steps = clock.advance(frameDelta);
    interpolation = clock.interpolationAlpha();
    // A STALL (a frame past the clock's 0.25 s clamp: a debugger, a window drag, a load) is warned of; a slow frame the
    // catch-up cap held back is not -- it is counted (droppedBacklogCount) and its time dilation is in the [stats] line
    if (clock.droppedBacklog() && frameDelta > 0.25)
        LOG_WARN << "SimClock dropped backlog (stall #" << clock.droppedBacklogCount()
                 << "): fixed steps capped at " << steps
                 << " this frame — motion will visibly jump";
    {
        RT_PROFILE_ZONE_NAMED("fixedUpdate");
        frameStats.beginPhase(FramePhase::FixedUpdate);
        FrameContext ctx = makeContext();
        // RT_DUMP_STATS phase timing: how much of the frame is the fixed
        // step, and how many steps ran (perf triage without Tracy).
        static const bool dumpStats = std::getenv("RT_DUMP_STATS") != nullptr;
        const auto t0 = std::chrono::steady_clock::now();
        ctx.fixedStepCount = steps;
        for (int i = 0; i < steps; i++) {
            ctx.fixedStepIndex = i;
            stateStack.forEachActive([&](AppState& state) { state.fixedUpdate(ctx); });
        }
        frameStats.endPhase(FramePhase::FixedUpdate);
        // The ledger times the whole phase; this adds the STEP COUNT, which is
        // what separates "the step got dearer" from "we ran more steps" — the
        // difference between a slow simulation and a backlog.
        if (dumpStats && steps > 0) {
            static int frames = 0;
            static double ms = 0.0;
            static int stepSum = 0;
            ms += std::chrono::duration<double, std::milli>(
                      std::chrono::steady_clock::now() - t0).count();
            stepSum += steps;
            if (++frames % 120 == 0) {
                // (time dilation: simulated over real seconds in the window, under 1 when the catch-up cap held
                // the sim back; the frames it did so in)
                static unsigned long long dropsBefore = 0;
                const unsigned long long drops = clock.droppedBacklogCount();
                LOG_INFO << "[stats] fixedUpdate " << (ms / frames)
                         << " ms/frame over " << (static_cast<double>(stepSum) / frames)
                         << " steps/frame (" << (ms / stepSum) << " ms/step); time dilation "
                         << clock.takeDilation() << " (" << (drops - dropsBefore) << " of " << frames
                         << " frames held at the catch-up cap of " << clock.stepCap() << ")";
                dropsBefore = drops;
                frames = 0; ms = 0.0; stepSum = 0;
            }
        }
    }

    // Deliver everything enqueued during update/fixedUpdate before the frame
    // renders, so reactions land in the same frame as their cause (ADR-0066).
    frameStats.beginPhase(FramePhase::Dispatch);
    eventBus.dispatchQueued();
    frameStats.endPhase(FramePhase::Dispatch);

    auto frameStart = std::chrono::steady_clock::now();
    frameStats.beginPhase(FramePhase::Render);
    renderFrame();
    frameStats.endPhase(FramePhase::Render);
    // Drop expired debug shapes now that they've been drawn; one-frame shapes
    // (the immediate-mode default) live exactly this long. The modal-resize
    // draw callback renders without expiring, so paused frames keep their
    // overlay.
    debugLines.endFrame();

    if (rendererPtr->targetFps > 0) {
        auto targetDuration = std::chrono::duration<double>(1.0 / rendererPtr->targetFps);
        auto elapsed = std::chrono::steady_clock::now() - frameStart;
        if (elapsed < targetDuration) {
            frameStats.beginPhase(FramePhase::Wait);
            std::this_thread::sleep_for(targetDuration - elapsed);
            frameStats.endPhase(FramePhase::Wait);
        }
    }

    {
        // Its own bracket, separate from the event drain: a push here runs the
        // new state's onEnter (a level load, an overlay's first-time setup),
        // which is a different cause with a different fix.
        frameStats.beginPhase(FramePhase::StateSwap);
        FrameContext ctx = makeContext();
        stateStack.applyPending(ctx);

        // A requested state swap (editor Play / game Stop) runs as
        // pop-then-push so onExit/onEnter bracket the switch cleanly.
        if (transitionRequest.pending()) {
            stateStack.popState();
            stateStack.pushState(std::move(transitionRequest.next));
            stateStack.applyPending(ctx);
        }
        frameStats.endPhase(FramePhase::StateSwap);
    }

    // Close this frame's ledger row with the renderer's submission counters,
    // so a capture correlates time spikes with what was drawn. The same
    // counters feed Tracy plots in profiler builds (ADR-0068).
    RenderStats rs = rendererPtr->getRenderStats();
    // Resources created during THIS frame: the backend counts monotonically,
    // we diff. A nonzero count on a slow frame names the hitch's cause
    // outright — something was built mid-play instead of at load.
    const uint32_t meshUploads =
        static_cast<uint32_t>(rs.meshUploadsTotal - prevMeshUploads);
    const uint32_t textureUploads =
        static_cast<uint32_t>(rs.textureUploadsTotal - prevTextureUploads);
    prevMeshUploads = rs.meshUploadsTotal;
    prevTextureUploads = rs.textureUploadsTotal;
    frameStats.endFrame(frameDelta, steps, rs.drawCalls, rs.totalInstances,
                        rs.trianglesDrawn, rendererPtr->lastGpuFrameMs(),
                        meshUploads, textureUploads);
    RT_PROFILE_PLOT("draw calls", static_cast<int64_t>(rs.drawCalls));
    RT_PROFILE_PLOT("instances", static_cast<int64_t>(rs.totalInstances));
    RT_PROFILE_PLOT("triangles", static_cast<int64_t>(rs.trianglesDrawn));

    if (passSweep.active()) {
        FrameContext ctx = makeContext();
        passSweep.update(ctx, *window, quit);
    }

    if (statsLogInterval > 0.0) {
        statsLogTimer += frameDelta;
        if (statsLogTimer >= statsLogInterval) {
            statsLogTimer = 0.0;
            FrameStats::Summary s = frameStats.summarize();
            LOG_INFO("frame %.2fms avg / %.2f p95 / %.2f max (%.0f fps) | "
                     "update %.2f fixed %.2f render %.2f (acquire %.2f encode %.2f submit %.2f) wait %.2f gpu %.2f other %.2f",
                     s.avgTotalMs, s.p95TotalMs, s.maxTotalMs, s.avgFps,
                     s.avgUpdateMs, s.avgFixedMs, s.avgRenderMs, s.avgAcquireMs, s.avgEncodeMs, s.avgSubmitMs, s.avgWaitMs,
                     s.avgGpuMs, s.avgOtherMs);
        }
    }
    RT_PROFILE_FRAME();
}

void Application::end() {
    controlChannel.shutdown();   // stop the socket thread before states die
    {
        FrameContext ctx = makeContext();
        stateStack.onStop(ctx);
    }

    int winWidth, winHeight;
    window->getSize(winWidth, winHeight);
    settingsStore.setDouble("windowWidth", winWidth);
    settingsStore.setDouble("windowHeight", winHeight);
    settingsStore.setDouble("fixedTimestep", clock.fixedStep());
    settingsStore.save(settingsFile);

    if (frameStats.capturing()) {
        LOG_INFO("frame stats capture closed: %ld frames -> %s",
                 frameStats.capturedFrames(), frameStats.capturePath().c_str());
        frameStats.stopCapture();
    }
    audioEngine.shutdown();
    window->shutdownDebugUi();
    rendererPtr->shutdownDebugUi();
    rendererPtr->shutdown();
}

void Application::run() {
    begin();
    while (running()) runFrame();
    end();
}

// --- control channel (ADR-0078) ---------------------------------------------

bool Application::enableControlChannel(
    std::function<std::unique_ptr<AppState>()> reloadFactory) {
    // RT_CONTROL=0 is the kill-switch; anything else (including unset) is on —
    // the channel is a dev tool's front door, and "Glenn's already-open viewer
    // is attachable" only works if attachability is the default.
    if (const char* env = std::getenv("RT_CONTROL"))
        if (env[0] == '0') return false;
    controlReloadFactory = std::move(reloadFactory);
    return controlChannel.initialize(ControlBackendMode::Socket);
}

void Application::pumpControlChannel() {
    ++frameCounter;
    controlChannel.drain(
        [this](const std::string& line) { return handleControlCommand(line); });
    // A watch ends with its connection: another client took the socket, or it closed.
    const uint64_t client = controlChannel.client();
    for (std::size_t i = eventWatches.size(); i-- > 0;) {
        if (eventWatches[i].client == client) continue;
        eventBus.unsubscribe(eventWatches[i].id);
        eventWatches.erase(eventWatches.begin() + static_cast<std::ptrdiff_t>(i));
    }
}

void Application::setDebugOverlay(bool on) {
    if (on == debugOverlayActive) return;
    if (on) {
        stateStack.pushState(std::make_unique<DebugOverlayState>(*window));
        debugOverlayActive = true;
    } else {
        stateStack.popState();
        debugOverlayActive = false;
    }
}

std::string Application::handleControlCommand(const std::string& line) {
    const ControlCommand cmd = parseControlCommand(line);
    // (A system that keeps island-wide counts for an answer counts only while its questions are being asked: it
    // knows through its ControlAnswers, ADR-0253 -- once a global telemetry.askedAt stamp here.)
    // Every verb is in the command table (application_commands.cpp, ADR-0253).
    return commandTable.run(cmd);
}

}  // namespace engine
