#include "playing_state.h"
#include "../systems/debug_overlay_system.h"
#include "../../renderer/window.h"
#include "../../log.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <typeinfo>
#include <vector>

#ifdef RT_ENABLE_IMGUI
#include <imgui.h>
#endif

namespace engine {

PlayingState::PlayingState(Window& window) : window(window) {}

void PlayingState::onEnter(FrameContext& ctx) {
    window.setCursorMode(CursorMode::Disabled);
    window.resetMouseDelta();
    for (auto& system : systems) system->onStart(ctx);
    DebugOverlaySystem::loadSettings(ctx);
}

void PlayingState::onExit(FrameContext& ctx) {
    for (auto& system : systems) system->onStop(ctx);
}

void PlayingState::onResume(FrameContext&) {
    window.setCursorMode(CursorMode::Disabled);
    window.resetMouseDelta();
}

void PlayingState::onEvent(const Event& event, FrameContext& ctx) {
    for (auto& system : systems) system->onEvent(event, ctx);
}

void PlayingState::update(FrameContext& ctx) {
    static const bool dumpStats = std::getenv("RT_DUMP_STATS") != nullptr;
    if (!dumpStats) {
        for (auto& system : systems) system->update(ctx);
        return;
    }
    static std::vector<double> ms, worst;   // worst: one frame's, so a job every N frames shows past its mean
    static int calls = 0;
    ms.resize(systems.size(), 0.0);
    worst.resize(systems.size(), 0.0);
    for (std::size_t i = 0; i < systems.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        systems[i]->update(ctx);
        const double t = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        ms[i] += t;
        worst[i] = std::max(worst[i], t);
        static const double spikeMs = std::getenv("RT_SPIKE_MS") ? std::atof(std::getenv("RT_SPIKE_MS")) : 16.0;   // as fixedUpdate's
        if (t > spikeMs) {
            const System& sys = *systems[i];
            LOG_INFO << "[stats] SPIKE update " << t << " ms  " << typeid(sys).name();
        }
    }
    if (++calls % 300 == 0) {
        for (std::size_t i = 0; i < systems.size(); ++i)
            if (ms[i] / calls > 0.05 || worst[i] > 2.0) {
                // Name the system through a reference, not `*systems[i]`:
                // typeid EVALUATES a polymorphic operand (it reads the vtable),
                // and a unique_ptr deref inside it reads as a side-effecting
                // expression. Same lookup, no warning.
                const System& sys = *systems[i];
                LOG_INFO << "[stats] update " << (ms[i] / calls) << " ms (worst " << worst[i] << ")  "
                         << typeid(sys).name();
            }
        std::fill(ms.begin(), ms.end(), 0.0);
        std::fill(worst.begin(), worst.end(), 0.0);
        calls = 0;
    }
}

void PlayingState::fixedUpdate(FrameContext& ctx) {
    // RT_DUMP_STATS: per-system fixed-step bill (typeid names), printed every
    // ~300 steps — the instrument that ends bottleneck guessing.
    static const bool dumpStats = std::getenv("RT_DUMP_STATS") != nullptr;
    if (!dumpStats) {
        for (auto& system : systems) system->fixedUpdate(ctx);
        return;
    }
    static std::vector<double> ms;
    static int calls = 0;
    ms.resize(systems.size(), 0.0);
    for (std::size_t i = 0; i < systems.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        systems[i]->fixedUpdate(ctx);
        const double one = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        ms[i] += one;
        // RT_SPIKE_MS=<ms> lowers the bar (default 16): a 10 ms bump every 2 s hides under 16
        static const double spikeMs = std::getenv("RT_SPIKE_MS") ? std::atof(std::getenv("RT_SPIKE_MS")) : 16.0;
        if (one > spikeMs) {   // a SPIKE: named now, not averaged away
            const System& sys = *systems[i];
            LOG_INFO << "[stats] SPIKE fixed " << one << " ms  " << typeid(sys).name();
        }
    }
    if (++calls % 300 == 0) {
        for (std::size_t i = 0; i < systems.size(); ++i)
            if (ms[i] / calls > 0.05) {
                const System& sys = *systems[i];   // see the update() note above
                LOG_INFO << "[stats] fixed " << (ms[i] / calls) << " ms  "
                         << typeid(sys).name();
            }
        std::fill(ms.begin(), ms.end(), 0.0);
        calls = 0;
    }
}

void PlayingState::render(FrameContext& ctx) {
    // RT_DUMP_STATS: each system's render(), as update's and fixedUpdate's are
    static const bool dumpStats = std::getenv("RT_DUMP_STATS") != nullptr;
    if (!dumpStats) {
        for (auto& system : systems) system->render(ctx);
    } else {
        static std::vector<double> ms;
        static int calls = 0;
        ms.resize(systems.size(), 0.0);
        for (std::size_t i = 0; i < systems.size(); ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            systems[i]->render(ctx);
            ms[i] += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        }
        if (++calls % 300 == 0) {
            for (std::size_t i = 0; i < systems.size(); ++i)
                if (ms[i] / calls > 0.05) {
                    const System& sys = *systems[i];   // see the update() note above
                    LOG_INFO << "[stats] render " << (ms[i] / calls) << " ms  " << typeid(sys).name();
                }
            std::fill(ms.begin(), ms.end(), 0.0);
            calls = 0;
        }
    }

#ifdef RT_ENABLE_IMGUI
    if (ctx.renderer.showHud) {
        ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(0.4f);
        ImGui::Begin("##hud", nullptr,
            ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize
            | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav
            | ImGuiWindowFlags_NoInputs);

        double fps = ctx.frameDelta > 0.0 ? 1.0 / ctx.frameDelta : 0.0;
        ImGui::Text("FPS: %.0f (%.2f ms)", fps, ctx.frameDelta * 1000.0);

        ImGui::Text("Entities: %zu", ctx.world.entityCount());

        const CameraState& cam = ctx.view.camera;
        ImGui::Text("Pos: %.1f, %.1f, %.1f",
                    cam.position.x, cam.position.y, cam.position.z);

        RenderStats rs = ctx.renderer.getRenderStats();
        // entitiesSubmitted counts submitted draws (instances included) and can
        // exceed the entity count — clamp so this never underflows to billions.
        const uint32_t totalEnts = static_cast<uint32_t>(ctx.world.entityCount());
        uint32_t culled =
            rs.entitiesSubmitted <= totalEnts ? totalEnts - rs.entitiesSubmitted : 0;
        ImGui::Text("Visible: %u  Culled: %u", rs.entitiesSubmitted, culled);
        ImGui::Text("Draws: %u (instanced: %u)", rs.drawCalls, rs.instancedDrawCalls);

        ImGui::End();
    }
#endif
}

}  // namespace engine
