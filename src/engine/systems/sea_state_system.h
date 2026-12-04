#ifndef RAYTRACER_ENGINE_SEA_STATE_SYSTEM_H
#define RAYTRACER_ENGINE_SEA_STATE_SYSTEM_H

#include "../system.h"
#include "../control/control_commands.h"
#include <string>
#include "../procgen/sea_state.h"
#include <future>
#include <memory>
#include <vector>

namespace engine {

// THE SEA'S STATE (ADR-0621), for the sea's shader. Each frame:
// - the SURF'S PHASE: the breakers' cycles, run on at the period the island's wind sets (surfPeriod), into the sea
//   material (seaSurfPhase). Integrated, not time / period: a period that changes would otherwise jump every crest;
// - the STATE MAP (procgen/sea_state.h): the wind over each part of the sea, how far it has blown over open water and
//   how developed the sea is -- baked on a worker from the weather's simulated wind (WeatherField) when it moves on,
//   or from the one wind when there is no simulation and that wind turns, and put in the sea material's emissive slot;
// - the BODY COLOUR (ADR-0630): the deep water's tint by the sky -- blue in sun, grey-green overcast, near black in a
//   storm -- from WeatherNow, into the sea material's albedo.
// - the WAVES (ADR-0632): the wave clock (the sim's time) into the sea material and the SeaSurface, and the baked
//   state map's texels kept on the SeaSurface for the CPU's height (seaSurfaceWaveAt);
// - `sea?`: the sea's height under the camera two ways -- the CPU's (what a swimmer rides) and the drawn one (the
//   depth the last frame drew at the centre of the screen) -- so a probe can check they agree.
class SeaStateSystem : public System {
public:
    void onStart(FrameContext& ctx) override;
    void update(FrameContext& ctx) override;
    void onStop(FrameContext& ctx) override;

private:
    ControlCommands::Binding seaCmd_;
    std::string seaAnswer_ = "none";
    double phase_ = 0.0;
    std::future<std::shared_ptr<const std::vector<float>>> pending_;
    bool baking_ = false;
    uint64_t builtVersion_ = ~uint64_t(0);   // the field's version baked (0: none, the one wind)
    float builtDir_[2] = {0.0f, 0.0f};
    float builtSpeed_ = -1.0f;
    double sinceBake_ = 1e9;
    TextureHandle tex_{}, oldTex_{};
    int oldTexFrames_ = 0;
};

}  // namespace engine

#endif
