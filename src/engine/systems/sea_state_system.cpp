#include "sea_state_system.h"

#include "../components.h"
#include "../sky/weather_sim.h"
#include "../weather_cycle.h"   // WeatherNow
#include "../../log.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>

namespace engine {

namespace {
// RT_WIND_TIME=<s> pins the sway, the clouds' drift and so the surf (every run's breakers in one place)
double pinnedWindTime() {
    static const double t = [] { const char* e = std::getenv("RT_WIND_TIME"); return e ? std::atof(e) : -1.0; }();
    return t;
}
constexpr double kMinSecondsForField = 10.0;   // (the simulated wind moves slowly; a bake is a fraction of a second)
constexpr int kOldTexFrames = 4;               // past the frames in flight
constexpr float kTurnDegrees = 10.0f, kSpeedStep = 1.0f;   // the one wind: rebaked when it turns or freshens this much
}  // namespace

void SeaStateSystem::update(FrameContext& ctx) {
    if (oldTexFrames_ > 0 && --oldTexFrames_ == 0 && oldTex_.valid()) {
        ctx.renderer.removeTexture(oldTex_);
        oldTex_ = {};
    }
    Renderable* sea = nullptr;
    const SeaSurface* surface = nullptr;
    ctx.world.each<SeaSurface>([&](Entity e, SeaSurface& s) {
        if (Renderable* r = ctx.world.get<Renderable>(e)) { sea = r; surface = &s; }
    });
    if (!sea || !surface || !surface->map) return;
    const SeaStateParams& p = surface->params;

    // THE SURF'S PHASE, at the island's wind
    const double period = surfPeriod(ctx.renderer.windSpeed, p);
    if (pinnedWindTime() >= 0.0) phase_ = pinnedWindTime() / period;
    else phase_ += std::clamp(ctx.frameDelta, 0.0, 0.25) / period;
    phase_ = std::fmod(phase_, 256.0);   // (each crest's noise is seeded by its count: 256 of them before one repeats)
    sea->material.seaSurfPhase = static_cast<float>(phase_);

    // THE BODY COLOUR BY THE SKY (ADR-0630): the weather now, as the sky has it (WeatherNow's eased state: its cloud
    // cover and its rain where the cloud is whole) -- not a second weather lookup
    {
        float cover = 0.22f, rain = 0.0f;
        bool any = false;
        ctx.world.each<WeatherNow>([&](Entity, WeatherNow& now) {
            if (!now.active) return;
            cover = now.live.coverage;
            rain = now.live.rainRate;
            any = true;
        });
        float col[3] = {surface->clearColor[0], surface->clearColor[1], surface->clearColor[2]};
        if (any) seaBodyColor(*surface, cover, rain, col);
        // the level's colour stays the albedo; the weather's rides as a tint over the whole of the water's palette (the
        // depth grading's teal shallows are mostly their own constants, and would stay holiday blue under a storm)
        for (int k = 0; k < 3; ++k) sea->material.seaTint[k] = col[k] / std::max(surface->clearColor[k], 1e-4f);
    }

    // THE STATE MAP: handed over when baked
    sinceBake_ += ctx.frameDelta;
    if (baking_ && pending_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        const std::vector<float> texels = pending_.get();
        baking_ = false;
        if (!texels.empty()) {
            const TextureHandle t = ctx.renderer.uploadTextureHDR(p.size, p.size, 4, texels.data());
            if (t.valid()) {
                sea->material.emissiveMap = t;
                if (oldTex_.valid()) ctx.renderer.removeTexture(oldTex_);
                oldTex_ = tex_;
                oldTexFrames_ = kOldTexFrames;
                tex_ = t;
            }
        }
    }
    if (baking_) return;
    std::shared_ptr<const WeatherSim> field;
    uint64_t version = 0;
    ctx.world.each<WeatherField>([&](Entity, WeatherField& f) {
        if (f.sim && f.sim->ready()) { field = f.sim; version = f.version; }
    });
    const float dx = ctx.renderer.windDir[0], dz = ctx.renderer.windDir[1], speed = ctx.renderer.windSpeed;
    bool stale;
    if (field) {
        stale = version != builtVersion_ && (builtVersion_ == ~uint64_t(0) || builtVersion_ == 0 || sinceBake_ > kMinSecondsForField);
    } else {
        const float turn = std::acos(std::clamp(dx * builtDir_[0] + dz * builtDir_[1], -1.0f, 1.0f)) * 57.29578f;
        stale = builtVersion_ != 0 || turn > kTurnDegrees || std::fabs(speed - builtSpeed_) > kSpeedStep;
    }
    if (!stale) return;
    WindField wind;
    if (field) {
        wind = [field](double x, double z, float& u, float& v) { field->windAt(x, z, u, v); };
    } else {
        const float l = std::max(std::hypot(dx, dz), 1e-6f);
        const float ux = dx / l * speed, uz = dz / l * speed;
        wind = [ux, uz](double, double, float& u, float& v) { u = ux; v = uz; };
    }
    const std::shared_ptr<const SeaMap> map = surface->map;
    pending_ = std::async(std::launch::async, [map, wind, p] {
        const auto t0 = std::chrono::steady_clock::now();
        std::vector<float> texels = bakeSeaState(*map, wind, p);
        LOG_INFO << "[sea] the sea state baked in "
                 << std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count() << " ms";
        return texels;
    });
    baking_ = true;
    sinceBake_ = 0.0;
    builtVersion_ = field ? version : 0;
    builtDir_[0] = dx;
    builtDir_[1] = dz;
    builtSpeed_ = speed;
}

void SeaStateSystem::onStop(FrameContext& ctx) {
    if (baking_) pending_.wait();
    baking_ = false;
    ctx.world.each<SeaSurface>([&](Entity e, SeaSurface&) {
        if (Renderable* r = ctx.world.get<Renderable>(e)) r->material.emissiveMap = {};
    });
    if (tex_.valid()) ctx.renderer.removeTexture(tex_);
    if (oldTex_.valid()) ctx.renderer.removeTexture(oldTex_);
    tex_ = oldTex_ = {};
}

}  // namespace engine
