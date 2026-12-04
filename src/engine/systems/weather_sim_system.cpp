#include "weather_sim_system.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../scripting/wetness_lua.h"   // wetness.lua
#endif

#include "../components.h"     // TerrainLodConfig
#include "../weather_cycle.h"  // WeatherNow
#include "../wind.h"
#include "../../hash.h"
#include "../../log.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace engine {

namespace {
// how the ground fills and dries, and how materials look wet: wetness.lua's (ADR-0613/0614), the defaults without Lua
WetDrying wetDrying() {
#ifdef RT_ENABLE_SCRIPTING
    return wetBook().drying;
#else
    return WetDrying{};
#endif
}
PersonWetRules personWetRules() {
#ifdef RT_ENABLE_SCRIPTING
    const WetBook& b = wetBook();
    return PersonWetRules{b.personSoakMm, b.personDryIndoorsH, b.personDryOutdoorsH};
#else
    return PersonWetRules{};
#endif
}
Renderer::WetLook wetLook() {
#ifdef RT_ENABLE_SCRIPTING
    return wetBook().look;
#else
    return Renderer::WetLook{};
#endif
}

// the simulation's inputs now: the Wind, the weather's air, the sun's height by the clock (a sine of the hours from
// six: up by day, below by night -- the latitude's finer arc is the sky's, not the weather's)
WeatherSimInputs inputsNow(FrameContext& ctx) {
    WeatherSimInputs in;
    ctx.world.each<Wind>([&](Entity, Wind& w) {
        in.windX = static_cast<float>(w.dir.x);
        in.windZ = static_cast<float>(w.dir.z);
        in.windSpeed = static_cast<float>(w.speed);
    });
    ctx.world.each<WeatherNow>([&](Entity, WeatherNow& now) {
        in.weather.humidity = now.live.humidity;
        in.weather.inversion = now.live.inversion;
        in.weather.convection = now.live.convection;
        in.weather.lift = now.live.lift;
        in.weather.rainRate = now.live.rainRate;
        in.weather.rainCover = now.live.rainCover;
        in.air = now.air;   // (the drying's warmth, ADR-0613)
    });
    in.drying = wetDrying();
    const double hours = ctx.view.lighting.clockHours >= 0.0f ? ctx.view.lighting.clockHours : 14.0;
    in.sunUp = static_cast<float>(std::sin((hours - 6.0) * PI / 12.0));
    return in;
}

// which terrain the grid stands on: its seed, size and sea (0 without one). A grid begun before the terrain, or on one
// since replaced, begins again.
uint32_t terrainKeyOf(FrameContext& ctx) {
    const TerrainLodConfig* cfg = nullptr;
    ctx.world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) { if (!cfg) cfg = &c; });
    if (!cfg) return 0u;
    const float sea = static_cast<float>(cfg->params.seaLevel);
    uint32_t halfBits = 0, seaBits = 0;
    std::memcpy(&halfBits, &cfg->worldHalf, sizeof(halfBits));
    std::memcpy(&seaBits, &sea, sizeof(seaBits));
    return hashPair(hashPair(cfg->seed, halfBits), seaBits) | 1u;
}
}  // namespace

void WeatherSimSystem::begin(FrameContext& ctx) {
    HeightRaster terrain;
    double sea = -1e30;
    const TerrainLodConfig* cfg = nullptr;
    ctx.world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) { if (!cfg) cfg = &c; });
    if (cfg) {
        terrain = rasterizeTerrain(cfg->params, cfg->seed, std::max(static_cast<double>(cfg->worldHalf), 0.5 * kMinExtent), kGrid);
        sea = cfg->params.seaLevel;
    } else {
        // (no terrain: flat land, no sea, round the origin)
        terrain = rasterizeHeights([](double, double) { return 0.0; }, -0.5 * kMinExtent, -0.5 * kMinExtent, kMinExtent, 4);
    }
    sim_.init(terrain, sea, kGrid);
    LOG_INFO << "[weather] simulation over " << terrain.extent / 1000.0 << " km, " << kGrid << "^2 cells of "
             << sim_.cellSize() << " m" << (sea > -1e29 ? ", with its sea" : ", no sea");
    // settled before the first handover (from the weather now: any snap so far is in it; the level starts in its
    // weather's rain, no onset)
    const WeatherSimInputs in = inputsNow(ctx);
    rainFed_ = in.weather.rainRate;
    ctx.world.each<WeatherNow>([&](Entity, WeatherNow& now) { snapsSeen_ = now.snaps; });
    resettleOwed_ = false;
    pending_ = std::async(std::launch::async, [sim = std::move(sim_), in]() mutable {
        const auto t0 = std::chrono::steady_clock::now();
        sim.settle(in);
        LOG_INFO << "[weather] settled in "
                 << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
        std::shared_ptr<const WeatherSim> snapshot = std::make_shared<const WeatherSim>(sim);
        return Stepped{std::move(sim), std::move(snapshot)};
    });
    stepping_ = true;
    terrainKey_ = terrainKeyOf(ctx);
    begun_ = true;
}

void WeatherSimSystem::publish(FrameContext& ctx) {
    // THE ISLAND'S RAIN AND WARMTH ON THE WHOLE (ADR-0611): the means over the simulation's land, onto the weather now
    if (snapshot_ && snapshot_->ready()) {
        const WeatherSim& s = *snapshot_;
        ctx.world.each<WeatherNow>([&](Entity, WeatherNow& now) {
            double rain = 0.0, warm = 0.0;
            std::size_t n = 0;
            for (std::size_t k = 0; k < s.land().size(); ++k) {
                if (s.land()[k] < 0.5f) continue;
                rain += s.rain()[k];
                warm += temperatureHereC(now.air, s.cover()[k], s.height()[k]);
                ++n;
            }
            now.rainMmH = n ? static_cast<float>(rain / n) : 0.0f;
            now.temperatureC = n ? static_cast<float>(warm / n) : now.air.meanC + now.air.swingC;
            now.meansIn = n > 0;
        });
    }
    WeatherField f;
    f.sim = std::move(snapshot_);
    f.version = ++version_;
    if (!ctx.world.alive(fieldEntity_)) {
        fieldEntity_ = ctx.world.create();
        ctx.world.add<WeatherField>(fieldEntity_, f);
    } else if (WeatherField* w = ctx.world.get<WeatherField>(fieldEntity_)) {
        *w = f;
    }
}

void WeatherSimSystem::update(FrameContext& ctx) {
    // THE RAIN AND THE WETNESS AT THE CAMERA for the rain map and the wet shading (ADR-0612/0613): the last
    // handed-over field's, where the camera stands; and how materials look wet (wetness.lua, ADR-0614)
    {
        float rain = 0.0f, wet = 0.0f, puddle = 0.0f;
        ctx.world.each<WeatherField>([&](Entity, WeatherField& f) {
            if (!f.sim || !f.sim->ready()) return;
            rain = f.sim->rainAt(ctx.view.camera.position.x, ctx.view.camera.position.z);
            wet = f.sim->wetAt(ctx.view.camera.position.x, ctx.view.camera.position.z);
            puddle = f.sim->puddleAt(ctx.view.camera.position.x, ctx.view.camera.position.z);
        });
        ctx.renderer.rainAtCamera = ctx.renderer.rainForce >= 0.0f ? ctx.renderer.rainForce : rain;
        ctx.renderer.wetAtCamera = ctx.renderer.wetForce >= 0.0f ? ctx.renderer.wetForce : wet;
        // the puddles' own, slower fill (ADR-0634); held by the `wet` test hook as it was (from the wetness)
        ctx.renderer.puddleAtCamera = ctx.renderer.wetForce >= 0.0f
                                          ? std::clamp((ctx.renderer.wetForce - 0.8f) / 0.2f, 0.0f, 1.0f) : puddle;
        if (!lookGiven_) {
            ctx.renderer.wetLook = wetLook();
            lookGiven_ = true;
        }
        // THE PLAYER GETTING WET (ADR-0616): the people's rule (personWetAfter), on the player's own Wetness -- the rain
        // where they stand (the `rain` command's when it holds it), dry inside a vehicle or aboard one, covered when the
        // rain map last said so over their head
        const PersonWetRules rules = personWetRules();
        const double dt = std::clamp(ctx.frameDelta, 0.0, 0.25);
        ctx.world.each<Transform, CharacterController, ControlledBy>(
            [&](Entity e, Transform& t, CharacterController&, ControlledBy&) {
                Wetness* w = ctx.world.get<Wetness>(e);
                if (!w) {
                    if (rain <= 0.0f && ctx.renderer.rainForce <= 0.0f) return;   // (dry and never wet: nothing to keep)
                    ctx.world.add<Wetness>(e, Wetness{});
                    w = ctx.world.get<Wetness>(e);
                }
                float here = 0.0f;
                if (ctx.renderer.rainForce >= 0.0f) here = ctx.renderer.rainForce;
                else ctx.world.each<WeatherField>([&](Entity, WeatherField& f) {
                    if (f.sim && f.sim->ready()) here = f.sim->rainAt(t.position.x, t.position.z);
                });
                const bool inside = ctx.world.has<InVehicle>(e) || ctx.world.has<Passenger>(e);
                w->wet = personWetAfter(w->wet, here, inside, w->covered, dt, rules);
            });
    }
    if (!ctx.view.lighting.volumetricClouds.enabled) return;
    // (begun again on a new terrain, once the worker is home -- the step in flight belongs to the old grid)
    if (begun_ && !stepping_ && terrainKeyOf(ctx) != terrainKey_) {
        begun_ = false;
        gathered_ = 0.0;
    }
    if (!begun_) begin(ctx);
    // THE WEATHER SNAPPED (`weather storm now`, ADR-0634; #377): the field settles afresh from the new state's inputs,
    // as it did at the start -- the sky, the cloud deck and the rain are the storm's within a settle (seconds), not the
    // hours its humidity would take to drift there
    ctx.world.each<WeatherNow>([&](Entity, WeatherNow& now) {
        if (now.snaps != snapsSeen_) {
            snapsSeen_ = now.snaps;
            resettleOwed_ = true;
        }
    });
    // the weather's time: the day's clock where it runs, real time where it is held
    const double perSecond = ctx.view.lighting.clockHoursPerSecond > 0.0f ? ctx.view.lighting.clockHoursPerSecond * 3600.0 : 1.0;
    gathered_ += std::clamp(ctx.frameDelta, 0.0, 0.25) * perSecond;
    // THE RAIN BUILDING (ADR-0634): the rate fed rises toward the weather's over the onset, in the weather's time
    if (rainFed_ >= 0.0f) {
#ifdef RT_ENABLE_SCRIPTING
        const RainLook& rl = wetBook().rain;
#else
        static const RainLook rl;
#endif
        float target = rainFed_;
        ctx.world.each<WeatherNow>([&](Entity, WeatherNow& now) { target = now.live.rainRate; });
        rainFed_ = rainOnsetAfter(rainFed_, target, std::clamp(ctx.frameDelta, 0.0, 0.25) * perSecond, rl);
    }
    if (stepping_ && pending_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        Stepped done = pending_.get();
        sim_ = std::move(done.sim);
        snapshot_ = std::move(done.snapshot);
        stepping_ = false;
        publish(ctx);
    }
    if (!stepping_ && sim_.ready() && resettleOwed_) {
        resettleOwed_ = false;
        gathered_ = 0.0;
        WeatherSimInputs in = inputsNow(ctx);
        // (the clouds settle to the new state's at once; its rain builds from what falls now -- a storm starts as a
        //  drizzle, ADR-0634)
        if (rainFed_ >= 0.0f) in.weather.rainRate = rainFed_;
        pending_ = std::async(std::launch::async, [sim = std::move(sim_), in]() mutable {
            const auto t0 = std::chrono::steady_clock::now();
            sim.settleAir(in);   // (the air only: the ground keeps its water and wets as the rain falls)
            LOG_INFO << "[weather] settled afresh on a snap in "
                     << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
            std::shared_ptr<const WeatherSim> snapshot = std::make_shared<const WeatherSim>(sim);
            return Stepped{std::move(sim), std::move(snapshot)};
        });
        stepping_ = true;
    }
    if (!stepping_ && sim_.ready() && gathered_ >= kStepEvery) {
        WeatherSimInputs in = inputsNow(ctx);
        if (rainFed_ >= 0.0f) in.weather.rainRate = rainFed_;   // (the rain building, ADR-0634)
        in.dt = std::min(gathered_, 3600.0);   // (an hour at most at once: a long stall does not leap the sky)
        gathered_ = 0.0;
        pending_ = std::async(std::launch::async, [sim = std::move(sim_), in]() mutable {
            sim.step(in);
            std::shared_ptr<const WeatherSim> snapshot = std::make_shared<const WeatherSim>(sim);
            return Stepped{std::move(sim), std::move(snapshot)};
        });
        stepping_ = true;
    }
}

void WeatherSimSystem::onStop(FrameContext&) {
    if (stepping_) pending_.wait();
    stepping_ = false;
}

}  // namespace engine
