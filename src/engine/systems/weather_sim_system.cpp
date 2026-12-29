#include "weather_sim_system.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../scripting/wetness_lua.h"   // wetness.lua
#endif

#include "../components.h"     // TerrainLodConfig
#include "../weather_cycle.h"  // WeatherNow, weatherTargets
#include "../sky/cloud_book.h"  // cloudBook().front (#377)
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
        in.weather.deck = now.live.deck;
        in.weather.mostCloud = now.live.mostCloud;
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
    WeatherSimInputs in = inputsNow(ctx);
    decorate(ctx, in);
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
    lastPublished_ = f.sim;   // (a front sweeps in over what was last handed over, #377)
    f.version = ++version_;
    if (!ctx.world.alive(fieldEntity_)) {
        fieldEntity_ = ctx.world.create();
        ctx.world.add<WeatherField>(fieldEntity_, f);
    } else if (WeatherField* w = ctx.world.get<WeatherField>(fieldEntity_)) {
        *w = f;
    }
}

void WeatherSimSystem::onStart(FrameContext& ctx) {
    // CLOUD AND RAIN HERE (ADR-0636): the panel's and the console's holds
    onCloud_ = ctx.events.listen<CloudHereRequest>([this](const CloudHereRequest& r) {
        cloudHere_ = r.cover < 0.0f ? -1.0f : std::clamp(r.cover, 0.0f, 1.0f);
        stepOwed_ = true;
    });
    onRain_ = ctx.events.listen<RainHereRequest>([this](const RainHereRequest& r) {
        rainHere_ = r.mmH < 0.0f ? -1.0f : r.mmH;
        stepOwed_ = true;
    });
}

// the rain's cap and the hold here, onto a step's inputs (ADR-0636): the disc round the camera, its cover the hold's
// or the cloud the held rain needs (a downpour brings its deck), whichever is the more
void WeatherSimSystem::decorate(FrameContext& ctx, WeatherSimInputs& in) const {
#ifdef RT_ENABLE_SCRIPTING
    in.rainCap = wetBook().rain;
#endif
    in.here.x = ctx.view.camera.position.x;
    in.here.z = ctx.view.camera.position.z;
    in.here.radius = in.rainCap.hereRadiusM;
    in.here.strength = hereStrength_;
    in.here.rainMmH = lastRain_;
    in.here.cover = std::max(lastCloud_, lastRain_ >= 0.0f ? cloudForRain(in.rainCap, lastRain_) : -1.0f);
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
        ctx.renderer.rainAtCamera = rain;   // (the field's, the `rain` hook's disc in it: ADR-0636)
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
        // (in the weather's seconds, the clock the ground soaks and dries by: #377 review 6)
        const double dt = std::clamp(ctx.frameDelta, 0.0, 0.25) *
                          (ctx.view.lighting.clockHoursPerSecond > 0.0f ? ctx.view.lighting.clockHoursPerSecond * 3600.0 : 1.0);
        ctx.world.each<Transform, CharacterController, ControlledBy>(
            [&](Entity e, Transform& t, CharacterController&, ControlledBy&) {
                Wetness* w = ctx.world.get<Wetness>(e);
                if (!w) {
                    if (rain <= 0.0f) return;   // (dry and never wet: nothing to keep)
                    ctx.world.add<Wetness>(e, Wetness{});
                    w = ctx.world.get<Wetness>(e);
                }
                float here = 0.0f;
                ctx.world.each<WeatherField>([&](Entity, WeatherField& f) {
                    if (f.sim && f.sim->ready()) here = f.sim->rainAt(t.position.x, t.position.z);
                });
                const bool inside = ctx.world.has<InVehicle>(e) || ctx.world.has<Passenger>(e);
                w->wet = personWetAfter(w->wet, here, inside, w->covered, dt, rules);
            });
    }
    // (the weather steps wherever there is weather -- not only under the volumetric deck: with the deck off its rain
    //  and wetness froze at the camera and the rain never ended. The deck only reads the field it hands over.)
    bool weather = false;
    ctx.world.each<WeatherNow>([&](Entity, WeatherNow&) { weather = true; });
    if (!weather) return;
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
        const int kind = now.active ? static_cast<int>(now.kind) : -2;
        if (now.snaps != snapsSeen_) {
            snapsSeen_ = now.snaps;
            resettleOwed_ = true;
            kindSeen_ = kind;
            // (a snap overtakes a front coming in: the field is the new state's at once)
            frontOwed_ = frontSettling_ = false;
            frontT_ = -1.0;
            frontFrom_.reset();
            frontTo_.reset();
        } else if (kindSeen_ == -100) {
            kindSeen_ = kind;
        } else if (kind != kindSeen_) {
            // EASED IN (#377): a front, the new state's weather sweeping over the grid in a few minutes
            kindSeen_ = kind;
            frontOwed_ = true;
        }
    });
    // the weather's time: the day's clock where it runs, real time where it is held
    const double perSecond = ctx.view.lighting.clockHoursPerSecond > 0.0f ? ctx.view.lighting.clockHoursPerSecond * 3600.0 : 1.0;
    gathered_ += std::clamp(ctx.frameDelta, 0.0, 0.25) * perSecond;
    // CLOUD AND RAIN HERE (ADR-0636): a hold takes at once; let go, it eases back to the weather's over the fade
    {
#ifdef RT_ENABLE_SCRIPTING
        const float fade = wetBook().rain.hereFadeS;
#else
        const float fade = RainLook{}.hereFadeS;
#endif
        if (cloudHere_ >= 0.0f || rainHere_ >= 0.0f) {
            lastCloud_ = cloudHere_;
            lastRain_ = rainHere_;
            hereStrength_ = 1.0f;
        } else if (hereStrength_ > 0.0f) {
            hereStrength_ = static_cast<float>(std::max(0.0, hereStrength_ - std::clamp(ctx.frameDelta, 0.0, 0.25) * perSecond / std::max(1.0f, fade)));
            if (hereStrength_ <= 0.0f) lastCloud_ = lastRain_ = -1.0f;
        }
        if (stepOwed_ && !stepping_) {   // (the field shows a new hold within a step, not the next 30 s)
            gathered_ = std::max(gathered_, kStepEvery);
            stepOwed_ = false;
        }
        WeatherHere status{cloudHere_, rainHere_, hereStrength_, 0.0f};
#ifdef RT_ENABLE_SCRIPTING
        status.radius = wetBook().rain.hereRadiusM;
#endif
        if (ctx.world.alive(fieldEntity_)) {
            if (WeatherHere* h = ctx.world.get<WeatherHere>(fieldEntity_)) *h = status;
            else ctx.world.add<WeatherHere>(fieldEntity_, status);
        }
    }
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
        stepping_ = false;
        if (frontSettling_) {   // (the front's own weather, settled: it sweeps in from here)
            frontSettling_ = false;
            frontTo_ = std::move(done.snapshot);
            frontFrom_ = lastPublished_;
            frontT_ = 0.0;
            frontPublishedT_ = -1.0;
        } else {
            snapshot_ = std::move(done.snapshot);
            publish(ctx);
        }
    }
    advanceFront(ctx, std::clamp(ctx.frameDelta, 0.0, 0.25) * perSecond);
    if (!stepping_ && sim_.ready() && frontOwed_ && !resettleOwed_ && frontT_ < 0.0) {
        // THE FRONT's WEATHER (#377): the new state's own targets (not the eased live values, half-way), settled on the
        // worker as a snap's are -- the air only, its rain the onset's drizzle (ADR-0634)
        frontOwed_ = false;
        WeatherSimInputs in = inputsNow(ctx);
        decorate(ctx, in);
        if (kindSeen_ >= 0) {
            const WeatherTargets t = weatherTargets(static_cast<WeatherKind>(kindSeen_));
            in.weather.humidity = t.humidity;
            in.weather.inversion = t.inversion;
            in.weather.convection = t.convection;
            in.weather.lift = t.lift;
            in.weather.rainRate = t.rainRate;
            in.weather.rainCover = t.rainCover;
            in.weather.deck = t.deck;
            in.weather.mostCloud = t.mostCloud;
        }
        if (rainFed_ >= 0.0f) in.weather.rainRate = std::min(in.weather.rainRate, std::max(rainFed_, 0.0f));
        frontWindX_ = in.windX;
        frontWindZ_ = in.windZ;
        gathered_ = 0.0;
        pending_ = std::async(std::launch::async, [sim = std::move(sim_), in]() mutable {
            const auto t0 = std::chrono::steady_clock::now();
            sim.settleAir(in);
            LOG_INFO << "[weather] a front's weather settled in "
                     << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
            std::shared_ptr<const WeatherSim> snapshot = std::make_shared<const WeatherSim>(sim);
            return Stepped{std::move(sim), std::move(snapshot)};
        });
        stepping_ = true;
        frontSettling_ = true;
    }
    if (!stepping_ && sim_.ready() && resettleOwed_ && !frontBlending_) {
        resettleOwed_ = false;
        gathered_ = 0.0;
        WeatherSimInputs in = inputsNow(ctx);
        decorate(ctx, in);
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
    if (!stepping_ && sim_.ready() && gathered_ >= kStepEvery && !inFront() && !frontOwed_) {
        WeatherSimInputs in = inputsNow(ctx);
        decorate(ctx, in);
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

// THE FRONT SWEEPING IN (#377): each half second of weather (and at its end) the old field with the new swept over it
// so far, blended on a worker and handed over as a step's is; at the end the new field whole, and the stepping resumes
void WeatherSimSystem::advanceFront(FrameContext& ctx, double weatherDt) {
    if (frontBlending_ && frontPending_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        snapshot_ = frontPending_.get();
        frontBlending_ = false;
        publish(ctx);
    }
    if (frontT_ < 0.0 || !frontTo_) return;
    const CloudBook::Front& F = cloudBook().front;
    frontT_ += weatherDt;
    const double progress = std::min(1.0, frontT_ / std::max(1e-3, static_cast<double>(F.seconds)));
    if (progress >= 1.0) {
        if (frontBlending_) return;   // (the last sweep handed over first)
        snapshot_ = frontTo_;
        publish(ctx);
        frontT_ = -1.0;
        frontFrom_.reset();
        frontTo_.reset();
        gathered_ = 0.0;
        return;
    }
    if (frontBlending_ || (frontPublishedT_ >= 0.0 && frontT_ - frontPublishedT_ < 0.5)) return;
    frontPublishedT_ = frontT_;
    if (!frontFrom_) {   // (nothing handed over yet: the new weather whole)
        frontT_ = F.seconds;
        return;
    }
    frontBlending_ = true;
    frontPending_ = std::async(std::launch::async, [from = frontFrom_, to = frontTo_, progress, wx = frontWindX_,
                                                    wz = frontWindZ_, edge = static_cast<double>(F.edgeM)]() {
        return std::make_shared<const WeatherSim>(WeatherSim::frontBetween(*from, *to, progress, wx, wz, edge));
    });
}

double WeatherSimSystem::frontProgress() const {
    if (frontT_ < 0.0) return frontSettling_ ? 0.0 : -1.0;
    return std::min(1.0, frontT_ / std::max(1e-3, static_cast<double>(cloudBook().front.seconds)));
}

void WeatherSimSystem::onStop(FrameContext&) {
    if (stepping_) pending_.wait();
    if (frontBlending_) frontPending_.wait();
    stepping_ = frontBlending_ = false;
}

}  // namespace engine
