#ifndef RAYTRACER_ENGINE_WEATHER_SIM_SYSTEM_H
#define RAYTRACER_ENGINE_WEATHER_SIM_SYSTEM_H

#include "../system.h"
#include "../sky/weather_sim.h"
#include "../properties.h"   // the requests' fields (ADR-0253)
#include <future>

namespace engine {

// CLOUD AND RAIN HERE (ADR-0636): the Weather panel's and the console's `cloud` / `rain` -- held over a disc round the
// camera in the simulation's own field, so the rain still follows the cloud (asking for rain past a sun shower brings
// the cloud it needs with it: a downpour never falls from a blue sky). < 0 lets go ("Back to the weather"): the disc
// eases back to the weather's over wetness.lua rain.here_fade_s.
struct CloudHereRequest {
    float cover = -1.0f;   // 0..1; < 0: back to the weather
};
inline void describeProperties(CloudHereRequest& r, PropertyVisitor& v) { v.field(FieldMeta("cover").range(-1, 1), r.cover); }
struct RainHereRequest {
    float mmH = -1.0f;     // mm an hour; < 0: back to the weather
};
inline void describeProperties(RainHereRequest& r, PropertyVisitor& v) { v.field(FieldMeta("mmH").range(-1, 200), r.mmH); }
// What is held here now (WeatherSimSystem, each frame: the panel's badge). < 0: not held; `strength` 0..1 (easing out)
struct WeatherHere {
    float cloud = -1.0f, rain = -1.0f, strength = 0.0f, radius = 0.0f;
};

// THE WEATHER SIMULATION, STEPPED (ADR-0390; sky/weather_sim.h). Once the level's terrain is known, a grid over it and
// its sea (at least 64 km); then, on a worker of its own, the simulation carried forward in the WEATHER's time (the
// day's clock: a fast day is a fast sky), by the world's Wind and WeatherNow (DayNightSystem) and the sun's height by
// the hour. Each finished step is handed over whole as the WeatherField (the weather map reads it). It begins settled:
// four hours run before the first handover, so a level opens on a sky that has formed.
class WeatherSimSystem : public System {
public:
    void onStart(FrameContext& ctx) override;
    void update(FrameContext& ctx) override;
    void onStop(FrameContext& ctx) override;

    static constexpr int kGrid = 256;
    static constexpr double kMinExtent = 64000.0;   // m: the grid at least this wide (the sea round a small level)
    static constexpr double kStepEvery = 30.0;      // weather seconds gathered before a step is run
    // a front coming in, 0..1 of its sweep (< 0: none; for the tests and the panel)
    double frontProgress() const;

private:
    void begin(FrameContext& ctx);
    void publish(FrameContext& ctx);

    // a step's result: the simulation to carry on, and its snapshot to hand over -- copied on the worker (a few MB:
    // not the main thread's to copy)
    struct Stepped {
        WeatherSim sim;
        std::shared_ptr<const WeatherSim> snapshot;
    };

    WeatherSim sim_;   // (moved to the worker while it steps)
    std::shared_ptr<const WeatherSim> snapshot_;   // the last step's, to publish
    std::future<Stepped> pending_;
    bool stepping_ = false;
    bool begun_ = false;
    // THE WEATHER SNAPPED (ADR-0634): the snap count last seen; a new one settles the field afresh from the new state's
    // inputs (on the worker, as at the start), owed until the worker is free
    uint32_t snapsSeen_ = 0;
    bool resettleOwed_ = false;
    // A FRONT COMING IN (#377: an eased storm showed nothing for minutes -- the field drifts at the weather's pace,
    // hours to settle): a state changed without a snap settles its own field on the worker, then sweeps it in over the
    // old one with the wind over clouds.lua front.seconds (WeatherSim::frontBetween); the stepping waits meanwhile
    int kindSeen_ = -100;               // the state last seen (-2: no weather; -100: none yet)
    bool frontOwed_ = false, frontSettling_ = false;
    double frontT_ = -1.0;              // weather seconds into the front (< 0: none)
    double frontPublishedT_ = -1.0;     // ...when its last sweep was handed over
    float frontWindX_ = 1.0f, frontWindZ_ = 0.0f;
    std::shared_ptr<const WeatherSim> frontFrom_, frontTo_, lastPublished_;
    std::future<std::shared_ptr<const WeatherSim>> frontPending_;
    bool frontBlending_ = false;
    bool inFront() const { return frontSettling_ || frontT_ >= 0.0; }
    void advanceFront(FrameContext& ctx, double weatherDt);
    // THE RAIN BUILDING (ADR-0634): the rate fed to the simulation, rising to the weather's over the onset (wetness.lua
    // rain.onset_s): a storm's rain starts as a drizzle; < 0 until the first settle (the level starts in its weather)
    float rainFed_ = -1.0f;
    // CLOUD AND RAIN HERE (ADR-0636): what the requests hold (< 0: not), what was last held (while it eases out), its
    // strength, and a step owed when a hold changes (the field shows it within a step, not the next 30 s)
    void decorate(FrameContext& ctx, WeatherSimInputs& in) const;
    float cloudHere_ = -1.0f, rainHere_ = -1.0f, lastCloud_ = -1.0f, lastRain_ = -1.0f, hereStrength_ = 0.0f;
    bool stepOwed_ = false;
    EventBus::Subscription onCloud_, onRain_;
    bool lookGiven_ = false;   // wetness.lua's look handed to the renderer (ADR-0614)
    uint32_t terrainKey_ = 0;   // the terrain the grid was begun on (0: none, flat land)
    double gathered_ = 0.0;   // weather seconds not yet stepped
    Entity fieldEntity_{};
    uint64_t version_ = 0;
};

}  // namespace engine

#endif
