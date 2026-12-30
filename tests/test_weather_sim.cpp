// THE WEATHER, SIMULATED (ADR-0390; engine/sky/weather_sim.h) on a made island in a made sea -- held to what NASA's
// afternoon views of real islands show (CREDITS.md): fair-weather cumulus over the sunlit land, the sea round it clear,
// a summit above the inversion clear, cloud carried downwind; by night the land clears; an overcast closes over the
// sea too.
#include "test_framework.h"
#include "../src/engine/procgen/noise.h"

#include "../src/engine/sky/weather_sim.h"
#include "../src/engine/sky/cloud_map.h"
#include "../src/engine/scripting/clouds_lua.h"
#include "../src/engine/weather_cycle.h"   // weatherTargets, WeatherNow
#include "../src/engine/asset_manager.h"
#include "../src/engine/frame_stats.h"
#include "../src/engine/mesh_uploader.h"
#include "../src/engine/system.h"
#include "../src/engine/control/control_commands.h"
#include "../src/engine/systems/weather_sim_system.h"
#include "../src/renderer/renderer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

using namespace engine;

namespace {
// 64 km of sea (-50 m) round a low island (a 12 km cone to 1400 m, at the origin) and a small high one (a 3.5 km cone
// to 3000 m, 18 km north: above a 2000 m inversion)
HeightRaster madeWorld() {
    return rasterizeHeights(
        [](double x, double z) {
            const double low = 1400.0 * std::max(0.0, 1.0 - std::hypot(x, z) / 12000.0) - 50.0 * (std::hypot(x, z) > 12000.0);
            const double high = 3050.0 * std::max(0.0, 1.0 - std::hypot(x, z + 18000.0) / 3500.0);
            return std::max({low, high - 50.0, -50.0});
        },
        -32000.0, -32000.0, 64000.0, 256);
}
WeatherSimInputs fairAfternoon() {
    WeatherSimInputs in;
    in.windX = 1.0f;   // the trade wind blows east (+x)
    in.windZ = 0.0f;
    in.windSpeed = 6.0f;
    in.sunUp = 0.9f;
    return in;
}
// the mean cover over the cells a predicate picks
template <class F>
float meanCover(const WeatherSim& s, F&& pick) {
    double sum = 0.0;
    int n = 0;
    for (int j = 0; j < s.size(); ++j)
        for (int i = 0; i < s.size(); ++i) {
            const double x = s.originX() + (i + 0.5) * s.cellSize(), z = s.originZ() + (j + 0.5) * s.cellSize();
            if (!pick(x, z)) continue;
            sum += s.cover()[static_cast<std::size_t>(j) * s.size() + i];
            ++n;
        }
    return n > 0 ? static_cast<float>(sum / n) : 0.0f;
}
}  // namespace

TEST_CASE(weather_sim_fair_afternoon_clouds_the_land_not_the_sea) {
    WeatherSim s;
    s.init(madeWorld(), 0.0, 256);
    s.settle(fairAfternoon());
    const float land = meanCover(s, [](double x, double z) { return std::hypot(x, z) < 10000.0; });
    const float seaUpwind = meanCover(s, [](double x, double z) { return x < -20000.0 && std::fabs(z) < 8000.0; });
    const float seaDownwind = meanCover(s, [](double x, double z) { return x > 14000.0 && x < 22000.0 && std::fabs(z) < 6000.0; });
    const float summit = s.coverAt(0.0, -18000.0);
    for (float c : s.cover()) CHECK(c >= 0.0f && c <= 1.0f && std::isfinite(c));
    CHECK(land > 0.25f && land < 0.55f);   // about a third of Puerto Rico's land under cumulus on a fair afternoon
    CHECK(seaUpwind < 0.05f);         // ...its sea upwind nearly clear
    CHECK(seaDownwind > seaUpwind);   // ...cloud carried off downwind
    CHECK(summit < 0.1f);             // a summit above the inversion stands clear (Mauna Kea)
}

TEST_CASE(weather_sim_the_land_clears_by_night) {
    WeatherSim day, night;
    day.init(madeWorld(), 0.0, 128);
    night.init(madeWorld(), 0.0, 128);
    WeatherSimInputs in = fairAfternoon();
    day.settle(in);
    in.sunUp = -0.4f;
    night.settle(in);
    auto onLand = [](double x, double z) { return std::hypot(x, z) < 10000.0; };
    CHECK(meanCover(night, onLand) < 0.5f * meanCover(day, onLand));
}

// CLEAR IS CLEAR (ADR-0809): neither the sun on the land nor a mountain in the wind makes a cloud
TEST_CASE(weather_sim_a_clear_day_has_no_cloud) {
    const WeatherTargets clear = weatherTargets(WeatherKind::Clear);
    for (float sunUp : {-0.4f, 0.1f, 0.9f}) {
        WeatherSim s;
        s.init(madeWorld(), 0.0, 128);
        WeatherSimInputs in = fairAfternoon();
        in.sunUp = sunUp;
        in.weather.humidity = clear.humidity;
        in.weather.inversion = clear.inversion;
        in.weather.convection = clear.convection;
        in.weather.lift = clear.lift;
        in.weather.mostCloud = clear.mostCloud;
        s.settle(in);
        CHECK(meanCover(s, [](double, double) { return true; }) == 0.0f);
    }
}

TEST_CASE(weather_sim_an_overcast_closes_over_the_sea) {
    WeatherSim s;
    s.init(madeWorld(), 0.0, 128);
    WeatherSimInputs in = fairAfternoon();
    in.weather.humidity = 0.92f;
    in.weather.lift = 0.35f;
    in.weather.convection = 0.3f;
    s.settle(in);
    const float sea = meanCover(s, [](double x, double) { return x < -20000.0; });
    CHECK(sea > 0.6f);
}

TEST_CASE(weather_sim_places_the_maps_clouds_over_the_land) {
    // the weather map baked from the simulated field alone (ADR-0390): its cells over the island, the sea upwind clear --
    // and with a fair day's own cover (ADR-0813) the sea has that
    auto sim = std::make_shared<WeatherSim>();
    sim->init(madeWorld(), 0.0, 128);
    sim->settle(fairAfternoon());
    CloudBook book = cloudBook();
    CHECK(book.loaded);
    book.mapExtent = 64000.0f;
    book.mapSize = 512;
    CloudMapInputs in;
    in.coverage = 0.0f;
    in.typeLo = 0.47f;
    in.typeHi = 0.75f;
    in.field = sim;
    in.fieldVersion = 1;
    CloudMapImage m;
    bakeCloudMap(book, in, m);
    auto coverIn = [&](double x0, double x1, double z0, double z1) {
        double sum = 0.0;
        int n = 0;
        for (int j = 0; j < m.size; ++j)
            for (int i = 0; i < m.size; ++i) {
                const double x = m.originX + (i + 0.5) * m.extent / m.size, z = m.originZ + (j + 0.5) * m.extent / m.size;
                if (x < x0 || x > x1 || z < z0 || z > z1) continue;
                sum += m.rgba[(static_cast<std::size_t>(j) * m.size + i) * 4] >= 128 ? 1.0 : 0.0;
                ++n;
            }
        return n > 0 ? sum / n : 0.0;
    };
    const double island = coverIn(-8000.0, 8000.0, -8000.0, 8000.0);
    const double seaUpwind = coverIn(-30000.0, -18000.0, -8000.0, 8000.0);
    CHECK(island > 0.15);
    CHECK(seaUpwind < 0.03);

    // A FAIR SKY KEEPS ITS CLOUDS WHEN THE SIMULATION TAKES OVER (ADR-0813): over the open sea the very clouds the map
    // began with, over the island no fewer than the simulation's
    in.coverage = weatherTargets(WeatherKind::Fair).coverage;
    bakeCloudMap(book, in, m);
    const CloudMapImage settled = m;
    CHECK(coverIn(-8000.0, 8000.0, -8000.0, 8000.0) > 0.9 * island);
    in.field = nullptr;
    bakeCloudMap(book, in, m);
    int differ = 0, clouded = 0, sea = 0;
    for (int j = 0; j < m.size; ++j)
        for (int i = 0; i < m.size; ++i) {
            const double x = m.originX + (i + 0.5) * m.extent / m.size, z = m.originZ + (j + 0.5) * m.extent / m.size;
            if (x > -20000.0 || std::fabs(z) > 24000.0) continue;
            const std::size_t at = (static_cast<std::size_t>(j) * m.size + i) * 4;
            ++sea;
            clouded += settled.rgba[at] >= 128;
            differ += std::abs(settled.rgba[at] - m.rgba[at]) > 8;
        }
    std::printf("    open sea: %.1f%% clouded, %.1f%% unlike the first map\n", 100.0 * clouded / sea, 100.0 * differ / sea);
    CHECK(clouded > 0);
    CHECK(differ < 0.05 * sea);
}

// THE RAIN (ADR-0611): none on a fair afternoon; a stormy one rains where its cloud is thick, more over the land than
// the clear sea upwind, and nowhere more than the weather's rate; the rain dries the air it falls from.
TEST_CASE(weather_sim_rains_out_of_thick_cloud_and_not_on_a_fair_day) {
    WeatherSim fair, storm, stormDry;
    fair.init(madeWorld(), 0.0, 128);
    fair.settle(fairAfternoon());
    float most = 0.0f;
    for (float r : fair.rain()) most = std::max(most, r);
    CHECK(most == 0.0f);
    WeatherSimInputs in = fairAfternoon();
    in.weather.humidity = 0.95f;
    in.weather.lift = 0.20f;
    in.weather.convection = 1.6f;
    in.weather.inversion = 9000.0f;
    in.weather.rainRate = 10.0f;
    in.weather.rainCover = 0.6f;
    storm.init(madeWorld(), 0.0, 128);
    storm.settle(in);
    WeatherSimInputs noRain = in;
    noRain.weather.rainRate = 0.0f;
    stormDry.init(madeWorld(), 0.0, 128);
    stormDry.settle(noRain);
    double rainLand = 0, rainSea = 0, q = 0, qDry = 0;
    int nLand = 0, nSea = 0;
    float wettest = 0.0f;
    for (int j = 0; j < storm.size(); ++j)
        for (int i = 0; i < storm.size(); ++i) {
            const double x = storm.originX() + (i + 0.5) * storm.cellSize(), z = storm.originZ() + (j + 0.5) * storm.cellSize();
            const std::size_t k = static_cast<std::size_t>(j) * storm.size() + i;
            wettest = std::max(wettest, storm.rain()[k]);
            q += storm.humidity()[k];
            qDry += stormDry.humidity()[k];
            if (std::hypot(x, z) < 10000.0) { rainLand += storm.rain()[k]; ++nLand; }
            if (x < -20000.0 && std::fabs(z) < 8000.0) { rainSea += storm.rain()[k]; ++nSea; }
        }
    std::printf("    [rain] storm: land %.2f mm/h, sea upwind %.2f, wettest %.2f; humidity %.4f against %.4f without rain\n",
                rainLand / std::max(1, nLand), rainSea / std::max(1, nSea), wettest, q, qDry);
    CHECK(rainLand / std::max(1, nLand) > 0.5);
    CHECK(rainLand / std::max(1, nLand) > rainSea / std::max(1, nSea));
    CHECK(wettest <= 10.0f + 1e-4f);
    CHECK(q < qDry);   // (rain takes its water out of the air)
}

// THE AIR TEMPERATURE (ADR-0611; weather_cycle.h): warmer in the afternoon than before dawn and in summer than winter;
// a cloudy night cooler than the mean by less than a clear one; 6.5 C colder a kilometre up; the wind chilling only cold
// air.
TEST_CASE(air_temperature_follows_the_hour_the_season_the_cloud_and_the_height) {
    const WeatherClimate c;   // summer 22, winter 10, a day's range of 8
    const AirTemperature afternoon = airTemperature(c, 196, 40.0, 15.0), dawn = airTemperature(c, 196, 40.0, 3.0);
    const AirTemperature winter = airTemperature(c, 15, 40.0, 15.0), south = airTemperature(c, 15, -35.0, 15.0);
    CHECK(afternoon.meanC + afternoon.swingC > dawn.meanC + dawn.swingC);
    CHECK(std::fabs(afternoon.swingC - 4.0f) < 1e-4f && std::fabs(dawn.swingC + 4.0f) < 1e-4f);
    CHECK(afternoon.meanC > winter.meanC + 10.0f);
    CHECK(south.meanC > winter.meanC + 10.0f);   // (January is the south's summer)
    const float clearNight = temperatureHereC(dawn, 0.0f, 0.0f), cloudyNight = temperatureHereC(dawn, 1.0f, 0.0f);
    CHECK(cloudyNight > clearNight && cloudyNight < dawn.meanC);
    CHECK(std::fabs(temperatureHereC(afternoon, 0.0f, 1000.0f) - (temperatureHereC(afternoon, 0.0f, 0.0f) - 6.5f)) < 1e-3f);
    CHECK(feelsLikeC(20.0f, 15.0f) == 20.0f);                       // warm air: no chill
    CHECK(feelsLikeC(0.0f, 10.0f) < -5.0f);                         // 0 C in a 36 km/h wind feels like about -6
    CHECK(feelsLikeC(0.0f, 1.0f) == 0.0f);                          // ...still air: no chill
    // THE HEAT INDEX (ADR-0728): 32 C at 70% feels like ~41 C (the NWS table: 90 F at 70% is 106 F); dry air hardly
    // more than itself; below 26.7 C the air as it is; a humidity not known, no heat index
    CHECK(std::fabs(feelsLikeC(32.0f, 0.0f, 0.70f) - 41.0f) < 1.0f);
    CHECK(feelsLikeC(32.0f, 0.0f, 0.15f) < 32.5f);
    CHECK(feelsLikeC(24.0f, 0.0f, 0.90f) == 24.0f);
    CHECK(feelsLikeC(32.0f, 0.0f) == 32.0f);
}

// A SNAP SETTLES THE FIELD AFRESH (ADR-0634; #377): `weather storm now` used to leave the simulation drifting from a
// fair sky toward the storm's for hours of weather time -- a blue sky and dry streets "in a storm". Now the system
// settles the field again from the storm's inputs, as at the start: the same steady state a storm settled from scratch
// reaches, from a field that was fair.
TEST_CASE(weather_sim_a_snap_to_a_storm_settles_the_field_afresh) {
    WeatherSimInputs storm = fairAfternoon();
    storm.weather.humidity = 0.95f;
    storm.weather.lift = 0.20f;
    storm.weather.convection = 1.6f;
    storm.weather.inversion = 9000.0f;
    storm.weather.rainRate = 10.0f;
    storm.weather.rainCover = 0.6f;
    auto landRainAndCover = [](const WeatherSim& s, double& rain, double& cover) {
        rain = cover = 0.0;
        int n = 0;
        for (int j = 0; j < s.size(); ++j)
            for (int i = 0; i < s.size(); ++i) {
                const double x = s.originX() + (i + 0.5) * s.cellSize(), z = s.originZ() + (j + 0.5) * s.cellSize();
                if (std::hypot(x, z) >= 10000.0) continue;
                const std::size_t k = static_cast<std::size_t>(j) * s.size() + i;
                rain += s.rain()[k];
                cover += s.cover()[k];
                ++n;
            }
        rain /= std::max(1, n);
        cover /= std::max(1, n);
    };
    // a fair afternoon, settled; then the storm's inputs for ten minutes of weather (as the drift was): partway there
    WeatherSim drifting;
    drifting.init(madeWorld(), 0.0, 128);
    drifting.settle(fairAfternoon());
    WeatherSim snapped = drifting;
    WeatherSimInputs tenMinutes = storm;
    tenMinutes.dt = 600.0;
    drifting.step(tenMinutes);
    // ...against the same fair field settled afresh from the storm's inputs (what a snap does now), and a storm settled
    // from nothing
    snapped.settleAir(storm);
    WeatherSim fresh;
    fresh.init(madeWorld(), 0.0, 128);
    fresh.settle(storm);
    double rD, cD, rS, cS, rF, cF;
    landRainAndCover(drifting, rD, cD);
    landRainAndCover(snapped, rS, cS);
    landRainAndCover(fresh, rF, cF);
    std::printf("    [snap] over the land: drifting 10 min rain %.2f mm/h cover %.2f; settled afresh %.2f, %.2f; a fresh "
                "storm %.2f, %.2f\n", rD, cD, rS, cS, rF, cF);
    CHECK(rS > 0.5);                                   // it rains, at once
    CHECK(rS > 1.5 * rD + 0.1);                        // ...clearly more than the drift had brought
    CHECK(cS > cD + 0.1);                              // under the storm's thicker cloud
    CHECK(std::fabs(rS - rF) < 0.25 * rF + 0.05);     // the storm's own steady state, whatever it settled from
    CHECK(std::fabs(cS - cF) < 0.1);
    // ...and the ground keeps its water: hours of settling do not soak the street at once (it wets as the rain falls)
    float wettest = 0.0f;
    for (float w : snapped.wet()) wettest = std::max(wettest, w);
    CHECK(wettest == 0.0f);
}

// RAIN FOLLOWS THE CLOUD OVERHEAD (ADR-0636; Glenn: no downpour under a sunny sky): the cap is a sun shower under thin
// cloud and grows only under thick; the field never rains past the cloud over a cell; and rain held round a point (the
// `rain` hook, the Weather panel) brings the cloud it needs, then eases back to the weather's when let go.
TEST_CASE(weather_sim_rain_follows_the_cloud_overhead) {
    const RainLook look;
    CHECK(rainCapByCloud(look, 0.0f) == look.sunShowerMmH);
    CHECK(rainCapByCloud(look, look.thickFrom) == look.sunShowerMmH);
    CHECK(rainCapByCloud(look, look.thickFull) == look.heaviestMmH);
    CHECK(rainCapByCloud(look, 0.6f) < rainCapByCloud(look, 0.75f));
    CHECK(cloudForRain(look, 0.5f) == 0.0f);                              // a sun shower needs no cloud
    const float c40 = cloudForRain(look, 40.0f);
    CHECK(c40 > look.thickFrom && c40 < look.thickFull);
    CHECK(std::fabs(rainCapByCloud(look, c40) - 40.0f) < 0.1f);          // the inverse

    // a storm's inputs, settled: no cell rains past its cloud's cap
    WeatherSimInputs storm = fairAfternoon();
    storm.weather.humidity = 0.95f;
    storm.weather.lift = 0.20f;
    storm.weather.convection = 1.6f;
    storm.weather.inversion = 9000.0f;
    storm.weather.rainRate = 60.0f;
    storm.weather.rainCover = 0.3f;   // (rain from thinner cloud than the cap allows: the cap must hold it)
    WeatherSim s;
    s.init(madeWorld(), 0.0, 128);
    s.settle(storm);
    int over = 0, raining = 0;
    for (std::size_t k = 0; k < s.rain().size(); ++k) {
        if (s.rain()[k] > 0.05f) ++raining;
        if (s.rain()[k] > rainCapByCloud(look, s.cover()[k]) + 1e-3f) ++over;
    }
    std::printf("    [cap] %d cells raining, %d past their cloud's cap\n", raining, over);
    CHECK(raining > 0);
    CHECK(over == 0);

    // a fair afternoon, then 40 mm/h held round a point: the rain there is 40 and the cloud over it thick enough
    WeatherSim fair;
    fair.init(madeWorld(), 0.0, 128);
    fair.settle(fairAfternoon());
    // (at the clearest cell within 10 km of the middle: the cloud has to come)
    double hx = 0.0, hz = 0.0;
    float clearest = 2.0f;
    for (int j = 0; j < fair.size(); ++j)
        for (int i = 0; i < fair.size(); ++i) {
            const double x = fair.originX() + (i + 0.5) * fair.cellSize(), z = fair.originZ() + (j + 0.5) * fair.cellSize();
            if (std::hypot(x, z) >= 10000.0) continue;
            const float c = fair.cover()[static_cast<std::size_t>(j) * fair.size() + i];
            if (c < clearest) { clearest = c; hx = x; hz = z; }
        }
    const float coverBefore = fair.coverAt(hx, hz), rainBefore = fair.rainAt(hx, hz);
    WeatherSimInputs held = fairAfternoon();
    held.here.x = hx;
    held.here.z = hz;
    held.here.radius = look.hereRadiusM;
    held.here.rainMmH = 40.0f;
    held.here.cover = cloudForRain(look, 40.0f);
    held.here.strength = 1.0f;
    held.dt = 30.0;   // (one of the system's steps)
    fair.step(held);
    const float coverHeld = fair.coverAt(hx, hz), rainHeld = fair.rainAt(hx, hz);
    const float rainFar = fair.rainAt(hx + 6.0 * look.hereRadiusM, hz);
    std::printf("    [here] before: rain %.2f cover %.2f; held 40: rain %.2f cover %.2f; 9 km off rain %.2f\n", rainBefore,
                coverBefore, rainHeld, coverHeld, rainFar);
    CHECK(rainBefore < 1.0f);
    CHECK(coverBefore < held.here.cover - 0.1f);                          // (clear enough that the cloud must come)
    CHECK(std::fabs(rainHeld - 40.0f) < 2.0f);                           // the rain held, from the field
    CHECK(coverHeld >= held.here.cover - 0.02f);                          // ...under the cloud it needs
    CHECK(rainFar < 1.0f);                                                // only round the point

    // let go at half strength (easing out): the rain there sits between the weather's and the held
    held.here.strength = 0.5f;
    fair.step(held);
    const float rainHalf = fair.rainAt(hx, hz);
    held.here.strength = 0.0f;
    fair.step(held);
    const float rainGone = fair.rainAt(hx, hz);
    std::printf("    [here] easing out: half %.2f, let go %.2f\n", rainHalf, rainGone);
    CHECK(rainHalf > 5.0f && rainHalf < 38.0f);
    CHECK(rainGone < rainHalf);
}

// A STORM SNAPPED IS A GREY CLOSED SKY AT ANY HOUR (ADR-0637; Glenn, 2026-12-04: "it doesn't seem to work" -- a storm at
// 7:48 on the island's coast settled to fair cumulus): clouds.lua's storm, snapped from a fair afternoon at its first
// drizzle (the onset), at a high sun, a low morning sun and by night -- the cover over the land and the sea is the
// front's deck, the weather map closes its base over nearly all of both at once, and it rains over the land by night too.
namespace {
void closesTheSkyAtAnyHour(WeatherKind kind) {
    CHECK(cloudBook().loaded);
    const WeatherTargets t = weatherTargets(kind);
    CHECK(t.deck >= 0.85f);
    CloudBook book = cloudBook();
    book.mapExtent = 64000.0f;
    book.mapSize = 256;
    const RainLook look;
    for (float sun : {0.9f, 0.3f, -0.5f}) {
        WeatherSimInputs s = fairAfternoon();
        s.sunUp = sun;
        s.weather.humidity = t.humidity;
        s.weather.inversion = t.inversion;
        s.weather.convection = t.convection;
        s.weather.lift = t.lift;
        s.weather.rainCover = t.rainCover;
        s.weather.deck = t.deck;
        s.weather.rainRate = t.rainRate * 0.05f;   // (the onset's first drizzle: what a snap re-settles with)
        auto sim = std::make_shared<WeatherSim>();
        sim->init(madeWorld(), 0.0, 128);
        sim->settle(fairAfternoon());
        sim->settleAir(s);
        // ...then a step at the storm's full rate: it rains over the land
        WeatherSimInputs full = s;
        full.weather.rainRate = t.rainRate;
        full.dt = 30.0;
        WeatherSim rained = *sim;
        rained.step(full);
        const auto isLand = [](double x, double z) { return std::hypot(x, z) < 10000.0; };
        const auto isSea = [](double x, double z) {
            return std::fabs(x) < 26000.0 && std::fabs(z) < 26000.0 && std::hypot(x, z) > 14000.0 && std::hypot(x, z + 18000.0) > 5000.0;
        };
        const float land = meanCover(*sim, isLand), sea = meanCover(*sim, isSea);
        double rainLand = 0.0;
        int nLand = 0;
        for (int j = 0; j < rained.size(); ++j)
            for (int i = 0; i < rained.size(); ++i) {
                const double x = rained.originX() + (i + 0.5) * rained.cellSize(), z = rained.originZ() + (j + 0.5) * rained.cellSize();
                if (!isLand(x, z)) continue;
                rainLand += rained.rain()[static_cast<std::size_t>(j) * rained.size() + i];
                ++nLand;
            }
        rainLand /= std::max(1, nLand);
        // the map, as CloudMapSystem bakes it under the storm's rain
        CloudMapInputs in;
        in.typeLo = t.typeLo;
        in.typeHi = t.typeHi;
        in.coverage = t.coverage;
        in.field = sim;
        in.fieldVersion = 1;
        in.rainMmH = t.rainRate;
        in.sunShowerMmH = look.sunShowerMmH;
        in.thickFrom = look.thickFrom;
        in.thickFull = look.thickFull;
        CloudMapImage m;
        bakeCloudMap(book, in, m);
        int closedLand = 0, allLand = 0, closedSea = 0, allSea = 0;
        for (int j = 0; j < m.size; ++j)
            for (int i = 0; i < m.size; ++i) {
                const double x = m.originX + (i + 0.5) * m.extent / m.size, z = m.originZ + (j + 0.5) * m.extent / m.size;
                const bool closed = m.rgba[(static_cast<std::size_t>(j) * m.size + i) * 4] >= 230;
                if (isLand(x, z)) { ++allLand; closedLand += closed; }
                else if (isSea(x, z)) { ++allSea; closedSea += closed; }
            }
        const float shareLand = static_cast<float>(closedLand) / std::max(1, allLand);
        const float shareSea = static_cast<float>(closedSea) / std::max(1, allSea);
        std::printf("    [%s] sunUp %+.1f: cover land %.2f sea %.2f; base closed over %.0f%% of the land, %.0f%% of the sea; "
                    "rain over the land at the full rate %.1f mm/h\n", weatherKindName(kind), sun, land, sea, 100.0f * shareLand, 100.0f * shareSea, rainLand);
        CHECK(land >= 0.85f && sea >= 0.85f);
        CHECK(shareLand >= 0.9f && shareSea >= 0.9f);
        CHECK(rainLand > 0.25 * t.rainRate);
        CHECK(rainLand <= t.rainRate + 1e-3);   // (no more than the state's own: an overcast's drizzle stays a drizzle)
    }
}
}  // namespace

TEST_CASE(weather_sim_a_storm_closes_the_sky_over_land_and_sea_at_any_hour) { closesTheSkyAtAnyHour(WeatherKind::Storm); }
// ...and an overcast is a grey sheet by definition (ADR-0637 follow-up), its rain no more than its own drizzle
TEST_CASE(weather_sim_an_overcast_closes_the_sky_over_land_and_sea_at_any_hour) { closesTheSkyAtAnyHour(WeatherKind::Overcast); }

// THE MAP BAKES A STORM QUICKLY (#385): under a front's deck every square holds the most cells and
// the bake went from 0.6 s to 4+ s in Glenn's viewer (6.1 s here against 0.3 s); cells that cannot change a texel are
// now skipped before their noise, their radius, or (a square at a time) their rolls -- the same bytes either way.
// Measured against a fixed piece of work on the same machine, sixteen noise reads a texel. (It was four times the fair
// day's bake, until ADR-0796 made that one ten times faster and a storm merely quicker than a fair day had been.)
TEST_CASE(cloud_map_bakes_a_storm_quickly) {
    double ms[2] = {0.0, 0.0};
    int at = 0;
    for (WeatherKind kind : {WeatherKind::Fair, WeatherKind::Storm}) {
        const WeatherTargets t = weatherTargets(kind);
        WeatherSimInputs s = fairAfternoon();
        s.sunUp = 0.3f;
        s.weather.humidity = t.humidity;
        s.weather.inversion = t.inversion;
        s.weather.convection = t.convection;
        s.weather.lift = t.lift;
        s.weather.rainCover = t.rainCover;
        s.weather.deck = t.deck;
        s.weather.rainRate = t.rainRate;
        auto sim = std::make_shared<WeatherSim>();
        sim->init(madeWorld(), 0.0, 128);
        sim->settle(s);
        CloudMapInputs in;
        in.typeLo = t.typeLo;
        in.typeHi = t.typeHi;
        in.coverage = t.coverage;
        in.field = sim;
        in.fieldVersion = 1;
        in.rainMmH = t.rainRate;
        // (the best of three: one timing on a shared machine is a load spike's as often as the bake's)
        double best = 1e30;
        for (int run = 0; run < 3; ++run) {
            CloudMapImage m;
            const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
            bakeCloudMap(cloudBook(), in, m);
            best = std::min(best, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        }
        ms[at++] = best;
    }
    constexpr int kReads = 16;
    const Noise noise(7u);
    const long long reads = static_cast<long long>(cloudBook().mapSize) * cloudBook().mapSize * kReads;
    double yard = 1e30, sum = 0.0;
    for (int run = 0; run < 3; ++run) {
        const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        for (long long k = 0; k < reads; ++k) sum += noise.noise2(k * 0.37, k * 0.011);
        yard = std::min(yard, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    }
    CHECK(std::isfinite(sum));   // (used, so the reads are not optimised away)
    std::printf("    [bake] %d^2: fair %.0f ms, storm %.0f ms; %d noise reads a texel %.0f ms (storm %.1fx)\n",
                cloudBook().mapSize, ms[0], ms[1], kReads, yard, ms[1] / yard);
    CHECK(ms[1] < 4.0 * yard);
}

// THE WEATHER STEPS WITHOUT THE CLOUD DECK (review #8): WeatherSimSystem returned early when the level's volumetric
// clouds were off, so the rain and the wetness at the camera froze where they were and the rain never ended. With the
// deck off: a storm rains at the camera, and the weather turned clear lets it stop.
TEST_CASE(weather_sim_system_steps_with_the_cloud_deck_off) {
    std::unique_ptr<Renderer> renderer = Renderer::create();
    RendererMeshUploader uploader{*renderer};
    AssetManager assets{uploader};
    World world;
    RenderView view;
    SimClock clock;
    Settings settings;
    JobSystem jobs{0};
    EventBus events;
    DebugDraw debug;
    AudioEngine audio;
    FrameStats stats;
    InputState input;
    InputMap actions;
    PlayerInputs players;
    XrState xr;
    bool quit = false;
    StateTransition transition;
    ControlCommands commands;
    view.lighting.volumetricClouds.enabled = false;
    view.lighting.clockHours = 12.0f;
    view.lighting.clockHoursPerSecond = 0.5f;   // (half an hour of weather a real second: 7.5 min a quarter-second frame)
    const Entity weather = world.create();
    WeatherNow now;
    now.active = true;
    now.kind = WeatherKind::Storm;
    now.live = weatherTargets(WeatherKind::Storm);
    world.add<WeatherNow>(weather, now);
    WeatherSimSystem sys;
    auto frame = [&]() {
        FrameContext c = FrameOwners(world, *renderer, assets, view, clock, settings, jobs, events, debug, audio, stats,
                                     input, actions, players, xr, quit, transition, &commands)
                             .context(1280, 720, 1280, 720, 0.25, 1.0, false);
        sys.update(c);
    };
    {
        FrameContext c = FrameOwners(world, *renderer, assets, view, clock, settings, jobs, events, debug, audio, stats,
                                     input, actions, players, xr, quit, transition, &commands)
                             .context(1280, 720, 1280, 720, 0.25, 1.0, false);
        sys.onStart(c);
    }
    // the storm: until the field is settled and handed over (the settle runs on a worker)
    // (by the clock and not by a count of frames: on a busy machine the worker gets no turn for a long while)
    constexpr std::chrono::minutes kPatience{4};
    auto until = std::chrono::steady_clock::now() + kPatience;
    while (std::chrono::steady_clock::now() < until && renderer->rainAtCamera < 1.0f) {
        frame();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const float stormRain = renderer->rainAtCamera;
    // ...then clear, for a few hours of weather
    world.get<WeatherNow>(weather)->kind = WeatherKind::Clear;
    world.get<WeatherNow>(weather)->live = weatherTargets(WeatherKind::Clear);
    until = std::chrono::steady_clock::now() + kPatience;
    while (std::chrono::steady_clock::now() < until && renderer->rainAtCamera > 0.05f) {
        frame();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::printf("    [deck off] storm: rain at the camera %.2f mm/h; turned clear: %.2f mm/h\n", stormRain, renderer->rainAtCamera);
    FrameContext c = FrameOwners(world, *renderer, assets, view, clock, settings, jobs, events, debug, audio, stats, input,
                                 actions, players, xr, quit, transition, &commands)
                         .context(1280, 720, 1280, 720, 0.25, 1.0, false);
    sys.onStop(c);
    CHECK(stormRain >= 1.0f);
    CHECK(renderer->rainAtCamera <= 0.05f);
}

// AN EASED STORM COMES IN AS A FRONT (#377, Glenn: "Ease into it" showed no change after a minute or more -- only a snap
// re-settled the field; eased, it drifted at the weather's pace for hours). A state changed without a snap settles its
// own field and sweeps it over the old with the wind in clouds.lua front.seconds: early on the sky over the camera is
// still the fair one; by the end it is closed. (The clock held: the weather's seconds are real ones.)
TEST_CASE(weather_sim_system_an_eased_storm_comes_in_as_a_front) {
    CHECK(cloudBook().loaded);
    std::unique_ptr<Renderer> renderer = Renderer::create();
    RendererMeshUploader uploader{*renderer};
    AssetManager assets{uploader};
    World world;
    RenderView view;
    SimClock clock;
    Settings settings;
    JobSystem jobs{0};
    EventBus events;
    DebugDraw debug;
    AudioEngine audio;
    FrameStats stats;
    InputState input;
    InputMap actions;
    PlayerInputs players;
    XrState xr;
    bool quit = false;
    StateTransition transition;
    ControlCommands commands;
    view.lighting.clockHours = 12.0f;
    view.lighting.clockHoursPerSecond = 0.0f;   // (held: a frame's quarter second is a quarter second of weather)
    const Entity weather = world.create();
    WeatherNow now;
    now.active = true;
    now.kind = WeatherKind::Fair;
    now.live = weatherTargets(WeatherKind::Fair);
    world.add<WeatherNow>(weather, now);
    WeatherSimSystem sys;
    auto ctx = [&]() {
        return FrameOwners(world, *renderer, assets, view, clock, settings, jobs, events, debug, audio, stats, input, actions,
                           players, xr, quit, transition, &commands)
            .context(1280, 720, 1280, 720, 0.25, 1.0, false);
    };
    auto coverHere = [&]() {
        float c = -1.0f;
        world.each<WeatherField>([&](Entity, WeatherField& f) { if (f.sim && f.sim->ready()) c = f.sim->coverAt(0.0, 0.0); });
        return c;
    };
    { FrameContext c = ctx(); sys.onStart(c); }
    for (int k = 0; k < 3000 && coverHere() < 0.0f; ++k) {   // (the fair field, settled on the worker)
        FrameContext c = ctx();
        sys.update(c);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const float fair = coverHere();
    // eased to a storm: the state changes, its live values with it (DayNightSystem's ease, at its end), no snap
    world.get<WeatherNow>(weather)->kind = WeatherKind::Storm;
    world.get<WeatherNow>(weather)->live = weatherTargets(WeatherKind::Storm);
    float early = -1.0f, last = -1.0f;
    double lastProgress = -1.0;
    for (int k = 0; k < 20000; ++k) {
        FrameContext c = ctx();
        sys.update(c);
        const double p = sys.frontProgress();
        if (p >= 0.08 && p <= 0.15 && early < 0.0f) early = coverHere();
        if (lastProgress >= 0.0 && p < 0.0) break;   // (the front has passed)
        lastProgress = p;
        std::this_thread::sleep_for(std::chrono::milliseconds(p < 0.01 ? 10 : 1));
    }
    for (int k = 0; k < 4; ++k) { FrameContext c = ctx(); sys.update(c); }
    last = coverHere();
    std::printf("    [front] cover over the camera: fair %.2f; 10%% into the front %.2f; after it %.2f\n", fair, early, last);
    { FrameContext c = ctx(); sys.onStop(c); }
    CHECK(fair >= 0.0f && fair < 0.6f);
    CHECK(early >= 0.0f && early < fair + 0.15f);   // (the line still upwind of the camera)
    CHECK(last >= 0.85f);                           // closed
    CHECK(lastProgress >= 0.0);                     // (a front came, and passed)
}
