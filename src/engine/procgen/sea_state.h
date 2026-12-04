#ifndef RAYTRACER_ENGINE_PROCGEN_SEA_STATE_H
#define RAYTRACER_ENGINE_PROCGEN_SEA_STATE_H

// THE SEA STATE (ADR-0621): how rough the sea is, place by place, from the wind over it and how far that wind has
// blown over open water to get there.
// - The FETCH: the distance upwind to the nearest land (the sea map's dry cells), marched against the local wind.
//   Past `maxFetch` with no land, the open ocean: unlimited.
// - The DEVELOPMENT: how far the sea has grown toward the sea that wind would raise given all the room it wants (a
//   "fully developed" sea, Pierson & Moskowitz 1964). The fetch-limited growth is JONSWAP's (Hasselmann et al. 1973):
//   gH/U^2 = 0.0016 (gF/U^2)^(1/2), up to the fully developed 0.2433. So a bay, or the sea in the lee of the island,
//   is calmer than the sea the wind has crossed an ocean to reach.
// Pure: baked on a worker (SeaStateSystem) whenever the weather's wind field moves on, and read by the sea's shader.

#include "city/water_mesh.h"   // SeaMap

#include <functional>
#include <memory>
#include <vector>

namespace engine {

struct SeaStateParams {
    int size = 256;              // texels a side over the sea map's square
    double maxFetch = 20000.0;   // m: no land within this far upwind is the open ocean (unlimited fetch)
    double fetchStep = 50.0;     // m, the march's step upwind
    // THE SURF (the breakers' rhythm, one for the whole sea: a period varying by place would shear the crests as the
    // hours went on): its period at the reference wind, and how it grows with the wind
    double refWind = 6.0;        // m/s: the wind the sea's look was authored at
    double surfPeriod = 8.0;     // s at the reference wind
    double surfPeriodMin = 5.0, surfPeriodMax = 14.0;
    double surfSpacingPerSecond = 3.0;   // m of breaker spacing a second of period (24 m at the authored 8 s)
    // THE WAVES' HEIGHT (ADR-0632; Glenn: "both calm and rough waters"): metres trough to crest of a fully developed
    // sea in a wind of waveWind[i] m/s, between them linearly -- glassy in a calm, about a metre in a moderate breeze,
    // 3-4 m in a storm -- times the development (a bay, a lee: less), times heightScale. Data: tune it, not the code.
    std::vector<double> waveWind{0.0, 2.0, 4.0, 6.0, 10.0, 16.0, 22.0, 30.0};
    std::vector<double> waveHeight{0.0, 0.05, 0.4, 1.0, 1.9, 3.2, 4.0, 4.5};
    double heightScale = 1.0;
};

// The wind at a world point, m/s, where the air goes (u along +x, v along +z)
using WindField = std::function<void(double x, double z, float& u, float& v)>;

// JONSWAP's development toward a fully developed sea, 0..1, for wind `u` m/s over `fetch` metres (< 0: unlimited)
float seaDevelopment(double u, double fetch);
// The fetch at (x, z), metres upwind to the map's land along the wind (dirX, dirZ unit, where the air goes); < 0 when
// there is none within maxFetch (the open ocean)
double seaFetch(const SeaMap& map, double x, double z, double dirX, double dirZ, const SeaStateParams& p);
// The breakers' period for the sea's wind `u` m/s: the reference period, growing as the square root of the wind
// (a fully developed sea's peak period grows as the wind; the surf's is damped by the shelf), clamped
double surfPeriod(double u, const SeaStateParams& p);
// The open sea's wave height, metres trough to crest, for wind `u` m/s at development `dev` (the waveHeight curve)
double seaWaveHeight(double u, double dev, const SeaStateParams& p);

// The map: size x size texels over the sea map's texture square (its corner texels' square: origin lo - cell/2,
// (nx + 1) x (nz + 1) cells), rgba floats: r the wind's speed (m/s), g the development (0..1), b the open sea's wave
// height there (m trough to crest, seaWaveHeight; ADR-0632), a the breakers' spacing there (m: surfSpacingPerSecond x the period the wind there would set --
// a spacing may vary by place, the rhythm may not).
std::vector<float> bakeSeaState(const SeaMap& map, const WindField& wind, const SeaStateParams& p);

// THE SEA, on its entity (the level loader's): the map it was drawn from and how its state is baked. SeaStateSystem
// bakes the state map from it and the weather's wind, and puts it in the sea material's emissive slot.
struct SeaSurface {
    std::shared_ptr<const SeaMap> map;
    SeaStateParams params;
    // THE WAVES AS DRAWN (ADR-0632; SeaStateSystem keeps them): the state map's texels (size x size rgba, over the sea
    // map's texture square), the wave clock (s, wrapped) and the island's wind heading -- what the sim reads the
    // drawn sea's height from (seaSurfaceWaveAt)
    std::shared_ptr<const std::vector<float>> state;
    double waveTime = 0.0;
    float windX = 1.0f, windZ = 0.0f;
    // THE SEA'S BODY COLOUR BY THE SKY (ADR-0630): the deep water's tint in sun (the level's water colour), under an
    // overcast (grey-green: the grey sky in it, the green of the water's own) and in a storm (near black), blended by
    // the weather now (WeatherNow): how much of the sky is cloud, and how hard it rains
    float clearColor[3] = {0.05f, 0.14f, 0.22f};
    float overcastColor[3] = {0.022f, 0.034f, 0.030f};
    float stormColor[3] = {0.006f, 0.009f, 0.010f};
    float overcastCover[2] = {0.45f, 0.85f};   // the cloud cover the overcast tint comes in over
    float stormRain[2] = {3.0f, 9.0f};         // ...and the rain (mm an hour) the storm's does
};

// The body colour for the weather: `cover` the sky's cloud (0..1), `rainMmH` the rain falling
void seaBodyColor(const SeaSurface& s, float cover, float rainMmH, float out[3]);

// THE SEA'S HEIGHT AT A POINT, as drawn (ADR-0632): the wave height above the still sea and its slope at (x, z), the
// open sea's height from the state map (bilinear, as the GPU reads it), carried into the depth there (the sea map's),
// through the one wave function the GPU runs (sea_waves.glsl). No state map yet: flat. Cheap enough to call at
// several points of a hull.
struct SeaWavePoint {
    float height = 0.0f, slopeX = 0.0f, slopeZ = 0.0f;
};
SeaWavePoint seaSurfaceWaveAt(const SeaSurface& s, double x, double z);

// HOW WHITE THE SEA IS AT A POINT, as drawn (ADR-0619): its whitecap breaking there (0..1) -- the shared text the GPU
// draws them with (sea_caps.glsl seaWhitecap), the wind and the development from the state map (bilinear, as the GPU
// reads them; with none, `windMs` over a developed sea), faded in the shallows as drawn. `clock` is the GPU's wave
// clock (Renderer::windClock, wind1.w); `windDirX/Z` the island's heading (Renderer::windDir). The spray rises where
// this is high (SeaSpraySystem).
float seaWhitecapAt(const SeaSurface& s, double x, double z, float clock, float windDirX, float windDirZ, float windMs);

}  // namespace engine

#endif
