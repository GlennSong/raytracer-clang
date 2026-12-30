#ifndef RAYTRACER_ENGINE_SKY_CLOUD_MAP_H
#define RAYTRACER_ENGINE_SKY_CLOUD_MAP_H

// THE WEATHER MAP THAT PLACES THE CLOUDS (ADR-0386; Nubis, Schneider 2015). A square of the sky round the camera, in
// AIR coordinates (the world plus the clouds' drift: the map drifts with them, so the wind alone never rebakes it),
// where every cloud is a CELL: a soft, noise-warped footprint of one of the book's four types, its own size and
// height. Each type's cells are scattered over its own grid, how many a square holds and where by a hash of the square
// and the seed -- no tile anywhere, and a cell's fate never depends on the map's window, so two bakes agree where they
// meet. As many as the weather's coverage asks for (a Poisson field: overlapping, an overcast closes into a deck), of
// the types its range spreads over. RGBA8, row by row:
//   R  the footprint, 0..1 (the march's coverage: 0 clear air, 1 a cloud's heart)
//   G  the type there, its slot on the axis (0, 1/3, 2/3, 1; between two where one passes into the other)
//   B  the cloud's top HERE, as a fraction of its type's height: lower for a small cell, and falling to every cell's rim,
//      so no cloud ends in a cliff (ADR-0796)
//   A  THE HIGH AIR (ADR-0797): how moist it is there, 0..1, every value about as common as any other -- so a high cloud
//      that is to cover a share c of the sky stands where this is over 1 - c, and its cover changes without a rebake

#include "cloud_book.h"
#include "weather_sim.h"
#include <cstdint>
#include <memory>
#include <vector>

namespace engine {

struct CloudMapInputs {
    float coverage = 0.25f;               // the share of the sky under cloud (the weather's)
    float typeLo = 0.5f, typeHi = 0.8f;   // the weather's range along the type axis
    uint32_t seed = 1;
    double centreX = 0.0, centreZ = 0.0;  // the camera, in the air (world + drift)
    // THE SIMULATED WEATHER (ADR-0390), when there is one: it places the cloud -- how much over each square (its
    // cover, read at the world point under the air: the air minus the drift), of which types (its convective share
    // leans to the range's severe end), and its solid masses. `coverage` is then the LEAST a sky holds (ADR-0813): where the
    // simulation has less (it grows a fair day's cloud over warm land only) the scatter makes up the difference, the same
    // clouds the map has with no simulation -- none on ground standing above `inversion` (m)
    std::shared_ptr<const WeatherSim> field;
    uint64_t fieldVersion = 0;
    double driftX = 0.0, driftZ = 0.0;
    float inversion = 2000.0f;
    // WHERE A RAINING STATE's CLOUD IS THICK, A CLOSED BASE (ADR-0637): the weather's rain now (mm/h; a closed base
    // only once it rains past `sunShowerMmH`) and the cover the base closes over (wetness.lua rain: sun_shower_mm_h,
    // thick_cloud -- the rain cap's own rule)
    float rainMmH = 0.0f, sunShowerMmH = 1.0f, thickFrom = 0.5f, thickFull = 0.85f;
};

struct CloudMapImage {
    int size = 0;
    double originX = 0.0, originZ = 0.0;   // the map's corner, in the air
    float extent = 0.0f;                   // metres across
    std::vector<uint8_t> rgba;
    CloudMapInputs inputs;                 // what it was baked from
    float bakeMs = 0.0f;                   // how long the bake took (the system's log)
};

// The direction the high clouds are drawn out along, a unit (x, z), by the seed (the jet stream's, for now)
void cloudCirrusSweep(uint32_t seed, float& x, float& z);
// Each slot's share of the cells for a type range (sums to 1): the overlap of [lo, hi] with the slot's own third
std::array<float, 4> cloudTypeWeights(float typeLo, float typeHi);
// THE CLOUDS' BASE (m; ADR-0796), one for every type a weather holds: air cools to its dew point at one height, so the
// clouds of one sky all start there and differ in how far they rise. The book's own base for the mildest type in the
// range, so a sky with stratus in it hangs as low as stratus does.
float cloudBaseFor(const CloudBook& book, float typeLo);
// Bake the map, on the calling thread (a few hundred ms for 1024^2: CloudMapSystem runs it beside the frame)
void bakeCloudMap(const CloudBook& book, const CloudMapInputs& in, CloudMapImage& out);
// The share of the map's texels at or over `footprint` -- what the coverage came to (tests, the lab)
float cloudMapCover(const CloudMapImage& map, float footprint = 0.5f);

}  // namespace engine

#endif
