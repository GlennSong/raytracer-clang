#ifndef RAYTRACER_ENGINE_SKY_CLOUD_BOOK_H
#define RAYTRACER_ENGINE_SKY_CLOUD_BOOK_H

// THE CLOUDS AS DATA (ADR-0386): assets/scripts/clouds.lua read into a CloudBook -- the four cloud types along the
// weather's type axis (where each stands, how big its cells are, its shape), and the weather map's size. The map
// (cloud_map.h) places cells of these types; the renderer's march shapes them (VolumetricCloudParams::types).

#include "../weather_cycle.h"   // WeatherTargets
#include <array>
#include <string>

namespace engine {

struct CloudTypeSpec {
    std::string name;
    float base = 1200.0f, top = 2700.0f;                  // metres above the sea
    std::array<float, 4> profile{0.0f, 0.1f, 0.5f, 1.0f};   // density by height, fractions of base..top
    float density = 1.0f, erosion = 1.0f, anvil = 0.0f;
    float radiusMin = 300.0f, radiusMax = 1200.0f;         // a cell's footprint, half across
    float aspect = 1.2f;                                    // long against wide
    float low = 0.4f;                                       // the smallest cell's top, as a fraction of the height
};

struct CloudBook {
    std::array<CloudTypeSpec, 4> types{};   // along the type axis: 0, 1/3, 2/3, 1
    float shapeScale = 3.0f;                // the shape noise against the level's noiseScale
    float shadow = 0.85f;                   // how much of the sun a cloud's heart takes on the ground (ADR-0387)
    float organisation = 0.0f;              // 0 cells sprinkled evenly .. 1 bunched into fields and streets
    float sizeSkew = 1.0f;                  // 1 a cell's radius even over its range; above, skewed to the small
    float mapExtent = 80000.0f;             // metres across
    int mapSize = 1024;                     // texels across
    float rebuildMetres = 8000.0f;          // the camera's drift in the air that rebakes the map
    // THE WEATHERS (ADR-0388): each state's targets, by WeatherKind (clear, fair, overcast, storm)
    std::array<WeatherTargets, 4> weathers{};
    // A FRONT COMING IN (#377; clouds.lua `front`): a state eased in (not snapped) brings its weather over the
    // simulation's grid in `seconds` of weather, a line moving with the wind with a soft edge `edgeM` wide
    struct Front {
        float seconds = 180.0f, edgeM = 6000.0f;
    } front;
    // LIGHTNING (ADR-0635): where a storm's strikes fall, how they flash and how the bolt is shaped (clouds.lua
    // `lightning`; the rate is each state's `lightning`)
    struct Lightning {
        float nearM = 400.0f, farM = 9000.0f, cloudBaseM = 1200.0f;
        float flashS = 0.08f, gapS = 0.06f;
        int restrikesMin = 1, restrikesMax = 3;
        float candela = 2.0e8f;
        int segments = 28;
        float jag = 0.35f, branch = 0.18f, branchLength = 0.35f, widthM = 3.0f, glow = 60.0f;
        // (seen far, #377: never thinner than `minPx` pixels on screen, and brighter by up to `farGlow` x toward far_m --
        //  a bolt 3 km off was a hairline under a pixel)
        float minPx = 1.5f, farGlow = 2.5f;
        float cloudGlow = 30.0f;   // the cloud lit from inside: x the flash's light at the channel (it scatters about)
        // the rain lit by it (#377: in a downpour the bolt is lost in the haze, but the flash is seen -- the falling
        // rain round the camera glows): x the flash's light at the camera's distance from the channel
        float rainGlow = 150.0f;
    } lightning;
    bool loaded = false;                    // false: clouds.lua was not read (the built-in cumulus everywhere)
};

void setCloudBook(const CloudBook& book);
// The book in use: clouds.lua, read once (with scripting); without it, four cumulus slots
const CloudBook& cloudBook();

}  // namespace engine

#endif
