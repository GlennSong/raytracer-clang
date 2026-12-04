#ifndef RAYTRACER_ENGINE_PROCGEN_GROUND_COVER_H
#define RAYTRACER_ENGINE_PROCGEN_GROUND_COVER_H

// THE GROUND-COVER MAP (the flora plan): what the ground is at any point -- grass, dirt, sand,
// rock, snow -- and which BIOME it belongs to (beach, lowland, upland, mountain). One answer
// for everything that asks: the terrain's colour (terrainColor, when TerrainParams::cover is
// set), the grass field's density (GrassSystem) and which tree species may grow there
// (loadVegetation's "biome"). It is a pure function of the point, its height and its slope,
// with noise that makes every boundary ragged and patchy rather than a contour line.
//
// Transitions are SHARPENED: each layer's raw coverage is pushed through a narrow smoothstep
// after its noise is added, so grass meets dirt at a ragged edge a metre or two wide, not a
// hundred-metre fade. Grass's colour sits just under the grass field's own (procgen/grass.h),
// so where blades part the ground reads as shaded grass, not a pale gap.

#include "../../rt_math.h"
#include "noise.h"
#include "city/polygon.h"   // Vec2 (the settled ground's outlines)

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace engine {

struct TerrainMaps;
// SETTLED GROUND (the terrain block's "settled": a beach town's outline, island_world.h stripGround): no beach sand
struct SettledGround {
    std::vector<std::vector<Vec2>> polys;
    std::vector<Vec2> lo, hi;   // each one's box
    explicit SettledGround(std::vector<std::vector<Vec2>> p);
    bool covers(double x, double z) const;
};
struct ForestParams;
class TrailNetwork;

enum class Biome : uint8_t { Sea = 0, Beach, Lowland, Upland, Mountain, Count };
bool biomeFromName(const std::string& name, Biome& out);

struct GroundCoverParams {
    double seaLevel = -1e30;       // world Y; -1e30 = no sea (no beach band)
    double beachHeight = 2.5;      // sand to about this far above the sea
    double uplandHeight = 40.0;    // above sea level: the dry upland (meadow, more bare earth)
    double mountainHeight = 85.0;  // above sea level: the mountain (pines, stone)
    double snowHeight = 1e30;      // above sea level: snow (off by default)
    double rockSlopeDeg = 36.0;    // bare rock on ground steeper than this
    double dirtPatches = 0.22;     // bare-earth patches in the lowland, 0..1
    uint32_t seed = 1;
    // linear albedo
    Vec3 grass{0.030, 0.068, 0.013};     // just under the grass field's blades
    Vec3 grassDry{0.075, 0.085, 0.030};  // upland meadow
    Vec3 dirt{0.105, 0.072, 0.040};
    Vec3 sand{0.40, 0.34, 0.22};
    Vec3 rock{0.085, 0.080, 0.072};      // dark enough to sit beside stylized grass in full sun
    Vec3 snow{0.85, 0.88, 0.92};
    // HEATH (ADR-0331; #187, the reference's red and orange hillsides): a share of the GRASS that is heath -- ling,
    // bilberry, dwarf shrub -- in patches over the open upland. 0 patches: none. It thins the meadow's grass layers
    // and feeds a layer that names it ("cover": "heath"); a flat-coloured ground tints toward `heath`. From
    // `heathFrom` x the upland height up to the mountain's, a patch `heathScale` m across, more on dry convex ground.
    Vec3 heath{0.11, 0.045, 0.02};
    double heathPatches = 0.0;
    double heathFrom = 0.5;
    double heathScale = 220.0;
    // THE GROUND'S MAPS (ADR-0128, procgen/terrain_maps.h), when the terrain is a weathered one: rock where
    // the ground sheds soil (steep, convex, high), scree below cliffs, meadow in the hollows, snow held in
    // gullies and blown off ridges, washed gravel down the channels
    std::shared_ptr<const TerrainMaps> maps;
    // THE FOREST FLOOR (ADR-0129): under the terrain's "forest" canopy the ground is leaf and needle
    // litter (the dirt layer) with a little grass, not meadow -- and the grass field thins with it
    std::shared_ptr<const ForestParams> forest;
    // HIKING TRAILS (ADR-0134): bare earth along the terrain's "trails", about 1.5 m wide, ragged
    std::shared_ptr<const TrailNetwork> trails;
    std::shared_ptr<const SettledGround> settled;
    // LEVELLED GROUND (the terrain block's "regrade" outlines, ADR-0323): the maps' scree, washed gravel and thin soil are
    // the ground's as it was before a town's patch was levelled; on it the cover reads plain soil
    std::shared_ptr<const SettledGround> levelled;
    // THE SEABED'S REEFS (ADR-0631, terrain.h seabedReefAt): 0..1 at a point -- rock on the reefs, and, with it, silt
    // darkening the sand as the floor deepens. Unset: the sea floor is sand, as before.
    std::function<double(double, double)> seabedReef;
};

struct Cover {
    double grass = 1, dirt = 0, sand = 0, rock = 0, snow = 0;   // sum to 1
    double heath = 0;   // the share of `grass` that is heath (0..1)
    Biome biome = Biome::Lowland;
    Vec3 colour;
};

class GroundCover {
public:
    explicit GroundCover(const GroundCoverParams& p);
    // `height` is the ground's world Y at (x, z), `normalUp` its normal's y (1 = flat).
    // normalX/Z: the horizontal part of the surface normal, when the caller has it -- snow lies lower on
    // shaded (north-facing) faces and runs down the fall line in tongues (ADR-0118); 0,0 = slope only
    Cover at(double x, double z, double height, double normalUp, double normalX = 0.0, double normalZ = 0.0) const;
    const GroundCoverParams& params() const { return p_; }

private:
    GroundCoverParams p_;
    Noise noise_;
};

}  // namespace engine

#endif
