#ifndef RAYTRACER_ENGINE_PROCGEN_FOREST_H
#define RAYTRACER_ENGINE_PROCGEN_FOREST_H

// FORESTS (ADR-0129, Glenn: "Forests with many trees as well"). A level-scale forest is hundreds of
// thousands of trees, so it is not a scatter of instanced models; it is three things:
//   1. WHERE: a density field from the ground itself -- soil (terrain_maps.h), slope, the cover's rock,
//      sand and snow, a wandering TREELINE, and stands and clearings (a slow noise) -- sampled on a
//      jittered grid at the stand's spacing: a full stand where the density is 1, thinning at its edges.
//   2. WHAT: the species by altitude, each preferring its own band, with a patchy noise per species so
//      a hillside holds stands of one kind rather than a salad; stunted near the treeline.
//   3. HOW FAR: real_tree.h models near (instanced, per cell), IMPOSTOR CARDS far -- two crossed side
//      cards and a top card per tree, merged per cell into one mesh on one atlas -- crossfaded per
//      pixel over a distance band (RenderMaterial::FLAG_LOD_BAND).
// The city keeps it out through the caller's `exclude` (roads, pads, graded lots).

#include "../../renderer/renderer.h"   // RenderMesh
#include "../../rt_math.h"
#include "real_tree.h"

#include <nlohmann/json.hpp>

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace engine {

class GroundCover;
struct TerrainMaps;

struct ForestSpecies {
    RealSpecies species = RealSpecies::Spruce;
    int variants = 4;
    double altLo = 0.0, altHi = 1e9;   // metres above the sea it prefers (soft edges)
    double weight = 1.0;
    double wet = 0.0;                  // affinity for wet ground (the maps' drainage): 1 = willow, alder
    bool understory = false;           // a bush under and around the canopy, in its own pass
    // A RECIPE species (tree_recipes.lua, tree_lods.h; Glenn, 2026-10-17: "can we try a forest?"): grown from the
    // recipe -- hero, mid and light levels near, impostors of the light level far -- instead of real_tree.h's `kind`
    std::string recipe;
    std::string age;   // ...at this age (tree_recipe.h TreeAge: "young", "old", ...; empty: the recipe as it is)
    std::string form;  // ...in this form (TreeRecipe::forms: "stand", a forest-grown tree; empty: open-grown)
    // ...where it grows thick only (Glenn's island: a lone tree in a meadow grown as in a stand read as a lollipop, a
    // bare pole under a small crown): the variants twice over, the first half open-grown, the second in `form`, and a
    // tree takes the second half as the stand thickens round it (placeForest)
    bool formByDensity = false;
    // ...or a MIX of ages (Glenn, 2026-10-18: the island's forests -- a stand is not one age): the variants dealt out
    // by these weights (a variant is an age; the trees pick variants evenly), "age" then unused
    std::vector<std::pair<std::string, double>> ageMix;
    double scale = 1.0;                // its trees' size on top of the placement's spread
    std::string kind;                  // its name in the level ("spruce"; a region names species by it)
    // A KIND GROWN BOTH WAYS ("recipes": a share, Glenn 2026-10-20): the kind's `twin` (its recipe, listed after every
    // kind) takes `twinShare` of its trees; a twin is never picked for itself (`twinOnly`)
    int twin = -1;
    double twinShare = 0.0;
    bool twinOnly = false;
};

// ROCKS (ADR-0131, Glenn: "scattered rocks"): layers placed by the same fast grid, each by what the
// ground's maps say is there -- boulder fields on scree, outcrops on bare convex rock, erratics in the
// open, mossy stones under the canopy, stones on the beach.
struct RockLayer {
    std::string family = "boulder", stone = "granite";   // the rock library's names (stylized_rock.h)
    double size = 2.0;
    int variants = 3;
    int ground = 0;              // 0 scree, 1 outcrop, 2 field, 3 forest, 4 beach, 5 shore (rivers, lakes)
    double spacing = 12.0;       // its grid
    double density = 1.0;        // the share of grid points kept where the ground is right
    double moss = -1.0;          // -1: the stone's default
    double drawM = 600.0;
};

// A REGION with its own mix (Glenn, 2026-10-19: "one of the forests near the mountains should be spruce/pine trees"):
// inside a ragged disc round `centre`, each species' weight is multiplied by its entry in `weight` (one per species,
// `others` for those the region doesn't name), fading to the island's mix over the last `edge` metres; and the
// species it names grow down to `altLo` there (a spruce wood at a mountain's foot, below the spruce's own band)
// (the first 8 regions; a level holds a few)
struct ForestRegion {
    std::string name;
    double cx = 0.0, cz = 0.0, radius = 1000.0, edge = 300.0;
    double altLo = 0.0;
    std::vector<double> weight;   // per species, filled from the region's "species" { kind: weight } and `others`
    std::vector<bool> named;
};

struct ForestParams {
    std::vector<ForestSpecies> species;
    std::vector<ForestRegion> regions;
    // WHERE THE FOREST STANDS AT ALL (ADR-0511): trees and rocks only inside this ring, thinning over its edge (a ragged
    // edge, as a region's). Off (`hasWithin` false): the whole ground, as before. A test town keeps its forest to the
    // land round it.
    bool hasWithin = false;
    ForestRegion within;
    double spacing = 7.5;          // metres between trees in a full stand
    double coverage = 0.55;        // share of the eligible land that is forest
    double standScaleM = 650.0;    // stands and clearings
    double treelineM = 620.0;      // above the sea (wanders +-90 m)
    double shoreClearM = 4.0;      // no trees within this height of the sea
    double maxSlopeDeg = 40.0;
    double cellM = 256.0;          // cull cells (near groups, far merged meshes)
    double nearM = 150.0;          // full models to here, crossfading over the last nearFadeM
    double nearFadeM = 40.0;
    // the recipe species' own levels near (tree_lods.h): the hero to heroM, the mid to midM, each crossfading into
    // the next over its last fade metres; the light level from there to nearM
    double heroM = 22.0, heroFadeM = 6.0;
    double midM = 70.0, midFadeM = 12.0;
    double lightM = 0.0, lightFadeM = 20.0;   // ...and the light to lightM, the far level from there (0: none)
    double farM = 7000.0;          // impostors to here
    double litter = 0.78;          // the forest floor: the ground cover's share of litter under a full canopy (the
                                   // rest stays grass: 0.78 the island's dark floor, less for a grassy wood)
    double understorySpacing = 5.0;  // the understory pass's grid
    double understoryDensity = 0.35; // its share where the canopy is, doubled along the edges
    double understoryM = 0.0;        // a RECIPE understory's draw distance, fading out over its last 10 m (a bush is
                                     // small: it has no impostor, and 150 m of 30k-triangle bushes was half the
                                     // recipe forest's frame); 0 = nearM
    uint32_t seed = 1;
    std::vector<RockLayer> rocks;
};

ForestParams forestFromJson(const nlohmann::json& j);
// how far inside a region a point is: 1 inside, 0 outside, smooth over its ragged edge
double forestRegionAt(const ForestRegion& r, uint32_t seed, double x, double z);
// How much of the forest may stand at (x, z): 1 without `within`, else the ring's share there (ADR-0511).
double forestWithin(const ForestParams& p, double x, double z);

struct ForestTree {
    Vec3 pos;
    float yaw = 0.0f, scale = 1.0f;
    uint16_t variant = 0;          // index into the global variant list (species-major)
};

// The canopy's cover at a point, 0..1, WITHOUT asking the ground cover (the cover asks this, to lay
// leaf and needle litter under the trees): the density's stands, soil, shore, treeline and slope.
double forestCanopy(const ForestParams& p, double seaLevel, const TerrainMaps* maps, double x, double z, double y,
                    double slopeDeg);

// WHY a point has no forest (the census, RT_FOREST_WHY): each factor of the density, 1 = no cut
struct ForestWhy { double stand = 0, soil = 1, scree = 1, shore = 1, treeline = 1, slope = 1, cover = 1; };
ForestWhy forestWhy(const ForestParams& p, double seaLevel, const GroundCover* cover, const TerrainMaps* maps, double x,
                    double z, double y, double slopeDeg);

// Place the forest over the square [-half, half]^2. `ground` is the drawn ground (thread-safe),
// `exclude` true where no tree may stand (roads, pads, water). Variant `v` of species `s` is global
// index s * variantsPerSpecies + v (variantsPerSpecies = the max over species).
std::vector<ForestTree> placeForest(const ForestParams& p, double half, double seaLevel, const GroundCover* cover,
                                    const TerrainMaps* maps, const std::function<double(double, double)>& ground,
                                    const std::function<bool(double, double)>& exclude, int variantsPerSpecies);

struct PlacedRock {
    Vec3 pos;
    float yaw = 0.0f, scale = 1.0f, tiltDir = 0.0f, tilt = 0.0f;
    uint16_t layer = 0, variant = 0;
};
std::vector<PlacedRock> placeRocks(const ForestParams& p, double half, double seaLevel, const GroundCover* cover,
                                   const TerrainMaps* maps, const std::function<double(double, double)>& ground,
                                   const std::function<bool(double, double)>& exclude,
                                   const std::function<double(double, double, double)>& shore = {},
                                   const std::function<bool(double, double)>& excludeShore = {});   // the shore layer's own

// SEATING A ROCK on the ground (#54): the ground's normal across the footprint (radius `foot`), and the height
// y0 of the rock's base plane at its centre -- tilted with it, nowhere above the ground over the footprint
// (centre + 8 points) and `bed` below it where it rides highest. The mesh's bottom goes on that plane.
struct Seat { Vec3 normal{0, 1, 0}; double baseY = 0.0; };
Seat seatOnGround(const std::function<double(double, double)>& ground, double x, double z, double foot, double bed);

// One tree variant's impostor slot in the atlas, and the tree's measures (unit scale).
struct ImpostorSlot {
    double u0 = 0, v0 = 0, u1 = 1, v1 = 1;     // side picture
    double sv0 = -1, sv1 = -1;                  // the SECOND side picture's rows (the tree turned 90 deg); < 0: none
    double tu0 = 0, tv0 = 0, tu1 = 1, tv1 = 1; // top picture
    double halfW = 1.0, height = 1.0, crownBase = 0.0;
    // MANY VIEWS (real_tree.h renderImpostorView): the variant's block of kImpostorAzimuths x kImpostorElevations
    // cells from (vu0, vv0), each cellU x cellV; the window half extents Rb, Hh about the centre centreY up its axis
    // (unit scale). vu0 < 0: no views (the crossed cards above).
    double vu0 = -1, vv0 = 0, cellU = 0, cellV = 0;
    double Rb = 1.0, Hh = 1.0, centreY = 0.5;
};
// the view grid: azimuths round the tree, elevations kImpostorElevationStep apart from the horizon (radians)
constexpr int kImpostorAzimuths = 8, kImpostorElevations = 3;
constexpr double kImpostorElevationStep = 35.0 * 3.14159265358979323846 / 180.0;

// Append `t`'s impostor (two crossed side cards + a top card) to `mesh`, world space. `colour` is the
// vertex colour (1 / the atlas's colour scale).
void appendImpostor(RenderMesh& mesh, const ForestTree& t, const ImpostorSlot& slot, double colour);
// ...or its MANY-VIEW impostor: ONE card, turned to the camera by mesh.vert (RenderMaterial::FLAG_IMPOSTOR_VIEWS),
// mesh.frag picking and blending the views nearest the camera's direction round the tree. Each corner carries the
// tree's centre plus its offset (so the mesh's bounds hold the trees), the window and yaw in its tangent slot, the
// variant's block in its normal, and `colour` and cellV in its colour: the mesh is tangentIsData. It casts no
// shadow (a card turned to the camera cannot): appendImpostorShadow's crossed cards do, FLAG_SHADOW_ONLY.
void appendImpostorViews(RenderMesh& mesh, const ForestTree& t, const ImpostorSlot& slot, double colour);
void appendImpostorShadow(RenderMesh& mesh, const ForestTree& t, const ImpostorSlot& slot);

// THE MANY-VIEW PICTURES (ADR-0193; one builder for the forest's far trees and the city's recipe trees' shadows,
// ADR-0586): every tree of `trees` seen from kImpostorAzimuths round it at kImpostorElevations (renderImpostorView), a
// block of `cellW` x `cellH` cells a tree, the blocks in a grid; each tree's slot (`slots`, one a tree) gets its block
// and window -- centreY, Rb, Hh, vu0, vv0, cellU, cellV. A null tree has no block. `foliage` / `bark` one a tree (bark
// may be null).
struct ImpostorViewAtlas {
    int width = 0, height = 0;
    std::vector<uint8_t> colour, normal;   // RGBA each
};
ImpostorViewAtlas bakeImpostorViews(const std::vector<const RealTree*>& trees, const std::vector<const TextureData*>& foliage,
                                    const std::vector<const TextureData*>& bark, int cellW, int cellH, double colourScale,
                                    std::vector<ImpostorSlot>& slots);

// THE IMPOSTOR'S TREE: a recipe tree's light level (`light`) measured as real_tree.h measures its own -- its height,
// crown base and reach, its trunk's radius a metre up -- for its pictures
RealTree impostorTreeOf(const TreeMesh& light);

}  // namespace engine

#endif
