#ifndef RAYTRACER_ENGINE_TERRAIN_H
#define RAYTRACER_ENGINE_TERRAIN_H

#include "../../renderer/renderer.h"   // RenderMesh
#include "noise.h"
#include <functional>
#include <memory>
#include <vector>

namespace engine {

// One ridge axis segment of a (possibly branching) mountain range: a ground-plane
// segment a->b with per-endpoint crest height.
struct RidgeSegment {
    Vec3  a, b;          // ground positions (x, 0, z)
    float ha = 0.0f, hb = 0.0f;
};

// A footprint where the terrain is graded flat — cut where the natural ground is
// too high, filled where it's too low — to a target surface, so a road or city
// block sits on level earth instead of the raw noise (ADR-0038). The target is a
// plane y = c + dx*x + dz*z: a constant pad for a block (dx=dz=0), or a ramp for
// a road segment that climbs along its length. Inside `polygon` the height is
// forced to the plane; within `falloff` metres outside, it eases back to the
// natural terrain (smoothstep) so the cut blends in rather than leaving a cliff.
struct TerrainFlatten {
    std::vector<Vec3> polygon;   // world footprint; uses .x and .z (.y ignored)
    double c = 0.0, dx = 0.0, dz = 0.0;
    double falloff = 6.0;
    // Tight XZ AABB, filled by the makers; queries quick-reject against it
    // (expanded by falloff) before the per-edge polygon test.
    double minX = 0, minZ = 0, maxX = 0, maxZ = 0;
    // How the graded surface returns to natural ground OUTSIDE the footprint
    // (ADR-0075 Phase 1). Smoothstep: ease plane -> natural over `falloff` (the
    // original feather). DaylightBatter: leave the deck edge on a real earthwork
    // slope — a CUT batter climbing the uphill side, a FILL embankment descending
    // the downhill side — until it DAYLIGHTS where it meets natural ground. Where
    // it can't daylight within `falloff` (the reach), the residual step is capped
    // by a retaining wall (emitted as a StructureSet, not baked into the terrain).
    enum class Falloff { Smoothstep, DaylightBatter };
    Falloff falloffMode = Falloff::Smoothstep;
    double cutBatter = 1.0;    // uphill cut slope, rise:run (1.0 = 45°, steeper rock cut)
    double fillBatter = 0.6;   // downhill fill embankment, rise:run (gentler than cut)
    // Overlap priority (ADR-0075 Phase 2). Inside overlapping footprints the
    // HIGHEST priority wins; among equal priority the LOWEST plane wins (the
    // junction rule). So a road/pad (default 0) overrides a block grade (-1)
    // inside its footprint — a building pad stays flat over the tilted block it
    // sits on, and a block still grades to its streets. Equal priority everywhere
    // reproduces the original lowest-plane-wins behaviour exactly.
    int priority = 0;   // see kRoadFlattenPriority / kPadFlattenPriority
    int owner = -1;   // diagnostic: which chain/pad emitted this region (RT_POKE_SITE)
    double planeY(double x, double z) const { return c + dx * x + dz * z; }
};

// Knobs for the earthwork displacement field (procgen/earthwork.h). `reach` is
// the screening length — how far from a road the land is reshaped (Glenn:
// ~100 m, one block). `cell` the finest grid spacing; `margin` how far past
// the roads the field may extend (0 = 3 * reach).
struct EarthworkParams {
    bool   enabled = true;
    double cell = 4.0;
    double reach = 100.0;
    double margin = 0.0;
};

// A constant-height pad over a polygon (a city block apron sits flat at targetY).
TerrainFlatten makeFlattenPad(std::vector<Vec3> polygon, double targetY,
                              double falloff = 6.0);
// A ramped corridor for a road segment a->b carrying heights yA..yB across a
// rectangle of the given half-width (so the terrain follows the road's grade).
TerrainFlatten makeFlattenRamp(const Vec3& a, const Vec3& b, double yA, double yB,
                               double halfWidth, double falloff = 6.0);
// ONE SIDE of a banked ramp: the strip from the centreline a -> b out `width` metres to its left (side = +1, left =
// the direction rotated +90 in XZ) or right (side = -1), its plane rising `bank` metres per metre OUTWARD from the
// centreline. Two of them, each with its own side's bank, follow a road drawn higher at one edge than the other.
TerrainFlatten makeFlattenRampSide(const Vec3& a, const Vec3& b, double yA, double yB, double width, int side,
                                   double bank, double falloff = 6.0);

// Blend a set of flatten footprints over a natural height at one point: the
// strongest (closest) footprint wins, levelling to its plane inside and easing
// back to `base` across each footprint's falloff. The pointwise core both the
// noise terrain and the composable HeightField (terrain.conform) cut/fill with.
double applyFlatten(const std::vector<TerrainFlatten>& regions, double x,
                    double z, double base);
// Dilated variant: every footprint is grown by `dilate` metres for this query.
// Coarse samplers (a distant CDLOD node) pass ~half their cell size so a grid
// triangle can never straddle a narrow corridor and lift natural ground over it.
double applyFlatten(const std::vector<TerrainFlatten>& regions, double x,
                    double z, double base, double dilate);

// Spatial index over flatten footprints (ADR-0075 Phase 0): a uniform grid,
// sized to the union of the footprints (i.e. the city, not the whole world),
// binning each region by its falloff-expanded AABB. A height query then tests
// only the footprints near it instead of the whole list — applyFlatten is
// otherwise O(regions) per sample, and it runs per CDLOD vertex under
// terrainHeight, so it dominates terrain build at city scale. Pure accelerator:
// the indexed applyFlatten returns bit-for-bit the same height as the linear
// scan (parity-tested). Build once when the footprint set changes.
struct FlattenGrid {
    double originX = 0, originZ = 0;      // min corner of the union AABB
    double cell = 0;                       // grid pitch (m)
    int    nx = 0, nz = 0;                 // grid dimensions
    std::vector<std::vector<int>> bins;    // nx*nz cells, each a list of region indices
    bool empty() const { return bins.empty(); }
};
FlattenGrid buildFlattenGrid(const std::vector<TerrainFlatten>& regions);
// Indexed applyFlatten: identical result to the linear overloads, but visits
// only the regions binned near (x,z). `grid` must have been built from `regions`.
double applyFlatten(const FlattenGrid& grid, const std::vector<TerrainFlatten>& regions,
                    double x, double z, double base, double dilate);

// Coverage query: is (x,z) inside any flatten footprint grown by `dilate`
// metres? The vegetation scatter uses this as its keep-out test — nothing
// grows on a road deck, building pad, or graded lot (plus a small margin).
bool flattenCovers(const FlattenGrid& grid, const std::vector<TerrainFlatten>& regions,
                   double x, double z, double dilate);

// The flatten priority ladder, NAMED (floorplan-conformance round): grades
// -1, generic/script 0, ROADS 1, BUILDING PADS 2. Pads above roads is what
// seats a frontage building on its own pad — the road conform region
// overlaps the first metres of building depth (its half-width includes
// sidewalk + margins), and priority is a hard override, so with pads below
// roads every frontage facade stood on the road's plane, not its pad
// ("the middle is surrounded by terrain but the front edge is not").
// Roads still own everything pads don't cover; pads can never reach the
// carriageway by construction (roadClear).
constexpr int kRoadFlattenPriority = 1;
constexpr int kPadFlattenPriority = 2;

// Lowest ROAD plane (priority == kRoadFlattenPriority, exactly — pads now
// rank higher and must NOT be misread as roads) within `reach` of (x,z);
// +1e30 when none. Fix A of the frontage-seam plan: terrain grid corners
// near a corridor clamp to this so an adjacent lot pad's higher plane can't
// tilt a triangle across the sidewalk.
double roadPlaneNear(const FlattenGrid& grid, const std::vector<TerrainFlatten>& regions,
                     double x, double z, double reach);

// Is (x,z) inside (or within `dilate` of) a NON-road region (a building pad,
// a block grade) whose plane sits above `planeCut`? The LOD corner clamp
// exempts such corners: a frontage pad keeps its grade instead of being
// dragged down to the road plane. `dilate` must MATCH the height query's
// flatten dilate — the old 0 made the clamp reach further than the pad's
// protection exactly in the frontage strip.
bool padPlaneAbove(const FlattenGrid& grid, const std::vector<TerrainFlatten>& regions,
                   double x, double z, double planeCut, double dilate = 0.0);

// Heightfield terrain (ROADMAP 4 Phase B.2) — the first generator combining the
// noise field (3.7) and the mesh builder (3.3). Deterministic for a given Noise,
// so the same recipe rebuilds the same terrain (ADR-0021).
struct TerrainParams {
    float size = 100.0f;       // world units across, centered on the origin (XZ)
    int   resolution = 64;     // grid cells per side; vertices = (resolution+1)^2
    float heightScale = 10.0f; // peak height (noise is ~[-1,1] * this)
    double noiseScale = 0.02;  // frequency: multiplies world coords before noise
    int   octaves = 5;
    double warp = 0.0;         // domain-warp amount (0 = plain FBM)
    // Planar TILT: a linear ground ramp (metres of rise per metre of world),
    // added to the base relief. Lets a terrain slope from high ground down to a
    // sea/basin on one side — a coastal city on a hillside — without any radial
    // primitive. 0 = flat. e.g. tiltX = -0.05 drops the +x side 5 m per 100 m.
    double tiltX = 0.0;
    double tiltZ = 0.0;
    // Sea level (world Y). When a level has a water block, the loaders copy
    // water.seaLevel here so terrainColor can band the coast by height-ABOVE-SEA:
    // sea floor below it, a sand/rock shore just above, then the upland bands.
    // -1e30 = no sea (inland terrain colours exactly as before).
    double seaLevel = -1e30;
    // THE GROUND-COVER MAP (procgen/ground_cover.h). When set, terrainColor's rich entry colours
    // from it (grass / dirt / sand / rock / snow) instead of the height bands below, so the
    // terrain agrees with the grass field and the tree biomes. Null = the bands, as before.
    std::shared_ptr<const class GroundCover> cover;
    // TERRAIN LAYERS (procgen/ground_layers.h): with a cover, bake the cover's WEIGHTS into the
    // vertex colour (r grass, g dirt, b sand; rock the rest) for the TerrainLayers surface to
    // blend its textures by, instead of a finished colour.
    bool coverWeights = false;
    // HYDROLOGY (procgen/hydrology.h, ADR-0099): the river network the land drains into. When set,
    // terrainHeight cuts its channels into the base relief (before earthworks and flattening),
    // so every consumer of the ground sees them. Built by readTerrainParams from "rivers".
    std::shared_ptr<const class Hydrology> hydro;
    // COLOUR BANDS scale to the level's relief: `snowLine` is the height where
    // snow starts to win (the old hardcoded 74 m suited ~240 m peaks; a 450 m
    // range needs ~200+), `rockLine` where stone starts displacing ground cover.
    // Every other colour threshold (scree bench, snow meander amplitudes, the
    // dryness ramp) derives from these two, so one pair of numbers rescales the
    // whole mountain wardrobe. Defaults preserve existing levels.
    double snowLine = 74.0;
    double rockLine = 16.0;
    // Long-range relief: a ridged-MULTIFRACTAL layer (varied, sharp, irregular
    // peaks — not uniform bumps), domain-warped, added on top of the hill octaves.
    // 0 = off.
    float  mountainHeight = 0.0f;
    double mountainScale = 0.004;
    // Regional mask: where mountains rise vs grassland. A large-scale field gates
    // the mountain layer (smoothstep maskLo..maskHi over it), so a range sits in
    // part of the map and plains/foothills elsewhere. 0 scale = mountains
    // everywhere (no regions).
    double mountainMaskScale = 0.0;
    float  mountainMaskLo = -0.12f;
    float  mountainMaskHi = 0.30f;
    // Confine the mountain layer to the RANGE corridor: when true and a rangeSpine
    // is set, the mountain mask is multiplied by the spine's cross falloff, so the
    // big varied ridged peaks (`mountainHeight`) only rise ALONG the range and fade
    // to plains away from it. Lets a level use dramatic mountainHeight relief west
    // of a city without spiking the buildable ground at the origin. Default off, so
    // whole-map mountain levels (cdlod.json) are unchanged.
    bool   mountainAlongRange = false;
    // A mountain RANGE driven by a spine curve (range axis), instead of (or on
    // top of) the regional mask: uplift falls off with distance from the spine
    // (range -> foothills -> plains) and varies along it (tall massifs, low
    // passes). `rangeSpine` is a polyline of (x,_,z) points (sampled from the
    // authored control curve by the loader); empty = no range.
    std::vector<Vec3> rangeSpine;
    float rangeWidth = 220.0f;     // cross-axis falloff distance (to plains)
    float rangeHeight = 0.0f;      // peak uplift on the spine (0 = off)
    float rangeVariation = 0.55f;  // 0..1 along-spine height variation

    // A BRANCHING range: a ridge network (compiled from an L-system skeleton by
    // the loader). Each segment is a ridge axis with per-endpoint height (tall
    // main divide -> lower spurs by branch depth). Empty = no branching range.
    std::vector<RidgeSegment> rangeRidges;

    // AN ISLAND (ADR-0105): the land is an elongated island in the sea, and everything above --
    // the fbm, the tilt, the mountains, the range -- rises only on it. Its outline is an ellipse
    // (radius x aspect along `angleDeg`, radius across) broken by warped noise into bays and inlets,
    // plus a PENINSULA (a lobe out along penDeg) and a stretch of CLIFF coast (a plateau cliffHeight
    // up, dropping to the sea within a few tens of metres, between cliffFromDeg and cliffToDeg around
    // the centre). Inland of the beach the ground rises to plainHeight; past the coast the shelf falls
    // to -shelfDepth. `land` (see islandLand) is 0 at the coast, about 1 at the centre.
    struct Island {
        bool on = false;
        double cx = 0.0, cz = 0.0;
        double radius = 6500.0, aspect = 1.45, angleDeg = 20.0;
        double coastNoise = 0.22, coastScale = 0.00032;
        double penDeg = -1e9, penLength = 2600.0, penWidth = 900.0;   // penDeg < -1e8: none
        double cliffFromDeg = 0.0, cliffToDeg = 0.0, cliffHeight = 0.0;
        double plainHeight = 14.0, shelfDepth = 45.0;
        // THE SEABED (ADR-0631): when on, the sea floor is a real one instead of the one flat shelf -- the beach's
        // concave equilibrium profile (Dean 1991: depth grows as the distance offshore to the 2/3) out across the
        // shelf to shelfDepth at shelfWidth, then the continental slope down to the ocean floor at oceanDepth over
        // slopeWidth; on the shelf, sandbars along the coast (the first barFirst out, each next barGrowth times as far,
        // barHeight high and barWidth wide, broken along the shore) and reefs (patches of a warped fbm rising to reefTop below the
        // surface over reefCover of the shelf between reefFrom and reefTo offshore, in patches). Off: the flat shelf, as before.
        // Land (above the sea) is untouched either way.
        struct Seabed {
            bool on = false;
            double shelfWidth = 1500.0, slopeWidth = 8000.0, oceanDepth = 3000.0, faceSoft = 60.0;
            int bars = 2;
            double barFirst = 120.0, barGrowth = 1.9, barHeight = 2.0, barWidth = 25.0, barBreak = 0.45;   // (a bar must outgrow the beach's slope to leave a trough behind it)
            double reefCover = 0.12, reefScale = 0.003, reefTop = 1.2, reefFrom = 150.0, reefTo = 1400.0;
        } seabed;
    } island;

    // Cut/fill footprints (ADR-0038): where a city road or block sits, the raw
    // noise is graded flat to a target surface so the ground doesn't poke through
    // the carriageway and the road sits on level earth. Applied last in
    // terrainHeight, so the mesh, the collider, the CDLOD field and every
    // placement query all see the same levelled ground. Empty = pristine terrain.
    std::vector<TerrainFlatten> flatten;
    // Optional spatial index over `flatten` (ADR-0075 Phase 0). Null => the
    // linear scan (unchanged behaviour). Shared so copying the recipe into
    // closures/entities stays cheap; rebuild via buildFlattenGrid after the
    // footprint set is assembled. terrainHeight uses it when present.
    std::shared_ptr<const FlattenGrid> flattenIndex;
    // The WEATHERED GROUND (optional, ADR-0126). When set, terrainHeight samples this
    // pre-baked grown-and-weathered height field as its base -- the drainage and
    // ridges the analytic noise can't produce -- instead of the raw analytic relief.
    // CDLOD, the collider and every placement query read terrainHeight, so this is
    // how the bake reaches the runtime terrain. Built by erodedForTerrain
    // (level_params.h) from the terrain block's "weather"; null = pure analytic.
    // The cut/fill flatten still applies on top.
    std::shared_ptr<const std::function<double(double, double)>> erodedBase;
    // THE EARTHWORK FIELD (procgen/earthwork.h): a smooth displacement fitted
    // to the road carve and ADDED to the base relief before the flatten stamps
    // apply — the ground follows the road network instead of meeting it in an
    // 8 m bank. Null = off. Copies of the params carry it (that is how lots,
    // pads, CDLOD, colliders and the census all see the same ground); any
    // "natural" sampler derived from a copy must reset it, or the road solve
    // would measure against ground already shaped to the roads.
    std::shared_ptr<const std::function<double(double, double)>> earthwork;
    EarthworkParams earthworkParams;   // how to build it (level JSON terrain.earthwork)
};

// Refresh params.flattenIndex from params.flatten (ADR-0075 Phase 0). The index
// is a derived cache keyed by position in `flatten`, so it MUST be rebuilt in
// lockstep whenever the cut/fill set is assigned or mutated — a stale index would
// sample the wrong regions. Cheap; clears the index when `flatten` is empty. Call
// after finishing a flatten assembly; copies that never touch `flatten` keep the
// (shared) index safely.
void rebuildFlattenIndex(TerrainParams& params);

// Build a branching ridge network from a planar L-system skeleton (consumer #2
// of the shared Skeleton): a main divide throws off spur ridges, sub-spurs, etc.
// Height falls by branch depth (depthFalloff). Lays the turtle's growth plane
// (x, y) onto the ground (x, z). Feeds TerrainParams::rangeRidges.
std::vector<RidgeSegment> buildRangeRidges(float length, float branchAngle,
                                           float falloff, float leaderFalloff,
                                           int iterations, float height,
                                           float depthFalloff, float angleJitter,
                                           uint32_t seed);

// Sample the terrain height at a world (x, z). The single source of truth for
// the surface — the mesh is built from it, and scatter/placement queries it
// directly (height, and slope via finite differences) without needing the mesh.
double terrainHeight(const TerrainParams& params, const Noise& noise,
                     double worldX, double worldZ);
// Coarse-sampler variant: `flattenDilate` grows the cut/fill footprints for
// this query (see applyFlatten's dilated overload). 0 = exact footprints.
double terrainHeight(const TerrainParams& params, const Noise& noise,
                     double worldX, double worldZ, double flattenDilate);

// The RAW analytic relief at (x, z): fbm base + mountain/range/ridge layers, with
// NO erosion and NO cut/fill. terrainHeight uses this as its base when no eroded
// field is baked, and the weather bake grows and weathers THIS into params.erodedBase.
double terrainBaseHeight(const TerrainParams& params, const Noise& noise,
                         double worldX, double worldZ);
// The island's land field at (x, z): 0 on the coast, positive inland (about 1 at the centre),
// negative at sea. Meaningful only with params.island.on.
double islandLand(const TerrainParams& params, const Noise& noise, double worldX, double worldZ);
// ...and how far out to sea (x, z) lies, metres from the coast (about: the outline's field scaled by the radius; the
// peninsula's by its width), 0 on land. The land field saturates a little way out (the lobe's open sea), so it cannot
// say how far out the sea is; this can (the seabed, ADR-0631).
double islandOffshore(const TerrainParams& params, const Noise& noise, double worldX, double worldZ);
// The seabed's reefs at (x, z): 0..1, 0 off the reefs or with no seabed (ADR-0631; the ground cover's rock)
double seabedReefAt(const TerrainParams& params, const Noise& noise, double worldX, double worldZ);

// Sample a smooth spine polyline from authored control points (Catmull-Rom) for
// TerrainParams::rangeSpine. Points are (x, 0, z).
std::vector<Vec3> sampleRangeSpine(const std::vector<Vec3>& controls,
                                   int samples = 80);

// Height/slope-based ground color (ROADMAP 4 Phase D): grass on low flats, rock
// on steep or high ground, plus a noise term to break up the bands. `normalUp`
// is the surface normal's y (1 flat, 0 vertical); `noiseValue` ~[-1,1] varies
// it. Pure and testable; baked into the terrain's per-vertex colors.
Vec3 terrainColor(double height, double normalUp, double noiseValue);
// Rich per-position variant: samples multi-frequency noise so the palette textures
// like a layered field (macro colour regions, ragged snowline, mottled stone, fine
// grain), plus a CURVATURE term (4 extra height taps) — gullies read wetter/
// darker and hold snow tongues, ridges stay bare. Band heights scale with
// params.snowLine/rockLine. Used by the mesh bakers; the 3-arg form is for tests.
// The layered surface's fifth weight (ground-cover map, coverWeights): snow, 0..1. The drawn
// terrain carries it in the vertex's u (the layers sample by world position, not UV); 0 when
// the level has no cover map or draws it as a flat colour.
double terrainSnowWeight(double worldX, double worldZ, double height, double normalUp,
                         const TerrainParams& params, double normalX = 0.0, double normalZ = 0.0);
// normalX/Z (optional): the rest of the surface normal -- the ground cover lowers snow on shaded faces and
// runs it down the fall line (ADR-0118); 0,0 = only the slope is known
Vec3 terrainColor(double worldX, double worldZ, double height, double normalUp,
                  const Noise& noise, const TerrainParams& params, double normalX = 0.0, double normalZ = 0.0);

// Build the terrain mesh: a grid in the XZ plane with y = terrainHeight, smooth
// normals, planar UVs spanning [0,1], and per-vertex height/slope coloration
// (terrainColor) baked in. Centered on the origin.
RenderMesh generateTerrain(const TerrainParams& params, const Noise& noise);
// The height of the DRAWN grid terrain at (x, z): the triangle of a regular grid (corner
// `origin`, spacing `step`, each cell split a->d as MeshBuilder::gridIndices winds it) that
// generateTerrain / generateTerrainChunks emit, interpolated -- not the smooth field, which on
// a rounded hill stands above the mesh's flat triangles (and planted trees floated).
double terrainGridSurfaceHeight(const TerrainParams& params, const Noise& noise, double x, double z,
                                double origin, double step);

// Build one square annular ring of terrain from inner to outer half-extent at
// `cells` resolution (coarse), with a hole for the inner (higher-detail) tile.
// Used to extend terrain to the horizon as concentric coarsening LOD rings —
// cheap distant mountains/hills. Same height field as generateTerrain.
RenderMesh generateTerrainRing(const TerrainParams& params, const Noise& noise,
                               float innerHalf, float outerHalf, int cells);

// Concentric LOD rings around the central tile: `levels` rings, each doubling
// the extent (so triangle count per ring stays ~constant while coverage grows
// geometrically). Ring 0 starts at the central tile's edge (size/2).
std::vector<RenderMesh> generateTerrainLOD(const TerrainParams& params,
                                           const Noise& noise, int levels,
                                           int cells = 40);

// One generated terrain chunk: a world-space mesh plus its tight world AABB, grid
// coordinate, and whether it should carry a collider. Position is baked into the
// vertices (identity transform), matching generateTerrain.
struct TerrainChunk {
    RenderMesh mesh;
    Vec3 boundsMin;        // world-space tight AABB (spans the chunk's height range)
    Vec3 boundsMax;
    int  cx = 0, cz = 0;   // chunk grid coordinate (0,0 = min corner)
    bool collider = false; // near chunks: the player walks on them
};

// Tile a bounded square world into a grid of terrain chunks (ADR-0034 Phase 1),
// replacing the single origin-centred tile + concentric rings. The world is
// `chunksPerSide` x `chunksPerSide` chunks of `chunkSize` world units each,
// centred on the origin. Each chunk is meshed independently at `resolution` cells
// per side from the shared height field, so it has its own tight AABB for frustum
// culling. Normals are taken analytically from the height field (finite
// differences), so they are continuous across chunk borders and seams don't show
// — no T-junction cracks (matching grids share exact edge vertices) and no skirts
// needed. A chunk is flagged for a collider when its centre is within
// `colliderRadius` world units of the origin.
std::vector<TerrainChunk> generateTerrainChunks(const TerrainParams& params,
                                                const Noise& noise,
                                                int chunksPerSide, float chunkSize,
                                                int resolution, float colliderRadius);

// Analytic surface normal of the height field at world (x, z), from central
// finite differences at offset `eps`. Used for seamless per-chunk normals; also
// handy for placement queries.
Vec3 terrainNormal(const TerrainParams& params, const Noise& noise,
                   double worldX, double worldZ, double eps);

}  // namespace engine

#endif
