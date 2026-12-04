#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_WATER_MESH_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_WATER_MESH_H

#include "polygon.h"          // Vec2
#include "buildability.h"     // HeightField
#include "../../mesh_builder.h"   // RenderMesh, MeshBuilder, Vec3

#include <cstdint>
#include <memory>
#include <vector>

namespace engine {

// A flat water surface at `seaLevel` over the region [lo,hi], wet only where the terrain floor sits below the sea.
// What the Water surface shader needs of it, per point, with NO dependence on a depth buffer:
//   depth = seaLevel - floorHeight (negative on land corners), the depth-colour gradient;
//   shore = SHORE distance (metres from the waterline, + offshore, - inland, capped at the wider of foamBand and
//           surfBand), the foam and the surf (ADR-0330).
// Drawn with a Surface::Water material (low roughness + <1 opacity), so waves + foam animate on windTime and it
// reflects via SSR / fresnel.
struct WaterMeshParams {
    double seaLevel = 0.0;
    Vec2   lo{-500, -500};
    Vec2   hi{ 500,  500};
    double cell     = 10.0;   // water grid step (m); shore detail comes from the shader
    double foamBand = 60.0;   // shore-distance cap (m)
    double surfBand = 120.0;  // ...and how far out the breakers roll from (0: none -- a pool)
    // Which cells are sea, when not `floor`: the NATURAL ground, so a river channel cut below
    // sea level near its mouth stays the river's (hydrology waterMesh), not a staircase of sea.
    HeightField extent;
};

// THE SEA MAP (ADR-0620): the one bake of a water body. Corner values on the `cell` grid from `lo` -- (nx+1) x (nz+1)
// depths and shore distances -- and a flag per cell, nx x nz: is it water (any corner below the sea on the extent's
// ground). Everything that draws or asks about the water reads it: the grid mesh (pools, the offline tracer), the
// sea's rings (their per-pixel map, seaMapTexels) and the sea's cells (the swimmer's Sea, the rivers' clip).
struct SeaMap {
    double level = 0.0;
    Vec2 lo{0, 0};
    double cell = 10.0;
    int nx = 0, nz = 0;
    std::vector<float> depth, shore;   // per corner, row-major, (nx + 1) a row
    // ...and the distance out to sea from the waterline, not capped at the surf's band (up to kOffshoreCap): where a bar
    // or a reef far out breaks the waves, the breakers' crests are laid along it (ADR-0631)
    std::vector<float> offshore;
    static constexpr float kOffshoreCap = 4000.0f;
    std::vector<uint8_t> wet;          // per cell, row-major, nx a row
    // THE OPEN OCEAN BEYOND (ADR-0631): a coarse map of the same seabed over a wider square, read past this one's edge
    // (its depth, its shore distance) instead of this map's edge running on -- the deep ocean floor out to the horizon
    std::shared_ptr<const SeaMap> outer;
    bool empty() const { return nx <= 0 || nz <= 0; }
    bool covers(double x, double z) const {
        return x >= lo.x && z >= lo.y && x <= lo.x + nx * cell && z <= lo.y + nz * cell;
    }
    float depthAt(int i, int j) const { return depth[static_cast<std::size_t>(j) * (nx + 1) + i]; }
    float shoreAt(int i, int j) const { return shore[static_cast<std::size_t>(j) * (nx + 1) + i]; }
    bool wetAt(int i, int j) const { return wet[static_cast<std::size_t>(j) * nx + i] != 0; }
    // At any point: bilinear over the corners; past the map's edge, its edge (the sea runs on as it leaves the map).
    float depthAt(double x, double z) const;
    float shoreAt(double x, double z) const;
};
SeaMap buildSeaMap(const HeightField& floor, const WaterMeshParams& p);

// The sea map as one RGBA texture of (nx+1) x (nz+1) texels: r the depth and g the shore distance at texel (i, j)'s
// corner; b 1 when cell (i, j) is water (the cell whose low corner it is; the last row and column copy their
// neighbour); a the distance offshore, uncapped (ADR-0631). The shader samples r, g and a bilinearly, texel centres on
// the corners, and fetches b by cell.
std::vector<float> seaMapTexels(const SeaMap& m);

// The map's wet cells as a grid mesh, a vertex per corner (u depth, v shore): pools and the offline tracer's scene.
RenderMesh buildWaterMesh(const SeaMap& m);
RenderMesh buildWaterMesh(const HeightField& floor, const WaterMeshParams& p);

// The map's wet cells, as squares: what other water surfaces clip against so the two meet edge to edge and never
// overlap, and where the swimmer's Sea is.
std::vector<std::vector<Vec2>> seaMapCells(const SeaMap& m);

// THE SEA'S RINGS (ADR-0620): the sea drawn round the camera out to the horizon, fine near and coarse far.
// Ring 0 is a square of 2*cells x 2*cells cells of `cell` metres about the origin; ring k (k >= 1) the square annulus
// between half-widths cells*cell*2^(k-1) and cells*cell*2^k, its cells twice ring k-1's. Rings are added until one
// reaches `reach`. Where a ring meets the finer one inside it, its cells along that edge fan to the finer ring's
// midpoints, so every edge is shared whole by the triangles either side: no crack, no T-junction.
// The mesh sits about the origin; the renderer moves it with the camera (FLAG_CAMERA_GRID): each vertex by the
// camera's position floored to the cell of the coarsest ring it belongs to (seaRingSnap), so every vertex stays on
// its own ring's world grid.
struct SeaRingParams {
    double cell = 2.0;       // ring 0's cell (m): fine enough near the camera to carry the 21 m wave train (ADR-0632)
    int cells = 16;          // ring 0's half-width in its cells (even, at least 4: ringCells)
    double reach = 120000;   // the outer ring's half-width at least (m): past the far plane, into the haze
    int levels() const;                  // how many rings
    int ringCells() const;               // `cells`, made even and at least 4
    double halfWidth(int ring) const;    // a ring's outer half-width (m)
};
// `map` (may be null): u/v baked at each vertex's rest position, for a backend that draws the rings unmoved.
RenderMesh seaRings(const SeaRingParams& r, double seaLevel, const SeaMap* map);
// The cell a ring vertex at rest position (x, z) moves by: that of the coarsest ring it belongs to (mesh.vert's rule).
double seaRingSnap(const SeaRingParams& r, double x, double z);

}  // namespace engine

#endif
