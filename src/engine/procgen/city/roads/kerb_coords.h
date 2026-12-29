#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_KERB_COORDS_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_KERB_COORDS_H

// WHERE A SIDEWALK LIES BESIDE ITS KERB (ADR-0793): each vertex's UV becomes u, the metres in from the kerb, and v, the
// metres along it, so a sidewalk can be drawn as one is laid -- a kerbstone, then slabs that follow the street and turn
// its corners (surfaces.glsl's surfKerbedWalk).
//
// Done as the city's meshes are handed over (lanes_builder.cpp), from the kerb loops the bake already holds: no re-bake.
#include "engine/procgen/city/roads/road_entity.h"
#include "renderer/renderer.h"

#include <cstdint>
#include <vector>

namespace engine::roads {

// Along the kerb a slab is about this long; each loop's metres are stretched a little to hold a whole number of slabs, so
// the joints meet where the loop closes. (surfaces.glsl draws them: SURF_WALK_SLAB.)
constexpr double kWalkSlab = 1.3;
// What has no kerb beside it (a footpath's deck, a step's faces) lies this far "in": no kerbstone is drawn there.
constexpr double kNoKerb = 13.0;

// Rewrites `sidewalk`'s UVs from the kerb loops within `reach` metres. A triangle over which the coordinates bend (round a
// corner) is cut into smaller ones on its own plane; the surface itself does not move.
void layKerbCoords(RenderMesh& sidewalk, const std::vector<Poly2>& kerbs, double reach);

// THE ROAD, FROM ITS KERBS (ADR-0805): a street wears as a whole -- dirt and oil toward the kerbs, a middle the traffic
// polishes -- so its asphalt asks how far the nearest kerb is. That changes smoothly over the road and the road's own
// triangles are as large as its shape allows, so it is a small picture of the ground and not cut into them: 8 bits a metre
// of ground, read by world position (surfaces.glsl's surfCarriageway). It goes on behind the kerb, below 0, so that it is
// right up to the kerb's line between two of its texels.
constexpr double kMidStreet = 6.0;        // a kerb further than this is no nearer than this
constexpr float kNoRepair = 100.0f;       // (surface_ids.glsl: SURF_NO_REPAIR)
constexpr double kKerbMapCell = 1.0;      // metres a texel
constexpr double kKerbMapFrom = -1.5, kKerbMapTo = kMidStreet;   // what 0 and 1 stand for (surface_ids.glsl: SURF_KERBMAP_FROM, _TO)

struct KerbMap {
    int nx = 0, nz = 0;
    Vec2 lo;                     // where the first texel's centre stands
    std::vector<uint8_t> grey;   // nx * nz, rows along x
    bool empty() const { return grey.empty(); }
    double at(const Vec2& p) const;   // metres from the kerb, as the shader reads it
};
KerbMap streetKerbMap(const RenderMesh& asphalt, const std::vector<Poly2>& kerbs);

}  // namespace engine::roads

#endif
