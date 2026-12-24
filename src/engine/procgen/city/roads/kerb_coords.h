#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_KERB_COORDS_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_KERB_COORDS_H

// WHERE A SIDEWALK LIES BESIDE ITS KERB (ADR-0793): each vertex's UV becomes u, the metres in from the kerb, and v, the
// metres along it, so a sidewalk can be drawn as one is laid -- a kerbstone, then slabs that follow the street and turn
// its corners (surfaces.glsl's surfKerbedWalk).
//
// Done as the city's meshes are handed over (lanes_builder.cpp), from the kerb loops the bake already holds: no re-bake.
#include "engine/procgen/city/roads/road_entity.h"
#include "renderer/renderer.h"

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

// THE ROAD, FROM ITS KERBS: a street wears as a whole -- dirt and oil toward the kerbs, a middle the traffic polishes --
// so its asphalt's UV is u, the metres from the nearest kerb (kMidStreet where that is further), and v, along that kerb.
// u is right everywhere, across a junction too; v only near a kerb.
constexpr double kMidStreet = 6.0;
void layStreetCoords(RenderMesh& asphalt, const std::vector<Poly2>& kerbs);

}  // namespace engine::roads

#endif
