#ifndef RAYTRACER_ENGINE_PROCGEN_LANELAB_DECK_MESH_H
#define RAYTRACER_ENGINE_PROCGEN_LANELAB_DECK_MESH_H

// lanelab -> engine RenderMesh, through MeshBuilder's winding rule. World is (x, height, z):
// lanelab's plan Vec2 (x, y) lands on (x, z). Decks carry lane-local UVs (u = lateral metres
// from the owning lane's centreline, v = station along its parent spine).

#include "engine/procgen/lanelab/lanelab.h"
#include "renderer/renderer.h"
#include <string>
#include <vector>

namespace engine {
namespace lanelab {

struct NamedMesh { std::string name; RenderMesh mesh; Vec3 color; };

// One mesh per material: asphalt (deck tops and bottoms), concrete (walls, piers), sidewalk,
// shoulder, median, paint white, paint yellow, terrain. Empty meshes are omitted.
std::vector<NamedMesh> buildMeshes(const Result& r);

}  // namespace lanelab
}  // namespace engine

#endif
