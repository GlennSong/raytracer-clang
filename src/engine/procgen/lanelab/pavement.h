#ifndef RAYTRACER_ENGINE_PROCGEN_LANELAB_PAVEMENT_H
#define RAYTRACER_ENGINE_PROCGEN_LANELAB_PAVEMENT_H

// The 2-D pavement and its 3-D surfaces (ADR-0083). Footprints: one polygon per lane.
// Closing fills gores and kerb returns only where two same-level footprints actually meet.
// Layers (shoulder, sidewalk, median) are ring differences around the roads. Then ONE
// constrained Delaunay over every lane outline: each triangle is classified by the lanes
// that cover its centroid, those lanes cluster by height into LEVELS (one surface per level:
// an overpass is two levels, a merge is one), each level's owner is its highest-ranked lane,
// and vertices weld across triangles by plan position and height into connected surfaces.

#include "engine/procgen/lanelab/deck_height.h"
#include "engine/procgen/lanelab/geom2d.h"
#include <array>
#include <map>
#include <vector>

namespace engine {
namespace lanelab {

struct DeckVertex { Vec2 xy; double z; };

struct Surface {
    std::vector<DeckVertex> verts;
    std::vector<std::array<int, 3>> tris;   // CCW in plan
    std::vector<int> triOwner;              // lane index per triangle
    std::vector<std::pair<int, int>> boundary;   // edges used by exactly one triangle, in CCW triangle order (interior on the left)
    std::vector<int> owners;                // distinct lanes
    double area = 0, thick = 0.5;
    int nonManifold = 0, cracks = 0, boundaryOdd = 0;
    struct CrackSample { Vec2 xy; double dz; std::vector<int> owners; };
    std::vector<CrackSample> crackSamples;   // the worst few, for diagnosis
};

struct PairStats { double sameLevelArea = 0, separatedArea = 0, dz = 0; };

struct Pavement {
    std::vector<PolySet> footprints;        // per lane, after closing pieces were merged in
    PolySet surface, shoulder, sidewalk, median;
    std::vector<std::vector<int>> partners; // per lane
    std::map<std::pair<int, int>, PairStats> pairs;
    std::vector<Surface> decks;
    std::vector<double> islands;            // holes 1..2000 m²
    int enclosedBlocks = 0, triangles = 0;
    double closingAdded = 0;
};

// Footprints + closing + layers (needs the lanes' own heights for the same-level test).
void buildFootprints(const RoadLabGraph& g, const LaneSet& L, const DeckHeight& H, Pavement& out);
// The arrangement, levels, partners and welded surfaces. Sets H's partners as a side effect.
void buildSurfaces(const RoadLabGraph& g, const LaneSet& L, DeckHeight& H, Pavement& out);

// Triangulate one polygon (with holes) of a layer; z from the nearest contributing road.
struct FlatMesh { std::vector<DeckVertex> verts; std::vector<std::array<int, 3>> tris; std::vector<std::pair<int, int>> boundary; };
std::vector<FlatMesh> layerMeshes(const RoadLabGraph& g, const DeckHeight& H, const PolySet& layer, const std::vector<int>& roads);

}  // namespace lanelab
}  // namespace engine

#endif
