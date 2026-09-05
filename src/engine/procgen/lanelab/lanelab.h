#ifndef RAYTRACER_ENGINE_PROCGEN_LANELAB_LANELAB_H
#define RAYTRACER_ENGINE_PROCGEN_LANELAB_LANELAB_H

// lanelab pipeline (ADR-0083): graph -> lanes -> profiles -> footprints -> arrangement ->
// surfaces -> terrain conform -> stats and invariants. Headless, engine types in and out.

#include "engine/procgen/lanelab/pavement.h"
#include "engine/procgen/lanelab/terrain_conform.h"
#include <memory>
#include <string>
#include <vector>

namespace engine {
namespace lanelab {

struct Pier { int edge; Vec2 xy; double z0, z1; };

struct Check { std::string name, detail; bool ok; };

struct Result {
    RoadLabGraph graph;
    LaneSet lanes;
    std::unique_ptr<DeckHeight> heights;
    Pavement pavement;
    std::vector<Pier> piers;
    std::map<std::string, double> bridgeLen;   // per edge
    bool hasTerrain = false;
    HeightGrid terrain;                        // conformed
    ConformStats conform;
    std::vector<std::pair<int, int>> adjacent;
    double nodeMismatchBefore = 0, nodeMismatchAfter = 0, seconds = 0;
    std::map<std::string, double> timings;
};

std::unique_ptr<Result> build(RoadLabGraph graph);   // heap: DeckHeight holds references into the result
std::vector<Check> invariants(const Result& r);
std::string summary(const Result& r);

}  // namespace lanelab
}  // namespace engine

#endif
