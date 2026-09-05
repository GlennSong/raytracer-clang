#ifndef RAYTRACER_ENGINE_PROCGEN_LANELAB_ROAD_TWIN_H
#define RAYTRACER_ENGINE_PROCGEN_LANELAB_ROAD_TWIN_H

// The lab network as the engine's own RoadEntity (ADR-0083 integration seam), so everything
// downstream that walks RoadEntity — the lot pass, the city map, street furniture — sees
// lanelab's streets without a second pipeline. Nodes at each spine's corners (Douglas-Peucker 0.25 m,
// runs capped at `nodeSpacing`), edges with the class and paved width, deck heights as absolute node
// elevations on freeway and ramp edges, the carriageway centrelines as plan.freewayPlans
// (the lot pass's right-of-way band). The STREET subgraph is planarised: every crossing and
// every T within 0.5 m becomes a shared node, which is what extractBlocks needs to close a
// block face. Freeways and ramps are grade-separated from streets: neither split nor splitting.

#include "engine/procgen/city/road_net.h"
#include "engine/procgen/lanelab/lanelab.h"

namespace engine {
namespace lanelab {

RoadEntity roadTwin(const Result& r, double nodeSpacing = 60.0);

}  // namespace lanelab
}  // namespace engine

#endif
