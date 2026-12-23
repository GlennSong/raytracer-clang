#ifndef RAYTRACER_ENGINE_CITY_GROW_H
#define RAYTRACER_ENGINE_CITY_GROW_H

// GROWING THE CITY: one function, every host (Glenn, 2026-09-22: "for building the
// city should be one path right?", after 2026-09-21: "I don't know why the editor
// should end up building a procedurally generated city different than any other
// path. There should only be one path.").
//
// lotGrowSetupForLevel (ADR-0084 B) already made the PARAMETERS one derivation.
// What stayed duplicated was the CALL around them — which blocks, which streets a
// door faces, the lane-built city's margin and paving datum, whether geometry is
// wanted at all — written out three times: in LevelLoader::growCityLots, in the
// `lots` bundle producer, and again in the offline tracer's level_scene, which
// re-derived the hub list and the coreness centre by hand and so grew a different
// city than the game whenever a level authored its own districts (ADR-0090).
//
// A host still owns its CACHING (the loader and the producer read and write
// bundles; the offline tracer grows in place). It no longer owns the rules.

#include "engine/lot_grow_setup.h"
#include "engine/procgen/city/city_lots.h"
#include <functional>
#include "engine/procgen/city/polygon.h"
#include "engine/procgen/city/road_network.h"
#include "engine/procgen/terrain_field.h"

#include <nlohmann/json.hpp>

#include <string>
#include <vector>

namespace engine {

// The blocks a city grows on arrive one of three ways, and a host fills exactly one:
//
//   HOLES    a builder that paved a whole city (RoadProducts): the pavement's
//            holes ARE the blocks, the road model's streets are what doors face
//            (`roads`), and its kerb band is the pavement a door walks out to.
//   BLOCKS   the same holes, already run through cityBlocksFromHoles.
//   AUTHORED a level with no roads draws its blocks by hand (citysim.blocks).
struct CityGrowInputs {
    LotCitysim citysim;   // the citysim fields the lot pass reads, and only those (lot_citysim.h, ADR-0457)
    std::string levelDir;
    HeightField padGround;              // what the lot pads grade off (eroded + the road carve)
    const std::vector<RoadEntity>* nets = nullptr;   // the level's road entities: their look (sidewalk, curb)
    const std::vector<Poly2>* holes = nullptr;   // HOLES: un-inset, straight from the builder
    const std::vector<Poly2>* blocks = nullptr;  // HOLES, already run through cityBlocksFromHoles
    const std::vector<std::vector<Vec2>>* water = nullptr;   // HOLES: rivers and lakes the blocks stand back from (levelWaterKeepOut)
    const LotRoadInputs* roads = nullptr;        // HOLES: the streets a door faces and the drawn deck (city_lots.h)
    double pavedSidewalk = 0.0;                  // HOLES: the band that was actually paved
    LotGroundWithFn groundWith;
    double groundMeshCell = 0.0;
    const Vec2* enterableAt = nullptr;   // the spawn building grows enterable (ADR-0080)
    // The ground already carries the streets (a lane city's earthwork field): no block planes or terraces
    // -- the smooth field IS the grade (Glenn: "not a huge fan of the terraced terrain look").
    bool smoothGround = false;
    // The height of the street in front of a building (lanesStreetHeight): its pad takes it (LotParams).
    std::function<bool(Real, Real, Real*)> streetHeight;
    std::function<bool(Real, Real, Real*)> sidewalkTop;   // the drawn sidewalk's top (LotParams)
    std::function<bool(Real, Real)> nearFreeway;   // lanesNearFreeway (LotParams)
    std::function<bool(const std::vector<Vec2>&)> trackKeepOut;   // lanesTrackKeepOut (LotParams)
    std::shared_ptr<const LotTileHooks> tiles;   // the tiles' host (LotParams::tiles, ADR-0504); none: every part kept
};

// `setupOut` (optional) receives the parameters the grow ran with — the loader
// wants its resolved script paths for the watch list, tests want the rest.
NetLotResult growCity(const CityGrowInputs& in, LotGrowSetup* setupOut = nullptr);

// The style and archetype books this level would grow with, resolved but not parsed —
// a host's file-watch list, on a load that reads its lots from a bundle and grows nothing.
std::vector<std::string> cityGrowScriptFiles(const std::string& levelDir);

// The pavement's holes as city blocks: ONE spelling of the inset and the minimum
// width, which three call sites had each written out with its own constants.
std::vector<Poly2> cityBlocksFromHoles(const std::vector<Poly2>& holes,
                                       const std::vector<std::vector<Vec2>>* water = nullptr);

}  // namespace engine

#endif
