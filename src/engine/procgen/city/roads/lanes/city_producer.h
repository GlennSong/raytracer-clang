#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_LANES_CITY_PRODUCER_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_LANES_CITY_PRODUCER_H

// The procedural city as the first bundle producer (ADR-0084). For every shape:"lanelab" entity of a
// level it runs the lane lab and writes what the loader instantiates — the material meshes split by
// render cell, the conformed ground, the drawn deck and kerb line, and the un-inset
// pavement holes the lot pass turns into blocks — under `city/e<ordinal>/...`. The loader reads exactly
// these sections back (readCityProducts) and instantiates from them whether they came from disk or from a
// build a moment ago, so a cold level and a cached level are the same geometry to the byte.
//
// Identity: the bytes of each entity's graph file (or its inline graph) and of the terrain grid file the
// graph references, the render cell size, sizeof(Real), kCityFormatVersion and kLanesBuildTag — the tag
// is bumped by hand whenever the lab's output changes (that is the rule; the key cannot see code).

#include "engine/bundle/bake.h"
#include "engine/bundle/codecs.h"
#include "engine/procgen/city/roads/lanes/lanes.h"
#include "engine/procgen/city/roads/lanes/road_graph_spec.h"
#include "engine/procgen/city/rail_track.h"

#include <string>
#include <vector>

namespace engine {
namespace roads::lanes {

constexpr int kCityFormatVersion = 1;
constexpr const char* kCityProducerName = "city";
extern const char* const kLanesBuildTag;
extern const char* const kRailBuildTag;   // keyed only by graphs that use a track class

void registerCityProducer();   // idempotent

// ONE obtain per level per process. The bundle is expensive and RT_NOCACHE builds it in
// memory every time it is asked for, so the loader's terrain pre-pass and the lanes road
// builder asking separately would build the same city twice. Both come here instead.
// `status` (optional) takes the obtain's own status line. Never null on success.
std::shared_ptr<bundle::Bundle> levelCityBundle(const bundle::LevelInputs& in,
                                                std::string* status = nullptr);
void forgetLevelCityBundles();   // between levels / tests: drop what is held

struct CityEntity {
    int ordinal = 0;        // n-th lanelab entity of the level: the section namespace
    int entityIndex = 0;    // position in the level's entities array
    nlohmann::json block;   // the entity's "lanelab" block
    std::string graphPath;  // empty when the graph is inline ("edges" in the block)
    bool inlineGraph = false;
};
// Every entity of the level that IS a lane-built city, in array order. Two spellings,
// one meaning: shape:"lanelab" (the lab's own, with a "lanelab" block) and the roads
// module's shape:"road" whose road block says `"builder": "lanes"` (ADR-0089). The
// ordinal — which the bundle sections are named by — counts both.
std::vector<CityEntity> cityEntities(const nlohmann::json& level);
// The ordinal of the city entity at `entityIndex` in the level's entities array, or
// -1 when that entity is not a city. This is the map from "which entity the loader is
// on" to "which section of the bundle is its city".
int cityOrdinalForEntity(const nlohmann::json& level, int entityIndex);
double cityRenderCell(const nlohmann::json& level);   // citysim.renderCell, default 250 m
std::string citySectionPrefix(int ordinal);          // "city/e<ordinal>/"
RoadLabGraph loadCityGraph(const CityEntity& e);      // the loader's rule: inline "edges" or the "graph" path

struct CityCellMesh { int cx = 0, cz = 0; bundle::PackedMesh mesh; };
struct CityProducts {
    bool hasTerrain = false;
    bundle::HeightGridBlob ground;
    // (No copy of the road graph is made: every agent routes on the street map built from the road model at load,
    // ADR-0425, and the lot pass reads the road model's streets and the deck below, ADR-0430. A bundle baked before
    // still holds the sections `roads/nav`, `roads/twin` and `roads/lotnav`; nothing reads them.)
    std::vector<Ring> holes;        // un-inset pavement holes >= 2000 m² (blocks after the level's sidewalk inset)
    // THE DRIVING SURFACE, as a queryable field, and the kerb line around it. Everything the
    // sim stands ON a road reads these: moving traffic, parked cars, painted bays, signal
    // poles, crosswalk decals. Without them a lane-built city hands the sim nothing and it
    // falls back to the terrain beside the asphalt (metro_lanes: cars 0.53 m under the deck).
    RoadDeckField deck;
    CurbBandAudit bands;
    std::vector<RailTrack> rails;    // every track lane, railhead line + platforms (rail_track.h)
    double cell = 250;
    std::vector<CityCellMesh> cells; // one per (render cell, material), material name inside
    nlohmann::json report;           // summary, invariants, timings, counts
};

// `withInvariants`: also run the lab's invariant sweep into the report (minutes on metro; the loader never
// needs it — rt_bake --check and the tests ask for it).
CityProducts cityProductsFromResult(const Result& r, double renderCell, bool withInvariants = false);
// The drawn deck of a road build, as the city's products carry it (CityProducts::deck): one spine per road of the
// file, in its order.
RoadDeckField deckFromResult(const Result& r);
// THE TOP OF THE DRAWN SIDEWALK beside (x, z): the nearest of the city's "sidewalk" triangles, within a metre. Read off the
// mesh, because no rule gives it: a sidewalk is blended between the roads it runs beside, and at a corner the street's own
// height plus the kerb was 5 cm out. False where there is none. Empty when the city draws no sidewalk.
using SidewalkTop = std::function<bool(Real, Real, Real*)>;
SidewalkTop lanesSidewalkTop(const std::vector<CityCellMesh>& cells);
void writeCityProducts(bundle::BundleWriter& w, int ordinal, const CityProducts& p);
bool readCityProducts(const bundle::Bundle& b, int ordinal, CityProducts& p, std::string* err);

}  // namespace roads::lanes
}  // namespace engine

#endif
