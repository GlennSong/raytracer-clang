#ifndef RAYTRACER_ENGINE_LEVEL_PARAMS_H
#define RAYTRACER_ENGINE_LEVEL_PARAMS_H

// Level-JSON -> params readers shared by BOTH level pipelines: the engine
// loader (level_loader.cpp, viewer/editor) and the offline tracer's importer
// (level_scene.cpp). One recipe, one parse — the only legitimate divergence
// between the pipelines is the renderer (AGENTS.md, "one pipeline, one
// divergence"). Before this module each importer parsed these blocks with its
// own copy, and the copies drifted: the offline city parse never learned the
// district-road fields, so a districtRoads level silently generated a
// different city offline than in the viewer.

#include "procgen/terrain.h"          // TerrainParams
#include "procgen/tree.h"             // TreeParams
#include "procgen/city/city_lots.h"   // LotParams
#include "procgen/city/water_mesh.h"  // WaterMeshParams
#include "procgen/sea_state.h"         // SeaStateParams
#include "lot_citysim.h"              // LotCitysim: the citysim fields the lot pass reads

#include <nlohmann/json.hpp>

#include <cstdint>
#include <functional>
#include <memory>

namespace engine {

// A [x,y,z] JSON array; `fallback` when absent/short. Lenient about extra
// elements (the loader always was; the importer's stricter copy had drifted
// to exact-3 before this was unified).
inline Vec3 parseVec3(const nlohmann::json& j, Vec3 fallback = Vec3()) {
    if (!j.is_array() || j.size() < 3) return fallback;
    return Vec3(j[0].get<Real>(), j[1].get<Real>(), j[2].get<Real>());
}

// An entity's "orientation" block: { "axis": [x,y,z], "angleDeg": d }.
inline Quat parseOrientation(const nlohmann::json& ent) {
    if (!ent.contains("orientation")) return Quat::identity();
    const auto& o = ent["orientation"];
    Vec3 axis = parseVec3(o.value("axis", nlohmann::json()), Vec3(0, 1, 0));
    return Quat::fromAxisAngle(axis,
                               degreesToRadians(o.value("angleDeg", 0.0)));
}

// Default the terrain's seaLevel from the level's top-level "water" block, so the
// coast the terrain colours IS the waterline that draws -- ONE number. A terrain
// that sets its own keeps it. Mutates `root` in place; no-op without a water block.
void propagateWaterSeaLevel(nlohmann::json& root);
// The rivers and lakes of a level's terrain (its "rivers" block, ADR-0099) as rings a city's blocks
// stand back from: each corridor grown by `margin` past the bank (ADR-0104). Empty: none.
// A terrain block's WEATHERED relief (its "weather" block, ADR-0126), baked once per block and shared;
// null without one (the caller gates on "erode": true, ADR-0257).
std::shared_ptr<const std::function<double(double, double)>> erodedForTerrain(const nlohmann::json& terrainBlock);
std::vector<std::vector<Vec2>> levelWaterKeepOut(const nlohmann::json& root, double margin = 6.0);

// The level's top-level "terrain" block.
TerrainParams readTerrainParams(const nlohmann::json& t);

// A shape:"tree" entity's "tree" block (hero L-system tree). `seedOut`
// receives the block's seed (0 when absent).
TreeParams readTreeParams(const nlohmann::json& ent, uint32_t& seedOut);

// The weathered ground (opt-in via terrain.erode + terrain.weather): bake ONCE and share the
// sampler across every consumer -- ground, roads, lots -- so they all conform to the same
// surface. Null when the level doesn't opt in.
std::shared_ptr<const std::function<double(double, double)>>
readErodedBase(const nlohmann::json& root);

// The cell the level's ground is DRAWN at: the finest CDLOD cell of its terrain.cdlod block
// (worldHalf*2 / 2^(numLods-1) / gridRes), or the baked pyramid's finest cell when the block
// says "baked" (ADR-0095; RT_BAKED_TERRAIN=0 turns baking off); 0 without a cdlod block. Every
// placement that must stand on the drawn ground -- the lot pass, the pre-pass, the lots producer
// derives its sampling from this one number.
double levelDrawnGroundCell(const nlohmann::json& root);

// The lot-growing knobs of a city block, read through the fields the lots key hashes (lot_citysim.h, ADR-0457).
// Callers still supply LotParams::ground and the hub list — those depend on
// loader-side state (terrain samplers, road nets), not on the JSON.
void readLotGrowParams(const LotCitysim& cityJson, LotParams& lots);

// A "water" block ({seaLevel, region | lo/hi, cell, foamBand}).
WaterMeshParams readWaterParams(const nlohmann::json& w);
// The sea's rings (ADR-0620): the water block's "rings" {cell, cells, reach}; defaults when absent.
SeaRingParams readSeaRingParams(const nlohmann::json& w);
// The sea's state (ADR-0621): the water block's "state" {size, maxFetch, fetchStep, refWind, surfPeriod, surfPeriodMin, surfPeriodMax,
// and the waves' height, ADR-0632: waveWind [m/s...], waveHeight [m...], heightScale}.
SeaStateParams readSeaStateParams(const nlohmann::json& w);
// ...and its body colours by the weather (ADR-0630): "weatherColors" {overcast [r g b], storm [r g b], overcastCover [lo hi], stormRain [lo hi]}
void readSeaWeatherColors(const nlohmann::json& w, SeaSurface& s);

}  // namespace engine

#endif
