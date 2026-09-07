#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_LOT_CACHE_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_LOT_CACHE_H

// Bundle codecs for the lot pass's products (ADR-0084, milestone B): what growLotBuildings returns —
// the lots with their plans, pads, units and building parameters, the plan debug record, the block
// terraces, and the grown part meshes (LOD0 and the LOD1 twin) — so a level can skip the grower and run
// everything after it (chunking, HLOD, colliders, trees) unchanged on data read back from disk.
//
// BuildingParams and OpeningStyle have no JSON or property description, so they are written field by
// field here. A new field in either struct must be added to putBuildingParams/getBuildingParams AND
// kLotsFormatVersion bumped; tests/test_lot_cache.cpp sets every field and compares.

#include "engine/bundle/bundle.h"
#include "engine/bundle/binary_stream.h"
#include "engine/procgen/city/city_lots.h"
#include "engine/procgen/terrain.h"

#include <string>
#include <vector>

namespace engine {
namespace lotcache {

constexpr int kLotsFormatVersion = 1;

void putBuildingParams(bundle::BinWriter& w, const BuildingParams& p);
bool getBuildingParams(bundle::BinReader& r, BuildingParams& p);
void putLots(bundle::BinWriter& w, const std::vector<LotBuilding>& lots);
bool getLots(bundle::BinReader& r, std::vector<LotBuilding>& lots);
void putLotPlan(bundle::BinWriter& w, const LotPlanDebug& plan);
bool getLotPlan(bundle::BinReader& r, LotPlanDebug& plan);
void putFlattens(bundle::BinWriter& w, const std::vector<TerrainFlatten>& f);
bool getFlattens(bundle::BinReader& r, std::vector<TerrainFlatten>& f);

// Sections under `prefix` (e.g. "lots/e0/"): meta, lots, plan, grade, parts/<i>, flat/<i>.
void writeLotResult(bundle::BundleWriter& w, const std::string& prefix, const NetLotResult& r);
bool readLotResult(const bundle::Bundle& b, const std::string& prefix, NetLotResult& r, std::string* err);

}  // namespace lotcache
}  // namespace engine

#endif
