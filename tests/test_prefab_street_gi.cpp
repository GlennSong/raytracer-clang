// THE TEST WORLD (assets/levels/prefab_street.json, room-probes plan step 0): the GI, rain and ray-tracing test bed loads
// and grows what the plan's steps test against -- the three-storey glass office south of the street (its block's
// recipeAt: floors 3, curtain) and offices with punched windows among the street's own, each with rooms lit by ceiling
// fittings and doors between them.
#include "test_framework.h"

#include "../src/engine/asset_manager.h"
#include "../src/engine/components.h"
#include "../src/engine/level_loader.h"
#include "../src/engine/mesh_uploader.h"
#include "../src/engine/procgen/city/building_records.h"
#include "../src/engine/procgen/city/shape_grammar.h"
#include "../src/engine/world.h"
#include "../src/renderer/renderer.h"
#include "room_grid_checks.h"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

using namespace engine;

TEST_CASE(prefab_street_grows_a_glass_office_and_punched_ones_with_lit_rooms) {
    std::unique_ptr<Renderer> renderer = Renderer::create();
    RendererMeshUploader uploader(*renderer);
    AssetManager assets(uploader);
    World world;
    RenderView view;
    const bool loaded = LevelLoader::load(std::string(RT_SOURCE_DIR) + "/assets/levels/prefab_street.json", world, *renderer, view, assets, false);
    CHECK(loaded);
    if (!loaded) return;
    // (the buildings are the level load's own: the city sim's build is not needed for them)
    const CityBuildings* cb = nullptr;
    world.each<CityBuildings>([&](Entity, CityBuildings& c) { if (!cb) cb = &c; });
    CHECK(cb != nullptr);
    if (!cb) return;
    int glass = 0, punched = 0;
    for (const BuildingRecord& r : cb->records) {
        if (r.plan.size() < 3 || r.type != "office" || !r.enterable) continue;
        Vec2 c(0, 0);
        for (const Vec2& v : r.plan) c = c + v;
        c = c * (Real(1.0) / r.plan.size());
        const BuildingMesh bm = growInterior(r.plan, r.params, r.baseY);
        std::printf("    [test world] %s at (%.1f, %.1f): %d floors, curtain %d, %zu room lights, %zu doorways\n", r.recipe.c_str(),
                    c.x, c.y, r.params.floors, r.params.curtainWall ? 1 : 0, bm.roomLights.size(), bm.doorways.size());
        if (bm.roomLights.empty() || bm.doorways.empty()) continue;
        // (every room probe inside the facade: the open space's grid too, behind the glass or the wall)
        const std::vector<RoomGrid> grids = roomGrids(r.plan, r.params, r.baseY, 0, 99, RoomGridRules{});
        CHECK(!grids.empty());
        CHECK(roomProbesOutsideFacade(grids, r.plan, r.params, r.recipe.c_str(), r.baseY + r.height) == 0);
        std::printf("    [test world] %s: %zu storeys, baseY %.2f, height %.2f, room grids up to y %.2f\n", r.recipe.c_str(),
                    storeyPlans(r.plan, r.params).size(), r.baseY, r.height,
                    grids.empty() ? 0.0 : static_cast<double>(grids.back().ceilY));
        if (r.params.curtainWall && std::abs(c.x - 18.0) < 8.0 && std::abs(c.y + 82.0) < 8.0) {
            CHECK(r.params.floors == 3);
            ++glass;
        } else if (!r.params.curtainWall) {
            ++punched;
        }
    }
    CHECK(glass == 1);
    CHECK(punched >= 1);
}
