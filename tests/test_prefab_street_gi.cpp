// THE TEST WORLD (assets/levels/prefab_street.json, room-probes plan step 0): the GI, rain and ray-tracing test bed loads
// and grows what the plan's steps test against -- the three-storey glass office south of the street (its block's
// recipeAt: floors 3, curtain) and offices with punched windows among the street's own, each with rooms lit by ceiling
// fittings and doors between them.
#include "test_framework.h"

#include "../src/engine/asset_manager.h"
#include "../src/engine/components.h"
#include "../src/engine/level_loader.h"
#include "../src/engine/mesh_uploader.h"
#include "../src/engine/model_motion.h"
#include "../src/engine/model_rooms.h"
#include "../src/engine/prefab_use.h"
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

// THE CORNELL BOXES (cornell_box.lua, ADR-0652): three stamped prefabs west of the offices, each a model's own room. The
// camera standing in one finds it (the lookup ProbeSystem makes), its room gets a probe grid by the rules every room's
// grid has, every probe in its box; its lamp (A and C) stands in the room and so is kept to it; its inside is indoors
// and its outside is not.
TEST_CASE(prefab_street_cornell_boxes_are_rooms_with_room_probes) {
    std::unique_ptr<Renderer> renderer = Renderer::create();
    RendererMeshUploader uploader(*renderer);
    AssetManager assets(uploader);
    World world;
    RenderView view;
    const bool loaded = LevelLoader::load(std::string(RT_SOURCE_DIR) + "/assets/levels/prefab_street.json", world, *renderer, view, assets, false);
    CHECK(loaded);
    if (!loaded) return;
    int boxes = 0, lit = 0;
    world.each<ModelRooms>([&](Entity e, ModelRooms&) {
        const ModelInstance* mi = world.get<ModelInstance>(e);
        if (mi == nullptr || mi->prefab.rfind("cornell_box", 0) != 0) return;
        ++boxes;
        const std::vector<ModelRoomBox> rooms = modelRoomsOf(world, e);
        CHECK(rooms.size() == 1);
        if (rooms.empty()) return;
        const ModelRoomBox& b = rooms[0];
        CHECK(std::abs(2.0 * b.halfU - 5.56) < 1e-3 && std::abs(2.0 * b.halfV - 5.59) < 1e-3 && std::abs(b.ceilY - b.floorY - 5.49) < 1e-3);
        // (standing in the room's middle at eye height, the camera is in this copy's room)
        Entity found;
        int room = -1;
        CHECK(modelRoomAt(world, Vec3(b.centre.x, b.floorY + 1.7, b.centre.y), found, room) && found == e && room == 0);
        const RoomGrid g = boxRoomGrid(b.centre, b.u, b.halfU, b.halfV, b.floorY, b.ceilY, 0, RoomGridRules{});
        std::printf("    [cornell] %s at (%.1f, %.1f): a room grid of %zu probes (%d x %d x %d)\n", mi->prefab.c_str(), b.centre.x,
                    b.centre.y, g.probes.size(), g.count[0], g.count[1], g.count[2]);
        CHECK(g.probes.size() >= 27);
        int outside = 0;
        for (const Vec3& p : g.probes) outside += b.holds(p) ? 0 : 1;
        CHECK(outside == 0);
        if (const PrefabLamps* lamps = world.get<PrefabLamps>(e)) {
            for (const PrefabLamp& l : lamps->lamps) {
                Vec3 at;
                Quat turn;
                CHECK(modelMarkerWorld(world, e, l.at, at, turn) && b.holds(at));
            }
            ++lit;
        }
        int indoor = 0, outdoor = 0;
        for (Entity piece : mi->pieces)
            if (const Renderable* r = world.get<Renderable>(piece))
                ((r->material.flags & RenderMaterial::FLAG_INDOOR) != 0 ? indoor : outdoor) += 1;
        CHECK(indoor > 0 && outdoor > 0);
    });
    CHECK(boxes == 3);
    CHECK(lit == 2);
}
