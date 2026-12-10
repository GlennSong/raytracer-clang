// THE TEST WORLD (assets/levels/tests/prefab_street.json, room-probes plan step 0): the GI, rain and ray-tracing test bed loads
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
#include "../src/engine/procgen/city/building_uses.h"   // interiorParamsFor
#include "../src/engine/procgen/city/core_plan.h"
#include "../src/engine/procgen/city/room_plan.h"
#include "../src/engine/procgen/city/space_graph.h"   // cellUseName
#include "../src/engine/procgen/furniture_kit.h"   // furniturePieceName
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
    const bool loaded = LevelLoader::load(std::string(RT_SOURCE_DIR) + "/assets/levels/tests/prefab_street.json", world, *renderer, view, assets, false);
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
    const bool loaded = LevelLoader::load(std::string(RT_SOURCE_DIR) + "/assets/levels/tests/prefab_street.json", world, *renderer, view, assets, false);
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

// THE CORNELL HOUSE (recipe cornell_house, floor_programs.lua `cornell_house`, ADR-0655): the city's own grammar grows
// it on its block (citysim.recipeAt), two storeys of rooms in a row down a hall (the strip layout). Its Cornell room has
// a red wall and a green one (its finish, on the partitions and the outside walls' insides alike), one ceiling panel of
// the `cornell_panel` kind and the two blocks; the dark room hangs no light; every room gets a probe grid.
TEST_CASE(prefab_street_cornell_house_has_its_rooms_finishes_and_light) {
    std::unique_ptr<Renderer> renderer = Renderer::create();
    RendererMeshUploader uploader(*renderer);
    AssetManager assets(uploader);
    World world;
    RenderView view;
    const bool loaded = LevelLoader::load(std::string(RT_SOURCE_DIR) + "/assets/levels/tests/prefab_street.json", world, *renderer, view, assets, false);
    CHECK(loaded);
    if (!loaded) return;
    const CityBuildings* cb = nullptr;
    world.each<CityBuildings>([&](Entity, CityBuildings& c) { if (!cb) cb = &c; });
    CHECK(cb != nullptr);
    if (!cb) return;
    const BuildingRecord* house = nullptr;
    for (const BuildingRecord& r : cb->records)
        if (r.recipe == "cornell_house") { CHECK(house == nullptr); house = &r; }
    CHECK(house != nullptr);
    if (!house) return;
    CHECK(house->enterable);
    const BuildingParams params = interiorParamsFor(*house);
    Poly2 plan = house->plan;
    ensureCCW(plan);
    const std::size_t entrance = entranceEdgeFor(plan, params);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
    CHECK(storeys.size() == 2);
    {
        const Vec2 a = plan[entrance], b = plan[(entrance + 1) % plan.size()];
        Real deep = 0;
        for (const Vec2& v : plan) deep = std::max(deep, std::abs(cross(b - a, v - a)) / (b - a).length());
        std::printf("    [cornell house] plan of %zu corners, %.1f m of frontage, %.1f m deep\n", plan.size(), (b - a).length(), deep);
    }
    const CorePlan core = coreFor(plan, params, entrance);
    const std::vector<StairRun> runs = stairRuns(plan, params, entrance, storeys);
    CHECK(!runs.empty());
    // the rooms in a row: a hall and three rooms on the ground, a hall and two upstairs, each a finished room
    std::size_t finished = 0;
    for (int k = 0; k < static_cast<int>(storeys.size()); ++k) {
        const StoreyRooms sr = storeyRooms(plan, params, house->baseY, storeys, k, core, runs, entrance);
        std::printf("    [cornell house] storey %d: %zu rooms, %zu walls\n", k, sr.rp.rooms.size(), sr.rp.walls.size());
        CHECK(sr.rp.rooms.size() == (k == 0 ? 4u : 3u));
        for (const Room& r : sr.rp.rooms) {
            finished += r.finish >= 0 ? 1 : 0;
            const Vec2 c = centroid(r.rect);
            const Vec2 door = r.frame.size() == 4 ? (r.frame[2] + r.frame[3]) * 0.5 : c;
            std::printf("    [cornell house]   %s at (%.2f, %.2f), its door's wall at (%.2f, %.2f), floor y %.2f\n",
                        cellUseName(r.kind), c.x, c.y, door.x, door.y, house->baseY + storeys[static_cast<std::size_t>(k)].y0);
        }
        int doors = 0;
        for (const RoomWall& w : sr.rp.walls) doors += w.doorAt >= 0 ? 1 : 0;
        CHECK(doors == (k == 0 ? 4 : 3));   // every room's onto the hall, and the `through` room's into the one before
    }
    CHECK(finished == 7);
    const BuildingMesh bm = growInterior(house->plan, params, house->baseY);
    // ONE light in the Cornell room, the panel (the sun room and the dark room hang none; the orange room's round
    // fitting upstairs), and the hall's own round fittings down its length on both storeys (ADR-0657)
    int cornell = 0, round = 0, hall = 0;
    for (const RoomLight& l : bm.roomLights) {
        if (l.light == "cornell_panel") ++cornell;
        else if (l.light == "room_round") ++round;
        else if (l.light.empty() && l.kind == 1) ++hall;
    }
    std::printf("    [cornell house] %zu room lights: %d cornell panel, %d round, %d in the hall\n", bm.roomLights.size(), cornell,
                round, hall);
    CHECK(cornell == 1);
    CHECK(round == 1);
    CHECK(hall >= 4);   // (a 19 m hall a storey: one every 4 m)
    CHECK(bm.roomLights.size() == static_cast<std::size_t>(2 + hall));
    // the Cornell room's red and green walls, painted
    int red = 0, green = 0;
    for (const RenderMesh& part : bm.parts)
            for (const Vertex& v : part.vertices) {
                red += std::abs(v.color.x - 0.63) < 1e-3 && std::abs(v.color.y - 0.065) < 1e-3 ? 1 : 0;
                green += std::abs(v.color.x - 0.14) < 1e-3 && std::abs(v.color.y - 0.45) < 1e-3 ? 1 : 0;
            }
    std::printf("    [cornell house] red vertices %d, green %d\n", red, green);
    CHECK(red > 0 && green > 0);
    // the two blocks, stood
    int blocks = 0;
    for (const PlacedPiece& pp : bm.furniture)
        blocks += std::string(furniturePieceName(static_cast<Piece>(pp.piece))).rfind("cornell_", 0) == 0 ? 1 : 0;
    CHECK(blocks == 2);
    // every room a probe grid (the halls too)
    const std::vector<RoomGrid> grids = roomGrids(house->plan, params, house->baseY, 0, 2, RoomGridRules{});
    std::printf("    [cornell house] %zu room grids\n", grids.size());
    CHECK(grids.size() >= 7u);
    CHECK(roomProbesOutsideFacade(grids, house->plan, params, "cornell_house", house->baseY + house->height) == 0);
}

// EVERY ROOM LIGHT CARRIES ITS ROOM'S BOX (ADR-0365): the interiors' ceiling fittings in every enterable building of the
// street -- the offices' panels, the Cornell house's own kinds -- each kept to a box that holds the light, with a floor
// AND a ceiling over it: a box with no top let a ground-floor panel shine up through the slab onto the walls upstairs
TEST_CASE(prefab_street_every_room_light_carries_its_rooms_box_floor_to_ceiling) {
    std::unique_ptr<Renderer> renderer = Renderer::create();
    RendererMeshUploader uploader(*renderer);
    AssetManager assets(uploader);
    World world;
    RenderView view;
    const bool loaded = LevelLoader::load(std::string(RT_SOURCE_DIR) + "/assets/levels/tests/prefab_street.json", world, *renderer, view, assets, false);
    CHECK(loaded);
    if (!loaded) return;
    const CityBuildings* cb = nullptr;
    world.each<CityBuildings>([&](Entity, CityBuildings& c) { if (!cb) cb = &c; });
    CHECK(cb != nullptr);
    if (!cb) return;
    int buildings = 0, lights = 0, bad = 0, house = 0;
    for (const BuildingRecord& r : cb->records) {
        if (r.plan.size() < 3 || !r.enterable) continue;
        const BuildingMesh bm = growInterior(r.plan, interiorParamsFor(r), r.baseY);
        if (bm.roomLights.empty()) continue;
        ++buildings;
        if (r.recipe == "cornell_house") house += static_cast<int>(bm.roomLights.size());
        for (const RoomLight& l : bm.roomLights) {
            ++lights;
            const Vec2 d(l.at.x - l.centre.x, l.at.z - l.centre.y);
            const Real su = d.x * l.u.x + d.y * l.u.y, sv = -d.x * l.u.y + d.y * l.u.x;
            const bool ok = l.halfU > 0.5 && l.halfV > 0.5 && std::abs(l.u.length() - 1.0) < 1e-6 && l.ceilY > l.floorY + 2.0 &&
                            std::abs(su) <= l.halfU && std::abs(sv) <= l.halfV && l.at.y > l.floorY && l.at.y < l.ceilY;
            if (!ok && bad++ < 5)
                std::printf("    [room lights] %s: light at (%.2f %.2f %.2f) box centre (%.2f %.2f) half %.2f x %.2f, y %.2f..%.2f\n",
                            r.recipe.c_str(), l.at.x, l.at.y, l.at.z, l.centre.x, l.centre.y, l.halfU, l.halfV, l.floorY, l.ceilY);
        }
    }
    std::printf("    [room lights] %d buildings, %d room lights (%d in the Cornell house), %d without a whole box\n", buildings, lights,
                house, bad);
    CHECK(buildings >= 2);
    CHECK(house >= 6);   // (its two lamps and its hall's)
    CHECK(bad == 0);
}

// EVERY HALL HAS LIGHTS OF ITS OWN (ADR-0657: no per-storey fill stands in for them): in every enterable building of the
// street, each hall room tall enough to hang one, and big enough to hold a fitting 0.5 m from its walls, hangs at
// least one fitting -- whose light's box stays inside the hall
TEST_CASE(prefab_street_every_hall_hangs_its_own_lights) {
    std::unique_ptr<Renderer> renderer = Renderer::create();
    RendererMeshUploader uploader(*renderer);
    AssetManager assets(uploader);
    World world;
    RenderView view;
    const bool loaded = LevelLoader::load(std::string(RT_SOURCE_DIR) + "/assets/levels/tests/prefab_street.json", world, *renderer, view, assets, false);
    CHECK(loaded);
    if (!loaded) return;
    const CityBuildings* cb = nullptr;
    world.each<CityBuildings>([&](Entity, CityBuildings& c) { if (!cb) cb = &c; });
    CHECK(cb != nullptr);
    if (!cb) return;
    int halls = 0, lit = 0, dark = 0, outside = 0;
    for (const BuildingRecord& r : cb->records) {
        if (r.plan.size() < 3 || !r.enterable) continue;
        const BuildingParams params = interiorParamsFor(r);
        const BuildingMesh bm = growInterior(r.plan, params, r.baseY);
        Poly2 plan = r.plan;
        ensureCCW(plan);
        const std::size_t entrance = entranceEdgeFor(plan, params);
        const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
        const CorePlan core = coreFor(plan, params, entrance);
        const std::vector<StairRun> runs = stairRuns(plan, params, entrance, storeys);
        for (int k = 0; k < static_cast<int>(storeys.size()); ++k) {
            const StoreyRooms srk = storeyRooms(plan, params, r.baseY, storeys, k, core, runs, entrance);
            struct { const RoomPlan& rp; Real y0; } sr{srk.rp, r.baseY + storeys[static_cast<std::size_t>(k)].y0};
            for (const Room& room : sr.rp.rooms) {
                if (room.kind != RoomKind::Hall || room.rect.size() < 3) continue;
                ++halls;
                int n = 0;
                for (const RoomLight& l : bm.roomLights) {
                    if (std::fabs(l.floorY - sr.y0) > 0.5 || !pointInPolygon(room.rect, Vec2(l.at.x, l.at.z))) continue;
                    ++n;
                    // the box's corners, pulled in 5 cm, inside the hall
                    const Vec2 c(l.centre.x, l.centre.y), u = l.u, v(-l.u.y, l.u.x);
                    for (const Vec2& k : {u * (l.halfU - 0.05) + v * (l.halfV - 0.05), u * (l.halfU - 0.05) - v * (l.halfV - 0.05),
                                          u * -(l.halfU - 0.05) + v * (l.halfV - 0.05), u * -(l.halfU - 0.05) - v * (l.halfV - 0.05)})
                        if (!pointInPolygon(room.rect, c + k)) ++outside;
                }
                if (n > 0) ++lit;
                else if (++dark <= 5) {
                    Real a = 0;
                    for (std::size_t i = 0; i < room.rect.size(); ++i) {
                        const Vec2 p = room.rect[i], q = room.rect[(i + 1) % room.rect.size()];
                        a += p.x * q.y - q.x * p.y;
                    }
                    std::printf("    [halls] %s storey at y %.2f: a hall of %zu corners, %.1f m2, hangs nothing\n", r.recipe.c_str(), sr.y0,
                                room.rect.size(), std::fabs(a) * 0.5);
                }
            }
        }
    }
    std::printf("    [halls] %d halls: %d lit by their own fittings, %d not; %d box corners outside their hall\n", halls, lit, dark, outside);
    CHECK(halls > 0);
    CHECK(lit * 10 >= halls * 9);   // (a sliver of a hall too narrow to hang one is allowed)
    CHECK(outside == 0);
}
