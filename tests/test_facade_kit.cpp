// A FACADE KIT'S BUILDING (facade_kit.h, facade_kits.lua; the brick loft): its pieces are sound at every size the
// grammar asks for, they stand in the openings the layout cut, and the frame's posts keep out of doorways and furniture.
#include "test_framework.h"

#include "../src/engine/mesh_audit.h"
#include "../src/engine/procgen/city/architect.h"
#include "../src/engine/procgen/city/building_uses.h"
#include "../src/engine/procgen/city/facade_kit.h"
#include "../src/engine/procgen/city/floor_zones.h"
#include "../src/engine/procgen/city/furniture.h"
#include "../src/engine/procgen/city/shape_grammar.h"
#include "../src/engine/procgen/furniture_library.h"
#include "../src/engine/scripting/furniture_library_lua.h"
#include "../src/engine/scripting/procgen_bindings.h"
#include "../src/engine/scripting/script_vm.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace engine;

#ifdef RT_ENABLE_SCRIPTING
namespace {

std::string script(const char* name) {
    std::ifstream in(std::string(RT_SOURCE_DIR) + "/assets/scripts/" + name);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// The shipped furniture and floor programs as the process-wide ones for one test
struct UseShippedRooms {
    FurnitureLibrary furniture = FurnitureLibrary::global();
    FloorProgramBook floors = FloorProgramBook::global();
    UseShippedRooms() {
        std::string err;
        FurnitureLibrary lib;
        CHECK(loadFurnitureLibrarySource(script("furniture_library.lua") + "\n" + script("furniture_rooms.lua"), lib, &err));
        FurnitureLibrary::global() = lib;
        FloorProgramBook book;
        CHECK(loadFloorProgramsSource(script("floor_programs.lua"), book, &err));
        if (!err.empty()) std::printf("    %s\n", err.c_str());
        FloorProgramBook::global() = book;
    }
    ~UseShippedRooms() {
        FurnitureLibrary::global() = furniture;
        FloorProgramBook::global() = floors;
    }
};

BuildingParams loftParams(uint32_t seed) {
    BuildingRecipe r;
    CHECK(architectRecipeByName("brick_loft", seed, 0.25, 20.0, 560.0, r));
    applyFloorUse(r.params, "brick_loft", r.placeType);
    r.params.walkableGround = true;
    r.params.openDoorway = true;
    return r.params;
}

const Poly2 kCorner = {{0, 0}, {28, 0}, {28, 20}, {0, 20}};
const Poly2 kSkewed = {{0, 0}, {26, 3}, {24, 22}, {-2, 18}};

long badTris(const BuildingMesh& m, const char* what) {
    long bad = 0;
    for (const RenderMesh& part : m.parts) {
        const MeshAudit a = auditMesh(part);
        if (a.inward + a.nonFinite + a.badNormals > 0) {
            std::printf("    %s part %d: %ld inward, %ld not finite, %ld bad normals, first at (%.2f %.2f %.2f)\n", what, part.materialIndex,
                        a.inward, a.nonFinite, a.badNormals, a.where.x, a.where.y, a.where.z);
            ++bad;
        }
    }
    return bad;
}

}  // namespace

TEST_CASE(facade_kit_belongs_to_its_recipe_only) {
    CHECK(facadeKitFor("brick_loft") != 0);
    CHECK(facadeKitFor("glass_tower") == 0);
    CHECK(facadeKitFor("apartments") != 0);
    CHECK(facadeKitFor("apartments") != facadeKitFor("brick_loft"));
    CHECK(facadeKit(0) == nullptr);
    CHECK(loftParams(3).facadeKit == facadeKitFor("brick_loft"));
}

// A BAKED CITY'S KEY HASHES EVERY SCRIPT ITS WALLS COME FROM (lots_producer.cpp): the list of kits, each recipe a kit
// names, and what those require -- and each is a file there is.
TEST_CASE(facade_kit_scripts_are_all_listed_for_the_bake_key) {
    const std::vector<std::string> files = facadeKitScripts();
    for (const char* name : {"facade_kits.lua", "town_bay.lua", "house_porch.lua", "flats_bay.lua", "loft_post.lua", "modern_crown.lua", "roof_things.lua",
                             "facade_shapes.lua", "facade_openings.lua", "facade_shopfront.lua", "facade_modernfront.lua", "model_kit.lua"})
        CHECK(std::find(files.begin(), files.end(), name) != files.end());
    for (const std::string& f : files) CHECK(!script(f.c_str()).empty());
}

TEST_CASE(facade_kit_pieces_are_sound_on_any_plan) {
    for (uint32_t seed : {1u, 7u, 23u})
        for (const Poly2& plan : {kCorner, kSkewed})
            for (int lod : {0, 1}) {
                const BuildingMesh m = growPlanBuilding(plan, loftParams(seed), 0.0, lod == 0 ? FacadeDetail::Full : FacadeDetail::Flat);
                CHECK(!m.parts.empty());
                CHECK(badTris(m, lod == 0 ? "full" : "flat") == 0);
            }
}

// THE TOWN'S KIT stands on whole streets: sound in every look, every wall material and on any plan, and light.
TEST_CASE(town_kit_is_sound_and_light_in_every_look) {
    for (const char* name : {"brick_shop", "corner_shop", "commercial_block", "mixed_use", "walkup_homes", "apartments", "oldtown_house", "oldtown_cafe", "oldtown_grand",
                             "yard_house", "cottage", "duplex", "ranch_house", "bungalow", "craftsman_house", "villa",
                             "office_midrise", "office_slab", "industrial_office", "office_park", "garden_condo", "terrace_condo", "condo_tower", "hotel", "loft_block", "courtyard_block"}) {
        double worst = 0, plain = 0;
        for (uint32_t seed = 1; seed <= 6; ++seed)
            for (const Poly2& plan : {kCorner, kSkewed})
                for (bool open : {true, false}) {
                    BuildingRecipe r;
                    CHECK(architectRecipeByName(name, seed * 7919u, 0.25, 20.0, 560.0, r));
                    applyFloorUse(r.params, name, r.placeType);
                    CHECK((r.params.facadeKit != 0) != r.params.curtainWall);   // (a glass wall wears none)
                    if (r.params.curtainWall) continue;
                    r.params.walkableGround = true;
                    r.params.openDoorway = open;
                    {
                        BuildingParams bare = r.params;
                        bare.facadeKit = 0;
                        long tris = 0;
                        for (const RenderMesh& part : growPlanBuilding(plan, bare, 0.0, FacadeDetail::Full).parts) tris += static_cast<long>(part.indices.size() / 3);
                        plain = std::max(plain, double(tris) / (bare.floors + 1));
                    }
                    for (FacadeDetail d : {FacadeDetail::Full, FacadeDetail::Flat}) {
                        const BuildingMesh m = growPlanBuilding(plan, r.params, 0.0, d);
                        CHECK(badTris(m, name) == 0);
                        long tris = 0;
                        for (const RenderMesh& part : m.parts) tris += static_cast<long>(part.indices.size() / 3);
                        if (d == FacadeDetail::Full) worst = std::max(worst, double(tris) / (r.params.floors + 1));
                    }
                }
        std::printf("    %s: at most %.0f triangles a storey (%.0f without the kit)\n", name, worst, plain);
        CHECK(worst < (std::string(name).rfind("oldtown", 0) == 0 ? 11000 : 9500));   // (few storeys share a roof and its rafters)
    }
    CHECK(kitPiecesFailed() == 0);
}

// A KIT'S LOOKS (ADR-0775): every one of them turns up, a building keeps its own however often it is dressed, and its
// windows' heads, its walls and its band are what the look says.
TEST_CASE(kit_looks_dress_a_building_the_same_every_time) {
    const FacadeKit* kit = facadeKit(facadeKitFor("oldtown_house"));
    CHECK(kit != nullptr && kit->looks.size() >= 4);
    if (kit == nullptr || kit->looks.empty()) return;
    std::vector<int> seen(kit->looks.size(), 0);
    for (uint32_t seed = 1; seed <= 200; ++seed) {
        BuildingRecipe r;
        CHECK(architectRecipeByName("oldtown_house", seed * 7919u, 0.25, 14.0, 240.0, r));
        const KitLook* look = kitLookFor(r.params);
        CHECK(look != nullptr);
        if (look == nullptr) continue;
        ++seen[static_cast<std::size_t>(look - kit->looks.data())];
        CHECK(look->head < 0 || static_cast<int>(r.params.window.head) == look->head);
        CHECK(look->wall < 0 || r.params.wallPart == PartId::Brick || static_cast<int>(r.params.wallPart) == look->wall);
        CHECK(look->course || !r.params.stringCourse);
        BuildingParams again = r.params;
        applyFloorUse(again, "oldtown_house", r.placeType);
        CHECK(kitLookFor(again) == look);
        CHECK((again.wallColor - r.params.wallColor).length() < 1e-12);
        CHECK((again.trimColor - r.params.trimColor).length() < 1e-12);
        CHECK(again.wallPart == r.params.wallPart && again.window.head == r.params.window.head);
    }
    for (int n : seen) CHECK(n >= 200 / static_cast<int>(seen.size()) / 3);
}

TEST_CASE(facade_kit_frame_keeps_out_of_doors_and_furniture) {
    const UseShippedRooms shipped;
    const FacadeKit* kit = facadeKit(facadeKitFor("brick_loft"));
    CHECK(kit != nullptr);
    if (!kit) return;
    long posts = 0;
    for (uint32_t seed : {1u, 7u, 23u}) {
        RenderMesh collider;
        const BuildingMesh m = growInterior(kCorner, loftParams(seed), 0.0, &collider, 0, -1);
        CHECK(badTris(m, "interior") == 0);
        posts += static_cast<long>(m.framePosts.size());
        for (const Vec3& p : m.framePosts) {
            for (const Doorway& d : m.doorways)
                if (std::fabs(d.at.y - p.y) < 1.0) CHECK((Vec2(d.at.x, d.at.z) - Vec2(p.x, p.z)).length() > 0.9);
            for (const PlacedPiece& f : m.furniture) {
                const FurniturePiece& piece = furniturePiece(static_cast<Piece>(f.piece), f.variant);
                const Vec3 o = instanceCentre(f.xform, Vec3(0, 0, 0));
                if (std::fabs(o.y - p.y) > 0.3 || piece.size.y < 0.1) continue;   // (another storey's, or a rug)
                const Vec3 x = instanceCentre(f.xform, Vec3(1, 0, 0)) - o, z = instanceCentre(f.xform, Vec3(0, 0, 1)) - o;
                const double u = dot(p - o, x), w = dot(p - o, z);
                CHECK(!(std::fabs(u) < piece.size.x * 0.5 && w > 0 && w < piece.size.z));
            }
        }
    }
    CHECK(posts > 12);
}

// Two zones of an open floor can stand along one wall: each hangs its pictures, and none through another's.
// WHAT A CITY BAKES ONTO ITS ROOFS stays light: thousands stand in a city, each in its building's own mesh.
TEST_CASE(baked_roof_pieces_are_sound_and_light) {
    const std::pair<const char*, long> kinds[] = {{"water_tower", 640}, {"vent", 130}, {"stack", 150}, {"condenser", 60}, {"skylight", 160}};
    for (const auto& [kind, most] : kinds) {
        BuildingMesh out;
        CHECK(appendKitPiece(out, "roof_things", {{"kind", kind}, {"size", 1.0}, {"baked", true}}, KitFrame{}));
        long tris = 0;
        for (const RenderMesh& m : out.parts) {
            const MeshAudit a = auditMesh(m);
            CHECK(a.inward == 0);
            CHECK(a.nonFinite == 0);
            tris += static_cast<long>(m.indices.size() / 3);
        }
        std::printf("    %s: %ld triangles in %zu parts\n", kind, tris, out.parts.size());
        CHECK(tris > 0);
        CHECK(tris <= most);
    }
}

TEST_CASE(open_floor_pictures_do_not_overlap) {
    const UseShippedRooms shipped;
    long pictures = 0;
    for (uint32_t seed = 1; seed <= 12; ++seed) {
        const BuildingMesh m = growInterior(kCorner, loftParams(seed), 0.0, nullptr, 1, -1);
        std::vector<Vec3> at, face;
        for (const PlacedPiece& f : m.furniture) {
            if (static_cast<Piece>(f.piece) != Piece::Picture) continue;
            const Vec3 o = instanceCentre(f.xform, Vec3(0, 0, 0)), n = instanceCentre(f.xform, Vec3(0, 0, 1)) - o;
            for (std::size_t i = 0; i < at.size(); ++i) CHECK(!((at[i] - o).length() < 0.6 && dot(face[i], n) > 0.5));
            at.push_back(o);
            face.push_back(n);
        }
        pictures += static_cast<long>(at.size());
    }
    CHECK(pictures > 12);
}
// THE LOFT IN A TOWN (ADR-0764): ci_town_lofts' own building mix is a book the engine takes whole, and its shopping
// streets roll the loft about as often as it asks (8 in 100), and no other district does
TEST_CASE(ci_town_lofts_book_puts_the_loft_in_the_shopping_streets) {
    std::ifstream f("assets/levels/labs/ci_town_lofts/archetype_book.lua");
    std::stringstream code;
    code << f.rdbuf();
    CHECK(!code.str().empty());
    ScriptVM vm;
    std::string err;
    const ArchetypeBook book = makeArchetypeBook(vm, code.str(), &err);
    CHECK(err.empty());
    CHECK(!book.empty());
    int lofts = 0, elsewhere = 0;
    const int rolls = 2000;
    for (int i = 0; i < rolls; ++i) {
        const uint32_t seed = static_cast<uint32_t>(i) * 7u + 3u;
        lofts += architectPick(DistrictTag::Commercial, 18.0, 400.0, seed, 0.5, &book).name == "brick_loft";
        elsewhere += architectPick(DistrictTag::Residential, 18.0, 400.0, seed, 0.5, &book).name == "brick_loft";
    }
    CHECK(lofts > rolls * 5 / 100);
    CHECK(lofts < rolls * 11 / 100);
    CHECK(elsewhere == 0);
}
#endif
