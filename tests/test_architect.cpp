#include "test_framework.h"

#include "../src/engine/procgen/city/architect.h"
#include "../src/engine/procgen/city/building_uses.h"
#include "../src/engine/procgen/city/city_lots.h"
#include "../src/engine/procgen/city/shape_grammar.h"

#include <map>
#include <set>
#include <string>

using namespace engine;

// The expanded architect (city-building-recipes): ~25 new fabric recipes and
// three new landmark kinds join the district tables, plus the new element
// vocabulary (balconies, porches, chimneys, spires, steeples, sawtooth roofs,
// parking decks, side bays) and lot landscaping (paths, hedges, tree spots).
// These tests pin: every new recipe is reachable and deterministic, keeps its
// signature, honours the district invariants, and grows real geometry.

namespace {
// Collect recipe names a district's table produces over many seeds.
std::map<std::string, int> tableNames(DistrictTag tag, Real shortSide,
                                      Real area, int seeds,
                                      Real coreness = 0) {
    std::map<std::string, int> names;
    for (uint32_t s = 1; s <= static_cast<uint32_t>(seeds); ++s)
        ++names[architectPick(tag, shortSide, area, s, coreness).name];
    return names;
}

// A rect plan for growing recipes through the plan grammar.
Poly2 rectPlan(Real w, Real d) {
    return {{-w / 2, -d / 2}, {w / 2, -d / 2}, {w / 2, d / 2}, {-w / 2, d / 2}};
}

std::size_t totalVerts(const BuildingMesh& bm) {
    std::size_t n = 0;
    for (const RenderMesh& p : bm.parts) n += p.vertices.size();
    return n;
}

bool hasPart(const BuildingMesh& bm, PartId id) {
    for (const RenderMesh& p : bm.parts)
        if (p.materialIndex == static_cast<int>(id) && !p.vertices.empty())
            return true;
    return false;
}
}  // namespace

TEST_CASE(new_recipes_are_reachable_in_their_districts) {
    // Every table carries its new archetypes: over enough seeds each recipe
    // name shows up in the district that owns it.
    std::map<std::string, int> fin = tableNames(DistrictTag::Financial, 24, 520, 300);
    for (const char* n : {"glass_tower", "office_slab", "art_deco_tower",
                          "stepped_tower", "drum_tower", "commercial_block",
                          "parking_garage", "civic_hall"})
        CHECK(fin[n] > 0);

    std::map<std::string, int> com = tableNames(DistrictTag::Commercial, 14, 300, 600);
    for (const char* n : {"brick_shop", "mixed_use", "office_midrise",
                          "condo_tower", "terrace_condo", "loft_block", "hotel",
                          "bank", "cinema", "strip_mall", "supermarket",
                          "office_park", "civic_midtown"})
        CHECK(com[n] > 0);
    CHECK(com["pagoda_tower"] == 0);   // a 14 m lot cannot hold a pagoda's top tier and its stair (pagodaFits)...
    CHECK(tableNames(DistrictTag::Commercial, 24, 600, 600)["pagoda_tower"] > 0);   // ...a 24 m one can

    std::map<std::string, int> res = tableNames(DistrictTag::Residential, 14, 260, 600);
    for (const char* n : {"yard_house", "modern_house", "bungalow",
                          "craftsman_house", "cottage", "villa", "ranch_house",
                          "duplex", "rowhouses", "garden_condo", "apartments",
                          "corner_shop", "pocket_park"})
        CHECK(res[n] > 0);

    std::map<std::string, int> ind = tableNames(DistrictTag::Industrial, 24, 500, 300);
    for (const char* n : {"metal_shed", "factory", "brick_warehouse",
                          "industrial_office"})
        CHECK(ind[n] > 0);

    std::map<std::string, int> old = tableNames(DistrictTag::OldTown, 12, 160, 300);
    for (const char* n : {"oldtown_house", "oldtown_cafe", "oldtown_grand"})
        CHECK(old[n] > 0);
}

TEST_CASE(new_recipes_keep_their_signatures) {
    // Recipe signatures survive across seeds: the archetype IS the look.
    std::set<std::string> placeTypes = {"home", "shop", "office", "civic",
                                        "park"};
    for (uint32_t s = 1; s <= 120; ++s) {
        BuildingRecipe f = architectPick(DistrictTag::Financial, 24, 520, s);
        CHECK(placeTypes.count(f.placeType) == 1);
        if (f.name == "art_deco_tower") {
            CHECK(f.params.spire);
            // Stepped massing: the 1916 street-wall envelope on a tall one,
            // uniform setbacks on a short one (ADR-0086 point 5).
            CHECK(f.params.envelope == BuildingParams::Envelope::StreetWallSetback ||
                  f.params.setbackFloors > 0);
        }
        if (f.name == "parking_garage") {
            CHECK(f.params.parkingDecks);
            CHECK(f.params.groundBays >= 2);
        }
        if (f.name == "drum_tower")
            CHECK(f.massing == BuildingRecipe::Massing::Circle);

        BuildingRecipe c = architectPick(DistrictTag::Commercial, 14, 300, s);
        CHECK(placeTypes.count(c.placeType) == 1);
        if (c.name == "condo_tower" || c.name == "terrace_condo") {
            CHECK(c.params.balconies);
            CHECK(c.placeType == "home");
        }
        if (c.name == "pagoda_tower") {
            CHECK(c.massing == BuildingRecipe::Massing::Pagoda);
            CHECK(c.params.shape == BuildingShape::Pagoda);
        }
        if (c.name == "supermarket") CHECK(c.params.sideBays > 0);
        if (c.name == "bank") CHECK(c.params.pilasters);

        BuildingRecipe r = architectPick(DistrictTag::Residential, 14, 260, s);
        CHECK(placeTypes.count(r.placeType) == 1);
        if (r.name == "bungalow" || r.name == "craftsman_house") {
            CHECK(r.params.porch);
            CHECK(r.params.wallPart == PartId::Siding);
            CHECK(r.massing == BuildingRecipe::Massing::RectYard);
        }
        if (r.name == "modern_house")
            CHECK(r.params.roofStyle == BuildingParams::RoofStyle::Flat);
        if (r.name == "cottage") CHECK(r.params.chimney);
        if (r.name == "ranch_house") CHECK(r.garageShare == 1.0 && r.params.sideBays == 0);   // (its garage is grown beside it: ADR-0731)
        if (r.name == "garden_condo") CHECK(r.params.balconies);

        BuildingRecipe ind = architectPick(DistrictTag::Industrial, 24, 500, s);
        if (ind.name == "factory")
            CHECK(ind.params.roofStyle == BuildingParams::RoofStyle::Sawtooth);
        if (ind.name == "brick_warehouse") {
            CHECK(ind.params.solidFacade);
            CHECK(ind.params.groundBays >= 2);
        }
    }
}

// THE PAGODA ON THE PLAN PATH (ADR-0270): every seed of the recipe, on lots of every proportion, stands on the square
// inscribed in its lot, its tiers each smaller than the one below, a flared tile roof over them and a gold finial on
// top -- grown by growPlanBuilding, the one massing path, so it has the city's floors, doors and interiors too.
TEST_CASE(a_pagoda_grows_its_tiers_on_the_plan_path_on_every_seed) {
    const std::vector<Poly2> lots = {
        {{0, 0}, {24, 0}, {24, 24}, {0, 24}},     // square
        {{0, 0}, {40, 0}, {40, 22}, {0, 22}},     // long
        {{0, 0}, {30, 0}, {26, 26}, {2, 24}},     // off-square
    };
    int grown = 0, tooSmall = 0;
    for (uint32_t seed = 1; seed <= 12; ++seed) {
        BuildingRecipe r;
        if (!architectRecipeByName("pagoda_tower", seed, 0.6, 24, 600, r)) continue;
        CHECK(r.massing == BuildingRecipe::Massing::Pagoda);
        for (const Poly2& lot : lots) {
            const Poly2 sq = pagodaPlan(lot, r.params.floors);
            if (sq.empty()) { ++tooSmall; continue; }   // a lot that cannot hold its tiers stays open (checked below)
            CHECK(sq.size() == 4);
            for (const Vec2& v : sq) CHECK(pointInPolygon(lot, v));   // it stands on its lot
            const std::vector<StoreyPlan> st = storeyPlans(sq, r.params);
            int steps = 0;
            for (std::size_t k = 1; k < st.size(); ++k) {
                CHECK(area(st[k].plan) <= area(st[k - 1].plan) + 1e-6);   // never wider than the tier below
                steps += area(st[k].plan) < area(st[k - 1].plan) - 1e-6;
            }
            if (steps != r.params.floors - 1) { std::printf("    [pagoda] seed %u: %d floors, %zu storeys, %d steps, short side %.2f; tiers:", seed, r.params.floors, st.size(), steps, std::sqrt(area(sq))); for (const MassTier& mt : envelopeTiers(sq, r.params)) std::printf(" %.2f@%d", std::sqrt(area(mt.plan)), mt.floor0); std::printf(" storeys:"); for (const StoreyPlan& sp : st) std::printf(" %.2f", std::sqrt(area(sp.plan))); std::printf("\n"); }
            CHECK(steps == r.params.floors - 1);   // a tier a floor from the second floor
            const BuildingMesh bm = growPlanBuilding(sq, r.params, 0.0);
            CHECK(!bm.parts.empty());
            bool roof = false, finial = false;
            for (const RenderMesh& m : bm.parts) {
                roof = roof || (m.materialIndex == static_cast<int>(PartId::Roof) && !m.indices.empty());
                finial = finial || (m.materialIndex == static_cast<int>(PartId::Detail) && !m.indices.empty());
            }
            CHECK(roof);
            CHECK(finial);
            CHECK(bm.height > r.params.groundHeight + r.params.floors * r.params.floorHeight);   // the roofs and the finial stand above
            ++grown;
        }
    }
    std::printf("    [pagoda] %d grown on the plan path, %d lots too small for their tiers\n", grown, tooSmall);
    CHECK(grown >= 24);
    CHECK(pagodaPlan(Poly2{{0, 0}, {14, 0}, {14, 14}, {0, 14}}, 3).empty());   // too small for any pagoda: open ground
    // ...which the architect never rolls: a lot too narrow for five tiers gets three, one too narrow for three the
    // street's mixed-use building, on every seed
    for (uint32_t seed = 1; seed <= 12; ++seed) {
        BuildingRecipe r;
        CHECK(architectRecipeByName("pagoda_tower", seed, 0.6, 19.0, 400, r));
        CHECK(r.massing == BuildingRecipe::Massing::Pagoda && r.params.floors == 3);
        CHECK(pagodaFits(19.0, r.params.floors));
        CHECK(architectRecipeByName("pagoda_tower", seed, 0.6, 16.0, 300, r));
        CHECK(r.massing != BuildingRecipe::Massing::Pagoda && r.params.shape != BuildingShape::Pagoda);
    }
}

TEST_CASE(new_recipes_are_deterministic) {
    for (uint32_t s = 1; s <= 24; ++s) {
        BuildingRecipe a = architectPick(DistrictTag::Commercial, 14, 300, s);
        BuildingRecipe b = architectPick(DistrictTag::Commercial, 14, 300, s);
        CHECK(a.name == b.name);
        CHECK(a.placeType == b.placeType);
        CHECK(a.params.floors == b.params.floors);
        CHECK(a.params.seed == b.params.seed);
    }
}

TEST_CASE(new_landmarks_are_coherent) {
    for (uint32_t s = 1; s <= 12; ++s) {
        BuildingRecipe church = architectLandmark(LandmarkKind::Church, 14, 260, s);
        CHECK(church.name == "church");
        CHECK(church.params.steeple);
        CHECK(church.params.floors == 0);               // one tall nave
        CHECK(church.params.roofStyle == BuildingParams::RoofStyle::Gable);
        CHECK(church.placeType == "civic");

        BuildingRecipe lib = architectLandmark(LandmarkKind::Library, 16, 300, s);
        CHECK(lib.name == "library");
        CHECK(lib.params.pilasters);
        CHECK(lib.params.entranceSteps);
        CHECK(lib.placeType == "civic");

        BuildingRecipe mus = architectLandmark(LandmarkKind::Museum, 20, 440, s);
        CHECK(mus.name == "museum");
        CHECK(mus.params.portico >= 6);
        CHECK(mus.massing == BuildingRecipe::Massing::RectYard);
        CHECK(mus.yardHalfWMax > 10.0);                 // the forecourt plaza
    }
}

TEST_CASE(new_mesh_ops_grow_real_geometry) {
    // Each new element emits geometry under the parts it promises, on top of
    // an identical base building (so the delta IS the element).
    BuildingParams base;
    base.seed = 7;
    base.floors = 4;
    Poly2 plan = rectPlan(16, 12);

    BuildingMesh plain = growPlanBuilding(plan, base);
    CHECK(totalVerts(plain) > 0);

    BuildingParams bal = base;
    bal.balconies = true;
    BuildingMesh withBal = growPlanBuilding(plan, bal);
    CHECK(totalVerts(withBal) > totalVerts(plain));   // slabs + rails appeared
    CHECK(hasPart(withBal, PartId::Metal));           // the railings

    BuildingParams por = base;
    por.floors = 1;
    por.porch = true;
    por.roofStyle = BuildingParams::RoofStyle::Gable;
    BuildingMesh withPorch = growPlanBuilding(plan, por);
    CHECK(hasPart(withPorch, PartId::Wood));          // posts + fascia

    BuildingParams chim = por;
    chim.porch = false;
    chim.chimney = true;
    BuildingMesh withChim = growPlanBuilding(plan, chim);
    CHECK(hasPart(withChim, PartId::Brick));          // the masonry stack

    BuildingParams saw = base;
    saw.floors = 1;
    saw.solidFacade = true;
    saw.roofStyle = BuildingParams::RoofStyle::Sawtooth;
    BuildingMesh withSaw = growPlanBuilding(plan, saw);
    CHECK(hasPart(withSaw, PartId::Glass));           // the clerestory teeth

    BuildingParams spi = base;
    spi.floors = 8;
    spi.spire = true;
    BuildingMesh withSpire = growPlanBuilding(plan, spi);
    BuildingParams noSpire = spi;
    noSpire.spire = false;
    BuildingMesh plainTall = growPlanBuilding(plan, noSpire);
    CHECK(withSpire.height > plainTall.height + 2.0); // the mast rises

    BuildingParams ste = base;
    ste.floors = 0;
    ste.groundHeight = 6.5;
    ste.steeple = true;
    ste.roofStyle = BuildingParams::RoofStyle::Gable;
    BuildingMesh withSteeple = growPlanBuilding(plan, ste);
    CHECK(withSteeple.height > 10.0);                 // tower + spire

    BuildingParams deck = base;
    deck.floors = 5;
    deck.parkingDecks = true;
    BuildingMesh withDecks = growPlanBuilding(plan, deck);
    CHECK(totalVerts(withDecks) > 0);
    CHECK(hasPart(withDecks, PartId::Concrete));      // piers + deck slabs

    BuildingParams gar = base;
    gar.floors = 1;
    gar.sideBays = 1;
    BuildingMesh withGarage = growPlanBuilding(plan, gar);
    CHECK(totalVerts(withGarage) > 0);

    // Determinism: same params, same seed, same mesh.
    BuildingMesh again = growPlanBuilding(plan, bal);
    CHECK(totalVerts(again) == totalVerts(withBal));
}

TEST_CASE(new_facade_styles_have_seeded_palettes) {
    for (uint32_t s = 1; s <= 20; ++s) {
        for (FacadeStyle st : {FacadeStyle::Wood, FacadeStyle::DarkBrick,
                               FacadeStyle::Sandstone}) {
            Vec3 c1 = facadeColor(st, s);
            Vec3 c2 = facadeColor(st, s);
            CHECK_APPROX(c1.x, c2.x, 1e-12);          // deterministic
            CHECK(c1.x >= 0 && c1.x <= 1);
            CHECK(c1.y >= 0 && c1.y <= 1);
            CHECK(c1.z >= 0 && c1.z <= 1);
        }
        // DarkBrick is actually dark; Sandstone (dressed stone: buff ashlar, limestone, granites, terracotta)
        // is never cool -- a neutral granite at most.
        Vec3 dark = facadeColor(FacadeStyle::DarkBrick, s);
        CHECK(dark.x + dark.y + dark.z < 1.2);
        Vec3 sand = facadeColor(FacadeStyle::Sandstone, s);
        CHECK(sand.x >= sand.z - 0.02);
    }
    // The new parts carry the intended surfaces.
    RenderMaterial siding = materialFor(PartId::Siding, Vec3(0.7, 0.7, 0.7));
    CHECK(siding.surface() == RenderMaterial::Surface::PaintedBoards);
    RenderMaterial path = materialFor(PartId::Path, Vec3(1, 1, 1));
    CHECK(path.surface() == RenderMaterial::Surface::Pavement);
}

TEST_CASE(parks_are_sculpted_with_paths_and_tree_spots) {
    // Grow a small city grid; every sculpted park keeps its tree spots inside
    // its own pad, and the landscaping kit (benches/planters/fountains) plus
    // walking paths land in the by-part output.
    LotParams p;
    p.center = {0, 0};
    p.seed = 9;
    std::vector<Poly2> blocks;
    for (int gx = -1; gx <= 1; ++gx)
        for (int gz = -1; gz <= 1; ++gz) {
            Real cx = gx * 115.0, cz = gz * 115.0, h = 50.0;
            blocks.push_back({{cx - h, cz - h}, {cx + h, cz - h},
                              {cx + h, cz + h}, {cx - h, cz + h}});
        }
    std::vector<RenderMesh> parts;
    std::vector<LotBuilding> lots = growLotBuildings(blocks, p, nullptr, &parts);
    CHECK(parts.size() == kLotPartSlots);   // base parts + ground-relative draped slots

    int parks = 0, yardsWithTrees = 0;
    for (const LotBuilding& lb : lots) {
        if (lb.type == "park") {
            ++parks;
            CHECK(!lb.padMesh.vertices.empty());
            // Sculpted pads bake their colours; the tint goes white.
            CHECK_APPROX(lb.color.x, 1.0, 1e-9);
            for (const Vec3& s : lb.treeSpots) {
                CHECK(pointInPolygon(lb.pad, Vec2(s.x, s.z)));
                CHECK(s.y >= 0.5 && s.y <= 1.6);      // sane trunk scale
            }
        } else if (lb.type == "home" && !lb.treeSpots.empty()) {
            ++yardsWithTrees;
        }
    }
    CHECK(parks > 0);                                 // the tables roll parks
    CHECK(yardsWithTrees > 0);                        // yards got landscaping
    // Front walks / park paths exist: the Path part carries geometry.
    // (Yard walks and hedges are ground-relative dressing: the draped slots.)
    CHECK(!parts[drapedSlot(PartId::Path)].vertices.empty() ||
          !parts[drapedSlot(PartId::Foliage)].vertices.empty());

    // Determinism: the same seed sculpts the same city.
    std::vector<RenderMesh> parts2;
    std::vector<LotBuilding> lots2 = growLotBuildings(blocks, p, nullptr, &parts2);
    CHECK(lots.size() == lots2.size());
    for (std::size_t i = 0; i < lots.size(); ++i) {
        CHECK(lots[i].recipe == lots2[i].recipe);
        CHECK(lots[i].treeSpots.size() == lots2[i].treeSpots.size());
    }
}

// WS3 lit windows: the per-opening night-light choice is a pure position
// hash — deterministic (LOD emitters and rebuilds agree on which homes glow)
// and roughly a third lit (inhabited, still night).
TEST_CASE(lit_window_choice_is_deterministic_and_about_a_third) {
    int lit = 0, n = 0;
    for (int x = 0; x < 40; ++x)
        for (int y = 0; y < 10; ++y)
            for (int z = 0; z < 25; ++z) {
                const Vec3 p(x * 1.7, y * 2.9, z * 2.3);
                const bool a = litWindow(p);
                CHECK(a == litWindow(p));   // stable
                lit += a ? 1 : 0;
                ++n;
            }
    const double frac = static_cast<double>(lit) / n;
    CHECK(frac > 0.25);
    CHECK(frac < 0.42);
    // Sub-quantum jitter maps to the same cell: the full emitter's pane anchor
    // and the flat emitter's (identical in exact arithmetic, but computed via
    // different expressions) can differ by float noise without flipping a
    // window's choice.
    CHECK(litWindow(Vec3(10.0, 5.0, 3.0)) == litWindow(Vec3(10.01, 5.01, 3.01)));
}

// A lit pane's vertex colour packs its glass (by day) and its lit tint index (by night) -- litPaneColour. Through
// the 8-bit vertex (vulkan_renderer's unorm8: round) the shader must read back the same index and the glass to a
// step of the 7-bit colour.
TEST_CASE(lit_pane_colour_packs_glass_and_lit_tint) {
    const Vec3 glasses[] = {glassGrey(), Vec3(0.72, 0.54, 0.18), Vec3(0.06, 0.07, 0.08), Vec3(1, 1, 1), Vec3(0, 0, 0)};
    for (const Vec3& g : glasses)
        for (int i = 0; i < 40; ++i) {
            const Vec3 at(i * 3.1, (i % 7) * 3.3, i * -2.7);
            for (bool curtain : {true, false}) {
                const Vec3 c = litPaneColour(g, at, curtain);
                auto u8 = [](Real v) { return static_cast<int>(std::clamp(v, Real(0), Real(1)) * 255.0 + 0.5); };
                const int r = u8(c.x), gg = u8(c.y), b = u8(c.z);
                const int idx = (r & 1) | ((gg & 1) << 1) | ((b & 1) << 2);
                CHECK(idx == litTintIndex(at, curtain));
                CHECK(idx >= 1 && idx <= 7);
                CHECK(std::fabs((r & ~1) / 255.0 - g.x) <= 1.5 / 255.0);
                CHECK(std::fabs((gg & ~1) / 255.0 - g.y) <= 1.5 / 255.0);
                CHECK(std::fabs((b & ~1) / 255.0 - g.z) <= 1.5 / 255.0);
            }
        }
    // The palette the shaders carry.
    CHECK_APPROX(litTintOf(1).z, 0.88, 1e-9);
    CHECK_APPROX(litTintOf(7).y, 1.00, 1e-9);
}

// WHAT THE FLOORS ARE FOR (assets/scripts/building_uses.lua, the building-uses plan): every recipe is listed by name,
// so the table is the one place to read a building's use; and the table agrees with the recipes about homes -- a
// recipe's floors are apartments, lofts or a house exactly when the recipe makes it residential (the exterior's fact: its
// lit windows, flats over shops), and an office floor never is.
TEST_CASE(building_uses_list_every_recipe_and_agree_about_homes) {
    int recipes = 0, unlisted = 0, disagree = 0;
    for (int i = 0; i < architectRecipeCount(); ++i) {
        const char* name = architectRecipeName(i);
        BuildingRecipe r;
        if (!architectRecipeByName(name, 3, 0.6, 24, 600, r)) continue;
        ++recipes;
        if (!floorUseListed(name)) { ++unlisted; std::printf("    [uses] %s is not in building_uses.lua\n", name); }
        const std::string use = floorUseFor(name, r.placeType);
        const bool homes = use == "apartments" || use == "house" || use == "lofts";
        if (homes != r.params.residential) {
            ++disagree;
            std::printf("    [uses] %s: use %s, residential %d\n", name, use.c_str(), r.params.residential ? 1 : 0);
        }
        CHECK(!(r.params.officeUse && r.params.residential));
        CHECK(floorUseName(r.params.floorUse) == use);
    }
    std::printf("    [uses] %d recipes, %d unlisted, %d disagree about homes\n", recipes, unlisted, disagree);
    CHECK(recipes > 50);
    CHECK(unlisted == 0);
    CHECK(disagree == 0);
}
