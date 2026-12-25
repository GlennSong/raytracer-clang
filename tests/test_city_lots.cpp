#include <cstdio>
#include <algorithm>
#include "test_framework.h"

#include "../src/engine/procgen/city/polyline.h"   // distToSegment
#include "../src/engine/procgen/city/architect.h"
#include "../src/engine/procgen/city/facade_kit.h"
#include "../src/engine/procgen/city/building_uses.h"   // recipeIsDebug
#include "../src/engine/level_params.h"   // readLotGrowParams (the alleys case)
#include "../src/engine/procgen/city/city_lots.h"
#include "../src/engine/procgen/city/parcel.h"
#include "../src/engine/procgen/city/road_network.h"
#include "../src/engine/procgen/city/shape_grammar.h"   // PartId (surfaced walls)
#include "planned_city.h"
#include "../src/engine/procgen/terrain.h"   // applyFlatten (park-adherence test)

#include <map>
#include <nlohmann/json.hpp>
#include <set>
#include <string>

using namespace engine;

// Living City, ADR-0066: buildings grown on the road network's blocks. The pass
// is pure geometry (blocks → lots → typed buildings), so its guarantees — real
// buildings come out, none are slivers, tagged for schedules, deterministic — are
// pinned headless; the visible spawn is device-gated.

namespace {
// A few big square blocks the parcel step can actually subdivide.
std::vector<Poly2> squareBlocks() {
    std::vector<Poly2> blocks;
    for (int i = 0; i < 4; ++i) {
        Real cx = (i % 2) * 120.0 - 60.0, cz = (i / 2) * 120.0 - 60.0;
        Real h = 45.0;   // 90 m block
        blocks.push_back({{cx - h, cz - h}, {cx + h, cz - h},
                          {cx + h, cz + h}, {cx - h, cz + h}});
    }
    return blocks;
}
bool isKnownType(const std::string& t) {
    return t == "home" || t == "shop" || t == "office" || t == "civic" ||
           t == "park" || t == "green";
}
}  // namespace

TEST_CASE(lot_buildings_are_grown_and_not_slivers) {
    LotParams p;
    p.center = {0, 0};
    p.seed = 3;
    std::vector<RenderMesh> parts;
    std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p, nullptr, &parts);
    CHECK(!b.empty());   // real blocks yield buildings
    for (const LotBuilding& lb : b) {
        const Real shortSide = std::min(lb.width, lb.depth);
        const Real longSide = std::max(lb.width, lb.depth);
        // The no-sliver guarantee is about BUILDINGS: parks and greens are
        // ground scenery shaped by the lot itself (dense districts parcel
        // small, so a leftover green can be a narrow lawn strip — fine).
        // Dense districts (OldTown/Commercial) build down to minShortUrban:
        // an 8 m rowhouse plan is correct there, not a knife blade.
        if (lb.type != "park" && lb.type != "green") {
            CHECK(shortSide >= std::min(p.minShort, p.minShortUrban) - 1e-6);
            CHECK(longSide <= shortSide * p.maxAspect + 1e-6);
        }
        CHECK(lb.height > 0.0);                         // has mass (park = low pad)
        CHECK(isKnownType(lb.type));                    // a valid schedule tag
        // Unbuilt lots carry their OWN polygon (device: "square green lots
        // don't fit the blocks they're in"). The TERRAIN is their ground now
        // (device: "remove the green pads"): greens bake no pad mesh at all,
        // and a park's padMesh holds only its plaza + walking paths.
        if (lb.type == "park" || lb.type == "green") {
            CHECK(lb.pad.size() >= 3u);
            if (lb.type == "green") CHECK(lb.padMesh.vertices.empty());
        } else {
            CHECK(lb.pad.empty());
        }
    }
    // The buildings' geometry lands in the per-PartId meshes with the part id set
    // (the loader binds the shape-grammar PBR recipes onto exactly these).
    CHECK(!parts.empty());
    int filled = 0;
    for (std::size_t i = 0; i < parts.size(); ++i) {
        if (parts[i].vertices.empty()) continue;
        ++filled;
        // A draped slot (ground-relative dressing) binds its base part's material.
        CHECK(parts[i].materialIndex == static_cast<int>(baseSlot(i)));
    }
    CHECK(filled >= 2);   // at least walls + one more class (glass/roof/trim)
    // Facades must land in the SURFACED wall parts (Brick/Concrete/Stucco/Metal
    // carry the procedural PBR texture recipes) — leaving every wall in the flat
    // PartId::Wall is the "buildings are colour-only" device bug.
    std::size_t surfacedVerts = 0;
    for (PartId id : {PartId::Brick, PartId::Concrete, PartId::Stucco, PartId::Metal})
        surfacedVerts += parts[static_cast<std::size_t>(id)].vertices.size();
    CHECK(surfacedVerts > 0);
}

TEST_CASE(lot_buildings_are_deterministic) {
    LotParams p;
    p.seed = 7;
    std::vector<LotBuilding> a = growLotBuildings(squareBlocks(), p);
    std::vector<LotBuilding> c = growLotBuildings(squareBlocks(), p);
    CHECK(a.size() == c.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
        CHECK(a[i].type == c[i].type);
        CHECK_APPROX(a[i].site.x, c[i].site.x, 1e-9);
        CHECK_APPROX(a[i].height, c[i].height, 1e-9);
    }
    LotParams q = p; q.seed = 99;
    std::vector<LotBuilding> d = growLotBuildings(squareBlocks(), q);
    CHECK(!d.empty());
}

// A BLOCK'S LOTS ARE ITS OWN (ADR-0503): its dice come from its outline, not its place in the list, so the same blocks
// handed over in another order, each ring starting at another corner, grow the same lots -- and a block added far off
// leaves the others' lots as they were.
TEST_CASE(a_blocks_lots_do_not_depend_on_where_it_stands_in_the_list) {
    LotParams p;
    p.seed = 7;
    auto key = [](const LotBuilding& b) {
        char k[160];
        std::snprintf(k, sizeof k, "%.6f %.6f %s %s %.6f %.6f", b.site.x, b.site.y, b.type.c_str(), b.recipe.c_str(), b.height, b.yaw);
        return std::string(k);
    };
    auto keys = [&](const std::vector<LotBuilding>& v, Real maxX) {
        std::vector<std::string> out;
        for (const LotBuilding& b : v) if (b.site.x < maxX) out.push_back(key(b));
        std::sort(out.begin(), out.end());
        return out;
    };
    const std::vector<LotBuilding> a = growLotBuildings(squareBlocks(), p);
    std::vector<Poly2> turned = squareBlocks();
    std::reverse(turned.begin(), turned.end());
    for (Poly2& r : turned) std::rotate(r.begin(), r.begin() + 1, r.end());
    const std::vector<LotBuilding> b = growLotBuildings(turned, p);
    CHECK(!a.empty());
    CHECK(keys(a, 1e9) == keys(b, 1e9));
    std::vector<Poly2> more = squareBlocks();
    const Real h = 45.0, cx = 1500.0, cz = 0.0;   // one block more, far off, at the front of the list
    more.insert(more.begin(), Poly2{{cx - h, cz - h}, {cx + h, cz - h}, {cx + h, cz + h}, {cx - h, cz + h}});
    const std::vector<LotBuilding> c = growLotBuildings(more, p);
    CHECK(keys(a, 1e9) == keys(c, 1000.0));
}

// PARTY WALLS STOP AT THE NEIGHBOUR'S ROOF (Glenn's grey glass towers, 2026-10-23): an attached building taller
// than the one against it keeps its windows above that roof. Every unit grown with a party top has no glass in that
// wall up to it and glass above it; its first growth is cut out of the parts (every index still in its mesh).
TEST_CASE(a_party_wall_is_blank_only_as_high_as_its_neighbour) {
    int topped = 0, checked = 0;
    for (uint32_t seed = 1; seed <= 6 && checked < 3; ++seed) {
        LotParams p;
        p.center = {-60, -60};
        p.seed = seed;
        LotPlanDebug dbg;
        std::vector<RenderMesh> parts;
        const std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p, &dbg, &parts);
        for (const RenderMesh& m : parts)
            for (uint32_t i : m.indices) CHECK(i < m.vertices.size());
        int units = 0;
        for (const LotBuilding& lb : b)
            for (const BuildingUnit& u : lb.units) {
                int k = -1;
                for (int w = 0; w < std::min<int>(u.params.partyWalls, 4); ++w)
                    if (u.params.partyTop[w] > 0) k = w;
                if (k < 0) continue;
                ++units;
                const std::vector<StoreyPlan> st = storeyPlans(u.plan, u.params);
                const Vec2 N = u.params.partyN[k];
                const Real at = u.params.partyAt[k];
                // glass on the wall's plane, at or under its top and above it -- as grown, and with no party walls
                // at all (a face the grammar draws blank anyway, a narrow side, has none above to keep: ADR-0272)
                auto glassOnPlane = [&](const BuildingParams& q, int& below, int& above) {
                    below = above = 0;
                    for (const RenderMesh& part : growPlanBuilding(u.plan, q, u.baseY).parts) {
                        if (part.materialIndex != static_cast<int>(PartId::Glass) &&
                            part.materialIndex != static_cast<int>(PartId::GlassLit) &&
                            part.materialIndex != static_cast<int>(PartId::GlassClear)) continue;
                        for (const Vertex& v : part.vertices) {
                            const Vec2 q2(v.position.x, v.position.z);
                            if (std::fabs(dot(q2, N) - at) > 0.6 || v.normal.x * N.x + v.normal.z * N.y < 0.9) continue;
                            for (std::size_t s = 0; s < st.size(); ++s)
                                if (v.position.y > u.baseY + st[s].y0 + 0.05 && v.position.y < u.baseY + st[s].y0 + st[s].h - 0.05)
                                    ++(static_cast<int>(s) <= u.params.partyTop[k] ? below : above);
                        }
                    }
                };
                int below = 0, above = 0, freeBelow = 0, freeAbove = 0;
                glassOnPlane(u.params, below, above);
                BuildingParams free = u.params;
                free.partyWalls = 0;
                glassOnPlane(free, freeBelow, freeAbove);
                if (below > 0) std::printf("    [party top] %d glass vertices at or under storey %d\n", below, u.params.partyTop[k]);
                CHECK(below == 0);
                CHECK(above > 0 || freeAbove == 0);   // the storeys above keep the windows the face has
                ++checked;
            }
        CHECK(units == dbg.partyTopped);
        topped += dbg.partyTopped;
    }
    CHECK(topped > 0);
}

TEST_CASE(lot_buildings_zone_radially) {
    // Downtown (near the centre) should skew commercial/civic, not all houses.
    LotParams p;
    p.center = {-60, -60};   // put downtown on the first block's centre
    p.seed = 5;
    std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p);
    int nearNonHome = 0;
    for (const LotBuilding& lb : b) {
        if ((lb.site - p.center).length() > p.innerRadius) continue;
        if (lb.type != "home") nearNonHome++;
    }
    CHECK(nearNonHome > 0);
}

// STAGE-10 ALLEYS (courts-with-alleys round). The frontage gate refuses any
// lot whose whole footprint sits beyond 14 m of a street surface -- and on a
// block deeper than one lot row, the OUTER row is exactly such land: real,
// parcelled, correctly shaped, and orphaned. Stage 10's contract says that
// land "connects out" by an alley. This is the can-fail pair for the alley
// pass: the same blocks grown with alleys OFF must show the orphaned rows (the
// gate rejecting them), and grown with alleys ON must show zero frontage
// rejections, at least one lane cut, and more built lots -- not fewer, which
// is what an over-fat lane does by shrinking the rows it serves (measured:
// a 5 m lane with 0.7 m clearance COST coverage on living_city).
// Grown the way a built city grows (engine::growCity): the blocks begin behind
// the sidewalk (no road margin), the street graph says where the doors face,
// and there is no clearance on top. (It ran on the retired graph-face rim
// blocks until ADR-0268.)
TEST_CASE(alleys_recover_frontage_orphaned_back_rows) {
    // One straight 10 m street far from the downtown rings (residential grain),
    // with blocks 56 m deep behind its 4 m sidewalks on both sides, deep enough
    // that the parcel walk lays TWO rows -- the outer one beyond frontage reach.
    const LotRoadInputs streets = lotRoadsFromLines({lotRoadSegment(Vec2(300, 260), Vec2(560, 260), 5.0, RoadClass::Local, 4.0)});
    std::vector<Poly2> blocks;
    const Real back = 5.0 + 4.0, depth = 56.0, len = 50.0;   // half the street + the sidewalk
    for (int i = 0; i < 5; ++i) {
        const Real x0 = 305 + i * (len + 0.4), x1 = x0 + len;
        blocks.push_back({{x0, 260 + back}, {x1, 260 + back}, {x1, 260 + back + depth}, {x0, 260 + back + depth}});
        blocks.push_back({{x0, 260 - back - depth}, {x1, 260 - back - depth}, {x1, 260 - back}, {x0, 260 - back}});
    }
    nlohmann::json cityJson = { { "seed", 9 }, { "sidewalk", 4.0 }, { "buildChance", 1.0 } };
    LotParams lp;
    readLotGrowParams(LotCitysim::of(cityJson), lp);
    lp.roadMargin = 0;   // the block already begins behind the sidewalk
    auto grow = [&](const LotParams& p, LotPlanDebug& plan) {
        int n = 0;
        for (const LotBuilding& b : growLotBuildings(blocks, p, &plan, nullptr, &streets, 0.0))
            if (b.type != "green" && b.type != "park") ++n;
        return n;
    };
    LotParams lpOff = lp;
    lpOff.alleys = false;
    LotPlanDebug without, with2;
    const int builtOff = grow(lpOff, without), builtOn = grow(lp, with2);
    std::printf("    [alleys] off: rejFrontage=%d built=%d | on: rejFrontage=%d built=%d lanes=%zu\n",
                without.rejFrontage, builtOff, with2.rejFrontage, builtOn, with2.alleys.size());
    // The can-fail half: the orphaned outer rows must EXIST, or this whole
    // test proves nothing (a change to the parcel walk that stops producing
    // them should be seen here, not silently absorbed).
    CHECK(without.rejFrontage >= 1);
    CHECK(without.alleys.empty());
    CHECK(with2.rejFrontage == 0);        // every orphan gained frontage
    CHECK(with2.alleys.size() >= 1);      // by an actual lane, not a loophole
    CHECK(builtOn > builtOff);            // and the city GAINED buildings
}

// Buildings keep clear of road corridors (device: "buildings overlapping
// sidewalks and poking out onto the street"): with the sampled road graph +
// clearance passed in, every vertex of the grown building MESHES stays at
// least half the road width + clearance from the centreline, even when the
// lot hugs the road. (The mesh is the guarantee — lot buildings are visual-
// only since the invisible-walls fix, so there is no collider to test.)
TEST_CASE(lot_buildings_keep_clear_of_roads) {
    LotParams p;
    p.seed = 3;
    p.roadMargin = 6.0;   // deliberately TIGHT: the block reaches into the verge
    const LotRoadInputs roads = lotRoadsFromLines({lotRoadSegment(Vec2(-105, -200), Vec2(-105, 200), 6.5, RoadClass::Arterial)});   // wide arterial
    std::vector<Poly2> blocks = {
        {{-101, -45}, {-11, -45}, {-11, 45}, {-101, 45}}};       // hugs the road
    const Real clearance = 4.6;
    std::vector<RenderMesh> parts;
    std::vector<LotBuilding> b =
        growLotBuildings(blocks, p, nullptr, &parts, &roads, clearance);
    CHECK(!b.empty());
    int built = 0;
    for (const LotBuilding& lb : b)
        if (lb.type != "park" && lb.type != "green") ++built;
    CHECK(built > 0);
    const Real minDist = 13.0 * 0.5 + clearance;                 // 11.1 m
    // Every building vertex — walls, trim, roofs — stays behind the corridor.
    // Facade elements protrude from the plan (awnings ~0.9 m, hood bands), so
    // the tolerance is the element depth, not a rounding epsilon. The Path
    // part is EXEMPT by design: plaza walks and stair runs exist to reach the
    // sidewalk, so they legitimately run right up to the carriageway edge.
    for (std::size_t pi = 0; pi < parts.size(); ++pi) {
        if (baseSlot(pi) == static_cast<std::size_t>(PartId::Path)) continue;
        for (const Vertex& v : parts[pi].vertices)
            CHECK(std::fabs(v.position.x + 105.0) >= minDist - 1.2);
    }
}

// --- The ARCHITECT pass (building-grammar-plan.md P5) ------------------------

TEST_CASE(district_map_places_quarters_deterministically) {
    DistrictMap dm;
    dm.center = {0, 0};
    dm.innerRadius = 55;
    dm.midRadius = 135;
    dm.seed = 5;
    CHECK(dm.tagAt({10, 5}) == DistrictTag::Financial);   // the core
    int oldTown = 0, commercial = 0, industrial = 0, residential = 0;
    for (int k = 0; k < 64; ++k) {                        // ring samples
        Real a = 6.28318 * k / 64;
        DistrictTag mid = dm.tagAt({std::cos(a) * 95, std::sin(a) * 95});
        if (mid == DistrictTag::OldTown) ++oldTown;
        if (mid == DistrictTag::Commercial) ++commercial;
        DistrictTag outer = dm.tagAt({std::cos(a) * 170, std::sin(a) * 170});
        if (outer == DistrictTag::Industrial) ++industrial;
        if (outer == DistrictTag::Residential) ++residential;
    }
    CHECK(oldTown > 3);          // the old-town pocket exists...
    CHECK(commercial > oldTown); // ...inside a commercial ring
    CHECK(industrial > 5);       // the industrial wedge exists...
    CHECK(residential > industrial);   // ...on a residential ring
    for (int k = 0; k < 16; ++k) {     // deterministic
        Vec2 q(std::cos(k * 0.7) * 120, std::sin(k * 0.7) * 120);
        CHECK(dm.tagAt(q) == dm.tagAt(q));
    }
}

TEST_CASE(architect_tables_are_coherent) {
    // The financial table holds no cottages; the residential table holds no
    // towers; the industrial wedge builds solid sheds; old town has ONE look.
    int finTall = 0, finPitched = 0;
    int resLow = 0, resPitched = 0, resTall = 0;
    int indSolid = 0;
    for (uint32_t s = 1; s <= 40; ++s) {
        BuildingRecipe f = architectPick(DistrictTag::Financial, 22, 460, s);
        if (f.params.floors >= 4) ++finTall;
        if (f.params.roofStyle != BuildingParams::RoofStyle::Flat) ++finPitched;
        BuildingRecipe r = architectPick(DistrictTag::Residential, 14, 220, s);
        if (r.massing != BuildingRecipe::Massing::Park) {
            if (r.params.floors <= 7) ++resLow;   // houses, rows, flats and walk-ups (denser housing, ADR-0298)
            if (r.params.floors >= 10) ++resTall;
            if (r.params.roofStyle != BuildingParams::RoofStyle::Flat) ++resPitched;
        }
        BuildingRecipe ind = architectPick(DistrictTag::Industrial, 24, 500, s);
        if (ind.params.solidFacade) ++indSolid;
        BuildingRecipe ot = architectPick(DistrictTag::OldTown, 12, 160, s);
        CHECK(ot.params.floors <= 3);                               // low
        CHECK(ot.params.roofStyle == BuildingParams::RoofStyle::Hip);   // one look
        CHECK(kitLookFor(ot.params) != nullptr);                    // (dressed by the old town's kit, ADR-0775)
    }
    CHECK(finTall >= 30);      // downtown is tall
    CHECK(finPitched == 0);    // and never a cottage roof
    CHECK(resTall == 0);       // the outskirts never grow a tower
    CHECK(resLow >= 30);
    CHECK(resPitched >= 6);    // pitched roofs are common out there (a quarter of the lots are houses)
    CHECK(indSolid >= 20);     // the wedge is mostly sheds

    // The CORE is a SKYSCRAPER cluster: full coreness lifts the glass towers
    // well past the ring's 10-16 floors (the relaxed slender cap lets them
    // stand), while the district rim (coreness 0) keeps its old heights.
    int core18 = 0;
    for (uint32_t s = 1; s <= 40; ++s) {
        BuildingRecipe c = architectPick(DistrictTag::Financial, 24, 520, s, 1.0);
        if (c.params.floors >= 18) ++core18;
        BuildingRecipe rim = architectPick(DistrictTag::Financial, 24, 520, s, 0.0);
        CHECK(rim.params.floors <= 16);
    }
    CHECK(core18 >= 8);
}

TEST_CASE(every_registered_recipe_is_rolled_by_some_table) {
    // "Will these show up in island 8?" (Glenn, 2026-10-15): a recipe in the registry is a word the lab and Lua can
    // say; a city only speaks from the district tables, the block landmarks and the civic quotas. Every registered
    // recipe must be reachable from one of them, or it is a word nobody will ever hear -- except the few a planner
    // places by hand (the allow list), which are named here so a new one has to be argued for.
    std::set<std::string> rolled;
    for (int t = 0; t < 5; ++t) {
        const DistrictTag tag = static_cast<DistrictTag>(t);
        for (uint32_t s = 1; s <= 600; ++s) {
            rolled.insert(architectPick(tag, 24, 520, s, (s % 3) * 0.5).name);
            rolled.insert(architectPick(tag, 12, 160, s + 9000, 0.0).name);
            // (over all 600: the twin towers are a 4 % landmark, and seeds 1-200 are the one window in 25 that never
            // rolls them -- a recipe is judged on enough rolls to hear it, not on a lucky few)
            rolled.insert(architectBlockLandmark(tag, 48, 2800, s, 0.6).name);
        }
    }
    for (int k = 0; k < static_cast<int>(LandmarkKind::Count); ++k)
        for (uint32_t s = 1; s <= 8; ++s) rolled.insert(architectLandmark(static_cast<LandmarkKind>(k), 30, 900, s).name);
    static const std::set<std::string> placedByHand = {
        // the campus pass's halls and the big-box pass's store: placed by their own passes (city_lots), never rolled
        "teaching_hall", "campus_library", "residence_hall", "big_box",
        // ...and a beach town's car parks: whole blocks the level names (LotParams::parkingAt), or a town's own mix
        "car_park",
        // ...and the high school: a whole large block with its grounds round it, which a level names
        // (LotParams::recipeAt) until the landmark planner learns to find it a lot that size
        "high_school",
    };
    // (a DEBUG building -- building_uses.lua `debug = true`, the Cornell house -- is a level's test building by name)
    std::vector<std::string> silent;
    int debug = 0;
    for (int i = 0; i < architectRecipeCount(); ++i) {
        const std::string name = architectRecipeName(i);
        if (recipeIsDebug(name)) {
            ++debug;
            CHECK(!rolled.count(name));   // ...and no table may roll it into a city
            continue;
        }
        if (rolled.count(name) || placedByHand.count(name)) continue;
        silent.push_back(name);
    }
    for (const std::string& n : silent) std::printf("    [tables] never rolled: %s\n", n.c_str());
    std::printf("    [tables] %d recipes registered, %zu rolled, %zu placed by hand, %d debug, %zu silent\n", architectRecipeCount(),
                rolled.size(), placedByHand.size(), debug, silent.size());
    CHECK(silent.empty());
}

TEST_CASE(landmark_recipes_are_coherent) {
    // Each civic archetype keeps its signature across seeds: a school is low
    // with a schoolyard, a fire station has vehicle bays, the market is one
    // tall arched hall, the courthouse is formal (pilasters + tall ground).
    for (uint32_t s = 1; s <= 12; ++s) {
        BuildingRecipe school =
            architectLandmark(LandmarkKind::School, 18, 420, s);
        CHECK(school.params.floors <= 3);
        CHECK(school.massing == BuildingRecipe::Massing::RectYard);
        CHECK(school.yardHalfWMax > 8.0);            // a real yard, not a lawn
        CHECK(school.name == "school");
        BuildingRecipe fire = architectLandmark(LandmarkKind::Fire, 16, 300, s);
        CHECK(fire.params.groundBays >= 2);
        CHECK(fire.params.floors <= 2);
        BuildingRecipe market =
            architectLandmark(LandmarkKind::Market, 14, 260, s);
        CHECK(market.params.floors == 0);            // one tall hall
        CHECK(market.params.window.head == OpeningStyle::Head::Round);
        CHECK(market.params.roofStyle == BuildingParams::RoofStyle::Gable);
        BuildingRecipe court =
            architectLandmark(LandmarkKind::Courthouse, 18, 400, s);
        CHECK(court.params.pilasters);
        CHECK(court.params.groundHeight > 5.0);
        CHECK(court.placeType == "civic");
    }
}

TEST_CASE(capitol_university_and_rowhouses_are_coherent) {
    // The capitol carries the full classical kit; the university keeps a
    // campus green; rowhouse strips pack Residential lots; mixed-use fills
    // commercial streets with shops-below-homes-above.
    for (uint32_t s = 1; s <= 10; ++s) {
        BuildingRecipe cap = architectLandmark(LandmarkKind::Capitol, 22, 480, s);
        CHECK(cap.params.dome);
        CHECK(cap.params.portico >= 6);
        CHECK(cap.params.entranceSteps);
        CHECK(cap.placeType == "civic");
        BuildingRecipe uni =
            architectLandmark(LandmarkKind::University, 20, 440, s);
        CHECK(uni.massing == BuildingRecipe::Massing::RectYard);
        CHECK(uni.yardHalfWMax > 10.0);   // the campus green
        CHECK(uni.params.portico >= 4);
        BuildingParams unit = architectRowUnit(s * 977u, 3);
        CHECK(unit.floors == 3);
        CHECK(unit.entranceSteps);        // the stoop
        CHECK(!unit.quoins);              // party walls, no corner masonry
    }
    int rowhouses = 0, mixed = 0;
    for (uint32_t s = 1; s <= 60; ++s) {
        BuildingRecipe r = architectPick(DistrictTag::Residential, 14, 300, s);
        if (r.massing == BuildingRecipe::Massing::RowStrip) ++rowhouses;
        BuildingRecipe c = architectPick(DistrictTag::Commercial, 12, 220, s);
        if (c.name == "mixed_use") ++mixed;
    }
    CHECK(rowhouses >= 4);   // the terrace archetype exists in the table
    CHECK(mixed >= 4);
}

TEST_CASE(style_book_hook_overlays_looks) {
    // The styleHook (the Lua data layer's engine-side seam) restyles by
    // recipe name without touching structure: force every yard house to a
    // hip roof and check the massing/floors survive untouched.
    LotParams p;
    p.center = {0, 0};
    p.seed = 11;
    p.styleHook = [](const std::string& recipe, BuildingParams& bp) {
        if (recipe == "yard_house") {
            bp.roofStyle = BuildingParams::RoofStyle::Hip;
            bp.roofPitch = 0.5;
        }
    };
    std::vector<Poly2> blocks;
    for (int gx = -1; gx <= 1; ++gx)
        for (int gz = -1; gz <= 1; ++gz) {
            Real cx = gx * 110.0, cz = gz * 110.0, h = 48.0;
            blocks.push_back({{cx - h, cz - h}, {cx + h, cz - h},
                              {cx + h, cz + h}, {cx - h, cz + h}});
        }
    std::vector<LotBuilding> b = growLotBuildings(blocks, p);
    std::vector<LotBuilding> plainB;
    {
        LotParams q = p;
        q.styleHook = nullptr;
        plainB = growLotBuildings(blocks, q);
    }
    CHECK(b.size() == plainB.size());   // looks changed, structure identical
    for (std::size_t i = 0; i < b.size(); ++i) {
        CHECK(b[i].recipe == plainB[i].recipe);
        CHECK(b[i].type == plainB[i].type);
    }
}

TEST_CASE(buildings_grow_from_terrain_base) {
    // City-on-terrain: with a ground sampler set, every building records its
    // graded PAD PLANE (groundY — the mid-slope average under the plan, which
    // the host flattens the terrain to) and grows from a small plinth reveal
    // above it. Park/green pads still drape per-vertex.
    LotParams p;
    p.center = {0, 0};
    p.seed = 3;
    p.ground = [](Real x, Real z) { return 0.04 * x + 0.02 * z; };
    std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p);
    CHECK(!b.empty());
    int sloped = 0;
    for (const LotBuilding& lb : b) {
        if (lb.type == "park" || lb.type == "green") {
            // Ground-relative pads (city_lots.h, kDrapedPartBase): laid on the
            // ground, the vertex heights track the sampler, not a flat 0.
            RenderMesh laid = lb.padMesh;
            drapeOnGround(laid, p.ground);
            for (const Vertex& v : laid.vertices)
                CHECK(std::fabs(v.position.y -
                                (0.04 * v.position.x + 0.02 * v.position.z)) <
                      1.5);
            continue;
        }
        if (lb.plan.size() < 3) continue;
        if (lb.recipe == "plaza") continue;   // paving, at the sidewalk's height
                                              // (no plinth reveal — by design)
        Real lo = 1e30, hi = -1e30;
        for (const Vec2& v : lb.plan) {
            const Real g = 0.04 * v.x + 0.02 * v.y;
            lo = std::min(lo, g);
            hi = std::max(hi, g);
        }
        // The pad plane is the ENTRANCE-side grade (sampled a couple of metres
        // toward the street), so it stays within the plan's own grades plus a
        // small slope allowance for that overstep.
        CHECK(lb.groundY >= lo - 0.5);
        CHECK(lb.groundY <= hi + 0.5);
        CHECK(lb.baseY > lb.groundY);             // walls sit proud of the pad
        CHECK(lb.baseY <= lb.groundY + 0.3);      // ...by a small plinth only
        if (std::fabs(lb.baseY) > 0.5) ++sloped;
    }
    CHECK(sloped > 0);   // the slope actually moved buildings off y=0
}

TEST_CASE(parcel_overrides_rescale_the_lot_grain) {
    // citysim.parcel (8km-city P3): a piedmont-scale metro lays 150 m+ blocks,
    // so the level can ask for bigger lots. The override rescales the per-
    // district grain; unset fields keep today's tuning exactly.
    LotParams p;
    p.seed = 3;
    LotPlanDebug base;
    growLotBuildings(squareBlocks(), p, &base);
    CHECK(!base.lots.empty());

    LotParams big = p;
    big.parcelTargetArea = 840;    // 2x the stock 420
    big.parcelFrontWidth = 32;     // 2x the stock 16
    big.parcelLotDepth = 42;       // 1.5x the stock 28
    big.parcelMinArea = 220;
    LotPlanDebug bigDbg;
    growLotBuildings(squareBlocks(), big, &bigDbg);
    CHECK(!bigDbg.lots.empty());
    CHECK(bigDbg.lots.size() < base.lots.size());   // bigger grain = fewer lots
    auto medianArea = [](const std::vector<Poly2>& lots) {
        std::vector<Real> a;
        for (const Poly2& l : lots) a.push_back(area(l));
        std::sort(a.begin(), a.end());
        return a.empty() ? Real(0) : a[a.size() / 2];
    };
    CHECK(medianArea(bigDbg.lots) > medianArea(base.lots) * 1.3);
    // Explicitly-unset overrides (< 0) change NOTHING: same plan as default.
    LotParams same = p;
    same.parcelTargetArea = -1;
    same.parcelMinEdge = -1;
    LotPlanDebug sameDbg;
    growLotBuildings(squareBlocks(), same, &sameDbg);
    CHECK(sameDbg.lots.size() == base.lots.size());
}

TEST_CASE(landmarks_by_each_places_kind) {
    // A place's hub carries its kind's landmarks (settlements.lua): two cities each get their own civic table, centred
    // on their own hub; a beach town its school, church, market hall and police post whatever its districts; a
    // cluster no list covers plans as before
    std::vector<LandmarkCand> cands;
    auto addLots = [&](int cluster, DistrictTag tag, int n, Vec2 base) {
        for (int i = 0; i < n; ++i) {
            LandmarkCand c;
            c.tag = tag;
            c.shortSide = 16 + (i % 5);
            c.area = 360 + 8 * i;
            c.pos = base + Vec2((i % 6) * 40.0, (i / 6) * 40.0);
            c.cluster = cluster;
            cands.push_back(c);
        }
    };
    for (int city : {1, 2}) {
        const Vec2 at(city * 5000.0, 0.0);
        addLots(city, DistrictTag::Financial, 8, at);
        addLots(city, DistrictTag::Commercial, 12, at + Vec2(150, 0));
        addLots(city, DistrictTag::Residential, 14, at + Vec2(0, 200));
    }
    addLots(3, DistrictTag::Commercial, 10, {0, 5000});    // a beach town: its seafront...
    addLots(3, DistrictTag::Residential, 10, {0, 5200});   // ...and the homes behind
    addLots(-1, DistrictTag::Residential, 30, {0, 9000});  // houses on a country road, no place's: bigger lots, none
    std::vector<LandmarkCluster> cl(4);
    cl[1].civic = cl[2].civic = true;
    cl[1].center = Vec2(5000, 0);
    cl[2].center = Vec2(10000, 0);
    for (const char* n : {"school", "church", "market_hall", "police"}) {
        LandmarkWant w;
        CHECK(landmarkKindNamed(n, w.kind));
        w.anyDistrict = true;
        cl[3].wants.push_back(w);
    }
    LandmarkKind none;
    CHECK(!landmarkKindNamed("lighthouse", none));
    const std::vector<int> plan = planLandmarks(cands, Vec2(0, 0), 60.0, &cl);
    auto countIn = [&](int cluster, LandmarkKind k) {
        int n = 0;
        for (std::size_t i = 0; i < plan.size(); ++i)
            if (cands[i].cluster == cluster && plan[i] == static_cast<int>(k)) ++n;
        return n;
    };
    for (int city : {1, 2}) {
        CHECK(countIn(city, LandmarkKind::Courthouse) == 1);   // each city its own civic anchors
        CHECK(countIn(city, LandmarkKind::Capitol) == 1);
    }
    CHECK(countIn(3, LandmarkKind::School) == 1);
    CHECK(countIn(3, LandmarkKind::Church) == 1);
    CHECK(countIn(3, LandmarkKind::Market) == 1);
    CHECK(countIn(3, LandmarkKind::Police) == 1);
    CHECK(countIn(3, LandmarkKind::University) == 0);   // (Deerhaven got one as "the city")
    CHECK(countIn(3, LandmarkKind::Hospital) == 0);
    for (std::size_t i = 0; i < plan.size(); ++i)
        if (cands[i].cluster < 0) CHECK(plan[i] < 0);
    CHECK(plan == planLandmarks(cands, Vec2(0, 0), 60.0, &cl));   // deterministic
}

TEST_CASE(landmark_quotas_run_per_hub_cluster) {
    // 8km-city P3: multi-site metros plan their civic anchors PER HUB CLUSTER
    // — the primary city (cluster 0) keeps the global table (one courthouse),
    // and every satellite town is guaranteed its own school and church when it
    // has enough candidate lots. Planned, never rolled; deterministic.
    std::vector<LandmarkCand> cands;
    auto addLots = [&](int cluster, DistrictTag tag, int n, Vec2 base) {
        for (int i = 0; i < n; ++i) {
            LandmarkCand c;
            c.tag = tag;
            c.shortSide = 16 + (i % 5);
            c.area = 360 + 8 * i;
            c.pos = base + Vec2((i % 6) * 40.0, (i / 6) * 40.0);
            c.cluster = cluster;
            cands.push_back(c);
        }
    };
    addLots(0, DistrictTag::Financial, 8, {0, 0});        // the city core...
    addLots(0, DistrictTag::Commercial, 12, {150, 0});
    addLots(0, DistrictTag::Residential, 14, {0, 200});
    addLots(1, DistrictTag::Residential, 14, {2000, 0});  // a residential town
    addLots(2, DistrictTag::OldTown, 12, {0, 2000});      // an old-town town
    const std::vector<int> plan = planLandmarks(cands, Vec2(0, 0), 60.0);
    CHECK(plan.size() == cands.size());
    auto countIn = [&](int cluster, LandmarkKind k) {
        int n = 0;
        for (std::size_t i = 0; i < plan.size(); ++i)
            if (cands[i].cluster == cluster &&
                plan[i] == static_cast<int>(k)) ++n;
        return n;
    };
    CHECK(countIn(0, LandmarkKind::Courthouse) == 1);   // the city's table holds
    CHECK(countIn(1, LandmarkKind::School) >= 1);       // each town keeps its
    CHECK(countIn(1, LandmarkKind::Church) >= 1);       // guaranteed anchors
    CHECK(countIn(2, LandmarkKind::School) >= 1);
    CHECK(countIn(2, LandmarkKind::Church) >= 1);
    CHECK(countIn(2, LandmarkKind::Market) == 1);       // old town: market hall
    for (std::size_t i = 0; i < plan.size(); ++i)       // city-only anchors
        if (cands[i].cluster != 0) {                    // never leave the city
            CHECK(plan[i] != static_cast<int>(LandmarkKind::Courthouse));
            CHECK(plan[i] != static_cast<int>(LandmarkKind::Capitol));
        }
    CHECK(plan == planLandmarks(cands, Vec2(0, 0), 60.0));   // deterministic

    // ...and the guarantee holds through the FULL lot pass: blocks around a
    // residential hub far from the city (cluster 1) grow their own school and
    // church, deterministically across two runs.
    LotParams p;
    p.seed = 11;
    p.center = {0, 0};
    p.hubs = {{Vec2(0, 0), 0}, {Vec2(900, 0), 2}};
    p.hubClusters = {0, 1};
    p.hubRadius = 260;
    std::vector<Poly2> blocks;
    auto grid = [&](Vec2 c) {
        for (int gx = -1; gx <= 1; ++gx)
            for (int gz = -1; gz <= 1; ++gz) {
                Real cx = c.x + gx * 110.0, cz = c.y + gz * 110.0, h = 48.0;
                blocks.push_back({{cx - h, cz - h}, {cx + h, cz - h},
                                  {cx + h, cz + h}, {cx - h, cz + h}});
            }
    };
    grid({0, 0});
    grid({900, 0});
    std::vector<LotBuilding> b = growLotBuildings(blocks, p);
    int townSchools = 0, townChurches = 0;
    for (const LotBuilding& lb : b) {
        if (lb.site.x < 450) continue;   // the town's half of the world
        if (lb.recipe == "school") ++townSchools;
        if (lb.recipe == "church") ++townChurches;
    }
    CHECK(townSchools >= 1);
    CHECK(townChurches >= 1);
    std::vector<LotBuilding> b2 = growLotBuildings(blocks, p);
    CHECK(b.size() == b2.size());
    for (std::size_t i = 0; i < b.size(); ++i) CHECK(b[i].recipe == b2[i].recipe);
}

TEST_CASE(landmarks_are_planned_not_rolled) {
    // The planner fills civic quotas on the BEST lots: a city grown over real
    // blocks gets exactly one courthouse (on the most central financial lot),
    // at most the quota of schools, and every landmark name is recorded.
    LotParams p;
    p.center = {0, 0};
    p.seed = 11;
    // 3x3 grid of blocks spanning core -> outskirts so every district exists.
    std::vector<Poly2> blocks;
    for (int gx = -1; gx <= 1; ++gx)
        for (int gz = -1; gz <= 1; ++gz) {
            Real cx = gx * 110.0, cz = gz * 110.0, h = 48.0;
            blocks.push_back({{cx - h, cz - h}, {cx + h, cz - h},
                              {cx + h, cz + h}, {cx - h, cz + h}});
        }
    std::vector<LotBuilding> b = growLotBuildings(blocks, p);
    int courthouse = 0, schools = 0, named = 0;
    for (const LotBuilding& lb : b) {
        if (lb.recipe == "courthouse") ++courthouse;
        if (lb.recipe == "school") ++schools;
        if (!lb.recipe.empty()) ++named;
    }
    CHECK(courthouse == 1);       // one per city, never rolled
    CHECK(schools >= 1);          // the residential ring got its school
    CHECK(schools <= 3);          // ...but not one per parcel
    CHECK(named == static_cast<int>(b.size()));   // every lot knows its recipe
    // Determinism holds through the planner.
    std::vector<LotBuilding> c = growLotBuildings(blocks, p);
    CHECK(b.size() == c.size());
    for (std::size_t i = 0; i < b.size(); ++i) CHECK(b[i].recipe == c[i].recipe);
}

// FRONTAGE GATE (ADR-0066, stage 4): every built lot must touch a road. A lot
// "fronts" a street when its nearest road edge is within a reasonable setback
// distance (max 30 m). This gate verifies that the lot-placement algorithm keeps
// buildings from floating in the middle of the block, far from any street face.
TEST_CASE(every_built_lot_touches_a_road) {
    // On planned cities (the round test brief, three seeds): the planner's streets, as every city's are.
    for (uint32_t seed : {11u, 29u, 53u}) {
        const plan::CityPlan city = citytest::plannedCity(seed);
        const RoadGraph& roads = city.streets;

        // Extract the blocks and grow buildings on them.
        std::vector<Poly2> blocks = extractBlocks(roads, 200.0);
        CHECK(!blocks.empty());

        LotParams lotParams;
        lotParams.center = city.brief.center;
        lotParams.seed = 11;
        std::vector<LotBuilding> buildings = growLotBuildings(blocks, lotParams);
        CHECK(!buildings.empty());
        // no degenerate building: its OBB is the hard limit of what a lot holds (test_city_stages' case, folded in here
        // at ADR-0671: the same three cities grown the same way)
        for (const LotBuilding& b : buildings)
            if (b.type != "park" && b.type != "green") CHECK(b.width < 1000 && b.depth < 1000);

        // For each built (non-park/non-green) lot, compute the minimum distance from
        // the lot's OBB to any road edge in the graph. The lot's rectangle is defined
        // by site (centroid), width, depth (half-extents), and yaw (rotation).
        //

        // Helper: distance from the building's OBB CENTER to the nearest road
        // CENTRELINE. The ring parceler fronts every lot on a block edge, so a
        // built mass can never sit deeper than the lot depth behind the street —
        // the centre-to-centreline bound is tight, not a corner-grazing 85 m.
        auto distToRoads = [&](const LotBuilding& lot) -> Real {
            Real minDist = 1e30;
            for (const RoadEdge& edge : roads.edges) {
                Vec2 a = roads.nodes[edge.a].pos;
                Vec2 b = roads.nodes[edge.b].pos;
                minDist = std::min(minDist, distToSegment(lot.site, a, b));
            }
            return minDist;
        };

        // Measure frontage distances and report the distribution.
        std::vector<Real> distances;
        int nonCourtLots = 0;
        Real maxFrontage = 0;
        for (const LotBuilding& b : buildings) {
            // Skip parks and greens (they're ground scenery, not buildings).
            if (b.type == "park" || b.type == "green") continue;

            Real dist = distToRoads(b);
            distances.push_back(dist);
            nonCourtLots++;
            maxFrontage = std::max(maxFrontage, dist);
        }

        // Report the measured maximum frontage distance.
        if (!distances.empty()) {
            std::sort(distances.begin(), distances.end());
            Real median = distances[distances.size() / 2];
            std::printf("        [frontage] %d buildings, median %.1f m, max %.1f m\n",
                        nonCourtLots, median, maxFrontage);
        }

        // Assert: every built (non-park/green) building's centre sits within
        // max(lotDepth * 1.6, 60 m) of a road centreline. The ring parceler
        // fronts every lot BY CONSTRUCTION (a lot is at most lotDepth deep behind
        // the block edge, which is a road face), and the 14 m surface gate greens
        // any stray — so a mid-block building here is a real regression. Stock
        // lotDepth is 28 (financial pads reach 60), so the bound is 60 m.
        const Real centreBound = std::max(ParcelParams().lotDepth * 1.6, Real(60.0));
        // A BIG-BOX store is the exception by design: a whole block, the store at the back behind its own parking lot.
        for (const LotBuilding& b : buildings) {
            if (b.type == "park" || b.type == "green" || b.recipe == "big_box") continue;
            CHECK(distToRoads(b) <= centreBound);
        }
    }
}

// The RING PARCELER contract (density round): on ANY simple block polygon —
// a trapezoid, an L — every emitted non-court lot fronts the block boundary
// (>= 1 footprint edge within 2 m of it); nothing is landlocked. This is the
// unit-level guarantee behind the frontage gate above.
TEST_CASE(ring_parceler_fronts_every_lot_on_any_polygon) {
    const Poly2 trapezoid{{0, 0}, {90, 0}, {70, 60}, {15, 60}};
    const Poly2 ell{{0, 0}, {120, 0}, {120, 50}, {60, 50}, {60, 110}, {0, 110}};
    auto distToBoundary = [](const Poly2& poly, const Vec2& q) {
        Real best = 1e30;
        for (std::size_t i = 0; i < poly.size(); ++i) {
            const Vec2& a = poly[i];
            const Vec2& b = poly[(i + 1) % poly.size()];
            Vec2 ab = b - a;
            Real len2 = ab.lengthSquared();
            Real t = len2 > 1e-12 ? std::clamp(dot(q - a, ab) / len2, 0.0, 1.0)
                                  : 0.0;
            best = std::min(best, (q - (a + ab * t)).length());
        }
        return best;
    };
    for (const Poly2* block : {&trapezoid, &ell}) {
        ParcelParams pp;
        pp.seed = 5;
        std::vector<Lot> lots = subdivideBlock(*block, pp);
        int nonCourt = 0, fronting = 0;
        for (const Lot& l : lots) {
            if (l.court) continue;
            ++nonCourt;
            bool fronts = false;
            for (std::size_t i = 0; i < l.footprint.size() && !fronts; ++i) {
                const Vec2& a = l.footprint[i];
                const Vec2& b = l.footprint[(i + 1) % l.footprint.size()];
                if ((b - a).length() < 3.0) continue;   // corner nicks
                fronts = distToBoundary(*block, a) < 2.0 &&
                         distToBoundary(*block, b) < 2.0;
            }
            if (fronts) ++fronting;
        }
        CHECK(nonCourt > 0);            // the walk parcels these shapes
        CHECK(fronting == nonCourt);    // zero landlocked lots
        // Deterministic for the seed.
        CHECK(lots.size() == subdivideBlock(*block, pp).size());
    }
}

// WINDING — carried over from `city_winding_matches_engine_convention`, which
// asserted this against the retired shape:"city" generator and would otherwise
// have been deleted with it. The engine winds front faces so the geometric normal
// OPPOSES the shading normal (AGENTS.md § Procgen Authoring); the Metal viewer
// culls back faces by it, and the offline tracer is two-sided, so an inside-out
// building is invisible in one renderer and fine in the other. That makes this
// the only place a flipped facade gets caught.
//
// Per-face against the face's own vertex normal is valid HERE and not for roads:
// the grammar emits through emitTri/emitQuad with flat per-face normals, whereas
// the road lattice shares vertices and averages them across creases (see
// tests/test_road_lattice.cpp per_face_normal_test_is_invalid_for_a_shared_vertex_lattice).
TEST_CASE(lot_building_parts_wind_to_the_engine_convention) {
    LotParams p;
    p.center = {0, 0};
    p.seed = 11;
    std::vector<RenderMesh> parts;
    std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p, nullptr, &parts);
    CHECK(!b.empty());

    std::size_t checked = 0;
    int wrong = 0;
    for (const RenderMesh& m : parts) {
        for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3) {
            const Vertex& v0 = m.vertices[m.indices[i]];
            const Vertex& v1 = m.vertices[m.indices[i + 1]];
            const Vertex& v2 = m.vertices[m.indices[i + 2]];
            const Vec3 gn = cross(v1.position - v0.position,
                                  v2.position - v0.position);
            if (gn.lengthSquared() < 1e-24) continue;
            ++checked;
            if (dot(gn, v0.normal) > 1e-6) ++wrong;
        }
    }
    CHECK(checked > 500);   // the merged district is real geometry, not a stub
    CHECK(wrong == 0);
}

// ONE BLOCK, ONE DISTRICT — the gate for city-pipeline.md stage 9.
//
// Zoning boundaries are supposed to land on STREETS. A block face is bounded by
// streets by construction, so the test of "a district ends at an avenue, not
// mid-block" is simply: every building in a block agrees on its district.
//
// It used not to. PASS A resolves a tag per block (which sets the parcel GRAIN,
// setback and buildChance) and PASS C used to re-derive one per LOT from the
// lot's own centroid (which sets the building RECIPE). DistrictMap::tagAt is a
// continuous function of position with no knowledge of where the streets are, so
// wherever a boundary crossed a block the two disagreed — one row of a commercial
// block built houses while the row opposite built shops, on lots that had all been
// cut into 13x30 m retail slots by the block's own decision.
//
// This fails if anyone reintroduces a per-lot tagAt lookup.
TEST_CASE(one_block_builds_one_district) {
    LotParams p;
    p.center = {0, 0};
    p.seed = 9;
    // Put the district boundaries INSIDE the block field rather than outside it:
    // with a small core the rings cut across blocks, which is precisely the
    // condition the old per-lot lookup got wrong. A test whose boundaries all
    // fall in empty space would pass either way.
    p.innerRadius = 70;
    p.midRadius = 130;
    std::vector<RenderMesh> parts;
    std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p, nullptr, &parts);
    CHECK(!b.empty());

    std::map<int, std::string> districtOfBlock;
    int checked = 0, disagreements = 0;
    for (const LotBuilding& lb : b) {
        if (lb.block < 0 || lb.district.empty()) continue;   // parks/greens/courts
        ++checked;
        auto it = districtOfBlock.find(lb.block);
        if (it == districtOfBlock.end()) districtOfBlock.emplace(lb.block, lb.district);
        else if (it->second != lb.district) ++disagreements;
    }
    CHECK(checked > 10);            // real buildings, not a degenerate pass
    CHECK(disagreements == 0);
}

TEST_CASE(polygon_area_is_absolute_so_ccw_guards_must_use_ensureCCW) {
    // The defect behind "the skirt is very broken looking with inverse normal
    // faces": area() returns |signedArea|, so the idiom
    // `if (area(poly) < 0) reverse` is DEAD CODE — a clockwise plan sailed
    // through and every right-normal offset downstream flipped inward. This
    // pins the semantics so the next such guard reaches for ensureCCW.
    Poly2 cw = {Vec2(0, 0), Vec2(0, 10), Vec2(10, 10), Vec2(10, 0)};
    CHECK(signedArea(cw) < 0);        // clockwise
    CHECK(area(cw) > 0);              // |area| — the guard's condition is dead
    Poly2 fixedPoly = cw;
    ensureCCW(fixedPoly);
    CHECK(signedArea(fixedPoly) > 0); // ensureCCW actually reverses
    // And a CCW polygon passes through untouched.
    Poly2 ccw = fixedPoly;
    ensureCCW(ccw);
    CHECK(signedArea(ccw) > 0);
    CHECK(ccw[0].x == fixedPoly[0].x && ccw[0].y == fixedPoly[0].y);
}

TEST_CASE(park_walkways_adhere_to_the_graded_ground) {
    // Device report ("floating walkways ... exist on their own as part of
    // plazas and parks"): parks sculpted during parcelling sampled the
    // PRE-terrace hillside; the block-grading cascade then re-shaped the
    // ground beneath them, and every walking path floated by the grade delta.
    // This pins the ordering fix as a GATE: on a real slope, every vertex of
    // a park's padMesh (plaza fan + path spokes + their skirts) must hug the
    // FINAL graded ground — the same sampler the terrain build consumes.
    auto natural = [](Real x, Real z) -> Real {
        return 0.22 * x + 3.0 * std::sin(z * 0.045);   // hillside + undulation
    };

    // Small residential-ring blocks (area < 2600) are eligible for the
    // whole-block park roll; big central blocks parcel courts. Between the
    // two, a handful of seeds always yields sculpted parks.
    std::vector<Poly2> blocks;
    for (int i = 0; i < 4; ++i) {
        Real cx = (i % 2) * 120.0 - 60.0, cz = (i / 2) * 120.0 - 60.0;
        Real h = 45.0;
        blocks.push_back({{cx - h, cz - h}, {cx + h, cz - h},
                          {cx + h, cz + h}, {cx - h, cz + h}});
    }
    for (int i = 0; i < 6; ++i) {
        Real cx = 240.0 + (i % 3) * 100.0, cz = (i / 3) * 100.0 - 50.0;
        Real h = 23.0;   // 46 m block, ~2100 m2
        blocks.push_back({{cx - h, cz - h}, {cx + h, cz - h},
                          {cx + h, cz + h}, {cx - h, cz + h}});
    }

    int parksChecked = 0;
    bool sawGradedPark = false;
    for (uint32_t seed = 1; seed <= 60 && parksChecked < 3; ++seed) {
        LotParams p;
        p.center = {0, 0};
        p.seed = seed;
        p.ground = natural;
        // The loader's priority-correct rebind hook: fold the block grades
        // into the sampler exactly the way the final terrain will.
        p.groundWith = [&natural](const std::vector<TerrainFlatten>& grades) {
            auto flat = std::make_shared<std::vector<TerrainFlatten>>(grades);
            return [&natural, flat](Real x, Real z, Real dilate) {
                return applyFlatten(*flat, x, z, natural(x, z), dilate);
            };
        };
        std::vector<RenderMesh> parts;
        std::vector<TerrainFlatten> grades;
        std::vector<LotBuilding> lots = growLotBuildings(
            blocks, p, nullptr, &parts, nullptr, 0.0, nullptr, &grades);
        auto finalGround = [&](Real x, Real z) {
            return applyFlatten(grades, x, z, natural(x, z));
        };
        for (const LotBuilding& lb : lots) {
            if (lb.type != "park" || lb.padMesh.vertices.empty()) continue;
            ++parksChecked;
            Real worstLow = 0.0, worstHigh = 0.0, maxGrade = 0.0;
            // Ground-relative (kDrapedPartBase): the host lays the pad on its
            // ground; here that ground is the graded field itself.
            RenderMesh laid = lb.padMesh;
            drapeOnGround(laid, finalGround);
            for (const Vertex& v : laid.vertices) {
                const Real g = finalGround(v.position.x, v.position.z);
                const Real d = v.position.y - g;
                worstLow = std::min(worstLow, d);
                worstHigh = std::max(worstHigh, d);
                maxGrade = std::max(maxGrade,
                                    std::abs(g - natural(v.position.x, v.position.z)));
            }
            if (maxGrade > 0.3) sawGradedPark = true;
            // Below: the 0.45 m curb skirt is the deepest authored drop.
            // Above: plaza podium (0.25) + path float (0.03) is the highest.
            CHECK(worstLow > -0.75);
            CHECK(worstHigh < 0.90);
            if (!(worstLow > -0.75) || !(worstHigh < 0.90))
                std::printf("  park '%s' seed %u: d in [%.2f, %.2f] (grade %.2f)\n",
                            lb.recipe.c_str(), seed, worstLow, worstHigh, maxGrade);
        }
    }
    // The fixture must BITE: sculpted parks exist, and at least one sits on
    // ground the block grade actually moved (else adherence is vacuous).
    CHECK(parksChecked >= 1);
    CHECK(sawGradedPark);
}

TEST_CASE(walkways_are_emitted_on_the_ground_the_host_draws) {
    // HISTORY: this measured every walkway vertex against a CDLOD-style tile
    // sampler and pinned the residual (2.28 m fine-cell worst, from terrace lips).
    // It could never reach zero, and the level-scale gate showed why the lot pass
    // cannot drape its own dressing: it runs BEFORE the ground is final — the
    // building pads, the block grades and a lane city's terraces are stamped in
    // after it (Glenn, 2026-09-21: "I noticed floating shrubs"; 583 of
    // metro_lanes' 974 front walks off the drawn ground by > 0.3 m).
    //
    // THE CONTRACT NOW (city_lots.h, kDrapedPartBase): walks, alleys and park
    // plazas/paths are emitted GROUND-RELATIVE — y is the lift over the ground
    // under each vertex — and the host lays them on the surface it draws
    // (level_tests: lot_dressing_is_planted_on_the_ground measures that against
    // real CDLOD tiles). This pins the emitter's half: nothing it emits carries
    // an absolute height, the terrain-grading RAMPS the paths stamp are still
    // there, and draped on any ground the walking surface sits at its lift.
    auto natural = [](Real x, Real z) -> Real {
        return 0.22 * x + 3.0 * std::sin(z * 0.045);
    };
    std::vector<Poly2> blocks;
    for (int i = 0; i < 4; ++i) {
        Real cx = (i % 2) * 120.0 - 60.0, cz = (i / 2) * 120.0 - 60.0;
        Real h = 45.0;
        blocks.push_back({{cx - h, cz - h}, {cx + h, cz - h},
                          {cx + h, cz + h}, {cx - h, cz + h}});
    }
    LotParams p;
    p.center = {0, 0};
    p.seed = 7;
    p.groundMeshCell = 2.0;
    p.ground = natural;
    p.groundWith = [&natural](const std::vector<TerrainFlatten>& grades) {
        auto flat = std::make_shared<std::vector<TerrainFlatten>>(grades);
        return [&natural, flat](Real x, Real z, Real dilate) {
            return applyFlatten(*flat, x, z, natural(x, z), dilate);
        };
    };
    std::vector<RenderMesh> parts;
    std::vector<TerrainFlatten> grades;
    LotPlanDebug dbg;
    std::vector<LotBuilding> lots = growLotBuildings(
        blocks, p, &dbg, &parts, nullptr, 0.0, nullptr, &grades);
    CHECK(parts.size() == kLotPartSlots);

    // Any ground will do for the host's half: a steep, wavy one.
    auto host = [](Real x, Real z) -> Real { return 40.0 + 0.3 * x + 4.0 * std::sin(z * 0.07); };
    int measured = 0, parksWithPaths = 0;
    Real worstTop = 0, worstAbs = 0;
    auto measure = [&](const RenderMesh& rel) {
        RenderMesh laid = rel;
        drapeOnGround(laid, host);
        for (std::size_t i = 0; i < rel.vertices.size(); ++i) {
            const Vertex& v = rel.vertices[i];
            worstAbs = std::max(worstAbs, std::fabs(v.position.y));   // relative: small
            if (v.normal.y < 0.5) continue;                           // skirts drop below
            const Vec3& q = laid.vertices[i].position;
            worstTop = std::max(worstTop, std::fabs(q.y - host(q.x, q.z)));
            ++measured;
        }
    };
    for (const LotBuilding& lb : lots)
        if (lb.type == "park" && !lb.padMesh.vertices.empty()) {
            ++parksWithPaths;
            measure(lb.padMesh);
        }
    measure(parts[drapedSlot(PartId::Path)]);   // yard walks, door walks, alleys
    std::printf("  %d walking-surface vertices: worst |relative y| %.2f m, "
                "worst gap once draped %.3f m\n", measured, worstAbs, worstTop);
    CHECK(parksWithPaths >= 1);
    CHECK(measured > 100);   // the fixture must actually produce walkways
    CHECK(worstAbs < 1.0);    // no absolute heights leaked into the dressing
    // The walking surface sits at its lift: 5-6 cm for walks and alleys, the
    // park height + 3 cm for a plaza (0.28 m in this fixture).
    CHECK(worstTop < 0.35);
    // The paths still GRADE the terrain: their ramps (makeFlattenRamp(..., hw + 0.6,
    // 2.5) — the only grades with a 2.5 m feather) are in the grade set.
    int ramps = 0;
    for (const TerrainFlatten& f : grades)
        if (std::fabs(f.falloff - 2.5) < 1e-9) ++ramps;
    CHECK(ramps > 0);
}

// Skyscrapers v2, M0: the skyline census is the instrument every later
// milestone is judged by, so it must reconcile with the records it reads —
// every built lot lands in exactly one storey bin and one district, the
// shape metric tells a rectangle from a trapezoid, and a podium tower counts
// the storeys of both its stacked units.
TEST_CASE(skyline_census_reconciles_with_the_grown_lots) {
    LotParams p;
    p.center = {0, 0};
    p.seed = 3;
    std::vector<RenderMesh> parts;
    std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p, nullptr, &parts);
    const SkylineCensus c = skylineCensus(b);
    int built = 0, parks = 0, greens = 0;
    for (const LotBuilding& lb : b) {
        if (lb.type == "green") ++greens;
        else if (lb.type == "park") ++parks;
        else if (lb.recipe != "plaza" && !lb.units.empty()) ++built;
    }
    CHECK(c.built == built);
    CHECK(c.parks == parks);
    CHECK(c.greens == greens);
    CHECK(c.built > 0);
    int binned = 0;
    for (int i = 0; i < SkylineCensus::kBins; ++i) binned += c.storeyBins[i];
    CHECK(binned == c.built);
    int inDistricts = 0;
    for (const SkylineCensus::District& d : c.districts) inDistricts += d.built;
    CHECK(inDistricts == c.built);
    CHECK(c.rectilinear <= c.built);
    CHECK(c.obliqueCorners <= c.corners);
    CHECK(c.tallestStoreys >= 1);
    CHECK(c.builtArea > 0.0);
    CHECK(c.line().rfind("[skyline] ", 0) == 0);
    CHECK(c.districtsLine().rfind("[skyline] districts:", 0) == 0);

    // The shape metric on hand-made records: a rectangle is rectilinear, a
    // trapezoid has four oblique corners, a collinear road sample is not a corner.
    LotBuilding rect;
    rect.type = "office";
    rect.district = "financial";
    rect.plan = {{0, 0}, {10, 0}, {20, 0}, {20, 10}, {0, 10}};   // one straight sample
    rect.units.resize(1);
    rect.units[0].params.floors = 4;
    LotBuilding trap = rect;
    trap.plan = {{0, 0}, {20, 0}, {16, 10}, {2, 10}};
    const SkylineCensus s = skylineCensus({rect, trap});
    CHECK(s.built == 2);
    CHECK(s.rectilinear == 1);
    CHECK(s.corners == 8);
    CHECK(s.obliqueCorners == 4);
    CHECK(s.storeyBins[1] == 2);   // 5 storeys each: the 4-8 bin
    CHECK(buildingStoreys(rect) == 5);

    // A podium tower: the tower unit stands on the podium's roof, so both count.
    LotBuilding pt = rect;
    pt.units.resize(2);
    pt.units[0].params.floors = 3;   pt.units[0].baseY = 0.0;
    pt.units[1].params.floors = 20;  pt.units[1].baseY = 14.0;
    CHECK(buildingStoreys(pt) == 4 + 21);
    const SkylineCensus t = skylineCensus({pt});
    CHECK(t.over20 == 1);
    CHECK(t.tallestStoreys == 25);
    // A rowhouse strip: units side by side on one base count once.
    LotBuilding row = rect;
    row.units.resize(3);
    for (BuildingUnit& u : row.units) { u.params.floors = 2; u.baseY = 0.0; }
    CHECK(buildingStoreys(row) == 3);
}

// Skyscrapers v2, M1 (ADR-0086): buildings are rectilinear, lots are not. The
// site plan puts every building on the largest frontage-aligned rectangle its
// lot holds, so the grown city's footprints are squared even where the blocks
// hand the parceller trapezoids — the census is the gate.
TEST_CASE(grown_buildings_stand_on_rectilinear_footprints) {
    LotParams p;
    p.center = {0, 0};
    p.seed = 3;
    std::vector<RenderMesh> parts;
    std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p, nullptr, &parts);
    const SkylineCensus c = skylineCensus(b);
    CHECK(c.built > 10);
    // Nine in ten buildings have no oblique corner (the rest are the lots no
    // rectangle of minShort fits, which keep their shape rather than green).
    CHECK(c.rectilinear >= (c.built * 9) / 10);
    CHECK(c.obliqueCorners * 10 <= c.corners);
    // Every building still sits inside its own lot: no corner past a lot line.
    LotPlanDebug dbg;
    std::vector<LotBuilding> b2 = growLotBuildings(squareBlocks(), p, &dbg, nullptr);
    int outside = 0;
    for (const LotBuilding& lb : b2) {
        if (lb.units.empty() || lb.plan.size() < 3) continue;
        const Vec2 c0 = centroid(lb.plan);
        bool inSome = false;
        for (const Poly2& lot : dbg.lots) {
            bool all = true;
            for (const Vec2& q : lb.plan)
                if (!pointInPolygon(lot, q + (c0 - q) * 0.02)) { all = false; break; }
            if (all) { inSome = true; break; }
        }
        if (!inSome) ++outside;
    }
    CHECK(outside == 0);
}

// ADR-0086: a downtown building stands on concrete at the sidewalk's height.
// With a sidewalk datum, every rectified urban lot is paved to its lot line at
// groundY + sidewalkRise, the building's base IS that paving, and the paving
// geometry lands in the Pavement part; a residential lot keeps its lawn.
TEST_CASE(urban_lots_are_paved_at_the_sidewalk_datum) {
    LotParams p;
    p.center = {0, 0};
    p.seed = 3;
    p.ground = [](Real, Real) { return Real(10.0); };
    p.sidewalkRise = 0.38;
    std::vector<RenderMesh> parts, flat;
    std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p, nullptr, &parts, nullptr, 0.0, &flat);
    int paved = 0, urbanRectified = 0, residentialPaved = 0;
    for (const LotBuilding& lb : b) {
        if (lb.units.empty()) continue;
        const bool urban = lb.district == "financial" || lb.district == "commercial" ||
                           lb.district == "oldtown" || lb.district == "industrial";
        if (!lb.pavedLot.empty()) {
            ++paved;
            CHECK(urban);
            CHECK_APPROX(lb.paveY, lb.groundY + 0.38, 1e-9);
            CHECK_APPROX(lb.baseY, lb.paveY, 1e-9);
            CHECK(lb.pavedLot.size() >= 3u);
            // The pad flattens the whole parcel (its bound), not just the plan.
            const TerrainFlatten f = lotPadFlatten(lb, 2.2, 5.0);
            CHECK(f.polygon.size() >= 3u);
            CHECK(std::fabs(area(lb.padBound)) > 0.8 * std::fabs(area(lb.lot)));
            if (lb.district == "residential") ++residentialPaved;
        }
        if (urban && !lb.open.empty()) ++urbanRectified;
    }
    CHECK(paved > 0);
    CHECK(residentialPaved == 0);
    CHECK(paved >= urbanRectified / 2);   // houses, drums-on-plazas aside, urban rectified lots pave
    CHECK(!parts[static_cast<std::size_t>(PartId::Path)].vertices.empty());
    CHECK(!flat[static_cast<std::size_t>(PartId::Path)].vertices.empty());
    const SkylineCensus c = skylineCensus(b);
    CHECK(c.paved == paved);
    // No datum: the paving sits at the plinth, still flush with the base.
    LotParams q = p;
    q.sidewalkRise = 0;
    std::vector<LotBuilding> b2 = growLotBuildings(squareBlocks(), q, nullptr, nullptr);
    for (const LotBuilding& lb : b2)
        if (!lb.pavedLot.empty()) CHECK_APPROX(lb.baseY, lb.groundY + q.plinth, 1e-9);
}

// Glenn, 2026-12-22: "some of them are weirdly triangular. They should not be. Plazas should also extend out to the sidewalk
// and be at the same height as them." Every plaza, over many towns: four corners or more, none sharp, its paving at the
// sidewalk's height, and a strip from it to under the sidewalk wherever its lot meets one.
TEST_CASE(a_plaza_is_square_cornered_and_meets_the_sidewalk) {
    int plazas = 0, strips = 0;
    for (uint32_t seed = 1; seed <= 40; ++seed) {
        LotParams p;
        p.center = {0, 0};
        p.seed = seed;
        p.ground = [](Real, Real) { return Real(10.0); };
        p.sidewalkRise = 0.12;
        p.padFeatherInside = 1.0;
        p.sidewalkTop = [](Real, Real, Real* y) { *y = 10.2; return true; };
        std::vector<RenderMesh> parts;
        for (const LotBuilding& lb : growLotBuildings(squareBlocks(), p, nullptr, &parts)) {
            if (lb.recipe != "plaza") continue;
            ++plazas;
            CHECK(lb.pavedLot.size() >= 4u);
            CHECK_APPROX(lb.paveY, lb.groundY + 0.12, 1e-9);
            const OBB2 ob = orientedBoundingBox(lb.pavedLot);
            CHECK(area(lb.pavedLot) > 0.65 * 4 * ob.half[0] * ob.half[1]);
            const RenderMesh strip = pavingAprons(lb, p.sidewalkTop);
            if (strip.vertices.empty()) continue;
            ++strips;
            Real top = -1e9;
            for (const Vertex& v : strip.vertices) top = std::max(top, v.position.y);
            CHECK(top < 10.2 + 1e-6);   // never over the sidewalk it runs under
            CHECK(pavingAprons(lb, [](Real, Real, Real*) { return false; }).vertices.empty());
        }
    }
    std::printf("  [plazas] %d, %d with a strip to the sidewalk\n", plazas, strips);
    CHECK(plazas > 0);
    CHECK(strips > 0);
}

// A building's pad never crosses its parcel line (ADR-0086 follow-up): the
// rectified rectangles hug the cross-street lot line on corner lots, and a
// pad spilling past it at the front street's level lifted the terrain through
// the lower cross street's deck (metro_road_decks_are_never_poked_by_the_
// drawn_terrain: 119 -> 276 pokes). Every flatten stays inside its parcel
// dilated by 0.3 m and feathers no further than the sidewalk strip.
TEST_CASE(building_pads_never_cross_their_parcel_line) {
    LotParams p;
    p.center = {0, 0};
    p.seed = 3;
    p.ground = [](Real, Real) { return Real(10.0); };
    p.sidewalkRise = 0.38;
    std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p, nullptr, nullptr);
    int checked = 0;
    for (const LotBuilding& lb : b) {
        if (lb.units.empty() || lb.lot.size() < 3) continue;
        const TerrainFlatten f = lotPadFlatten(lb, 2.2, 5.0);
        CHECK(f.falloff <= 1.0 + 1e-9);
        Poly2 lot = lb.lot;
        ensureCCW(lot);
        for (const Vec3& v3 : f.polygon) {
            const Vec2 v(v3.x, v3.z);
            for (std::size_t i = 0; i < lot.size(); ++i) {
                const Vec2 a = lot[i], c = lot[(i + 1) % lot.size()];
                const Vec2 d = c - a;
                const Real len = d.length();
                if (len < 1e-9) continue;
                const Vec2 n(d.y / len, -d.x / len);
                CHECK(dot(n, v - a) <= 0.3 + 1e-6);
            }
        }
        ++checked;
    }
    CHECK(checked > 10);
}

// The paved plate reaches the sidewalk (ADR-0086): the block inset leaves a
// strip of grass between the lot line and the band's outer edge; along a
// street-facing parcel edge the plate is pushed out to halfWidth + sidewalk
// from the centreline — and never into the band itself.
TEST_CASE(paved_plates_reach_the_sidewalk_and_stop_there) {
    // Over twelve seeds (ADR-0265): each one's lots ON the road -- an EDGE along it, not a corner lot whose mitre
    // only touches it at a point -- reach the band, and no plate enters it.
    int reached = 0, paved = 0;
    for (uint32_t seed = 1; seed <= 12; ++seed) {
        LotParams p;
        p.seed = seed;
        p.roadMargin = 6.0;
        p.sidewalkWidth = 3.5;
        // band edge at x = -105 + 6.5 + 3.5 = -95
        const LotRoadInputs roads = lotRoadsFromLines({lotRoadSegment(Vec2(-105, -200), Vec2(-105, 200), 6.5, RoadClass::Arterial, 3.5)});
        std::vector<Poly2> blocks = {{{-101, -45}, {-11, -45}, {-11, 45}, {-101, 45}}};
        const Real clearance = 4.6;
        std::vector<LotBuilding> b = growLotBuildings(blocks, p, nullptr, nullptr, &roads, clearance);
        for (const LotBuilding& lb : b) {
            if (lb.pavedLot.size() < 3) continue;
            ++paved;
            Real minX = 1e30;
            for (const Vec2& v : lb.pavedLot) minX = std::min(minX, v.x);
            CHECK(minX >= -95.0 - 0.15);                 // never into the band
            bool onRoad = false;                         // an edge of the lot runs along the road side
            for (std::size_t i = 0; i < lb.lot.size(); ++i) {
                const Vec2 a = lb.lot[i], c = lb.lot[(i + 1) % lb.lot.size()];
                onRoad = onRoad || (a.x < -90.0 && c.x < -90.0 && (c - a).length() > 2.0);
            }
            if (onRoad) {                                // a lot on the road: its plate reaches the band
                if (minX > -95.0 + 0.3) std::printf("    [plates] seed %u: a lot on the road stops at x %.2f\n", seed, minX);
                CHECK(minX <= -95.0 + 0.3);
                ++reached;
            }
        }
    }
    std::printf("    [plates] twelve seeds: %d plates, %d on the road reach the band\n", paved, reached);
    CHECK(paved > 12);
    CHECK(reached > 12);
    // The offset helper itself: a square pushed out on one edge only.
    const Poly2 sq = {{0, 0}, {10, 0}, {10, 10}, {0, 10}};
    const Poly2 o = offsetPolygonEdges(sq, {2.0, 0.0, 0.0, 0.0});   // edge 0 (y = 0) moves to y = -2
    CHECK(o.size() == 4u);
    CHECK(std::fabs(o[0].y + 2.0) < 1e-9 && std::fabs(o[1].y + 2.0) < 1e-9);
    CHECK(std::fabs(o[2].y - 10.0) < 1e-9 && std::fabs(o[0].x) < 1e-9 && std::fabs(o[1].x - 10.0) < 1e-9);
}

// TOWER IN THE PLAZA (ADR-0086 point 5, the 1961 New York model): on a deep
// financial site a glass tower stands 12-30 m back from the avenue and the
// strip in front is a paved plaza — recorded as open space, dressed, and the
// tower re-capped on its own plate.
TEST_CASE(a_tower_in_a_plaza_stands_back_from_the_avenue) {
    int plazas = 0;
    for (uint32_t seed = 1; seed <= 32 && plazas == 0; ++seed) {
        LotParams p;
        p.center = {0, 0};
        p.seed = seed;
        p.innerRadius = 200;   // every fixture block is downtown
        p.midRadius = 400;
        std::vector<RenderMesh> parts;
        std::vector<LotBuilding> b = growLotBuildings(squareBlocks(), p, nullptr, &parts);
        for (const LotBuilding& lb : b) {
            for (const OpenSpace& o : lb.open) {
                if (o.kind != OpenKind::Plaza) continue;
                ++plazas;
                CHECK(lb.recipe == "glass_tower");
                CHECK(area(o.poly) >= 10.0 * 26.0 * 0.9);
                // The plaza lies between the lot's frontage and the tower: no
                // tower corner inside it. (The tower's front corners stand ON the plaza's back edge, by design: a corner
                // on that edge is not inside, whichever way the point test rounds it -- ADR-0503's dice put the first
                // plaza on a lot whose frame makes the test call them inside, 0.000000 m from the edge.)
                for (const Vec2& v : lb.plan) {
                    Real edge = 1e30;
                    for (std::size_t k = 0; k < o.poly.size(); ++k) edge = std::min(edge, distToSegment(v, o.poly[k], o.poly[(k + 1) % o.poly.size()]));
                    CHECK(!pointInPolygon(o.poly, v) || edge < 1e-3);
                }
                CHECK(!lb.pavedLot.empty());
                CHECK(!lb.treeSpots.empty());   // the planters' trees
            }
        }
    }
    CHECK(plazas > 0);
}

// A building fronts a STREET, never a freeway or a ramp (Glenn, 2026-09-29: "buildings shouldn't face a
// freeway as a road since that's not an accessible road"). A block with a freeway 8 m off its south edge and
// a local street 12 m off its east edge: every building faces the street, even the lots nearest the freeway.
TEST_CASE(buildings_face_the_street_not_the_freeway) {
    const Poly2 block{{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const LotRoadInputs roads = lotRoadsFromLines({lotRoadSegment(Vec2(-60, -8), Vec2(100, -8), 11.0, RoadClass::Freeway),
                                                   lotRoadSegment(Vec2(52, -60), Vec2(52, 100), 4.0, RoadClass::Local)});
    LotParams lp;
    lp.seed = 7;
    std::vector<RenderMesh> parts;
    const std::vector<LotBuilding> lots = growLotBuildings({block}, lp, nullptr, &parts, &roads, 0.0);
    int units = 0, towardFreeway = 0;
    for (const LotBuilding& lb : lots)
        for (const BuildingUnit& u : lb.units) {
            ++units;
            const Vec3& d = u.params.faceDir;
            if (d.z < -0.5) ++towardFreeway;   // -Z in world = graph -y = the freeway's side
            CHECK(d.x > 0.5);                  // +X: the street
        }
    std::printf("    [frontage] %d units, %d facing the freeway\n", units, towardFreeway);
    CHECK(units > 0);
    CHECK(towardFreeway == 0);
}

// NO LOTS ALONG A FREEWAY: a block edge that borders a freeway or ramp is not frontage, so the parcel walk
// lays nothing along it; a block with no street at all grows nothing (island_8_nature: a row of lots laid
// along the freeway's edge overhung its block onto the embankment and were buried 7 m, 2026-09-29).
TEST_CASE(no_lots_are_laid_along_a_freeway) {
    // 120 x 80 block: freeway 12 m off its south edge (z = 0), local street 8 m off its east edge (x = 120)
    const Poly2 block{{0, 0}, {120, 0}, {120, 80}, {0, 80}};
    const LotRoadInputs roads = lotRoadsFromLines({lotRoadSegment(Vec2(-80, -12), Vec2(220, -12), 11.0, RoadClass::Freeway),
                                                   lotRoadSegment(Vec2(128, -60), Vec2(128, 160), 4.0, RoadClass::Local)});
    LotParams lp;
    lp.seed = 11;
    LotPlanDebug dbg;
    std::vector<RenderMesh> parts;
    const std::vector<LotBuilding> lots = growLotBuildings({block}, lp, &dbg, &parts, &roads, 0.0);
    int built = 0, onFreewayEdge = 0;
    for (const LotBuilding& lb : lots) {
        if (lb.units.empty()) continue;
        ++built;
        // a lot laid along the freeway edge has its front on z = 0: its plan reaches the south 3 m
        Real zmin = 1e9; for (const Vec2& q : lb.plan) zmin = std::min(zmin, q.y);
        Real xmax = -1e9; for (const Vec2& q : lb.plan) xmax = std::max(xmax, q.x);
        if (zmin < 3 && xmax < 90) ++onFreewayEdge;   // south-edge lots, away from the street corner
    }
    std::printf("    [frontage] %d built, %d along the freeway edge, walk skipped %d freeway edge(s)\n", built, onFreewayEdge, dbg.pNotStreet);
    CHECK(built > 0);
    CHECK(onFreewayEdge == 0);
    CHECK(dbg.pNotStreet >= 1);

    // A block bordered by freeway alone: nothing to face, nothing built.
    const LotRoadInputs fw = lotRoadsFromLines({lotRoadSegment(Vec2(-80, -12), Vec2(220, -12), 11.0, RoadClass::Freeway),
                                                lotRoadSegment(Vec2(-80, 92), Vec2(220, 92), 11.0, RoadClass::Freeway),
                                                lotRoadSegment(Vec2(-12, -80), Vec2(-12, 160), 6.0, RoadClass::Ramp),
                                                lotRoadSegment(Vec2(132, -80), Vec2(132, 160), 6.0, RoadClass::Ramp)});
    std::vector<RenderMesh> parts2;
    const std::vector<LotBuilding> none = growLotBuildings({block}, lp, nullptr, &parts2, &fw, 0.0);
    int built2 = 0; for (const LotBuilding& lb : none) if (!lb.units.empty()) ++built2;
    std::printf("    [frontage] freeway-only block: %d built\n", built2);
    CHECK(built2 == 0);
}

// ...and the street it faces is ON THE GROUND (Glenn, 2026-09-30: "assuming the city road is on the ground in
// front of the house"): a city street on a bridge 6 m off the block's south edge, an at-grade one 12 m off its
// east edge -- the building faces the one it can walk out onto.
TEST_CASE(buildings_face_an_at_grade_street_not_a_bridge) {
    const Poly2 block{{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    LotRoad bridge = lotRoadSegment(Vec2(-60, -6), Vec2(100, -6), 5.0, RoadClass::Collector);
    bridge.overGround = true;   // on a bridge over the ground here
    const LotRoadInputs roads = lotRoadsFromLines({bridge, lotRoadSegment(Vec2(56, -60), Vec2(56, 100), 4.0, RoadClass::Local)});
    LotParams lp;
    lp.seed = 7;
    std::vector<RenderMesh> parts;
    const std::vector<LotBuilding> lots = growLotBuildings({block}, lp, nullptr, &parts, &roads, 0.0);
    int units = 0, towardBridge = 0;
    for (const LotBuilding& lb : lots)
        for (const BuildingUnit& u : lb.units) {
            ++units;
            if (u.params.faceDir.z < -0.5) ++towardBridge;
            CHECK(u.params.faceDir.x > 0.5);
        }
    std::printf("    [frontage] %d units, %d facing the bridge\n", units, towardBridge);
    CHECK(units > 0);
    CHECK(towardBridge == 0);
}

// THE OPEN-LOT PROGRAM (2026-10-09, the city's next ten #1): a lot that does not build is given a use -- a car
// park, a playground, a community garden or a pocket park -- not left a bare green. A grid of street blocks with the
// occupancy roll at zero (every lot "unbuilt"): out on the residential edge the lots become playgrounds, gardens and
// pocket parks; downtown, car parks too. Each use is furnished, its fenced or paved ground sealed, and no tree is
// planted on the playground's rubber or a garden's beds.
TEST_CASE(lots_that_do_not_build_get_a_use) {
    std::vector<LotRoad> lines;
    std::vector<Poly2> blocks;
    // a 3 x 3 grid of 90 m blocks, streets 12 m wide between them
    for (int i = 0; i <= 3; ++i) {
        const Real x = i * 102.0 - 6.0;
        lines.push_back(lotRoadSegment(Vec2(x, -60), Vec2(x, 366), 6.0, RoadClass::Local));
        lines.push_back(lotRoadSegment(Vec2(-60, x), Vec2(366, x), 6.0, RoadClass::Local));
    }
    const LotRoadInputs roads = lotRoadsFromLines(lines);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            const Real x0 = i * 102.0 + 6.0, z0 = j * 102.0 + 6.0;
            blocks.push_back({{x0, z0}, {x0 + 84, z0}, {x0 + 84, z0 + 84}, {x0, z0 + 84}});
        }
    auto grow = [&](Vec2 centre, LotPlanDebug& dbg, uint32_t seed = 29) {
        LotParams lp;
        lp.seed = seed;
        lp.buildChance = 0.0;
        lp.center = centre;
        lp.hubs = {{centre, 0}};   // radial rings from one centre hub: no industrial wedge
        std::vector<RenderMesh> parts(kLotPartSlots);
        return growLotBuildings(blocks, lp, &dbg, &parts, &roads, 0.0);
    };
    LotPlanDebug edge;
    const std::vector<LotBuilding> res = grow(Vec2(5000, 5000), edge);   // downtown far away: all residential
    int greens = 0, uses = 0, treesOnPlay = 0, unfurnished = 0;
    // A PLAYGROUND'S EQUIPMENT is prefabs from open_lots.lua (#315, ADR-0524): at least two, each one the book
    // lists, each inside the fence, no two in the same place
    std::set<std::string> listed;
    for (const OpenLotPiece& p : openLotBook().playground) listed.insert(p.prefab);
    CHECK(listed.size() >= 5);
    std::set<std::string> seating;   // the prefabs that stand for the kit's outdoor furniture (open_lots.lua `furniture`)
    for (const std::pair<const std::string, OpenLotFurniture>& f : openLotBook().furniture) seating.insert(f.second.prefabs.begin(), f.second.prefabs.end());
    CHECK(seating.count("park_bench") == 1);
    int equipment = 0, strays = 0, unknown = 0, stacked = 0, benches = 0;
    for (const LotBuilding& lb : res) {
        if (lb.recipe != "playground" || lb.sealed.empty()) continue;
        std::vector<Vec2> stood;
        for (const OutdoorPiece& op : lb.furniture) {
            if (op.prefab.empty()) continue;
            if (seating.count(op.prefab)) { ++benches; continue; }   // (the grown-ups' benches by the gate)
            ++equipment;
            unknown += listed.count(op.prefab) == 0;
            strays += !pointInPolygon(lb.sealed.front(), op.at);
            for (const Vec2& other : stood) stacked += (other - op.at).length() < 2.0;
            stood.push_back(op.at);
        }
        CHECK(stood.size() >= 2);
    }
    std::printf("    [open lots] playgrounds stand %d prefabs\n", equipment);
    CHECK(equipment > 0 && strays == 0 && unknown == 0 && stacked == 0);
    CHECK(benches > 0);   // a bench is the park_bench prefab now, not the kit's
    // A FOUNTAIN is the largest prefab the book lists that fits: none in a round too small for any
    {
        Real r = 0;
        CHECK(fountainFor(0.5).empty());
        CHECK(fountainFor(2.0, &r) == "fountain" && r > 1.0 && r <= 2.0);
        CHECK(fountainFor(9.0, &r) == "fountain_plaza" && r > 2.0);
    }
    // A GARDEN'S BEDS, SHED, WATER BUTT AND COMPOST BINS are prefabs too: at least three beds, one shed, all inside
    {
        const OpenLotBook& book = openLotBook();
        const std::set<std::string> bedNames(book.gardenBeds.begin(), book.gardenBeds.end());
        CHECK(bedNames.size() >= 4 && !book.gardenShed.empty());
        int gardens = 0, bedsOut = 0;
        for (const LotBuilding& lb : res) {
            if (lb.recipe != "community_garden" || lb.sealed.empty()) continue;
            ++gardens;
            int beds = 0, sheds = 0;
            for (const OutdoorPiece& op : lb.furniture) {
                beds += bedNames.count(op.prefab) > 0;
                sheds += op.prefab == book.gardenShed;
                if (!op.prefab.empty()) bedsOut += !pointInPolygon(lb.sealed.front(), op.at);
            }
            CHECK(beds >= 3 && sheds == 1);
        }
        CHECK(gardens > 0 && bedsOut == 0);
    }
    for (const LotBuilding& lb : res) {
        if (lb.type == "green") { ++greens; continue; }
        if (lb.recipe != "playground" && lb.recipe != "community_garden" && lb.recipe != "pocket_park") continue;
        ++uses;
        if (lb.recipe != "pocket_park" && (lb.sealed.empty() || lb.furniture.empty() || lb.fenceSegs.empty())) ++unfurnished;
        if (lb.recipe == "pocket_park") continue;
        for (const Vec3& t : lb.treeSpots)
            if (pointInPolygon(lb.sealed.front(), Vec2(t.x, t.z))) ++treesOnPlay;
    }
    std::printf("    [open lots] residential: %d playgrounds, %d gardens, %d pocket parks, %d left green\n", edge.openPlaygrounds,
                edge.openGardens, edge.openParks, greens);
    CHECK(edge.openPlaygrounds > 0);
    CHECK(edge.openGardens > 0);
    CHECK(edge.openParks > 0);
    CHECK(uses > greens * 2);   // most unbuilt lots have a use; a few stay vacant
    CHECK(unfurnished == 0);
    CHECK(treesOnPlay == 0);

    // DOWNTOWN in the middle block, over four seeds: one seed grew one car park on Linux and none on macOS (the same
    // code grows a different city there, issue #102), so the rule is checked over several rolls, not one
    int carParks = 0, bays = 0, gates = 0;
    for (uint32_t seed : {29u, 31u, 37u, 41u}) {
        LotPlanDebug town;
        const std::vector<LotBuilding> dt = grow(Vec2(150, 150), town, seed);
        int b = 0, g = 0;
        for (const LotBuilding& lb : dt) {
            if (lb.recipe != "car_park") continue;
            CHECK(lb.type == "depot");   // the host's paved-yard path
            CHECK(lb.pavedLot.size() >= 3);
            for (const LotBuilding::Area& ar : lb.areas) { b += ar.kind == "car_bay"; g += ar.kind == "car_gate"; }
            // ON FOOT (ADR-0734): a path in from the gate, and an aisle path beside every stall's aisle
            for (const LotBuilding::Area& ar : lb.areas) {
                if (ar.kind == "car_gate") {
                    bool fromGate = false;
                    for (const ModelWalkway& w : lb.walkways) fromGate = fromGate || (w.line.front() - ar.center).length() < 0.5;
                    CHECK(fromGate);
                }
                if (ar.kind != "car_bay") continue;
                const Vec2 aisle = ar.center - normalize(ar.axis) * (ar.halfL + kCarParkAisle * 0.5);
                Real nearest = 1e30;
                for (const ModelWalkway& w : lb.walkways) nearest = std::min(nearest, nearestOnPolyline(aisle, w.line).dist);
                CHECK(nearest < 1.0);
                // ITS ASPHALT KNOWS IT (ADR-0795): in the middle of a stall the mesh UV says half a stall in from the aisle,
                // half way between two lines -- the surface draws the lines and the oil from that
                bool found = false;
                for (std::size_t t = 0; t + 2 < lb.padMesh.indices.size() && !found; t += 3) {
                    const Vertex &va = lb.padMesh.vertices[lb.padMesh.indices[t]], &vb = lb.padMesh.vertices[lb.padMesh.indices[t + 1]], &vc = lb.padMesh.vertices[lb.padMesh.indices[t + 2]];
                    const Vec2 pa(va.position.x, va.position.z), pb(vb.position.x, vb.position.z), pc(vc.position.x, vc.position.z);
                    const Real det = cross(pb - pa, pc - pa); if (std::fabs(det) < 1e-9) continue;
                    const Real wb = cross(ar.center - pa, pc - pa) / det, wc = cross(pb - pa, ar.center - pa) / det;
                    if (wb < -1e-6 || wc < -1e-6 || wb + wc > 1 + 1e-6) continue;
                    found = true;
                    const double u = va.u + wb * (vb.u - va.u) + wc * (vc.u - va.u), v = va.v + wb * (vb.v - va.v) + wc * (vc.v - va.v);
                    CHECK_APPROX(std::fabs(u), kCarParkAisle * 0.5 + kCarParkStallL * 0.5, 0.01);
                    CHECK_APPROX(v / kCarParkStallW - std::floor(v / kCarParkStallW), 0.5, 0.01);
                }
                CHECK(found);
            }
        }
        std::printf("    [open lots] downtown, seed %u: %d car parks (%d stalls), %d pocket parks, %d gardens\n", seed,
                    town.openCarParks, b, town.openParks, town.openGardens);
        CHECK(g == town.openCarParks);
        CHECK(b >= 6 * town.openCarParks);
        carParks += town.openCarParks; bays += b; gates += g;
    }
    CHECK(carParks > 0);
}
