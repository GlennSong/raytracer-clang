#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_ARCHITECT_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_ARCHITECT_H

#include "polygon.h"        // Vec2
#include "shape_grammar.h"  // BuildingParams (the recipe the architect fills)
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace engine {

// The ARCHITECT pass (building-grammar-plan.md P5): a deterministic planning
// stage between the city's districts and its lots. The city is divided into
// named DISTRICTS; each district owns an ARCHETYPE TABLE — the weighted set of
// building recipes that belong there — and every lot asks the architect what
// to build. Coherence lives here: the financial district's table simply
// contains no cottages, and an industrial shed never lands on a old-town lane.

enum class DistrictTag : uint8_t {
    Financial,     // the downtown core: office towers, glass, concrete slabs
    Commercial,    // the midtown ring: masonry mid-rises, shops, mixed use
    Residential,   // the outer ring: houses, duplexes, low walk-ups, parks
    OldTown,       // a dense pocket: narrow stucco, round arches, hip roofs
    Industrial,    // an edge wedge: metal sheds, solid facades, wide lots
};
const char* districtName(DistrictTag t);

// v1 district GEOGRAPHY: the proven radial rings (downtown core, midtown,
// outskirts) plus two seeded WEDGES — an industrial sector on the outer ring
// and an old-town pocket in midtown, both placed by angle from `seed` — so a
// city has recognizable quarters, not just gradients. A polygon-region map
// replaces this when districts become authorable.
struct DistrictMap {
    Vec2 center{0, 0};
    Real innerRadius = 55.0;    // < this: Financial
    Real midRadius = 135.0;     // < this: Commercial (or OldTown); else outer
    uint32_t seed = 1;
    // POLYCENTRIC geography (the metropolis tier): secondary centres with a
    // dominant flavor. Non-empty = tagAt zones by the NEAREST hub — the centre
    // hub keeps the radial-ring reading (Financial core, Commercial ring),
    // a flavored hub grades from its flavor out to Residential. Each entry is
    // {position, kind} with kind mirroring DistrictTag's order
    // (0 financial, 1 commercial, 2 residential, 3 oldtown, 4 industrial).
    std::vector<std::pair<Vec2, int>> hubs;
    Real hubRadius = 220.0;     // a hub's flavor reach before Residential wins
    // A hub may be a LINE (a beach town's seafront; ~/.claude/plans/beach-town.md) -- distance to it is to the line --
    // and may have its own reach (0: hubRadius). Index-aligned with hubs; shorter: the rest are points of hubRadius.
    std::vector<std::vector<Vec2>> hubLines;
    std::vector<Real> hubRadii;
    DistrictTag tagAt(const Vec2& p) const;
    // The hub nearest p (by hubDistance), -1 with none.
    int nearestHub(const Vec2& p) const;
    Real hubDistance(std::size_t i, const Vec2& p) const;
};

// What the architect hands back for one lot: a fully-populated grammar recipe,
// the place type agents schedule around, and the massing choice.
struct BuildingRecipe {
    enum class Massing : uint8_t {
        LotPlan,     // the lot's own polygon is the floorplan (urban infill)
        RectYard,    // a small centred rectangle — a house with a YARD
        Circle,      // a chord-tessellated drum (roomy curtain-wall lots)
        Park,        // no building: a green with trees
        RowStrip,    // the lot packed with side-by-side ROWHOUSE units
        Pagoda,      // the square inscribed in the lot (pagodaPlan), tiered (ADR-0270)
        Plaza,       // no storeys: a raised paver podium with stairs, fencing,
                     // fountain and planting ("a building without the building")
        PodiumTower, // a full-lot PODIUM of a few floors carrying a slender
                     // TOWER above it — the modern downtown block (density
                     // round: "more varied building shapes")
        BigBox,      // a BIG-BOX store on a whole block: the box at the back,
                     // a striped parking lot in front (Glenn, 2026-10-01)
        TowerInPlaza,// the 1961 New York model (Seagram): the tower pulled
                     // 12-30 m back from the avenue, the front of the lot a
                     // paved PLAZA with pools, planters and benches
                     // (skyscrapers v2, ADR-0086 point 5)
        Section,     // THE TOOLKIT'S SECTION (section.h, issue #105): the plan is `section` fitted to the lot's
                     // rectangle, shrink-to-fit like the drum -- rounded corners, a stadium, and the shapes to come
        Complex      // THE TOOLKIT'S COMPLEX (cells.h, issue #105 step 5): cells on one frame sharing faces --
                     // `complex` says which (a bundle of tubes); each cell is grown as its own unit
    };
    Massing massing = Massing::LotPlan;
    BuildingParams params;      // style/windows/roof/floors, ready to grow
    std::string placeType;      // "home" | "shop" | "office" | "civic" | "park"
    std::string name;           // the RECIPE that made it ("school", "hotel",
                                // "glass_tower", ...) — debug + tests
    // RectYard massing caps (a house keeps a small pad; a school a big one).
    Real yardHalfWMax = 7.0;
    // A HOUSE'S GARAGE (ADR-0731): the share of a RectYard house's driveways that end in one (garage.lua)
    Real garageShare = 0.6;
    Real yardHalfDMax = 6.0;
    // PodiumTower massing: how many of params.floors belong to the full-lot
    // podium (the rest rise in the tower). 0 elsewhere.
    int podiumFloors = 0;
    // Section massing: the outline, as a DESCRIPTOR the lot pass fits to the site (never geometry: the record keeps
    // the fitted plan). Rounded: a rectangle with corners of `radius`; Stadium: semicircular ends.
    struct SectionSpec {
        enum class Kind : uint8_t { None, Rounded, Stadium } kind = Kind::None;
        Real radius = 0;        // Rounded: the corner radius (m), clamped to what the site can give
    } section;
    // Complex massing (cells.h): BundledTubes -- nx by ny tubes on the lot's box, each its own height (the Sears
    // Tower's nine), fewer where a tube would be too narrow for a core.
    // Courtyard -- four wings `depth` deep round an open court, the corners their own cells (a perimeter block).
    // Ring -- `sides` cells `depth` deep round a court on a regular polygon that fills the lot (a round block).
    struct ComplexSpec {
        enum class Kind : uint8_t { None, BundledTubes, Courtyard, Ring, Twins, Mall } kind = Kind::None;
        int nx = 3, ny = 3;
        Real depth = 15.0;
        int sides = 12;
        Real gap = 12.0;         // Twins: the gap the sky bridge spans
        int bridgeStorey = 0;    // Twins: 0 = two thirds of the way up (cells.h twinTowers)
        Real bridgeW = 4.5;
    } complex;
};

// LANDMARK archetypes: placed by the PLANNER (best-lot picks with quotas —
// one courthouse per city, one school per residential quarter), never rolled
// per lot. A city has civic anchors, not a 6% chance of one per parcel.
enum class LandmarkKind : uint8_t {
    School,        // 2-3 fl masonry, classroom window grid, a real schoolyard
    Hospital,      // near-white concrete slab, wings, roof plant
    Courthouse,    // the government hall: pilasters, tall ground, quoins
    Police,        // squat concrete, dark trim
    Fire,          // brick, VEHICLE BAY doors on the street face
    Market,        // one tall arched masonry hall (shop anchor)
    Capitol,       // THE town hall: portico + steps + dome rotunda, dead centre
    University,    // the campus hall: brick, portico, a real green (RectYard)
    Church,        // one tall gabled nave with a BELL TOWER steeple
    Library,       // sandstone civic reading hall: pilasters, arched windows
    Museum,        // the gallery: formal portico + steps on a plaza (RectYard)
    Count
};
const char* landmarkName(LandmarkKind k);
BuildingRecipe architectLandmark(LandmarkKind kind, Real shortSide, Real area,
                                 uint32_t seed);

// The LANDMARK QUOTA PLAN (8km-city P3, per-hub-cluster): civic anchors are
// placed on the best-scoring lots, never rolled — and the quotas are now
// evaluated PER HUB CLUSTER. Cluster 0 (the primary city) keeps the full
// city-wide table (one capitol, courthouse, hospital, a school per
// residential quarter, ...); every other cluster is a satellite TOWN
// guaranteed at least its own school and church (and, for an old-town
// settlement, a market hall) once it has enough candidate lots — a town is a
// settlement with its own anchors, not a suburb of the city's. Purely
// best-score (no rng), so the plan is deterministic in the candidates' order.
struct LandmarkCand {
    DistrictTag tag = DistrictTag::Residential;  // the lot's district
    Real shortSide = 0;    // lot OBB short side (m)
    Real area = 0;         // lot polygon area (m²)
    Vec2 pos{0, 0};        // lot centroid (world XZ)
    int cluster = 0;       // hub-cluster id (0 = the city; 1+ = towns; -1 = no place's: no landmark)
};
// A PLACE'S LANDMARKS (its settlement kind's, settlements.h, carried by its hub): a `civic` place has the city's full
// table, centred on `center`; any other the `wants` -- `count` of a kind once the place has `minLots` lots (and
// `minOldTown` of them old town), on its districts' best lot or, `anyDistrict`, any lot's.
struct LandmarkWant {
    LandmarkKind kind = LandmarkKind::School;
    int count = 1, minLots = 0, minOldTown = 0;
    bool anyDistrict = false;
};
struct LandmarkCluster {
    bool civic = false;
    std::vector<LandmarkWant> wants;
    Vec2 center{0, 0};
    std::vector<Poly2> limits;   // its town or city limits: a lot inside them is its own (none: by the nearest hub)
};
// The LandmarkKind named `name` (landmarkName's); false for none.
bool landmarkKindNamed(const std::string& name, LandmarkKind& out);
// One entry per candidate: the assigned LandmarkKind as int, -1 = none.
// `cityCenter`/`innerRadius` feed the centrality scoring of the wantCore
// picks (capitol, courthouse, museum), exactly as the city-only planner did.
// `places` (by cluster id): each place's own landmarks. A cluster it does not
// cover plans as before: 0 the city's table, 1+ a satellite town's.
std::vector<int> planLandmarks(const std::vector<LandmarkCand>& cands,
                               const Vec2& cityCenter, Real innerRadius,
                               const std::vector<LandmarkCluster>* places = nullptr);

// One ROWHOUSE unit's dressed params for the RowStrip massing: the lot pass
// splits the strip and calls this per unit, so neighbours vary in cladding
// and colour while sharing the strip's floor count and eave line.
BuildingParams architectRowUnit(uint32_t seed, int floors);

// ---- THE ARCHETYPE BOOK (city-lots-v2 item 3): the SELECTION layer as data.
//
// The architect has three layers. Zoning (tagAt) and the 79 recipe BODIES stay
// C++ — the bodies are not data (they branch on coreness/roomy and feed the
// floor cap back through RecipeCtx::slender; porting them is what the
// abandoned Lua branch attempted and failed). The layer worth authoring is
// SELECTION: each district's weighted table over named recipes, today written
// as if/else ladders inside architectPick. A book replaces those weights.
//
// Recipes are named by the SAME strings the style book keys on (out.name:
// "glass_tower", "brick_shop", ...), so the two authoring surfaces share one
// vocabulary. A district absent from the book keeps its compiled ladder.
// The book is resolved to registry indices ONCE at load (makeArchetypeBook,
// procgen_bindings.h) — no per-lot Lua — and the pick consumes the same
// single rng roll in the same order, so a book carrying the ladder's own
// weights reproduces today's cities EXACTLY.
struct ArchetypeBook {
    // Per DistrictTag (same order): ascending {cumulative threshold, recipe
    // registry index}, last threshold 1.0. Empty vector = compiled ladder.
    std::array<std::vector<std::pair<Real, int>>, 5> tables;
    bool empty() const {
        for (const auto& t : tables)
            if (!t.empty()) return false;
        return true;
    }
};

// A book table from {registry index, weight} entries: ascending cumulative thresholds runningSum/total (for k/100-style
// weights the compiled ladders' literals to the exact double), the last owning everything up to 1. The Lua book and a
// level's hub mixes both build them so.
void archetypeThresholds(const std::vector<std::pair<int, double>>& entries, std::vector<std::pair<Real, int>>& table);

// The recipe REGISTRY: every recipe the architect can produce, rolled and
// landmark alike, by its out.name string. Index is stable within a build.
// Unknown name = -1 — the caller must HARD-ERROR, never skip (the
// courtMinArea false-knob rule, parcel.h).
int architectRecipeIndex(const std::string& name);
int architectRecipeCount();
const char* architectRecipeName(int index);   // nullptr out of range
// ONE named recipe, grown as the city would grow it on a footprint of `shortSide` / `area` at `coreness` (the
// slenderness cap included) -- a gallery or a lineup shows exactly what a lot gets. False for an unknown name.
bool architectRecipeByName(const std::string& name, uint32_t seed, Real coreness, Real shortSide, Real area,
                           BuildingRecipe& out);

// The civic building's own rooms (BuildingParams::civicRooms): university 1, library 2, museum 4, school 5,
// hospital 6, church 7, cinema 8, fire station 9, police 10, courthouse 11, capitol 12, market hall 14, factory 15,
// warehouse (brick warehouse, metal shed) 16, hotel 17 (its lobby), else 0.
uint8_t civicRoomsFor(const std::string& recipe);

// Pick a recipe for a lot in `tag`'s district. `shortSide`/`area` describe the
// buildable footprint (the table filters recipes the lot can't carry — no
// tower on a cottage lot). `coreness` is how deep into the city centre the
// lot sits (0 = at the district rim, 1 = dead centre): the financial table
// uses it to peak the skyline — a SKYSCRAPER cluster downtown, shoulders
// around it. Deterministic in `seed`. A non-null `book` with a non-empty
// table for `tag` replaces the district's compiled weight ladder.
BuildingRecipe architectPick(DistrictTag tag, Real shortSide, Real area,
                             uint32_t seed, Real coreness = 0,
                             const ArchetypeBook* book = nullptr);

// A WHOLE BLOCK the parcel walk could not fill, as ONE landmark site: a tower in a plaza, a
// podium tower on the whole block or a stepped mass on its polygon downtown; a mansion block in
// a residential quarter; a grand hall in an old town; a works in industry. Deterministic in seed.
BuildingRecipe architectBlockLandmark(DistrictTag tag, Real shortSide, Real area, uint32_t seed,
                                      Real coreness = 0);

// A BIG-BOX STORE (Glenn, 2026-10-01: "Big box stores like Costco or Bestbuy"): one tall storey of blank walls in
// its chain's colours, a lit sign and a canopy over the doors, loading docks behind; Massing::BigBox (the parking
// lot in front). BuildingParams::bigBox names the chain: 1 warehouse club, 2 electronics, 3 home improvement,
// 4 discount store.
BuildingRecipe architectBigBox(uint32_t seed);
// THE CAMPUS's buildings by role (Lot::campus): 1 a teaching hall, 2 the library, 3 a residence hall, 4 the QUAD (a
// green with paths, trees and benches; Massing::Park), 5 the SPORTS FIELD (a pitch, goals, bleachers).
BuildingRecipe architectCampus(int role, uint32_t seed);
// THE OPEN-AIR MALL (Santana Row; Glenn: "outdoor pedestrian walkways like they do at these upscale malls"): role 1 a
// two- or three-storey building of shops fronting the paseo (stucco or stone, awnings, the mall's trade mix), role 2
// the paseo -- Park massing, sculpted by the lot pass (sculptPaseo).
BuildingRecipe architectPaseo(int role, uint32_t seed);
// THE MALL (bigBox 6; ADR-0271), its variants: the BOX mall (architectMall: one tall level, an I of shops between an
// anchor and a food court), the WINGS mall (architectMallWings; ~/.claude/plans/malls-v2-and-managed-ground.md: wings
// off a skylit court, two 5.5 m storeys round atria, anchors and entrances at the wing ends) and the COMPLEX
// (mallComplex). The lot pass shapes the first two's plans (mallOutline: mallArms, mallCourt).
BuildingRecipe architectMall(uint32_t seed);
BuildingRecipe architectMallWings(uint32_t seed);
// THE MALL AS CELLS (cells.h mallCells, ADR-0180): `mall` (a wings mall's params) as the spine of `box`, two anchors
// of the big-box chains, a parking garage behind its court and a cafe pavilion, all drawn from `seed`. The lot pass
// and Lua's building.cells{mall = true} both build it here.
struct Complex;
Complex mallComplex(const Poly2& box, const Vec2& faceDir, const BuildingParams& mall, bool withGarage, Real anchorDepth,
                    uint32_t seed);
// A BUS DEPOT's yard (Massing::Park, place type "depot"): sculpted by the lot pass (sculptBusDepot).
BuildingRecipe architectBusDepot();
// A MULTI-STOREY PARKING GARAGE rolled for parking (ADR-0736: open_lots.lua car_parks.garage_share): the
// parking_garage recipe on this lot
BuildingRecipe architectGarage(uint32_t seed, Real shortSide, Real lotArea);
// The chain's look on `p` (walls, cladding, the band's colour) and p.bigBox = chain.
void dressBigBox(BuildingParams& p, int chain, uint32_t seed);

}  // namespace engine

#endif
