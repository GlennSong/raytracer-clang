#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_CITY_LOTS_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_CITY_LOTS_H

#include "architect.h"      // ArchetypeBook (the Lua-authored selection layer)
#include "polygon.h"        // Poly2, Vec2
#include "road_network.h"   // RoadClass (a road's class, as the lot pass reads it)
#include "roads/walkway.h"  // ModelWalkway: a lot's paths, stated as the road model's walkways (ADR-0476)
#include "road_mesh.h"      // RoadDeckField (the drawn deck the lot pass keeps off)
#include "shape_grammar.h"  // BuildingParams (the style-book hook's target)
#include "site_plan.h"      // OpenSpace (the lot's ground around the building)
#include "../furniture_kit.h"   // Piece (an outdoor piece)
#include "../terrain.h"      // TerrainFlatten (block grades computed in-pass)
#include "../../../rt_math.h"   // Vec3
#include "../../../renderer/renderer.h"   // RenderMesh (the grown building geometry)
#include <map>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace engine {

// Grow BUILDINGS on the blocks a road network encloses (Living City, ADR-0066).
// This is the "real roads → city blocks → lots → buildings" pass: take the block
// faces (extractBlocks), parcel each block's interior into lots (subdivideBlock),
// and place one typed box building — set back from its lot lines — in each viable
// lot. Each building carries a place-type TAG (a string, so this stays engine-core
// with no citysim dependency) that the caller turns into a Place agents route to.
//
// Pure geometry — no ECS, no rendering — so it is unit-tested headless and stays
// deterministic (ADR-0002). The host (level_loader) spawns each LotBuilding as a
// box entity + collider and registers it as a place for the agents' schedules.

// A real 3-D door on a grown building (ADR-0080): where the grammar put the
// aperture. `foot` is the threshold centre (world XZ, at the unit's baseY),
// `normal` the outward facade direction. Collected from the grammar's
// "entrance" attaches (which mergeParts otherwise discards).
// A kit piece placed OUTDOORS (furniture_kit.h Piece). `yaw` turns the piece's +z (its front) to world
// (sin yaw, 0, cos yaw); `y` is its floor -- world height, or above the finished ground when `draped` (parks lie on
// the terrain, which is only known once it is graded).
// Or a PREFAB placed outdoors (#315, ADR-0524): `prefab` names it (prefabs.lua) and `piece` and `variant` are unused.
// `at` is then the prefab's own origin, and `yaw` turns its +z as it does a kit piece's. The level loader stands it as
// a copy in its ground tile's batches (prefab_batch.h).
struct OutdoorPiece {
    std::string prefab;
    uint8_t piece = 0;
    uint32_t variant = 0;
    Vec2 at{0, 0};
    Real yaw = 0;
    Real y = 0;
    bool draped = false;
};
// The piece -> world transform for a floor at world height `y`.
Mat4 outdoorPieceXform(const OutdoorPiece& p, Real y);
// A stable hash of a point (an outdoor piece's variant, without drawing from a pass's own dice).
uint32_t posHash(const Vec2& p);
// An outdoor library piece at `at` (its back's centre), its front facing `face`; the variant's wood from `h`.
OutdoorPiece outdoorPiece(Piece pc, uint32_t h, const Vec2& at, const Vec2& face, Real y, bool draped);
// A prefab at `at` (its origin), its +z facing `face` and then turned `turnDeg` anticlockwise from above.
OutdoorPiece outdoorPrefab(const std::string& prefab, const Vec2& at, const Vec2& face, Real turnDeg, Real y, bool draped);

// WHAT STANDS ON AN OPEN LOT (open_lots.lua, #315): the prefabs a playground chooses from and the room each needs.
// The lot pass reads only this -- never a prefab's model -- so this file is what a re-bake follows.
struct OpenLotPiece {
    std::string prefab;
    Real along = 4, deep = 4;   // metres along the street and back from it
    Real turn = 0;              // degrees from facing the gate
};
struct OpenLotFurniture {
    std::vector<std::string> prefabs;   // one of these, by where the piece stands
    Real back = 0;   // the prefab's origin, this far in front of its back edge
};
struct OpenLotBook {
    std::vector<OpenLotPiece> playground;
    std::map<std::string, OpenLotFurniture> furniture;   // by the kit piece's name (furniturePieceName)
    // a community garden's: the bed prefabs a bed is rolled from and a bed's size, the shed, the water butt, the
    // compost bin
    // the fountains a park's round or a plaza stands, each with its own radius; `fountainFor` picks one
    std::vector<std::pair<std::string, Real>> fountains;
    std::vector<std::string> gardenBeds;
    Real gardenBedLength = 2.4, gardenBedWidth = 1.2;
    std::string gardenShed, gardenWater, gardenCompost;
    // CAR PARKS AROUND TOWN (ADR-0732): by district name, the share of its lots that are a surface car park instead of
    // a building (rolled lot by lot, among lots on a street of this size); none listed, none
    std::map<std::string, Real> carParkShare;
    Real carParkMinArea = 500, carParkMaxArea = 3000;
    // ...and of those, by district name, the share that are a MULTI-STOREY GARAGE instead (ADR-0736), where the
    // garage's decks and ramps fit the lot; one that does not fit stays a surface car park
    std::map<std::string, Real> garageShare;
    // ...and by district name, the share of its BLOCKS that are one multi-storey garage, where its lots are too small
    // for one (an old town's)
    std::map<std::string, Real> garageBlockShare;
};
// The largest fountain the book lists whose radius is at most `room`; empty when none fits. `radius`: the one chosen's.
std::string fountainFor(Real room, Real* radius = nullptr);
const OpenLotBook& openLotBook();          // open_lots.lua's once read (a scripting build), else empty
void setOpenLotBook(const OpenLotBook& book);

struct DoorSpec {
    Vec2 foot;
    Vec2 normal;
    Real width = 0;
    Real height = 0;
    bool back = false;   // the rear service door (attached buildings): it faces the yard, not the street
    bool open = false;   // an OPEN BAY (a fire station's, its roller door up): a gap in the wall, no leaf to swing
    // WHERE ITS FOOT FRONTS (ADR-0474): the street a building may front nearest the foot, its station and kerb, as the
    // road model answers for the same point (LotRoads::frontageOf, RoadModel::frontageAt). Written once every unit stands.
    StatedFrontage frontage{};
};

// One GROWN MASSING and its verbatim regen key (ADR-0080): growPlanBuilding
// is pure in (plan, params, baseY), so `params` (824 B) is the whole recipe
// for rebuilding this unit's interior on demand. A rowhouse strip is N units,
// a podium tower two; the box-grammar fallback records its synthesized plan.
struct BuildingUnit {
    Poly2 plan;
    Real baseY = 0;
    BuildingParams params;
    std::vector<DoorSpec> doors;
    bool enterable = false;   // grown with openDoorway (LotParams::enterableAt)
    std::vector<Vec3> beacons;   // aviation lamp centres (world), from the grammar's "beacon" attaches
    std::vector<RoofItem> roof;  // what stands on the roof (BuildingMesh::roof): walled by the collider
    std::string recipe;          // a unit that is not the lot's recipe (a house's garage, "house_garage"); empty: the lot's
};

struct LotBuilding {
    Vec2 site;              // footprint centroid (world XZ)
    Real width = 0;         // OBB extent along the lot's long axis (m) — collider
    Real depth = 0;         // OBB extent along the short axis (m) — collider
    Real height = 0;        // building height (m); a park is a low green pad
    Real yaw = 0;           // OBB rotation about +Y (rad) — collider orientation
    std::string type;       // "home" | "shop" | "office" | "civic" | "park"
                            // | "green" (an UNBUILT lot — the caller plants
                            //   grass + trees on it; not a routable place)
    // Which BLOCK this came from, and the district that block resolved to.
    // Both are set on real buildings (PASS C); parks/greens/courts leave block
    // at -1. They exist so the one-block-one-district invariant is TESTABLE:
    // zoning boundaries are supposed to land on streets, and a block face is
    // bounded by streets, so every building in a block must share a district.
    // Without the block id that invariant can only be checked by
    // point-in-polygon against LotPlanDebug, which no test should have to do.
    int block = -1;   // the block's own number (its outline's, 31 bits: ADR-0503/0504), not its place in a list
    std::string district;   // districtName(tag) — "financial", "oldtown", ...
    std::string recipe;     // the architect RECIPE that built it ("school",
                            // "glass_tower", "fire_station", ...) — debug/UI
    // WHERE IT FRONTS (ADR-0474): the street it was turned to face at the facing step, from its site, its station and
    // kerb (LotRoads::frontageOf). Says nothing for a lot that never reaches the facing step (a park, a green).
    StatedFrontage frontage;
    Real baseY = 0;         // world Y the building grows from (terrain-sampled
                            // when LotParams::ground is set; 0 on flat ground)
    Real groundY = 0;       // the building's graded PAD plane (terrain levels):
                            // the plan-centred grade the terrain is flattened to
                            // under the footprint. baseY sits a small plinth
                            // reveal above it. 0 on flat ground.
    // The building's grown PLAN polygon (world XZ) — the caller extrudes it
    // into a prism collider that matches the massing exactly, where an
    // oriented box would spill onto the sidewalk on L / courtyard / prow
    // plans (the old invisible-walls bug). Empty for parks/greens.
    Poly2 plan;
    Vec3 color{0.72, 0.70, 0.64};
    // Park / "green" lots only (device: "square green lots don't fit the
    // blocks"): the lot's OWN polygon (world XZ) and a low slab mesh built
    // from it, so the pad follows the parcel instead of its bounding box.
    // padMesh vertices are white — the caller tints via material albedo —
    // and world-space with ground at y=0. Empty for real buildings.
    // EXCEPTION: sculpted parks bake lawn/path colours into the vertices and
    // set `color` white, so the bake reads as-is under the tint.
    Poly2 pad;
    RenderMesh padMesh;
    // LANDSCAPING tree spots: deterministic planting positions the hosts grow
    // real trees at (parks: around the paths; yards: behind the house). Each
    // entry is (world x, trunk scale, world z). Empty = host's own scatter.
    std::vector<Vec3> treeSpots;
    // OUTDOOR FURNITURE (the furniture library, M2): benches, bistro sets -- library pieces placed by the park,
    // plaza and forecourt passes, drawn instanced and sat on like any interior piece (engine/interaction.h).
    std::vector<OutdoorPiece> furniture;
    // Fenced ring spans (world XZ pairs) sculptPark actually built — the
    // loader turns them into thin wall colliders (drive feedback: "Parks
    // also have no collision detection").
    std::vector<std::pair<Vec2, Vec2>> fenceSegs;
    // SEALED GROUND on a park (the quad, a park's walks): its paths and plazas, world XZ -- the host keeps grass off
    // them (a meadow grew over every path once the grass came to the city).
    std::vector<Poly2> sealed;
    // ITS PATHS, STATED AS WALKWAYS of the one road model (ADR-0476): a park's paths, the quad's walks, a paseo's, an
    // open lot's. Drawn as lines with a kind and a width; once every lot stands, each gets its id, its heights and where
    // each end lands (another path, a street's sidewalk, or a dead end), looked up once. The host hands every lot's to
    // the level's road model (lots_producer.h stateLotWalkways); nothing joins them by distance after.
    // (While drawing, an end already marked a dead end is one that may not land on a street: a walk to a hall's quad
    // door, whose nearest street is through the hall.)
    std::vector<ModelWalkway> walkways;
    // LOOPS to run (a sports field's track: the middle of its first lane), closed polylines, world XZ: the citysim's
    // jog spots (activities.h)
    std::vector<Poly2> loops;
    // AREAS an activity happens on (a sports field's pitch): its kind, its centre, its long axis (unit), and its half
    // length and width, world XZ -- the citysim's activity areas (a kickabout's two halves)
    struct Area { std::string kind; Vec2 center, axis{1, 0}; Real halfL = 0, halfW = 0; };
    std::vector<Area> areas;
    // PLACES TO SIT that are not furniture (a fountain's rim): point, the way it faces, seat height, world XZ / Y
    // above the ground -- the citysim's seats like the benches'
    struct SitSpot { Vec2 at, face{0, 1}; Real hip = 0.45; };
    std::vector<SitSpot> sitSpots;
    // A DRIVEWAY (ADR-0731): a house's own place to leave a car, paved from the lot line to a stall beside the house.
    // `stall` is where a car standing in it has its middle, `inward` the way it faces there (nose in: away from the
    // street), `mouth` the middle of where it meets the lot's street edge, `width` its paved width. The road model takes
    // it at load as an entrance on the street the mouth fronts (RoadModel::stateDriveways): no kerb space across it, a
    // dropped kerb there, and the household's car left in it. World XZ.
    // `garage`: the stall is in the house's garage (a unit of its own, recipe "house_garage"), this far in from its
    // door; 0, an open stall
    struct Driveway { Vec2 stall, inward{0, 1}, mouth; Real width = 3.0; Real garage = 0; };
    std::vector<Driveway> driveways;
    // The grown massings + regen keys + doors (ADR-0080). Parks/greens: empty.
    std::vector<BuildingUnit> units;
    // SITE PLAN (skyscrapers v2, ADR-0086): the lot's ground around the
    // building — the lot minus the buildable rectangle, by where each piece
    // lies (forecourt / side yards / rear yard). World XZ. Empty when the lot
    // kept its own shape, and for parks/greens.
    std::vector<OpenSpace> open;
    // PAVED URBAN LOT (ADR-0086): the whole lot polygon is one concrete plate
    // at `paveY` (= groundY + sidewalkRise), the pad flattens the whole lot,
    // and the building's baseY IS paveY. Empty / 0 when the lot is not paved.
    Poly2 pavedLot;
    Real paveY = 0;
    // The PARCEL the building was placed in (world XZ, CCW) — the lot line. The
    // pad flatten is clipped to it: a pad that crosses its parcel line reaches
    // the road's band and lifts the terrain through a lower cross street's
    // deck. Set for every lot the pass places a building on.
    Poly2 lot;
    // Where the building's PAD may flatten the ground: the parcel, pulled in
    // 1 m along every street-facing edge except the frontage. A pad sits at
    // the FRONT street's level; on a corner lot its rectangle runs the full
    // depth along the cross street, and a pad reaching that street's band
    // stood above a lower cross street's deck (the poke gate: 108 -> 275).
    // Off those edges the terrain falls to the road's own carve and the
    // foundation shows a base toward the lower street, as a real corner
    // building does. CCW. Empty on parks/greens.
    Poly2 padBound;
};

// The strip between a paved lot's plate, which stops where its pad does, and the sidewalk behind which its lot ends: from
// the plate's height to the sidewalk's (Glenn, 2026-12-22: "Plazas should also extend out to the sidewalk and be at the
// same height"). A metre of grass lay there. Drawn with the lot and walked on (level_loader.cpp), world space. None where
// the two heights are over kApronStep apart: there the plate's side is a wall.
constexpr Real kApronStep = 0.6;
constexpr Real kApronTuck = 0.6;   // how far past the lot line it runs (a block begins 0.3 m behind the drawn sidewalk)
// `sidewalkTop`: LotParams::sidewalkTop. No sidewalk beside an edge, no strip.
RenderMesh pavingAprons(const LotBuilding& lb, const std::function<bool(Real, Real, Real*)>& sidewalkTop);

struct LotTileHooks;   // (below: the lot pass by tiles)
struct LotParams {
    // The ground already carries the streets smoothly (a lane city's earthwork field): skip the block
    // planes and terraces -- they would replace a gentle slope with steps.
    bool smoothGround = false;
    // The height of the street a building fronts, at a point in front of it (a lane city's decks:
    // lanesStreetHeight). Set, the pad takes the street's height, not the lawn's; unset, the ground's.
    std::function<bool(Real, Real, Real*)> streetHeight;
    // The top of the sidewalk beside a point, as DRAWN (lanesSidewalkTop); false where there is none within a metre.
    std::function<bool(Real, Real, Real*)> sidewalkTop;
    // Within the freeway clearance of a freeway or ramp (a lane city's decks: lanesNearFreeway). Set, it replaces
    // the lot graph's own test.
    std::function<bool(Real, Real)> nearFreeway;
    // Within a rail line's clearance, a whole footprint (lanesTrackKeepOut): no building there, as near a freeway.
    std::function<bool(const std::vector<Vec2>&)> trackKeepOut;
    Real roadMargin = 11.0;   // inset from the block edge to the buildable interior
                              // (road half-width + sidewalk) — wider = more sidewalk
    Real lotSetback = 1.4;    // building inset from its own lot lines
    Real minShort = 9.0;      // reject a building whose short side is under this (m)
    Real minShortUrban = 7.0; // ...relaxed in DENSE districts (OldTown/Commercial
                              // parcel small — an 8 m rowhouse plan is correct there)
    Real maxAspect = 3.5;     // ...or whose long/short exceeds this (no knife blades)
    Real minLotArea = 90.0;   // skip tiny leftover lots
    Real buildChance = 0.92;  // per-lot occupancy (rest become plazas/gaps)
    bool openLots = true;     // a lot that does not build gets a use (car park, playground, garden, pocket park)
    // SIDEWALK RISE (site plans, ADR-0086): how far the adjoining sidewalk's
    // top stands above the ground the lot samples 2 m out from its frontage —
    // the road carve step plus the kerb (kRoadConformStep + RoadLook::curb on
    // the lattice, lanesSidewalkRise() in the lab). An urban lot is paved
    // at groundY + sidewalkRise so its threshold meets the sidewalk; 0 = no
    // datum, the paving sits at the plinth.
    Real sidewalkRise = 0.0;
    // The DRAWN sidewalk band's width (RoadLook::sidewalk on the lattice): a paved
    // lot's plate reaches out to the band's outer edge along its street-facing
    // edges, closing the grass strip the block inset leaves between the lot line
    // and the sidewalk. 0 = unknown, the plate stops at the lot line.
    Real sidewalkWidth = 0.0;
    // A lane-built city's pads are inset by this feather and clipped to the block
    // (clipPadsToBlocks): paved plates pull their block-edge sides in by it so
    // they stand on flat pad, not on the ramp up to the sidewalk. 0 = lattice.
    Real padFeatherInside = 0.0;
    Vec2 center{0, 0};        // downtown centre for the radial zoning
    Real innerRadius = 55.0;  // < this: downtown (offices/shops)
    Real midRadius = 135.0;   // < this: mixed; beyond: residential
    // Polycentric zoning (metropolis tier): {position, kind} hubs forwarded to
    // DistrictMap::hubs (kind mirrors DistrictTag order). Empty = radial rings.
    std::vector<std::pair<Vec2, int>> hubs;
    Real hubRadius = 220.0;
    // Per hub (index-aligned; shorter: the rest are points of hubRadius with the level's mixes): its LINE (a beach town's
    // seafront), its own reach, and its own MIXES -- an archetype book whose tables replace the ladders for lots it
    // is the nearest hub of (~/.claude/plans/beach-town.md)
    std::vector<std::vector<Vec2>> hubLines;
    std::vector<Real> hubRadii;
    std::vector<ArchetypeBook> hubBooks;
    // Blocks to make SURFACE CAR PARKS whole (Glenn: "a parking lot so that people visiting the beach can park"): the
    // block holding each point is one car-park lot (a beach town's hub `parking`)
    std::vector<Vec2> parkingAt;
    // Finest RENDERED terrain cell (leaf CDLOD node size / gridRes). When set,
    // walkway sculptors sample the ground through the tile's own bilinear
    // interpolation on this grid instead of the ideal analytic function — so
    // ribbons sit on the MESH the player sees, not on heights the mesh never
    // shows between its samples (device: "if the analytic algorithm says they
    // are on the ground, it's wrong" — it was right about itself and wrong as
    // a proxy for the mesh; this stops using it as one). 0 = legacy/off.
    Real groundMeshCell = 0.0;
    // Filled by the grower's rebind from groundWith: the dilate-aware sampler
    // the mesh-conforming wrapper queries. Hosts never set this directly.
    std::function<Real(Real, Real, Real)> groundDilatedFn;
    // Hub CLUSTER ids parallel to `hubs` (8km-city P3): 0 = the primary city,
    // 1+ = satellite towns. The landmark planner runs its quotas PER CLUSTER
    // (the city keeps the full civic table; each town is guaranteed its own
    // school + church). Empty = every hub is the city.
    std::vector<int> hubClusters;
    // EACH PLACE'S OWN LANDMARKS (by cluster id; a hub that carries its kind's `civic` or `landmarks`, level_params:
    // the hubs of one `_place` are one cluster, 1 up; hubs that carry neither stay cluster 0, the city as before).
    // Empty = the old plan.
    std::vector<LandmarkCluster> landmarkClusters;
    // Level-authored PARCEL overrides (citysim.parcel — the 8km-metro knob:
    // 150 m+ blocks parcel bigger lots). <= 0 = unset: the parceler keeps its
    // compiled-in district tuning EXACTLY. When set, targetArea / frontWidth /
    // lotDepth RESCALE the per-district grain (each district's value is
    // multiplied by override/stock-default, so financial plates stay the
    // widest and old town the tightest — the whole city just parcels bigger),
    // while minArea / minEdge / courtMinArea replace their base values
    // outright (they are floors, not grain).
    Real parcelTargetArea = -1;     // stock 420 (ParcelParams::targetArea)
    Real parcelMinArea = -1;        // stock: minLotArea above
    Real parcelMinEdge = -1;        // stock: minShort above
    Real parcelFrontWidth = -1;     // stock 16 (ParcelParams::frontWidth)
    Real parcelLotDepth = -1;       // stock 28 (ParcelParams::lotDepth)
    Real parcelCourtMinArea = -1;   // stock 400 (ParcelParams::courtMinArea)
    // Stage-10 ALLEYS (courts-with-alleys round): when a block's parcelled lots
    // sit beyond the frontage reach (rim-block outer rows, deep interiors), cut
    // ONE service alley along the block's long axis so that land gains legal
    // frontage instead of going green. `citysim.alleys` / `citysim.alleyWidth`.
    bool alleys = true;
    // Pavement width (m). 2.8 = 2 x lotSetback: centred on the rows' shared
    // boundary, the lane's edges land exactly where building walls already
    // stop, so cutting it never shrinks an existing row.
    Real alleyWidth = 2.8;
    // Enterable buildings (ADR-0080): world XZ points; the unit whose plan
    // contains one grows with an OPEN doorway (no leaf, deep reveal, inner
    // shell + ceiling) and is marked BuildingUnit::enterable. The loader
    // passes the player spawn; a level can name more later.
    std::vector<Vec2> enterableAt;
    // A LAB'S LOT (toolkit_lab, issue #105 -- Glenn, 2026-10-15: "a building in a lot. No town just one
    // building in a lot"): every block is ONE site, no parcel walk (citysim.wholeBlocks), and `recipe` (when
    // set) is the architect recipe every such site grows, by name, the way a lineup grows it -- not the
    // district's roll or the block landmark (citysim.recipe). `recipeCoreness` (0..1) stands in for the
    // lot's own coreness when >= 0 (citysim.coreness), so a lab can ask for a 20-storey tower rather
    // than the 56 a downtown centre rolls.
    bool wholeBlocks = false;
    std::string recipe;
    // ...or BLOCK BY BLOCK (citysim.recipeAt, the test level prefab_street): the block a point lies in grows this
    // recipe, as ONE site (`whole`) or on each of the lots the parcel walk makes of it (a street of one kind of
    // house). Blocks with no point are the district's, as in a city.
    struct RecipeAt {
        Vec2 at;
        std::string recipe;
        bool whole = true;
        // (a test world's fixed building, prefab_street's offices: its storeys, 0 the recipe's own; its facade all glass (1), punched
        //  windows (0) or the recipe's own (-1))
        int floors = 0;
        int curtain = -1;
    };
    std::vector<RecipeAt> recipeAt;
    Real recipeCoreness = -1;
    // ...and where its stairs and lifts stand (citysim.stairs = "core" | "ends", citysim.lifts = "bank" | "facing":
    // BuildingParams::stairPlace / liftBanks; 0 leaves the recipe's)
    uint8_t recipeStairs = 0, recipeLifts = 0;
    uint32_t seed = 1;
    // TERRAIN sampler (world y at x,z): buildings grow from their graded pad
    // plane (the ENTRANCE-side grade, so the front door sits level with the
    // sidewalk it faces), park/green pads drape per-vertex, and
    // LotBuilding::groundY/baseY record the result. Unset = flat ground at y 0.
    std::function<Real(Real, Real)> ground;
    // Plinth height (terrain levels): how far the wall base rises above the
    // graded pad, on a concrete foundation course — the knob for "how tall the
    // base is" (device feedback). Ignored on flat ground.
    Real plinth = 0.15;
    // Max ground rise/fall across a lot's footprint before it is HILLSIDE
    // rather than a buildable parcel (goes green). Two storeys-ish: with the
    // draping foundation skirt, a moderate-relief lot reads as a stepped
    // hillside house (the downhill face grows a real foundation wall), so the
    // gate only catches TRUE brinks — the island shelf's 10-60 m drops where
    // no pad plane can be honest. (First cut was 4.0; it deleted whole
    // hillside neighbourhoods that the skirt drape had just made viable —
    // Glenn: "the buildings are gone, which seems incorrect".)
    Real maxPadRelief = 8.0;
    // A BIG-BOX STORE's site is ONE flat floor and its parking lot: the streets round its block may climb at most this
    // much (measured on the streets themselves where streetHeight is set). maxPadRelief let 8 m through and six of the
    // island's ten stores sat 3-5.6 m below a street on some side (Glenn: "a massive sunken building").
    Real maxBigBoxRelief = 2.0;
    // Host hook (floorplan-conformance round): rebuild the ground sampler
    // with EXTRA flatten regions folded in priority-correctly (one region
    // set, one applyFlatten). The in-pass block-grade fold uses this so
    // road-vs-grade priority during growth matches the final terrain; the
    // legacy wrapper composition (grades applied OVER the road-carved base)
    // inverted it inside the +4.5 m grade/road overlap. Null = legacy.
    // The returned sampler takes (x, z, flattenDilate) — the third argument is
    // the CDLOD mesher's footprint dilation (terrain_lod: step * 1.45), so the
    // mesh-conforming walkway sampler can reproduce a tile's corner heights
    // EXACTLY. Callers wanting the plain height pass dilate 0.
    std::function<std::function<Real(Real, Real, Real)>(
        const std::vector<TerrainFlatten>&)> groundWith;
    // STYLE BOOK hook (the Lua data layer): called with every recipe's NAME
    // so the host can overlay look overrides (cladding, windows, colours)
    // from assets/scripts/style_book.lua. The architect decides WHAT + WHERE
    // (C++, deterministic, tested); the style book owns HOW IT LOOKS (data,
    // hot-reloadable). Empty = the built-in looks. Row units get
    // "rowhouse_unit". Overrides must stay deterministic (pure data).
    std::function<void(const std::string& recipe, BuildingParams&)> styleHook;
    // ARCHETYPE BOOK (architect.h): the Lua-authored SELECTION layer — per-
    // district recipe weights, resolved to registry indices at load
    // (makeArchetypeBook). Empty = the architect's compiled ladders. The
    // style book restyles what stands; this book decides WHAT stands.
    ArchetypeBook archetypeBook;
    // THE TILES' HOST (#317 step 6b, ADR-0504): asked for each tile's key and for a tile kept from the last bake, and
    // handed each tile as it is done (its parts with it, which the pass then lets go). None: the pass keeps every tile's
    // parts in `outParts` and `outFlatParts`, in tile order.
    std::shared_ptr<const LotTileHooks> tiles;
};

// The intermediate planning geometry, exposed for debug visualization: the block
// interiors the parcel pass actually subdivided (post road-margin inset) and every
// lot it produced (built or not) — so "blocks → lots → buildings" can be SEEN.
// THE LOT PASS'S TILE (#317 step 6, ADR-0503): a square this many metres on a side. A block belongs, whole, to the tile
// holding its centre; the blocks are taken tile by tile (row, then column), and within a tile by their centres.
constexpr Real kLotTile = 1000.0;

struct LotPlanDebug {
    int wholeBlocks = 0;         // blocks the parcel walk could not fill, given to ONE landmark
    std::vector<Poly2> blocks;   // buildable block interiors (inset from the roads)
    std::vector<Poly2> lots;     // every parcelled lot
    // Stage-10 alleys cut this build: centreline segments (plan view + tests).
    std::vector<std::pair<Vec2, Vec2>> alleys;
    // Why lots did NOT build (each one became a green) — the density tuning
    // dials. A "small town" city is usually one of these counters running hot.
    int rejChance = 0;   // lost the occupancy roll (plaza / gap)
    int rejSliver = 0;   // site's OBB short side under minShort
    int rejAspect = 0;   // long/short over maxAspect (knife blade)
    int rejFill = 0;     // polygon fills too little of its OBB
    int attachedSites = 0;   // sites run out to a shared side line (attached buildings)
    int attachedBuilt = 0;   // buildings grown with at least one party wall
    int partyTopped = 0;     // ...of them, grown again with windows above a lower neighbour's roof (partyTop)
    std::vector<Vec2> attachedAt;   // a few of them, for the log's teleport hint
    int bigBoxBlocks = 0;            // whole blocks given to a big-box store and its parking lot
    int mallBlocks = 0;              // big-box blocks given to an indoor mall
    std::vector<Vec2> mallAt;
    int paseoBlocks = 0;             // open-air malls: a paseo between two rows of shops
    std::vector<Vec2> paseoAt;
    int nightlifeBuildings = 0;
    int towerVenues = 0;             // towers with a department store over the lobby or restaurant floors on top      // low-rise bars/clubs/restaurants round each town's nightlife strip
    int campusBlocks = 0;            // blocks given to a university campus (its halls round a quad)
    int sportsBlocks = 0;            // the campus's sports field (a block of its own, near it)
    int dormBlocks = 0;              // the campus's dorm block (residence halls round a courtyard, near it)
    std::vector<Vec2> campusAt;      // where (the block's centre)
    std::vector<std::string> campusWhat;   // what each campusAt is ("campus", "sports field", "dorms")
    std::vector<Vec2> bigBoxAt;
    int depotBlocks = 0;             // blocks given to a bus depot (its yard, bays and shed)
    std::vector<Vec2> depotAt;
    int rejPlan = 0;     // finished plan too pinched (inradius gauge) — was
                         // double-counted into rejFill
    int rejClear = 0;    // no inset of the plan cleared the road corridors
    int rejBox = 0;      // no plan to stand on (the box fallback before ADR-0270): open ground
    int rejFrontage = 0; // whole footprint too far from any road surface
    int bisectedBlocks = 0;   // blocks the frontage walk failed on, filled by
                              // blind bisection (lots with no street by design)
    // WHY the frontage walk rejected the lots it tried to lay (ParcelReject,
    // parcel.h — kept as plain ints so this header need not include it).
    int pEdgeShort = 0, pShallow = 0, pMitered = 0, pOverlap = 0;
    int pNotStreet = 0;   // block edges that border a freeway or ramp, not a street: no lots laid
    int pEscaped = 0, pTiny = 0, pThin = 0, pPlaced = 0;
    int pClips = 0, pLeftOverlapping = 0, pSameEdge = 0, pAtInsert = 0, pConcave = 0, pClipFailed = 0;
    int rejRelief = 0;   // ground range across the lot exceeds maxPadRelief
    // THE OPEN-LOT PROGRAM: what the lots that did not build became instead of a bare green
    int openCarParks = 0, openPlaygrounds = 0, openGardens = 0, openParks = 0;
};

// THE LOT PASS BY TILES (#317 step 6b, ADR-0504). The pass plans the whole city at once (parcels, grades, landmarks,
// every choice made in block order), then grows it a tile at a time: a tile is a kLotTile square, and a block belongs,
// whole, to the tile holding its centre. A tile's lots, their parts, the grades they add and what they counted are its
// own; the next tile starts empty, so the pass holds one tile's parts at a time, not the city's.
struct LotTileId {
    int64_t tz = 0, tx = 0;   // the row (z) and column (x) of the kLotTile square
    bool operator<(const LotTileId& o) const { return tz != o.tz ? tz < o.tz : tx < o.tx; }
    bool operator==(const LotTileId& o) const { return tz == o.tz && tx == o.tx; }
};
// A tile as planned, before it grows: what the host needs to key it.
struct LotTilePlan {
    LotTileId id;
    Vec2 lo, hi;              // its REACH: every block of it, the paths and parks round them, kLotTileReach out
    uint64_t plan = 0;        // a hash of its slice of the plan: its blocks, lots, landmarks, greens and the grades
                              // that reach it (the host adds the ground, roads and rules it reads)
};
// A tile as grown (or as kept from the last bake): its records (before the paths' ends and the doors' streets are
// stated, which the pass does for the whole city after every tile), parts, the grades it added, and its counts.
struct LotTile {
    LotTileId id;
    uint64_t key = 0;                     // the host's
    bool kept = false;                    // kept from the last bake (no parts: the host copies its cells)
    std::vector<LotBuilding> lots;
    std::vector<RenderMesh> parts, flatParts;
    std::vector<TerrainFlatten> grade;
    LotPlanDebug counts;                  // what its lots added to the ledger's counts (no lists)
    bool malls = false;                   // it read or changed the malls placed so far (ONE MALL IN kMallSpacing):
    std::vector<Vec2> mallsBefore, mallsAfter;   // ...the list as it found it and as it left it
};
// The ledger's counts as one list, in a fixed order (a tile's, stored with it), and back
const std::vector<int LotPlanDebug::*>& lotPlanCountFields();
std::vector<int> lotPlanCounts(const LotPlanDebug& d);
bool setLotPlanCounts(LotPlanDebug& d, const std::vector<int>& counts);
constexpr Real kLotTileReach = 150.0;     // metres past a tile's blocks its lots may lay anything
struct LotTileHooks {
    // a tile's key (its plan's, with what else the host knows it reads)
    std::function<uint64_t(const LotTilePlan&)> key;
    // the tile kept from the last bake under `key`, when the host can hand it over unchanged (its lots, grades, counts
    // and malls; never its parts): true = it is not grown
    std::function<bool(const LotTilePlan&, uint64_t key, LotTile& kept)> keep;
    // a tile done, grown or kept, in tile order (a kept one comes without parts)
    std::function<void(LotTile&)> done;
};

// The SKYLINE CENSUS (skyscrapers v2, M0): what the lot pass actually BUILT, as
// numbers — storeys, towers, footprint shape, open space, per district. It is
// computed from the finished LotBuilding records, not from the grow, so the
// same function reports a cold grow, a warm bundle load (which grows nothing)
// and a test. Numbers first: the repo's own record is that counts without a
// census sent the parcel tuning chasing the wrong knob twice (d5db9a7), and
// until this struct existed no height histogram of any city existed at all.
struct SkylineCensus {
    static constexpr int kBins = 6;
    // Storey bins: 1-3, 4-8, 9-20, 21-40, 41-60, 61+.
    static constexpr int kBinLo[kBins] = {1, 4, 9, 21, 41, 61};
    int built = 0;          // lots with grown units (a plaza is open space, not a building)
    int paved = 0;          // built lots paved to their lot line at the sidewalk datum
    int parks = 0, greens = 0;
    int storeyBins[kBins] = {0, 0, 0, 0, 0, 0};
    int over20 = 0, over40 = 0, over60 = 0;
    int tallestStoreys = 0;
    Real tallestHeight = 0;
    Vec2 tallestAt{0, 0};
    std::string tallestRecipe, tallestDistrict;
    // FOOTPRINT SHAPE. A plan corner is RIGHT when the turn there is 90°
    // either way within the tolerance, STRAIGHT (not a corner) when it is ~0°
    // — a road sample the simplifier kept — and OBLIQUE otherwise. A building
    // is rectilinear when none of its corners is oblique. Real buildings are
    // rectilinear; today's lot-shaped prisms mostly are not, and this is the
    // number M1 (site plans) moves.
    int rectilinear = 0;
    int corners = 0, obliqueCorners = 0;
    double builtArea = 0;   // m² of built plans
    // OPEN SPACE by kind, in m² of the lot's own polygon: keyed by recipe —
    // "plaza", "pocket_park", "park_block", "court_green", "underfreeway_*",
    // and "green" for every unbuilt lot. Sorted by kind.
    std::vector<std::pair<std::string, double>> openByKind;
    struct District {
        std::string name;
        int built = 0;
        double builtArea = 0;
        int maxStoreys = 0;
        int over20 = 0;
    };
    std::vector<District> districts;   // sorted by name
    std::string line() const;            // one "[skyline] …" line: totals
    std::string districtsLine() const;   // one "[skyline] districts: …" line
};
// Storeys of a built lot: the ground storey plus BuildingParams::floors of the
// tallest unit standing on the lowest base (a rowhouse strip's units stand side
// by side), plus every unit STACKED above it (a podium tower's tower unit,
// ground storey included). 0 for parks, greens and unit-less lots.
int buildingStoreys(const LotBuilding& lot);
SkylineCensus skylineCensus(const std::vector<LotBuilding>& lots, Real rightTolDeg = 2.0);

// GROUND-RELATIVE DRESSING (Glenn, 2026-09-21: "I noticed floating shrubs. They
// should be planted on the ground."). The lot pass runs BEFORE the ground it
// dresses is final: the building pads, the block grades and a lane city's
// terraces are stamped into the terrain after it, so whatever it draped on "the
// ground" was draped on a surface that then changed under it. Measured against
// the drawn mesh: 408 of metro_lanes' 1264 hedge/bush pieces and 583 of its 974
// front walks stood > 0.3 m off it (the lattice metro: 927 of 1856 hedges).
//
// So yard, door-walk and park dressing is emitted into the DRAPED slots of the
// part list — `kDrapedPartBase + PartId` — with every vertex's y measured FROM
// THE GROUND UNDER THAT VERTEX, and a park's or under-deck lot's padMesh the
// same way. The host resolves both with drapeOnGround once the terrain is final
// and draws a draped slot as its base part. What a building stands on (pads,
// paved plates and their skirts) stays absolute: the terrain is graded to it,
// not the other way round. Per-vertex, not per-object: a hedge on a slope
// follows the slope, and pieces that meet (a planter's curb and its greenery, a
// fence post and its rails) meet at the same ground.
constexpr std::size_t kDrapedPartBase = static_cast<std::size_t>(PartId::Count);
constexpr std::size_t kLotPartSlots = 2 * kDrapedPartBase;
inline std::size_t drapedSlot(PartId p) { return kDrapedPartBase + static_cast<std::size_t>(p); }
inline bool isDrapedSlot(std::size_t slot) { return slot >= kDrapedPartBase; }
inline std::size_t baseSlot(std::size_t slot) {
    return isDrapedSlot(slot) ? slot - kDrapedPartBase : slot;
}
// Lift every vertex by the ground under it: ground-relative y becomes world y.
// With `gridStep` > 0 the ground is the terrain MESH on that grid (cells of
// gridStep from `gridOrigin`, each split on its (i,j)-(i+1,j+1) diagonal — the
// CDLOD leaf layout): every triangle is first cut along the cell lines and
// diagonals it crosses, so each piece lies inside one terrain triangle and, once
// lifted, follows it EXACTLY — no chord between two joints can dip under the
// grass or bridge a hollow.
// `followCreases`: a WALKING SURFACE (paths, plazas) -- its up-facing triangles are also checked below the cell size
// (down to 1/16 of it), so a crease through a small triangle is followed. Off for everything else: checking every
// small triangle of every draped kit cost the island load 10x in part chunks.
void drapeOnGround(RenderMesh& m, const std::function<Real(Real, Real)>& ground,
                   Real gridStep = 0, Vec2 gridOrigin = Vec2(0, 0), bool followCreases = false);

// One building per viable lot across every block. Deterministic in seed.
// `debug`, when non-null, receives the intermediate blocks + lots.
//
// `outParts`, when non-null, receives the buildings' GEOMETRY merged by material
// class — one world-space RenderMesh per shape-grammar PartId (Wall / Glass /
// Brick / Concrete / Stucco / …), exactly like CityModel::parts — so the caller
// binds the SAME PBR recipes (materialFor + baked surface maps) the shape:"city"
// pipeline uses, and the whole district draws as a handful of textured meshes.
// Each entry's materialIndex is set to its PartId. The list is kLotPartSlots
// long: slots past kDrapedPartBase hold ground-relative dressing (above).
//
// `outFlatParts`, when non-null, additionally receives the SAME buildings grown
// at FacadeDetail::Flat — the middle LOD (city-render-perf R2): identical bay
// and opening layout, a fraction of the triangles. Same PartId merge scheme as
// `outParts`, so the loader binds the same materials and chunks it the same
// way, drawn only between the detail and mass-box distances.
//
// `roads` + `roadClearance` (device: "buildings overlapping sidewalks and poking
// out onto the street"): when given, every building box is additionally kept at
// least `roadClearance` from every drawn road's carriageway.
//
// THE ROADS AS THE LOT PASS READS THEM (LotRoadInputs). Two things, and nothing else about the roads:
//   - the road model's streets, each by its id: its centre line, how wide its carriageway and its sidewalk are and
//     its class. A door faces the nearest one a building may front; a lot's paving reaches out to its sidewalk.
//   - the drawn deck (RoadDeckField): the asphalt as built. What keeps buildings, pads and trees off the road, and
//     what says a lot lies under a freeway, asks it.
// Both are copied numbers and a built product: this is a look-up made from the road model on request (never saved,
// holding no fact of its own). A host makes it with roads::lanes::lotRoadInputs (lots_producer.h).
struct LotRoad {
    std::string id;            // the road model's street id; for a stretch of road inside a junction, the junction's id
    std::vector<Vec2> line;    // its centre line
    // each point's station along its road's spine, as the road model states it (RoadModel::lineStations); a hand-made
    // road's are its lengths from the first point (lotRoadsFromLines)
    std::vector<Real> stations;
    bool insideJunction = false;   // a stretch of road inside a junction (`id` is the junction's): no street to front
    // where its sidewalks run, as stations: from the kerb end at its first junction to the one at its last (the model's
    // kerbEndStation; the street's own ends where it meets no junction). A path ending past them lands at the kerb end.
    // NaN: not known (a hand-made road), and nothing is moved.
    Real sidewalkFrom = std::numeric_limits<Real>::quiet_NaN(), sidewalkTo = std::numeric_limits<Real>::quiet_NaN();
    Real halfWidth = 0;      // from the centre line to the carriageway's edge (travel lanes and shoulder)
    Real sidewalk = 0;         // the sidewalk's width beyond that edge (0: none)
    RoadClass klass = RoadClass::Local;
    // Buildings may face it: the road model section's `frontage`, its class's (ADR-0515). A hand-made road's
    // (lotRoadSegment) is a freeway's or a ramp's "none", any other's "both", as the classes' rows say.
    bool frontage = true;
    // Carried over the ground on a bridge here: no one's front door (Glenn, 2026-09-30: "assuming the city road
    // is on the ground in front of the house"). The road model does not state this of a street yet, so a level's
    // roads all say false (lotRoadInputs); a hand-made scene may say it.
    bool overGround = false;
};
struct LotRoadInputs {
    std::vector<LotRoad> roads;
    std::shared_ptr<const RoadDeckField> deck;   // the drawn deck, its index built (null: no keeping off)
};
// For a test or a hand-made scene with no road build: the roads as given, and a deck drawn from the same lines at the
// same half widths (flat, at height 0).
LotRoadInputs lotRoadsFromLines(std::vector<LotRoad> roads);
// WHERE THE LOTS' PATHS LAND (ADR-0476): the step growLotBuildings ends with, once every lot stands. Each lot's drawn
// paths (LotBuilding::walkways) get an id ("lot<8 hex of its site>.p<k>", ADR-0503), a height per point (`ground`; none: the lot's groundY) and
// both ends stated, looked up once: another path's end or middle, else the street a building may front nearest within
// reach (its station and kerb, by the road model's one rule), else a dead end. A door on a path states it in its
// frontage's walkway slot. What landed where, counted:
struct LotPathCounts {
    int walkways = 0, dropped = 0, onWalkway = 0, onStreet = 0, deadEnds = 0, insideJunction = 0, crossCarriageway = 0;
    int doorsOnWalkway = 0;
    int heldToKerbEnd = 0;   // street ends past the sidewalk's kerb end, stated at it (within reach)
    int pastKerbEnd = 0;     // ...too far past it: dead ends
};
LotPathCounts stateLotPaths(std::vector<LotBuilding>& lots, const LotRoadInputs* roads, const std::function<Real(Real, Real)>& ground);
// One straight road from a to b, for a test or a hand-made scene.
LotRoad lotRoadSegment(const Vec2& a, const Vec2& b, Real halfWidth, RoadClass klass = RoadClass::Local, Real sidewalk = 0);
// A building's graded pad: its plan dilated by `apron` (the foundation ring and entrance steps sit just
// outside the plan) as a flat TerrainFlatten at groundY with the given feather. One derivation for the
// loader and every audit — a pad that is built one way and checked another is not checked.
TerrainFlatten lotPadFlatten(const LotBuilding& lb, double apron = 2.2, double falloff = 5.0);

std::vector<LotBuilding> growLotBuildings(const std::vector<Poly2>& blocks,
                                          const LotParams& params,
                                          LotPlanDebug* debug = nullptr,
                                          std::vector<RenderMesh>* outParts = nullptr,
                                          const LotRoadInputs* roads = nullptr,
                                          Real roadClearance = 0.0,
                                          std::vector<RenderMesh>* outFlatParts = nullptr,
                                          std::vector<TerrainFlatten>* outGrade = nullptr);

// What a city's grow hands its host (engine::growCity): the buildings, the plan, the meshes.
struct NetLotResult {
    std::vector<LotBuilding> lots;
    LotPlanDebug plan;               // blocks + lots, for debug overlays
    std::vector<RenderMesh> parts;   // grown geometry merged by PartId
    std::vector<RenderMesh> flatParts;   // the LOD1 twin of `parts` (R2)
    // Block grades/terraces, computed BETWEEN parcelling and building growth
    // so every building's pad plane is sampled off the TERRACED ground it
    // will actually stand on (the old order graded after the buildings were
    // meshed — pads froze pre-terrace heights and hillside houses sat metres
    // under the bands: "buried to the eaves"). The host stamps these into the
    // terrain INSTEAD of re-deriving them.
    std::vector<TerrainFlatten> gradeFlatten;
};
// The mass box for one lot (metropolis-scale-plan P1.2): the building's oriented box, ground to roof, four walls + a roof
// cap. The far city stands in for a lot with it only where there is no grown building to outline (appendLotShape below);
// RT_FAR_SHAPES=0 draws every lot so. Appends to `out` (one mesh per render cell).
// The distant tier's window grid: a cell is one bay by one storey, and the
// lit-window emissive map the loader bakes repeats every kMassBoxTile cells
// (its first cell is always dark, for the roof cap).
constexpr Real kMassBoxCell = 3.2;
constexpr int kMassBoxTile = 8;
void appendLotMassBox(RenderMesh& out, const LotBuilding& lot,
                      const Vec3& sideColor, const Vec3& roofColor,
                      Real bottomY = std::numeric_limits<Real>::quiet_NaN());

// What of `mesh` no outline stands for (ADR-0808): its triangles whose middle is over none of `plans`, nor within `margin`
// metres of one -- a yard's fence, a car park's lamp poles, a depot's shed, that share their parts with the buildings.
RenderMesh outsidePlans(const RenderMesh& mesh, const std::vector<Poly2>& plans, Real margin);
// The plans of the buildings appendLotShape draws for `lot`; its own plan where it has none grown (the box).
void appendLotPlans(std::vector<Poly2>& plans, const LotBuilding& lot);

// THE SAME LOT BY ITS REAL OUTLINE (ADR-0800): each of its buildings grown again as FacadeDetail::Shape from the plan and
// parameters it was grown from, so its steps, roof and spire are the near building's own. Glass goes to `glass`, the rest
// to `masonry`, in the colours the near parts wear; walls carry the window grid above, everything else its dark cell.
// `bottomY` as above. False, and nothing appended, for a lot with no grown building: it keeps the box.
bool appendLotShape(RenderMesh& masonry, RenderMesh& glass, const LotBuilding& lot,
                    Real bottomY = std::numeric_limits<Real>::quiet_NaN(), FacadeDetail detail = FacadeDetail::Shape);

// WHAT PICTURES OF THE FAR CITY WOULD COST (docs/far-buildings-plan.md, step 1): the shapes' triangles, and the texels
// of each one's walls and roofs at `texel` metres -- all of them, and once for each building that is its own (two of the
// same outline, size, style and seed would share theirs).
struct FarCityCount {
    std::size_t buildings = 0, distinct = 0, triangles = 0, boxTriangles = 0, mostTriangles = 0;
    double texels = 0, distinctTexels = 0;
    std::string mostRecipe;   // the building with the most triangles
};
FarCityCount countFarCity(const std::vector<LotBuilding>& lots, double texel);

// A MULTI-STOREY GARAGE is rolled only where its layout holds at least this many stalls (ADR-0736) [~ estimate: two
// surface car parks' worth]
constexpr std::size_t kGarageFewestStalls = 40;
// A SURFACE CAR PARK'S SIZES (sculptCarPark; the loader reads the aisles to steer cars to and from its stalls,
// ADR-0732): a stall 2.7 x 5 m (Glenn, 2026-12-18: "those stalls need to be a bit wider"; the big-box lots' 2.7 m), its
// aisles 6 m (a wider bay needs less aisle to swing into; UK guidance pairs 6 m with a 2.4 m bay), the cross aisle along
// the street edge the same. (Measured: 5.5 m stalls or a 7 m aisle and no downtown lot left unbuilt is deep enough
// for one row -- test lots_that_do_not_build_get_a_use.)
constexpr Real kCarParkStallW = 2.7, kCarParkStallL = 5.0, kCarParkAisle = 6.0;

// THE PARKING LOT'S STALLS (a big box's or a mall's lot, as sculptParking stripes it): each stall's centre and the
// way a car parked nose-in faces, height left 0 (the lot's plate). `facing`: the store's faceDir (the lot's frame
// is v = -facing, inward from the street). `portal` / `out`: the lot's way in, the middle of its street edge.
std::vector<ParkingStall> surfaceStallsOf(const Poly2& lotP, Vec2 facing, Vec2* portal = nullptr, Vec2* out = nullptr);

}  // namespace engine

#endif
