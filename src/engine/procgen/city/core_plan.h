#ifndef ENGINE_PROCGEN_CITY_CORE_PLAN_H
#define ENGINE_PROCGEN_CITY_CORE_PLAN_H

// THE CORE (skyscrapers v2 M5, ADR-0086 point 12): a tall building's vertical
// circulation — a bank of elevator hoistways flanked by two enclosed dog-leg
// stairwells — as pure geometry from the plan, the mass stack and the params,
// so the exterior grow (the ground ceiling's shaft holes), the streamed
// interior (walls, flights, landings, colliders) and the runtime (the
// elevator cab, the hoistway doors) all derive the SAME core by construction.
//
// The core is a rectangle seated at the centre of the TOP tier (the smallest
// plan, which every tier below contains), its door wall facing the entrance:
//
//        v (into the core, away from the lobby)
//        ^  +-------+----+----+----+-------+
//        |  | stair | ho | is | tw | stair |   hoistways 2.4 x 2.6
//        |  |  A    | ay |  s |    |  B    |   stairs   2.6 x (1.5 + run + 1.5)
//        |  |       |----service----|       |   service  the closed block behind
//        |  +--=----+-=--+-=--+-=--+----=--+
//        +----------------------------------> u (along the bank)
//                 = doors, all in the v = 0 wall, facing the lobby
//
// Every shaft is a hole in every slab. A stair is two flights of 1.2 m
// either side of a 0.2 m spine wall: flight A climbs away from the door to a
// half landing at the far end, flight B climbs back to the next floor's
// landing at the door (riser <= 0.20, tread 0.26). The ground storey's
// taller flight sizes the shaft; upper storeys get a longer half landing.
// Walls are 0.15 m thick (two skins; the skin between two shafts is drawn
// once). The service block has no door.

#include "polygon.h"
#include "site_plan.h"       // SiteFrame
#include "shape_grammar.h"   // MassTier, StoreyPlan, BuildingParams, RenderMesh
#include <cstddef>
#include <vector>

namespace engine {

// One shaft of the core. `frame.origin` is the shaft's door-wall left corner;
// u runs along the door wall, v into the shaft. The door (when doorWidth > 0)
// sits in the v = 0 wall, centred at `doorX`, on every storey.
struct CoreShaft {
    SiteFrame frame;
    Real width = 0;        // along u
    Real depth = 0;        // along v
    Real doorX = 0;
    Real doorWidth = 0;    // 0 = no door (the service block)
    Real doorHeight = 2.1;
    int block = 0;         // the CorePlan block it stands in
    Poly2 rect() const;                                        // world XZ, CCW
    Vec2 doorFoot() const { return frame.toWorld({doorX, 0}); }
    Vec2 doorNormal() const { return frame.v * -1.0; }         // out of the shaft
    Vec3 at(Real u, Real v, Real y) const {
        const Vec2 w = frame.toWorld({u, v});
        return {w.x, y, w.y};
    }
};

struct CoreStair {
    CoreShaft shaft;
    Real flightWidth = 1.2;
    Real spine = 0.2;      // the wall between the two flights
    Real landing = 1.5;    // the floor landing's depth (v in [0, landing])
    Real tread = 0.26;
};

// A BLOCK: shafts standing together inside one outer ring, their doors in its v = 0 wall -- the whole core, or (the
// circulation layouts that place them apart, circulation.h) a stairwell on its own, a bank of lifts on its own. Every
// block gets the corridor ring round it on the floors.
struct CoreBlock {
    SiteFrame frame;                 // u along the door wall, v away from it
    Real length = 0, depth = 0;      // along u / v
    Poly2 rect() const;              // world XZ, CCW
};

struct CorePlan {
    bool valid = false;
    SiteFrame frame;                 // u along the bank, v away from the lobby -- blocks[0]'s, the lifts' block
    Real length = 0, depth = 0;      // along u / v
    std::vector<CoreShaft> hoistways;
    std::vector<CoreStair> stairs;   // two, at the bank's ends (or wherever the layout put them)
    std::vector<CoreShaft> services; // the closed blocks behind the hoistways, one per bank row deep enough
    std::vector<CoreBlock> blocks;   // [0] the lifts' block (the lobby faces it); one block = the classic core
    Poly2 rect() const;              // blocks[0], world XZ, CCW
    std::vector<CoreBlock> allBlocks() const;   // `blocks`, or the one frame/length/depth block when it is empty
    std::vector<Poly2> rects() const;   // every block of allBlocks: what a floor plans round
};

// Hoistways by height: 1 up to 8 floors, 2 to 20, 3 to 40, 4 beyond.
int hoistwaysFor(int floors);
// Risers in one half flight (riser <= 0.20) and its horizontal run.
int halfFlightRisers(Real storeyHeight);
Real halfFlightRun(Real storeyHeight, Real tread = 0.26);
// The core policy: `params.core` 0 = auto (four floors and up), 1 = never,
// 2 = always (a Lua override).
bool wantsCore(const BuildingParams& params);

// The core for a plan and its tiers (massStack), the door wall facing the
// entrance edge. `valid` is false when no bank — down to one hoistway, in
// either orientation — fits inside every tier with a 2.2 m corridor around
// it; the building then keeps the straight stair of ADR-0080 (or no stair).
CorePlan corePlan(const Poly2& plan, const std::vector<MassTier>& tiers,
                  const BuildingParams& params, std::size_t entranceEdge);
// wantsCore ? corePlan(plan, massStack(plan, params), ...) : invalid — the
// one call the grammar, the lot pass and the runtime share.
CorePlan coreFor(const Poly2& plan, const BuildingParams& params, std::size_t entranceEdge);

// The holes every slab (and the ground ceiling) carries: hoistways + stairs.
std::vector<Poly2> coreSlabHoles(const CorePlan& core);

// One storey's share of the core: shaft walls with their doors, the two
// flights, the half landing and (for storeys above ground) the floor landing,
// the spine wall and the soffits. `drywall` takes the painted walls (the
// Interior part), `floor` the landings (the floor finish), `stair` the treads,
// risers and soffits (the stair finish). `colliderOut` receives everything a
// walker touches. `flightsUp` is false on the top storey (nowhere to climb);
// `landing` is false on the ground storey (the ground slab is already there).
struct CoreMeshes {
    RenderMesh drywall;
    RenderMesh floor;
    RenderMesh stair;
    RenderMesh shell;   // the bulkhead's outside faces (the Trim part): what the roof sees
    RenderMesh lid;     // ...and its top (the Roof part)
};
void emitCoreStorey(CoreMeshes& out, RenderMesh* colliderOut, const CorePlan& core,
                    const StoreyPlan& sp, Real baseY, const BuildingParams& params,
                    bool flightsUp, bool landing, bool walls = true);

// THE ROOF EXIT (architectural toolkit, issue #105, step 1 -- Glenn, 2026-10-15: "a real building that is fully
// accessible ... be able to exit out on the roof"): both stairs climb one more storey, from the top floor through
// the roof slab onto the deck, inside a BULKHEAD -- the core's overrun standing on the roof over the whole core
// rectangle, `kBulkheadH` tall and lidded, each stair's door in its front wall opening straight onto the deck. The
// hoistways stay capped by the roof slab (their overrun is the empty room behind the stairs). The crown's painted
// "roof access" box is gone where a core stands: the bulkhead IS the roof access.
constexpr Real kBulkheadH = 2.9;
// Whether this building's core reaches the roof: a flat roof, an open doorway (the building is enterable) and a
// core that fits. The exterior grow, the streamed interior and the collider all ask this one question.
bool coreReachesRoof(const BuildingParams& params);
// The bulkheads' footprints on the roof, each block with a stair in it grown by `grow` (the roof plant's keep-out).
std::vector<Poly2> coreBulkheads(const CorePlan& core, Real grow);
// The roof slab's holes: the stairs' shafts (the top flights rise through them).
std::vector<Poly2> coreRoofHoles(const CorePlan& core);
// A setback deck's holes: every shaft of the core -- the stairs AND the hoistways -- where the core climbs on
// through the deck. A collider that caps a deck across the whole plan puts a plane through the shafts (Glenn's
// walk of toolkit_lab, 2026-10-15: "the elevator threw me off before it got to my floor").
std::vector<Poly2> coreDeckHoles(const CorePlan& core);
// The bulkhead on the deck at `deckY` (world): the outer ring with the stair doors only, the lid, the stairs' shaft
// skins inside it, and each stair's roof landing with the well guarded. `walls` false emits colliders only (the
// exterior mesh carries the walls, as emitCoreShaftWalls does for the storeys).
void emitCoreBulkhead(CoreMeshes& out, RenderMesh* colliderOut, const CorePlan& core, Real deckY,
                      const BuildingParams& params, bool walls);

// The shaft WALLS alone (inner and outer skins, the doors with their reveals)
// for one storey: the PERMANENT half of the core. The exterior grow emits
// them for every storey (growPlanBuilding, Full detail), so the shafts read
// enclosed from the lobby, from a stairwell looking down and from a riding
// cab whatever storeys the interior has streamed — Glenn's walk
// (2026-09-14): "sides disappear", "gaps around the stairwell and
// elevators", "the elevator door disappears and I can see the non-interior
// as we go up". emitCoreStorey with `walls` false then adds their colliders
// only, for the storeys it streams.
void emitCoreShaftWalls(CoreMeshes& out, RenderMesh* colliderOut, const CorePlan& core,
                        const StoreyPlan& sp, Real baseY, const BuildingParams& params);

}  // namespace engine

#endif
