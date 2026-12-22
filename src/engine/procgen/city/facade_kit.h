#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_FACADE_KIT_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_FACADE_KIT_H

// FACADE KITS (#308): the pieces a building is clad and framed in, as Lua models the grammar places.
//
// The grammar decides WHERE: the bays and their openings (facadeLayout), the storeys, the roof edge, the lines the
// posts and joists stand on. A kit says WHAT stands there: `assets/scripts/facade_kits.lua` lists the kits as data,
// each naming a recipe (a Lua script) for its bay, its crown, its post and its beam. The grammar runs the recipe with
// the place's exact size and lays the result into the building's own parts, so it is baked, lit, drawn at distance and
// streamed like everything else the grammar draws.
//
// A piece is built in the street's own frame: x left to right as seen from outside, y up from the storey's floor,
// z out of the wall, the wall's face at z = 0. Its materials are named for the building part they become
// (kitPartNamed): "brick", "trim", "wall", "metal", "wood", "roof" ...

#include "face.h"
#include "shape_grammar.h"

#include <nlohmann/json.hpp>

#include <string>

namespace engine {

struct FacadeKit {
    std::string name;
    std::string bay, crown, post, beam;   // the recipes (scripts); empty: the grammar's own
    // The openings the layout cuts, so every reader (outside, inside, furniture) sees the same ones:
    Real pier = 1.0;       // the wall between two upper windows (m)
    Real sill = 0.75;      // an upper window's sill over its floor
    Real headDrop = 0.7;   // its head under the storey's top
    Real windowMax = 100;  // the tallest an upper window gets
    Real roundMax = 100;   // the widest a round-headed one gets (its arch rises half its width)
    bool byStorey = true;  // its bays differ from storey to storey (false: only the street's from the rest, so far fewer pieces are built)
    Real shopPier = 0.7;   // the pier between two shopfronts
    // The timber frame inside (joist = 0: none)
    Real joist = 0;        // joist spacing
    Real joistW = 0.08, joistH = 0.24, girderW = 0.26, girderH = 0.36, postW = 0.28;
    Real rowMax = 6.0;     // the widest span between two rows of posts
    bool brickInside = false;    // the outside walls bare brick indoors
    bool plankCeiling = false;   // the ceiling the boards of the floor above
    int floorFinish = -1;        // the floors' finish (floorFinishFor's own list; -1: the building's seed picks)
    bool painted = false;        // the partitions wear `paint` (false: the building's own pick)
    Vec3 paint{0.87, 0.85, 0.80};
    std::string plant;           // the recipe of what stands on the roof (its water tower and its air handlers)
    Vec3 insideColor{0.62, 0.40, 0.31}, plankColor{0.50, 0.34, 0.20}, timberColor{0.42, 0.27, 0.15};
};

// The kit of a recipe (its id; 0: none), and a kit by its id (null: none).
uint8_t facadeKitFor(const std::string& recipe);
const FacadeKit* facadeKit(uint8_t id);

// Where a kit piece stands: its origin and its three axes (unit, right-handed).
struct KitFrame { Vec3 o, x, y, z; };
// A face's frame as the kit sees it: x left to right from OUTSIDE (the face's own h runs the other way).
KitFrame kitFrameOf(const Face& fr, Real xFromLeft = 0);

// Run `recipe` with `args` and lay it into `out`'s parts at `at`: its wood and metal a room's own (`indoors`) or the
// weathered ones outside. False, logged once a recipe, when it fails.
bool appendKitPiece(BuildingMesh& out, const std::string& recipe, const nlohmann::json& args, const KitFrame& at, bool indoors = false);

// One face of one storey in the kit: every bay's piece, its pane, its door's attach point.
struct KitStorey { int storey = 0, storeys = 1; Real mitreLeft = 0, mitreRight = 0; bool full = true; bool clearPanes = false; };

// How far a moulding `z` out from the wall runs past each end of plan edge `e` to meet its neighbour's in a mitre,
// per metre of z: tan(half the corner's turn), as seen from outside (left, right).
void kitMitres(const Poly2& ccwPlan, std::size_t e, Real& left, Real& right);

}  // namespace engine

#endif
