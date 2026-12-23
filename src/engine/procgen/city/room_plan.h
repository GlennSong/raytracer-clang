#ifndef ENGINE_PROCGEN_CITY_ROOM_PLAN_H
#define ENGINE_PROCGEN_CITY_ROOM_PLAN_H

// ROOMS (skyscrapers v2 M7, Glenn 2026-09-15). A storey's floor plate is
// divided by ONE of two topologies, chosen by the plate itself:
//
//   RING         a deep plate: rooms line the outside walls, the middle
//                stays open. Offices behind a curtain wall (glass fronts),
//                apartments behind masonry (drywall).
//   WHOLE FLOOR  a plate too small for a ring — a house, a cottage, one
//                rowhouse unit: the floor IS one dwelling. A hall crosses
//                it, picked up at the stair, with rooms either side and a
//                door from each into the hall.
//
//       RING                          WHOLE FLOOR
//   +---------------+             +--------------------+
//   | r | r | r | r |             | bed  | bed  | bath |
//   |---+-------+---|             |---=------=---------|   = doorways
//   | r |  open | r |             |  hall, with stair  |
//   |---+-------+---|             |------=-------=-----|
//   | r | r | r | r |             | living    | kitchen|
//   +---------------+             +--------------------+
//
// Two bands of a ring can only ever meet on a SHALLOW plate, and a shallow
// plate is a house — so the topology rule is also the overlap guard. A
// 10 x 8 m plate used to grow its rooms straight through each other
// (rooms_do_not_overlap_on_a_house_sized_plate); the ring now caps its band
// depth as well, so the invariant holds whatever the plate.
//
// Ring room widths group the facade's window bays (the same bay rule the
// facade layout uses), so a partition lands on a pier or a mullion, never
// across a pane. Pure in (storey plan, params, core, storey) like the core,
// so the streamed interior grows the same rooms every time.

#include "polygon.h"
#include "core_plan.h"
#include "shape_grammar.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace engine {

// How a storey's plate is divided.
enum class PlateTopology : uint8_t {
    Ring,        // rooms around an open middle (offices, flats)
    WholeFloor,  // the whole plate is one dwelling (houses, rowhouse units)
    Apartments,  // whole apartments off a corridor round the core (residential towers, buildings B)
};

// What a room is FOR. The ring names its rooms by use only; the whole floor
// names them properly, which is what furniture and lighting read later.
// OpenPlan, Meeting, Kitchenette: the office floor's zones (buildings C). An OpenPlan room is a zone, not a room:
// it has no walls of its own and overlaps the rooms set into it (the corner offices, the meeting rooms).
// Shop: a ground-floor shop unit (Room::style its trade: 0 cafe, 1 grocery, 2 boutique, 3 bookshop, 4 electronics,
// 5 pharmacy, 6 bakery).
// Classroom .. Dorm: the university campus (campusPlan): a classroom, a tiered lecture hall, a teaching lab, the
// library's reading room and its stacks, a residence hall's two-bed room.
// DeskRow: an office floor too shallow for rooms (a setback tier round its base's core): desks along the glass.
// Lounge: the same strip in a residential tower: the residents' lounge, sofas along the glass; on an office floor, its
// breakout space against the corridor.
// Reception: an office floor's front desk, facing the lifts across the corridor, a screen behind it.
// Gallery: a museum's room: pictures round its walls, display cases down the middle, a bench.
// Ward .. Waiting: the hospital (hospitalPlan): a patients' room (one bed or two), an examination room, the nurses'
// station facing the lifts, the entrance lobby's waiting area with its information desk.
// Nave .. Chamber: the civic halls (hallPlan, campusPlan): a church's nave, a cinema's foyer and its auditoriums, a
// market hall's floor of stalls, a police cell, a courtroom, a council chamber, a fire station's engine bay and the
// floor one engine stands on (Apparatus: kept clear, furnished by nothing -- a loading bay's strip and a stair's flight
// too), a factory's shop floor, a warehouse's racked floor; a hotel's lobby (its reception, its lounge).
// CopyRoom .. WaterCooler: the zoned office floor's points (floor_zones.h): a copy room by the core, a row of phone
// booths, a water cooler's corner with a high table to stand at.
enum class RoomKind : uint8_t { Office, Flat, Hall, Living, Kitchen, Bath, Bed, Closet, OpenPlan, Meeting, Kitchenette,
                                Shop, Classroom, Lecture, Lab, Reading, Stacks, Dorm, DeskRow, Lounge, Reception, Gallery,
                                Ward, Exam, NurseStation, Waiting,
                                Nave, Foyer, Auditorium, Market, Cell, Courtroom, Chamber, EngineBay, Apparatus,
                                ShopFloor, Warehouse, HotelLobby,
                                CopyRoom, PhoneBooths, WaterCooler,
                                SalesFloor, CashDesk, FittingRooms, Stockroom,   // a department store's (floor_programs.lua)
                                HotelRoom, HotelSuite, LinenRoom,                // a hotel's
                                Garage };                                        // a house's (ADR-0731)
constexpr RoomKind kLastRoomKind = RoomKind::Garage;

struct RoomWall {
    Vec2 a, b;           // world XZ, the wall's centre line
    Real doorAt = -1;    // parameter along a->b of a doorway's centre; < 0 = none
    bool glass = false;  // an office front: clear glass instead of drywall
    bool accent = false; // this wall wears the building's interior finish
    // A FACE OF ITS OWN (a shop's room, trades.h tradeInterior): its paint and a panelled band up to dadoH, on side
    // A (right of a->b) or B; unset faces take the floor's paint.
    struct Face { bool set = false; Vec3 paint; Real dadoH = 0; Vec3 dado; };
    Face faceA, faceB;
};

// WALL FINISHES (Glenn, 2026-09-15: "do something more interesting with the
// walls... what about architectural styles and keeping them the same inside
// and out"). One wall in a room wears the finish; the rest are the field
// colour. Slats and panelling stand PROUD of the wall face, so the wall
// itself is unchanged and nothing z-fights.
enum class WallFinishKind : uint8_t {
    Paint,     // nothing but the field colour
    Accent,    // the whole wall in a saturated colour (postmodern colour block)
    Slats,     // vertical timber battens: 45 mm wide, 25 mm proud, 90 mm pitch
    Wainscot,  // a dado band with a rail on top (tile, lacquer or painted timber)
    Masonry,   // the wall itself in brick or board-formed concrete
};

struct WallFinish {
    WallFinishKind kind = WallFinishKind::Paint;
    Vec3 base{0.87, 0.85, 0.80};    // the field colour every other wall takes
    Vec3 accent{0.45, 0.35, 0.28};  // slats, dado, brick, colour block
    PartId part = PartId::Interior; // the part the finish geometry rides
    Real bandH = 0.9;               // dado height (m)
};

// The interior finish a building's OWN FACADE implies. The style a recipe
// dressed the building with is not stored anywhere (architect.cpp `dress`
// applies it and drops it), but the wall part, the curtain-wall flag and the
// window head are its fingerprint — so the inside follows the outside
// without a new field, a cache version or a city regrow:
//
//   concrete            brutalist    board-formed concrete, monochrome
//   brick / dark brick  loft         one exposed brick wall
//   stucco + round head spanish      white plaster over a talavera tile dado
//   stucco + flat head  deco         tall lacquer dado, pale plaster above
//   painted siding      craftsman    painted timber wainscot with a rail
//   metal               industrial   dark timber slats
//   curtain wall        modern       walnut slat wall against white
//   anything else       postmodern   a colour-block accent wall
WallFinish interiorFinishFor(const BuildingParams& params);

struct Room {
    Poly2 rect;          // world XZ, CCW -- four corners, or a CURVED room's polygon (the chords of an arc outside, the
                         // offset arc inside; the ring's corner office on a rounded plan)
    std::size_t edge = 0;   // the plan edge it sits against (ring only)
    RoomKind kind = RoomKind::Office;
    uint8_t style = 0;      // a shop's trade
    Poly2 frame;         // a curved room's rectangle for the furniture: inside the polygon, along the arc's chord
    // WHICH HOME on its storey it is a room of (a flat's rooms share one number; 0: not known -- on a floor that is
    // one dwelling, every room is the one home). The furniture reads it to tell a home's bedrooms from its
    // neighbour's: the smaller of two is a child's room (furniture.cpp).
    uint16_t home = 0;
    // ITS OWN FIT-OUT (floor_zones.h RoomFinish: per-side paint, its lights, its furniture program): an index into
    // FloorProgramBook::global()'s finishes, -1 none (the floor's paint, its kind's lights and furniture)
    int16_t finish = -1;
    // A ZONE OF AN OPEN FLOOR (floor_zones.cpp, a rule not `enclosed`): no walls of its own, one space with the open
    // floor beside it. Its light probes are the storey's open space's (lights/room_grids.h).
    bool open = false;
};

// AN OPENING IN AN OUTSIDE WALL (Glenn, 2026-10-13: "a tv sitting in front of the front doorway ... a shelf in a store
// blocking the front entrance"; "a picture or mirror shouldn't be placed over a window but a desk or sofa could"): a
// window or a door the facade cuts, as its span a->b along the inner face of the wall (world XZ) and its sill and head
// above the storey floor. The facade's own layout fills these in (growInterior), so the furniture sees the same doors
// and windows the walls are cut with; the room planner never makes them.
struct WallOpening {
    Vec2 a, b;
    Real sill = 0, head = 0;
    bool door = false;   // the street door, a shop's own door, the back door: kept clear to walk in through
};

struct RoomPlan {
    PlateTopology topology = PlateTopology::Ring;
    bool office = false;
    WallFinish finish;              // what an accent wall on this storey wears
    std::vector<Room> rooms;
    std::vector<RoomWall> walls;
    std::vector<WallOpening> openings;   // the outside walls' doors and windows (empty: none known)
    std::vector<Vec2> posts;             // the frame's posts standing in the rooms (facade_kit.h): floor nothing else takes
};

// Which topology a plate takes. A plate with a core, or behind a curtain
// wall, is always a ring; a masonry plate whose short side is under
// kWholeFloorShortSide is one dwelling per floor.
PlateTopology plateTopologyFor(const Poly2& storeyPlan, const BuildingParams& params,
                               const CorePlan& core);

// The rooms of one storey. `inset` is the interior wall inset (the inner
// face of the exterior wall), `blankEdge` an edge to leave alone (the
// straight stair's), npos for none. `stairWell` is that stair's well, where
// the hall is picked up; `entranceEdge` keeps a partition off the front
// door. In RING topology storey 0 (the lobby) gets no rooms; in WHOLE FLOOR
// it does, because the ground floor of a house is where you live. `storeyUse` (storeyUseOf: a tower's store or
// restaurant floor) names the floor program this storey takes over the building's own use.
RoomPlan roomPlan(const Poly2& storeyPlan, const BuildingParams& params, const CorePlan& core,
                  std::size_t blankEdge, Real inset, int storey,
                  const Poly2& stairWell = Poly2{},
                  std::size_t entranceEdge = static_cast<std::size_t>(-1),
                  const Vec2& stairFoot = Vec2(1e30, 1e30),
                  const std::string& storeyUse = std::string());

// ONE STOREY'S ROOMS as growInterior plans them, and the SPACE GRAPH reads them (space_graph.h, issue #105): a
// mall's levels, a big box's floor, the ground storey's shops, else the room planner's ring / flats / apartments
// (roomPlan above; a tower's department-store and restaurant floors as storeyUseOf says). Empty on a mechanical storey
// (no partitions). With the storey's own circulation where its plan has it: a mall's atria (the slab's holes, the
// upper level), its escalators (feet on the lower level, rising `escalatorRun` along `dir` one storey) and its glass
// lift. `plan` is the building's CCW plan; `storeys` its storey stack; `core` its core (invalid: none); `runs` the
// straight stair's runs (stairRuns); the entrance edge as entranceEdgeFor gives it.
struct StoreyRooms {
    RoomPlan rp;
    std::vector<Poly2> holes;
    struct Escalator { Vec2 foot, dir; bool up; };
    std::vector<Escalator> escalators;
    Real escalatorRun = 0;
    bool lift = false;
    Vec2 liftAt, liftDir;
};
StoreyRooms storeyRooms(const Poly2& plan, const BuildingParams& params, Real baseY,
                        const std::vector<StoreyPlan>& storeys, int storey, const CorePlan& core,
                        const std::vector<StairRun>& runs, std::size_t entranceEdge);

// A TRANSFER FLOOR'S LOUNGE (issue #105, the stair runs): the open storey between the stair that came up and the
// stair that goes on, furnished as a lounge -- sofas along the glass on every edge but the two the stairs hug,
// every strip clear of both wells (`keepOut`). No walls: the floor stays open.
RoomPlan transferLoungePlan(const Poly2& storeyPlan, const BuildingParams& params, Real inset, int storey,
                            const std::vector<Poly2>& keepOut, const std::vector<std::size_t>& blankEdges);

// WALKABILITY (Glenn, 2026-09-15: "it might help if there's an algorithm to
// determine if the entire floor is walkable which could be used for
// validation, and if not the entire interior needs to be rebuilt"). A coarse
// grid over the plate with the walls stamped in and the doorways left open,
// flooded from `entry`: true when every room is reachable. Walls are
// inflated by the player's radius, so a doorway that a capsule cannot fit
// through counts as closed. roomPlan runs this and simplifies the floor
// until it passes, so a blocked interior is never grown.
// ONE APARTMENT laid out into rooms and walls: the unit x0..x1 along its window wall, from the glass (depth vIn) to
// its front (vFront; D the depth), its front door at xd along it. P maps (along, depth in) to the plan. The front
// wall with its door (frontWall) and a party wall at x1 (partyWallRight) are emitted when asked; a zoned flat
// (floor_zones.cpp) walls its own outline.
void layoutApartment(RoomPlan& rp, std::size_t e, const std::function<Vec2(Real, Real)>& P, Real x0, Real x1,
                     Real vIn, Real vFront, Real D, Real xd, bool partyWallRight, bool frontWall = true);

// FLATS ROUND THE CORE off its lobby (no corridor): the zoned floor's apartment layout for a plate too shallow for a
// corridor round the core (floor_zones.h lobby mode). A rectangular plate square to the core; empty when it does not fit.
RoomPlan wrapFlatsLayout(const Poly2& plate, const CorePlan& core, Real inset, int storey);

// `unreached` (optional): every room it could not reach, by index, rather than stopping at the first.
bool floorIsWalkable(const RoomPlan& rp, const Poly2& storeyPlan, const Vec2& entry,
                     const Poly2& stairWell = Poly2{}, std::vector<std::size_t>* unreached = nullptr);
// ...round several solids (a core's blocks placed apart: each is a hole in the floor, as the stairwell is)
// `reach` (optional): points that must be reached too -- the doors of the stairwells a layout placed apart -- reported
// in `unreached` after the rooms (rooms.size() + i).
bool floorIsWalkable(const RoomPlan& rp, const Poly2& storeyPlan, const Vec2& entry,
                     const std::vector<Poly2>& solids, std::vector<std::size_t>* unreached = nullptr,
                     const std::vector<Vec2>* reach = nullptr);

// The geometry: drywall partitions and fronts (`drywall`), glass fronts
// (`glass`, the GlassClear part), doorways cut with their reveals, every
// wall into `colliderOut`.
struct RoomMeshes {
    RenderMesh drywall;
    RenderMesh glass;
    RenderMesh accent;   // the finish geometry; rides RoomPlan::finish.part
};
void emitRooms(RoomMeshes& out, RenderMesh* colliderOut, const RoomPlan& rp, Real y0, Real h,
               const Vec3& paint);

// The doorway every room front carries.
// AN OPENING THE PLAYER FITS THROUGH (Glenn, 2026-09-17: "the player cannot fit
// through the doorway"). This was 0.9 x 2.05 -- shorter than the 2.2 m capsule
// metro_v2_test ships, so every interior doorway was a duck. Exactly the bug
// fixed in the CORE doors this morning (kDoorH -> human::DOOR_HEIGHT); the room
// doors kept their own literal and were missed.
constexpr Real kRoomDoorW = human::INNER_DOOR_WIDTH;
constexpr Real kRoomDoorH = human::DOOR_HEIGHT;
constexpr Real kRoomWallT = 0.12;
// A WALL'S DOORWAY (RoomWall::doorAt), the one rule its cut, its glass, its collider and its door leaf all read: a
// wall of length L has one when it names a place for it and is long enough, centred where it asked but never
// nearer than 0.3 m to the wall's end.
inline bool wallHasDoorway(Real doorAt, Real L) { return doorAt >= 0 && L > kRoomDoorW + 0.6; }
inline Real doorwayCentre(Real doorAt, Real L) {
    return std::min(std::max(doorAt * L, kRoomDoorW * 0.5 + 0.3), L - kRoomDoorW * 0.5 - 0.3);
}
// A masonry plate narrower than this, with no core, is one dwelling a floor.
constexpr Real kWholeFloorShortSide = 13.0;

}  // namespace engine

#endif
