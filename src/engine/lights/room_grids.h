#ifndef RAYTRACER_ENGINE_LIGHTS_ROOM_GRIDS_H
#define RAYTRACER_ENGINE_LIGHTS_ROOM_GRIDS_H

// WHERE A BUILDING'S ROOM PROBES STAND (room-probes plan step 1, ~/.claude/plans/room-probes.md). Light probes --
// points that gather the light arriving from every direction -- placed inside the rooms, so a room's surfaces read only
// their own room's light: one small grid per room the floor planner made (storeyRooms: the same rooms the walls are
// built from), and one per storey for what no walled room covers (corridors, the lobby, landings, an open floor's zones). Each grid fills its room's
// box at about `spacing` apart, the outer probes `inset` in from the walls, the floor and the ceiling; a probe outside
// its room's outline (a curved room), in another room, in the core's shafts or in a stair well is not placed. Pure:
// the renderer's pool and gather (step 2) and the lookup (step 3) take these as they are.

#include "../../rt_math.h"
#include "../procgen/city/polygon.h"   // Poly2, Vec2

#include <vector>

namespace engine {

struct BuildingParams;

// The rules (lights.lua `room_probes`; these are the defaults a missing field takes).
struct RoomGridRules {
    double spacing = 1.25;   // m between probes, about
    double inset = 0.35;     // m the outer probes keep from the walls, the floor and the ceiling
    double ramp = 0.5;       // s a room's probe light takes to come in once gathered, and to go when let go (no pop)
};

struct RoomGrid {
    int storey = 0;
    int room = -1;           // the storey's room it fills (StoreyRooms::rp.rooms), -1 the storey's open space
    Vec2 centre, u{1, 0};    // the box: its middle and its long axis in plan (world XZ) ...
    double halfU = 0, halfV = 0;   // ... its half sizes along u and across it (across: `across()`) ...
    // ACROSS: u turned a quarter left. The grid's third index runs along it, and the shader's lookup
    // (giRoomIrradiance) finds a point's probes by it, so the two must be this one direction (ADR-0654)
    Vec2 across() const { return Vec2(-u.y, u.x); }
    double floorY = 0, ceilY = 0;  // ... and the storey's floor and ceiling (world Y)
    Poly2 outline;                 // the room's own outline (world XZ, CCW); the storey's plan for its open space
    int count[3] = {0, 0, 0};      // probes along u, up, across: the grid the probes were picked from
    std::vector<Vec3> probes;      // the ones placed
    // ...and the whole grid, u outermost, then across, then up (index (i * count[2] + k) * count[1] + j), with which of
    // its points were placed: the renderer keeps the grid whole, so a surface finds its eight probes by index
    std::vector<Vec3> grid;
    std::vector<uint8_t> placed;
};

// The grids of storeys [k0, k1) of the building with ground plan `plan` (world XZ), `params` and base height `baseY`.
std::vector<RoomGrid> roomGrids(const Poly2& plan, const BuildingParams& params, double baseY, int k0, int k1,
                                const RoomGridRules& rules = RoomGridRules{});

// THE GRID OF A ROOM THAT IS ONE BOX (a model's own room, model_rooms.h, ADR-0652): the box with middle `centre`, axis
// `u` (unit, world XZ), half sizes along and across it and its floor and ceiling, filled by the same rules (every probe
// is placed: the room is its box). `room` is the grid's room number; its storey 0.
RoomGrid boxRoomGrid(const Vec2& centre, const Vec2& u, double halfU, double halfV, double floorY, double ceilY, int room,
                     const RoomGridRules& rules = RoomGridRules{});

}  // namespace engine

#endif
