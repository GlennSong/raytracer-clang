#ifndef RAYTRACER_ENGINE_MODEL_ROOMS_H
#define RAYTRACER_ENGINE_MODEL_ROOMS_H

// A MODEL'S OWN ROOMS (ADR-0652). A building's rooms come from the floor planner; a model may declare rooms of its own:
// a marker of role "room" with a box (`size = { w, h, d }`) is one, the box standing on the marker's point, centred
// across its x and z and rising h up its y. A stamped copy of such a model (a level's Cornell box, a shed, a kiosk)
// then has rooms the light systems treat as any building's:
//   - the light probes: while the camera is in one, its model's rooms each get a room grid (ProbeSystem, the same
//     roomGrids table the planner's rooms fill, and the same lookup on the GPU: giRoomGridAt);
//   - the lamps: a lamp of the copy's (prefabs.lua `lights`, a use's `light`) standing in one of its rooms is kept to
//     that room's box, as a ceiling fitting is to its room (ADR-0365);
//   - its surfaces: a material with `indoor = true` is FLAG_INDOOR (the room's own walls, floor and things; the
//     model's outside skin stays outdoor).
// No kind is named here: any model with a room marker is a model with a room.

#include "components.h"
#include "world.h"

#include <string>
#include <vector>

namespace engine {

struct LightCandidate;
struct ProcModel;

// On a stamped prefab whose model has rooms: their markers' names (stampPrefab adds it).
struct ModelRooms {
    std::vector<std::string> markers;
};

// One room in the world: its plan box (middle, long-or-not axis u, half sizes along u and across it) and its floor and
// ceiling. The same box a room grid fills (lights/room_grids.h boxRoomGrid).
struct ModelRoomBox {
    Vec2 centre, u{1, 0};
    double halfU = 0, halfV = 0;
    double floorY = 0, ceilY = 0;
    // whether p is in the box (grown by `margin` metres on every side)
    bool holds(const Vec3& p, double margin = 0.0) const;
};

// The names of `model`'s room markers (role "room" with a box), in the model's order.
std::vector<std::string> modelRoomMarkers(const ProcModel& model);
// Where the rooms of the copy `instance` are now (its ModelRooms through its place and pose); none without them.
std::vector<ModelRoomBox> modelRoomsOf(World& world, Entity instance);
// The copy and the room of it holding p, if any (the first found); false when none does.
bool modelRoomAt(World& world, const Vec3& p, Entity& instance, int& room, ModelRoomBox* box = nullptr);
// Keep light candidate `c` to `box` (LightCandidate::roomBox: lit only inside it, ADR-0365).
void holdLightToRoom(const ModelRoomBox& box, LightCandidate& c);

}  // namespace engine

#endif
