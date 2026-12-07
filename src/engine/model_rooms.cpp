// A model's own rooms (ADR-0652). See model_rooms.h.
#include "model_rooms.h"

#include "lights/light_board.h"
#include "model_motion.h"
#include "procgen/proc_model.h"

#include <cmath>

namespace engine {

bool ModelRoomBox::holds(const Vec3& p, double margin) const {
    const Vec2 d(p.x - centre.x, p.z - centre.y);
    const Vec2 v(-u.y, u.x);
    return std::abs(dot(d, u)) <= halfU + margin && std::abs(dot(d, v)) <= halfV + margin && p.y >= floorY - margin &&
           p.y <= ceilY + margin;
}

std::vector<std::string> modelRoomMarkers(const ProcModel& model) {
    std::vector<std::string> out;
    for (const ProcNode& n : model.nodes)
        for (const ProcMarker& mk : n.markers)
            if (mk.role == "room" && mk.box.x > 0 && mk.box.y > 0 && mk.box.z > 0) out.push_back(mk.name);
    return out;
}

std::vector<ModelRoomBox> modelRoomsOf(World& world, Entity instance) {
    std::vector<ModelRoomBox> out;
    const ModelRooms* rooms = world.get<ModelRooms>(instance);
    const ModelInstance* mi = world.get<ModelInstance>(instance);
    if (rooms == nullptr || mi == nullptr || mi->model == nullptr) return out;
    for (const std::string& name : rooms->markers) {
        const ProcMarker* mk = mi->model->findMarker(name);
        Vec3 at;
        Quat turn;
        if (mk == nullptr || !modelMarkerWorld(world, instance, name, at, turn)) continue;
        // (a room stands upright: its plan axis is the marker's x laid flat; a tilted marker's box is its plan's)
        const Vec3 x = turn.rotate(Vec3(1, 0, 0));
        const double len = std::sqrt(x.x * x.x + x.z * x.z);
        ModelRoomBox b;
        b.centre = Vec2(at.x, at.z);
        b.u = len > 1e-9 ? Vec2(x.x / len, x.z / len) : Vec2(1, 0);
        b.halfU = 0.5 * mk->box.x;
        b.halfV = 0.5 * mk->box.z;
        b.floorY = at.y;
        b.ceilY = at.y + mk->box.y;
        out.push_back(b);
    }
    return out;
}

bool modelRoomAt(World& world, const Vec3& p, Entity& instance, int& room, ModelRoomBox* box) {
    bool found = false;
    world.each<ModelRooms>([&](Entity e, ModelRooms&) {
        if (found) return;
        const std::vector<ModelRoomBox> boxes = modelRoomsOf(world, e);
        for (std::size_t i = 0; i < boxes.size(); ++i)
            if (boxes[i].holds(p)) {
                instance = e;
                room = static_cast<int>(i);
                if (box != nullptr) *box = boxes[i];
                found = true;
                return;
            }
    });
    return found;
}

void holdLightToRoom(const ModelRoomBox& box, LightCandidate& c) {
    c.roomBox = true;
    c.boxCx = static_cast<float>(box.centre.x);
    c.boxCz = static_cast<float>(box.centre.y);
    c.boxUx = static_cast<float>(box.u.x);
    c.boxUz = static_cast<float>(box.u.y);
    c.boxHalfU = static_cast<float>(box.halfU);
    c.boxHalfV = static_cast<float>(box.halfV);
    c.boxFloorY = static_cast<float>(box.floorY);
    c.boxCeilY = static_cast<float>(box.ceilY);
}

}  // namespace engine
