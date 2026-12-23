#include "fire_escape_system.h"

#include "../components.h"
#include "../procgen/city/building_records.h"
#include "../procgen/city/shape_grammar.h"
#include "../mesh_builder.h"
#include "../world.h"
#include "physics_system.h"
#include <vector>

namespace engine {

void syncFireEscapes(PhysicsWorld& world, const CityBuildings& city, const Vec3& pos, std::unordered_map<std::size_t, uint64_t>& bodies) {
    for (std::size_t i = 0; i < city.records.size(); ++i) {
        const BuildingRecord& r = city.records[i];
        if ((!r.params.fireEscape && !r.params.balconies) || r.plan.empty()) continue;
        const Real away = (Vec2(r.plan[0].x, r.plan[0].y) - Vec2(pos.x, pos.z)).length();
        const std::unordered_map<std::size_t, uint64_t>::iterator it = bodies.find(i);
        if (away < FireEscapeSystem::NEAR_M && it == bodies.end()) {
            RenderMesh col = fireEscapeCollider(r.plan, r.params, r.baseY);
            MeshBuilder::append(col, balconyCollider(r.plan, r.params, r.baseY));
            if (col.indices.empty()) { bodies.emplace(i, kNoEscape); continue; }
            std::vector<Vec3> verts;
            verts.reserve(col.vertices.size());
            for (const Vertex& v : col.vertices) verts.push_back(v.position);
            std::vector<uint32_t> idx = col.indices;
            const std::size_t one = idx.size();   // both faces: a tread is stood on from above, hit from below
            for (std::size_t k = 0; k + 2 < one; k += 3) { idx.push_back(idx[k]); idx.push_back(idx[k + 2]); idx.push_back(idx[k + 1]); }
            bodies.emplace(i, static_cast<uint64_t>(world.addMesh(verts, idx, Vec3(0, 0, 0), 0.85)));
        } else if (away > FireEscapeSystem::RELEASE_M && it != bodies.end()) {
            if (it->second != kNoEscape) world.removeBody(static_cast<PhysicsBodyId>(it->second));
            bodies.erase(it);
        }
    }
}

void FireEscapeSystem::update(FrameContext& ctx) {
    const CityBuildings* city = nullptr;
    ctx.world.each<CityBuildings>([&](Entity, CityBuildings& c) { if (!city) city = &c; });
    if (!city) return;
    const Transform* player = nullptr;
    ctx.world.each<Transform, ControlledBy>([&](Entity, Transform& t, ControlledBy&) { if (!player) player = &t; });
    if (player) syncFireEscapes(physics_.physicsWorld(), *city, player->position, bodies_);
}

void FireEscapeSystem::onStop(FrameContext&) {
    for (const std::pair<const std::size_t, uint64_t>& kv : bodies_)
        if (kv.second != kNoEscape) physics_.physicsWorld().removeBody(static_cast<PhysicsBodyId>(kv.second));
    bodies_.clear();
}

}  // namespace engine
