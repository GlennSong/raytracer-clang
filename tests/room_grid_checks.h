// ROOM PROBES INSIDE THE FACADE (room-probes plan; the orange discs past the glass): how many of a building's room
// probes stand outside its storey's real interior -- less than interiorWallInset in from the storey's outline, the
// line the camera's collider keeps to, behind a curtain wall's glass (0.10 m in) and a punched wall's inner face. Used
// by test_room_grids (a made-up office) and test_prefab_street_gi (the test world's own offices).
#pragma once

#include "../src/engine/lights/room_grids.h"
#include "../src/engine/procgen/city/polyline.h"
#include "../src/engine/procgen/city/shape_grammar.h"

#include <algorithm>
#include <cstdio>
#include <vector>

// (`top`: the building's top, world y -- its record's baseY + height; a probe above it is in the open air)
inline int roomProbesOutsideFacade(const std::vector<engine::RoomGrid>& grids, const engine::Poly2& plan, const engine::BuildingParams& p,
                                   const char* name, double top = 1e30) {
    using namespace engine;
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, p);
    const Real inner = interiorWallInset(p);
    int outside = 0;
    for (const RoomGrid& g : grids) {
        if (g.storey < 0 || g.storey >= static_cast<int>(storeys.size())) { outside += static_cast<int>(g.probes.size()); continue; }
        const Poly2& sp = storeys[static_cast<std::size_t>(g.storey)].plan.size() >= 3 ? storeys[static_cast<std::size_t>(g.storey)].plan : plan;
        for (const Vec3& q : g.probes) {
            const Vec2 xz(q.x, q.z);
            double d = 1e30;
            for (std::size_t i = 0; i < sp.size(); ++i) d = std::min(d, distToSegment(xz, sp[i], sp[(i + 1) % sp.size()]));
            if (!pointInPolygon(sp, xz) || d < inner - 1e-6 || q.y > top) {
                if (outside < 3)
                    std::printf("    [room grids] %s: probe (%.2f, %.2f, %.2f) of storey %d room %d is %.2f m %s the facade (top %.2f)\n", name,
                                q.x, q.y, q.z, g.storey, g.room, d, pointInPolygon(sp, xz) ? "inside" : "OUTSIDE", top);
                ++outside;
            }
        }
    }
    return outside;
}
