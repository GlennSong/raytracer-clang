// WHERE A BUILDING'S ROOM PROBES STAND (src/engine/lights/room_grids.h, room-probes plan step 1): every probe inside its
// own room, the inset clear of its walls, floor and ceiling; none in two rooms; the open space's probes in no room; the
// counts the spacing asks for.
#include "test_framework.h"

#include "../src/engine/lights/room_grids.h"
#include "../src/engine/procgen/city/polyline.h"
#include "../src/engine/procgen/city/shape_grammar.h"
#include "room_grid_checks.h"

#include <cmath>
#include <cstdio>

using namespace engine;

namespace {


double edgeDist(const Poly2& poly, const Vec2& p) {
    double d = 1e30;
    for (std::size_t i = 0; i < poly.size(); ++i) d = std::min(d, distToSegment(p, poly[i], poly[(i + 1) % poly.size()]));
    return d;
}

void checkBuilding(const char* name, const BuildingParams& p, const Poly2& plan) {
    const RoomGridRules rules;
    const std::vector<RoomGrid> grids = roomGrids(plan, p, 0.0, 0, 99, rules);
    int rooms = 0, open = 0, probes = 0, outside = 0, inTwo = 0, heights = 0, openInRoom = 0, badCount = 0;
    for (const RoomGrid& g : grids) {
        (g.room >= 0 ? rooms : open) += 1;
        probes += static_cast<int>(g.probes.size());
        // the counts the spacing asks for: about one every `spacing` across the inset span, at least one
        for (int a = 0; a < 3; ++a) {
            const double len = a == 0 ? 2 * g.halfU : a == 1 ? g.ceilY - g.floorY : 2 * g.halfV;
            const double inner = len - 2 * rules.inset;
            const int want = inner <= 0 ? 1 : std::max(1, static_cast<int>(std::lround(inner / rules.spacing)) + 1);
            if (g.count[a] != want) ++badCount;
        }
        for (const Vec3& q : g.probes) {
            if (q.y < g.floorY + rules.inset - 1e-6 || q.y > g.ceilY - rules.inset + 1e-6) ++heights;
        }
        // the whole grid kept, in index order: (i * across + k) * up + j
        if (g.grid.size() != static_cast<std::size_t>(g.count[0] * g.count[1] * g.count[2]) || g.placed.size() != g.grid.size()) ++badCount;
    }
    // each room grid's probes inside its own room, clear of its walls; in no other room of the storey
    for (const RoomGrid& g : grids) {
        for (const Vec3& q : g.probes) {
            const Vec2 xz(q.x, q.z);
            int holders = 0;
            for (const RoomGrid& h : grids) {
                if (h.storey != g.storey || h.room < 0) continue;
                if (pointInPolygon(h.outline, xz)) ++holders;
            }
            if (g.room >= 0) {
                if (!pointInPolygon(g.outline, xz) || edgeDist(g.outline, xz) < rules.inset * 0.99 - 1e-6) ++outside;
                if (holders > 1) ++inTwo;
            } else if (holders > 0) {
                ++openInRoom;
            }
        }
    }
    std::printf("    [room grids] %s: %zu grids (%d rooms, %d open spaces), %d probes; outside their room %d, in two rooms %d, "
                "open-space probes in a room %d, off the floor-to-ceiling band %d, counts off the spacing %d\n",
                name, grids.size(), rooms, open, probes, outside, inTwo, openInRoom, heights, badCount);
    CHECK(rooms > 0);
    CHECK(open > 0);
    CHECK(outside == 0);
    CHECK(inTwo == 0);
    CHECK(openInRoom == 0);
    CHECK(heights == 0);
    CHECK(badCount == 0);
    CHECK(roomProbesOutsideFacade(grids, plan, p, name) == 0);
}

}  // namespace

// THE LOOKUP FINDS EACH PROBE WHERE IT STANDS (ADR-0654): giRoomIrradiance (gi_common.glsl) turns a point into grid
// coordinates by its distance along u and along (-u.y, u.x) over the probes' span; this is that arithmetic. Every grid
// point must come out at its own index -- before ADR-0654 a room whose long axis was its box's second one (the Cornell
// box, 5.59 deep by 5.56 wide) had its grid laid out along the other "across", and every surface read the probes
// mirrored across the room.
static int lookupMisplaced(const RoomGrid& g, const RoomGridRules& r) {
    int bad = 0;
    const Vec2 across(-g.u.y, g.u.x);
    const double bu = g.halfU - r.inset, bv = g.halfV - r.inset, y0 = g.floorY + r.inset, y1 = g.ceilY - r.inset;
    for (int i = 0; i < g.count[0]; ++i)
        for (int k = 0; k < g.count[2]; ++k)
            for (int j = 0; j < g.count[1]; ++j) {
                const Vec3& q = g.grid[static_cast<std::size_t>((i * g.count[2] + k) * g.count[1] + j)];
                const Vec2 d(q.x - g.centre.x, q.z - g.centre.y);
                const double su = d.x * g.u.x + d.y * g.u.y, sv = d.x * across.x + d.y * across.y;
                const double gx = g.count[0] > 1 ? (su + bu) / (2.0 * bu) * (g.count[0] - 1) : 0.0;
                const double gy = g.count[1] > 1 ? (q.y - y0) / (y1 - y0) * (g.count[1] - 1) : 0.0;
                const double gz = g.count[2] > 1 ? (sv + bv) / (2.0 * bv) * (g.count[2] - 1) : 0.0;
                if (std::fabs(gx - i) > 1e-6 || std::fabs(gy - j) > 1e-6 || std::fabs(gz - k) > 1e-6) ++bad;
            }
    return bad;
}

TEST_CASE(room_grid_lookup_finds_every_probe_at_its_own_index) {
    const RoomGridRules rules;
    int bad = 0, grids = 0;
    // a box room deeper than wide (its long axis the box's second), one wider than deep, and one turned 30 degrees
    const double c = std::cos(0.5236), s = std::sin(0.5236);
    for (const RoomGrid& g : {boxRoomGrid({-46, -78}, {1, 0}, 2.78, 2.795, 0.12, 5.61, 0, rules),
                              boxRoomGrid({0, 0}, {1, 0}, 4.0, 2.0, 0.0, 3.0, 0, rules),
                              boxRoomGrid({5, 3}, {c, s}, 1.5, 3.5, 0.0, 3.0, 0, rules)}) {
        bad += lookupMisplaced(g, rules);
        ++grids;
    }
    // ...and every room and open space of an office the floor planner made
    const Poly2 plan = {{0, 0}, {30, 0}, {30, 20}, {0, 20}};
    BuildingParams office;
    office.floors = 2;
    office.seed = 11;
    for (const RoomGrid& g : roomGrids(plan, office, 0.0, 0, 99, rules)) {
        bad += lookupMisplaced(g, rules);
        ++grids;
    }
    std::printf("    %d grids: %d grid points the lookup finds at another index\n", grids, bad);
    CHECK(grids > 3);
    CHECK(bad == 0);
}

TEST_CASE(room_grids_place_every_probe_inside_its_own_room_clear_of_its_walls) {
    const Poly2 plan = {{0, 0}, {30, 0}, {30, 20}, {0, 20}};
    BuildingParams office;
    office.floors = 3;
    office.groundRetail = true;
    office.seed = 11;
    checkBuilding("punched office", office, plan);
    BuildingParams glass = office;
    glass.curtainWall = true;
    checkBuilding("glass office", glass, plan);
}
