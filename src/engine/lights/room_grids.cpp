// WHERE A BUILDING'S ROOM PROBES STAND (room_grids.h).
#include "room_grids.h"

#include "../procgen/city/core_plan.h"
#include "../procgen/city/polyline.h"   // distToSegment
#include "../procgen/city/room_plan.h"
#include "../procgen/city/shape_grammar.h"

#include <algorithm>
#include <cmath>

namespace engine {

namespace {

// the probe count along a span of length `len`: about one every `spacing`, the outer ones `inset` in; at least one
int countAlong(double len, const RoomGridRules& r) {
    const double inner = len - 2.0 * r.inset;
    if (inner <= 0.0) return 1;
    return std::max(1, static_cast<int>(std::lround(inner / r.spacing)) + 1);
}
// the i-th of n positions across [lo, hi] (n 1: the middle)
double placeAlong(double lo, double hi, int i, int n) { return n <= 1 ? 0.5 * (lo + hi) : lo + (hi - lo) * i / (n - 1); }

// how far p is from polygon `poly`'s outline, and that distance as depth inside it (negative outside)
double edgeDistance(const Poly2& poly, const Vec2& p) {
    double d = 1e30;
    for (std::size_t i = 0; i < poly.size(); ++i) d = std::min(d, distToSegment(p, poly[i], poly[(i + 1) % poly.size()]));
    return d;
}
double depthInside(const Poly2& poly, const Vec2& p) { return pointInPolygon(poly, p) ? edgeDistance(poly, p) : -edgeDistance(poly, p); }

// A ROOM'S REAL INTERIOR: the room planner's rectangle runs to the storey's outline -- the facade's outer face -- where
// the room has an outside wall; the room itself ends `wall` in from it (interiorWallInset: behind a curtain wall's glass,
// a punched wall's inner face; the line the camera's collider keeps to). Each side of the rectangle lying on the outline
// moves in by `wall`, so the probes stand in the room and not in the facade (the dead orange discs at the glass).
Poly2 interiorOf(const Poly2& rect, const Poly2& outline, double wall) {
    Poly2 out = rect;
    if (rect.size() != 4) return out;
    const double sign = signedArea(rect) >= 0.0 ? 1.0 : -1.0;   // (the inward side of each edge)
    for (std::size_t i = 0; i < 4; ++i) {
        const Vec2 a = rect[i], b = rect[(i + 1) % 4];
        if (edgeDistance(outline, a) > 0.05 || edgeDistance(outline, b) > 0.05 || edgeDistance(outline, (a + b) * 0.5) > 0.05) continue;
        const Vec2 d = b - a;
        const double len = std::sqrt(d.x * d.x + d.y * d.y);
        if (len < 1e-9) continue;
        const Vec2 n = Vec2(-d.y, d.x) * (sign * wall / len);   // (left of a->b is inside a counter-clockwise rectangle)
        out[i] = out[i] + n;
        out[(i + 1) % 4] = out[(i + 1) % 4] + n;
    }
    return out;
}

// one grid over box `ob` of a storey from floorY to ceilY, its probes those `keep` accepts
template <typename Keep>
RoomGrid gridOver(const OBB2& ob, int storey, int room, double floorY, double ceilY, const RoomGridRules& r, Keep keep) {
    RoomGrid g;
    g.storey = storey;
    g.room = room;
    const int a = ob.longAxis(), b = 1 - a;
    g.centre = ob.center;
    g.u = ob.axis[a];
    g.halfU = ob.half[a];
    g.halfV = ob.half[b];
    g.floorY = floorY;
    g.ceilY = ceilY;
    g.count[0] = countAlong(2.0 * g.halfU, r);
    g.count[1] = countAlong(ceilY - floorY, r);
    g.count[2] = countAlong(2.0 * g.halfV, r);
    // ACROSS is u turned a quarter left, (-u.y, u.x): the one direction the lookup reads the grid by (gi_common.glsl
    // giRoomIrradiance, RoomGrid::across). Not ob.axis[b]: when the long axis is the box's second one that points the other
    // way, and every surface of the room read the probes mirrored across it (ADR-0654)
    const Vec2 v = g.across();
    for (int i = 0; i < g.count[0]; ++i)
        for (int k = 0; k < g.count[2]; ++k) {
            const double su = placeAlong(-g.halfU + r.inset, g.halfU - r.inset, i, g.count[0]);
            const double sv = placeAlong(-g.halfV + r.inset, g.halfV - r.inset, k, g.count[2]);
            const Vec2 p = g.centre + g.u * su + v * sv;
            const bool in = keep(p);
            for (int j = 0; j < g.count[1]; ++j) {
                const Vec3 q(p.x, placeAlong(floorY + r.inset, ceilY - r.inset, j, g.count[1]), p.y);
                g.grid.push_back(q);
                g.placed.push_back(in ? 1 : 0);
                if (in) g.probes.push_back(q);
            }
        }
    return g;
}

}  // namespace

std::vector<RoomGrid> roomGrids(const Poly2& planIn, const BuildingParams& params, double baseY, int k0, int k1,
                                const RoomGridRules& r) {
    std::vector<RoomGrid> out;
    Poly2 plan = planIn;
    if (plan.size() < 3) return out;
    ensureCCW(plan);
    // (the same storeys, core, stair runs and entrance growInterior builds the rooms from)
    const std::size_t entranceEdge = entranceEdgeFor(plan, params);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
    const std::vector<StairRun> runs = stairRuns(plan, params, entranceEdge, storeys);
    const CorePlan core = coreFor(plan, params, entranceEdge);
    const std::vector<Poly2> shafts = core.valid ? coreSlabHoles(core) : std::vector<Poly2>{};
    const double wall = interiorWallInset(params);
    const int nS = static_cast<int>(storeys.size());
    for (int k = std::max(0, k0); k < std::min(k1, nS); ++k) {
        const StoreyPlan& sp = storeys[static_cast<std::size_t>(k)];
        // (the slab's top 0.05 over the storey's base; the next one's underside 0.2 under its base: growInterior's)
        const double floorY = baseY + sp.y0 + 0.05;
        const double ceilY = baseY + sp.y0 + sp.h - 0.2;
        if (ceilY - floorY < 2.0 * r.inset) continue;
        const StoreyRooms sr = storeyRooms(plan, params, baseY, storeys, k, core, runs, entranceEdge);
        std::vector<Poly2> holes = shafts;
        holes.insert(holes.end(), sr.holes.begin(), sr.holes.end());
        for (const StairRun& run : runs)
            if (k >= run.k0 && k <= run.k1) holes.push_back(run.il.well);
        auto inHole = [&](const Vec2& p) {
            for (const Poly2& h : holes)
                if (h.size() >= 3 && pointInPolygon(h, p)) return true;
            return false;
        };
        const Poly2& sp2 = sp.plan.size() >= 3 ? sp.plan : plan;
        const std::vector<Room>& rooms = sr.rp.rooms;
        for (std::size_t ri = 0; ri < rooms.size(); ++ri) {
            // (an open floor's zones are one space, lit as one: a grid each, and the strips between two zones, too narrow
            // for a probe of their own, read the light outdoors -- a bright line across the floor)
            if (rooms[ri].rect.size() < 3 || rooms[ri].open) continue;
            const Poly2 rect = interiorOf(rooms[ri].rect, sp2, wall);
            RoomGrid g = gridOver(orientedBoundingBox(rect), k, static_cast<int>(ri), floorY, ceilY, r, [&](const Vec2& p) {
                return depthInside(rect, p) >= r.inset * 0.99 && depthInside(sp2, p) >= wall + r.inset * 0.99 && !inHole(p);
            });
            g.outline = rect;
            if (!g.probes.empty()) out.push_back(std::move(g));
        }
        // ...and the storey's open space: inside the outside walls, in no walled room, no shaft, no well
        // (its walls stand where they stand, not in line with its grid: a row of probes that falls within `inset` of one is
        // kept until it all but touches it. Dropped, the floor between that wall and the row had no live probe round it
        // and read the light outdoors: a bright strip along the wall)
        const double openInset = r.inset * 0.25;
        RoomGrid open = gridOver(orientedBoundingBox(sp2), k, -1, floorY, ceilY, r, [&](const Vec2& p) {
            if (depthInside(sp2, p) < wall + openInset || inHole(p)) return false;
            for (const Room& room : rooms)
                if (!room.open && room.rect.size() >= 3 && depthInside(room.rect, p) > -openInset) return false;   // (in a room, or by its wall)
            return true;
        });
        open.outline = sp2;
        if (!open.probes.empty()) out.push_back(std::move(open));
    }
    return out;
}

RoomGrid boxRoomGrid(const Vec2& centre, const Vec2& u, double halfU, double halfV, double floorY, double ceilY, int room,
                     const RoomGridRules& r) {
    OBB2 ob;
    ob.center = centre;
    ob.axis[0] = u;
    ob.axis[1] = Vec2(-u.y, u.x);
    ob.half[0] = halfU;
    ob.half[1] = halfV;
    RoomGrid g = gridOver(ob, 0, room, floorY, ceilY, r, [](const Vec2&) { return true; });
    for (int k = 0; k < 4; ++k) {
        const double su = (k == 0 || k == 3) ? -halfU : halfU, sv = k < 2 ? -halfV : halfV;
        g.outline.push_back(centre + u * su + Vec2(-u.y, u.x) * sv);
    }
    ensureCCW(g.outline);
    return g;
}

}  // namespace engine
