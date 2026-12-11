// The core (skyscrapers v2 M5, core_plan.h): the elevator bank and the two
// dog-leg stairwells a tall building climbs by — pure geometry from the plan,
// the mass stack and the params, shared by the exterior grow, the streamed
// interior and the runtime.
#include "test_framework.h"

#include "../src/engine/procgen/city/architect.h"
#include "../src/engine/procgen/city/circulation.h"
#include "../src/engine/procgen/city/core_plan.h"
#include "../src/engine/procgen/city/shape_grammar.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace engine;

namespace {
BuildingParams towerParams(int floors, bool curtain) {
    BuildingParams p;
    p.floors = floors;
    p.curtainWall = curtain;
    p.walkableGround = true;
    p.openDoorway = true;
    p.seed = 77;
    return p;
}
bool inside(const Poly2& poly, const Poly2& q) {
    for (const Vec2& v : q)
        if (!pointInPolygon(poly, v)) return false;
    return true;
}
}  // namespace

TEST_CASE(core_plan_seats_a_bank_and_two_stairs_facing_the_entrance) {
    const Poly2 plan = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(30, true);
    const std::size_t e = entranceEdgeFor(plan, p);
    const CorePlan core = coreFor(plan, p, e);
    CHECK(core.valid);
    CHECK(core.hoistways.size() == 3);   // 21-40 floors
    CHECK(core.stairs.size() == 2);
    CHECK(core.services.size() == 1);
    // Every shaft sits inside the plan and inside the core's own outline
    // (its corners lie ON the outline, so the centroid is the inside test).
    const Poly2 outline = core.rect();
    for (const CoreShaft& h : core.hoistways) { CHECK(inside(plan, h.rect())); CHECK(pointInPolygon(outline, centroid(h.rect()))); }
    for (const CoreStair& s : core.stairs) { CHECK(inside(plan, s.shaft.rect())); CHECK(pointInPolygon(outline, centroid(s.shaft.rect()))); }
    // The doors face the entrance: the door normal points toward the
    // entrance edge's midpoint from the core's centre.
    Poly2 ccw = plan;
    ensureCCW(ccw);
    const Vec2 mid = (ccw[e] + ccw[(e + 1) % ccw.size()]) * 0.5;
    const Vec2 c = centroid(outline);
    for (const CoreShaft& h : core.hoistways) CHECK(dot(h.doorNormal(), normalize(mid - c)) > 0.5);
    for (const CoreStair& s : core.stairs) CHECK(dot(s.shaft.doorNormal(), normalize(mid - c)) > 0.5);
    // Shafts never overlap each other.
    std::vector<Poly2> holes = coreSlabHoles(core);
    CHECK(holes.size() == 5);
    for (std::size_t i = 0; i < holes.size(); ++i)
        for (std::size_t j = i + 1; j < holes.size(); ++j)
            CHECK(!pointInPolygon(holes[j], centroid(holes[i])));
}

// Glenn, 2026-09-16: "the elevator cabs are too short to enter. I have to
// duck and crawl into one." The player capsule that ships in metro_v2_test
// is 2.2 m tall (halfHeight 0.8 + radius 0.3); the core's doors were a local
// 2.1 m literal while the building's entrance is 2.7. An interior opening
// may never be smaller than the entrance the player already came through.
TEST_CASE(core_doors_clear_the_entrance_the_player_walked_through) {
    const Poly2 plan = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(12, true);
    const CorePlan core = coreFor(plan, p, entranceEdgeFor(plan, p));
    CHECK(core.valid);
    const Real shipping = 2.0 * 0.8 + 2.0 * 0.3;   // metro_v2_test's capsule
    for (const CoreShaft& hw : core.hoistways) {
        CHECK(hw.doorHeight >= human::DOOR_HEIGHT - 1e-6);
        CHECK(hw.doorHeight >= shipping);
    }
    for (const CoreStair& st : core.stairs) CHECK(st.shaft.doorHeight >= shipping);
}

TEST_CASE(core_plan_scales_the_bank_with_height_and_refuses_a_small_plan) {
    CHECK(hoistwaysFor(6) == 1);
    CHECK(hoistwaysFor(20) == 2);
    CHECK(hoistwaysFor(21) == 3);
    CHECK(hoistwaysFor(41) == 4);
    // A 4.5 m ground storey: 12 risers of 0.1875 per half flight, 3.12 m run.
    CHECK(halfFlightRisers(4.5) == 12);
    CHECK(std::fabs(halfFlightRun(4.5) - 12 * 0.26) < 1e-9);
    CHECK(halfFlightRisers(3.2) == 8);
    // Too small for a core with its corridor: the building keeps the old stair.
    const Poly2 small = {{0, 0}, {8, 0}, {8, 10}, {0, 10}};
    const BuildingParams p = towerParams(6, false);
    CHECK(!coreFor(small, p, entranceEdgeFor(small, p)).valid);
    // The policy: under four floors no core; "never" and "always" override.
    BuildingParams low = towerParams(3, false);
    CHECK(!wantsCore(low));
    low.core = 2;
    CHECK(wantsCore(low));
    BuildingParams tall = towerParams(30, true);
    CHECK(wantsCore(tall));
    tall.core = 1;
    CHECK(!wantsCore(tall));
    CHECK(!coreFor({{0, 0}, {40, 0}, {40, 40}, {0, 40}}, tall, 0).valid);
}

TEST_CASE(core_plan_fits_inside_every_tier_of_a_setback_tower) {
    const Poly2 plan = {{0, 0}, {36, 0}, {36, 44}, {0, 44}};
    BuildingParams p = towerParams(40, false);
    p.envelope = BuildingParams::Envelope::StreetWallSetback;
    p.baseFloors = 5;
    p.setback1 = 5;
    p.stepFloors = 10;
    p.stepDepth = 3;
    p.towerFrac = 0.35;
    p.towerFloor = 20;
    const std::vector<MassTier> tiers = massStack(plan, p);
    CHECK(tiers.size() >= 2);
    const CorePlan core = corePlan(plan, tiers, p, entranceEdgeFor(plan, p));
    CHECK(core.valid);
    for (const MassTier& t : tiers) CHECK(inside(t.plan, core.rect()));
}

TEST_CASE(core_storey_is_enclosed_climbable_and_lands_on_the_next_floor) {
    const Poly2 plan = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(12, true);
    const CorePlan core = coreFor(plan, p, entranceEdgeFor(plan, p));
    CHECK(core.valid);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, p);
    CoreMeshes cm;
    RenderMesh col;
    const Real baseY = 10.0;
    emitCoreStorey(cm, &col, core, storeys[3], baseY, p, true, true);
    CHECK(!cm.drywall.vertices.empty());
    CHECK(!cm.floor.vertices.empty());
    CHECK(!cm.stair.vertices.empty());
    CHECK(!col.indices.empty());
    // The stair's highest tread is the next storey's slab top; nothing of it
    // rises above that, nothing sits below this storey's slab top.
    const Real y0 = baseY + storeys[3].y0, h = storeys[3].h;
    Real hi = -1e9, lo = 1e9;
    for (const Vertex& v : cm.stair.vertices) { hi = std::max(hi, (Real)v.position.y); lo = std::min(lo, (Real)v.position.y); }
    CHECK(std::fabs(hi - (y0 + h + 0.05)) < 1e-6);
    CHECK(lo >= y0 + 0.05 - 1e-6);
    // Walls span the storey: the drywall reaches the ceiling and the floor.
    Real whi = -1e9, wlo = 1e9;
    for (const Vertex& v : cm.drywall.vertices) { whi = std::max(whi, (Real)v.position.y); wlo = std::min(wlo, (Real)v.position.y); }
    CHECK(std::fabs(whi - (y0 + h)) < 1e-6);
    CHECK(wlo <= y0 + 1e-6);
    // Every riser is a code riser: the emitted tread tops (up-facing quads in
    // the stair mesh) climb in steps of at most 0.2 m from the slab to the
    // next slab, with no level skipped.
    {
        std::vector<Real> tops;
        for (const Vertex& v : cm.stair.vertices)
            if (v.normal.y > 0.99) tops.push_back(v.position.y);
        std::sort(tops.begin(), tops.end());
        tops.erase(std::unique(tops.begin(), tops.end(), [](Real a, Real b) { return std::fabs(a - b) < 1e-6; }), tops.end());
        CHECK(tops.size() >= 6);
        CHECK(std::fabs(tops.front() - (y0 + 0.05 + (h * 0.5) / halfFlightRisers(h))) < 1e-6);
        for (std::size_t i = 1; i < tops.size(); ++i) CHECK(tops[i] - tops[i - 1] <= 0.2 + 1e-9);
        CHECK(std::fabs(tops.back() - (y0 + h + 0.05)) < 1e-6);
    }
    // The top storey grows no flights but guards the well: a floor-to-ceiling
    // wall at the landing's inner edge across flight A's half and the spine.
    CoreMeshes top;
    emitCoreStorey(top, nullptr, core, storeys.back(), baseY, p, false, true);
    CHECK(top.stair.vertices.empty());
    {
        const CoreStair& st = core.stairs[0];
        const Real yT0 = baseY + storeys.back().y0, hT = storeys.back().h;
        bool guard = false;
        for (std::size_t i = 0; i + 3 < top.drywall.vertices.size(); i += 4) {
            bool onLine = true, spans = true;
            Real uMin = 1e9, uMax = -1e9;
            for (std::size_t j = 0; j < 4; ++j) {
                const Vertex& v = top.drywall.vertices[i + j];
                const Vec2 q = st.shaft.frame.toFrame(Vec2(v.position.x, v.position.z));
                if (std::fabs(q.y - st.landing) > 1e-6) onLine = false;
                uMin = std::min(uMin, q.x);
                uMax = std::max(uMax, q.x);
                if (v.position.y < yT0 - 1e-6 || v.position.y > yT0 + hT + 1e-6) spans = false;
            }
            if (onLine && spans && uMin < 1e-6 && std::fabs(uMax - (st.flightWidth + st.spine)) < 1e-6) guard = true;
        }
        CHECK(guard);
    }
    // The ground storey grows flights but no floor landing: nothing of the
    // floor part lies at the ground slab's top (the half landing is higher).
    CoreMeshes ground;
    emitCoreStorey(ground, nullptr, core, storeys[0], baseY, p, true, false);
    CHECK(!ground.stair.vertices.empty());
    for (const Vertex& v : ground.floor.vertices) CHECK(v.position.y > baseY + 0.05 + 0.5);
}

TEST_CASE(core_plan_refuses_a_notch_through_the_bank) {
    // An L/notched plan whose notch cuts the corridor ring's edge while the
    // ring's four corners stay inside — the corner-only test would seat the
    // bank through the notch.
    const Poly2 notched = {{0, 0}, {40, 0}, {40, 40}, {25, 40}, {25, 22}, {15, 22}, {15, 40}, {0, 40}};
    const Poly2 square = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(30, true);
    CHECK(coreFor(square, p, entranceEdgeFor(square, p)).valid);
    const std::size_t en = entranceEdgeFor(notched, p);
    CHECK(!corePreset(notched, massStack(notched, p), p, en).valid);
    // ...so the building slides its lifts clear along the long axis (or stands its stairs apart): every block, ring
    // and all, off the notch
    const CorePlan slid = coreFor(notched, p, en);
    CHECK(slid.valid);
    for (const CoreBlock& b : slid.blocks) {
        const Poly2 r = b.rect();
        for (std::size_t i = 0; i < r.size(); ++i)
            for (int j = 0; j < 8; ++j) CHECK(pointInPolygon(notched, r[i] + (r[(i + 1) % r.size()] - r[i]) * (j / 8.0)));
    }
    // The policy's threshold is pinned: four floors open, three do not.
    CHECK(wantsCore(towerParams(4, false)));
    CHECK(!wantsCore(towerParams(3, false)));
}

TEST_CASE(grow_interior_with_a_core_punches_the_shafts_and_streams_a_window) {
    const Poly2 plan = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(12, true);
    const CorePlan core = coreFor(plan, p, entranceEdgeFor(plan, p));
    CHECK(core.valid);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, p);
    const Real baseY = 0;
    RenderMesh col;
    const BuildingMesh all = growInterior(plan, p, baseY, &col);
    // A point in a hoistway at storey 4's slab height has no floor
    // triangle over it; a point in the corridor beside the core does.
    const Vec2 inShaft = core.hoistways[0].frame.toWorld({1.2, 1.3});
    const Vec2 corridor = core.frame.toWorld({-1.0, core.depth * 0.5});
    const Real ySlab = baseY + storeys[4].y0 + 0.05;
    auto floorOver = [&](const BuildingMesh& bm, const Vec2& q) {
        for (const RenderMesh& part : bm.parts) {
            if (part.materialIndex == static_cast<int>(PartId::Interior)) continue;
            for (std::size_t i = 0; i + 2 < part.indices.size(); i += 3) {
                const Vertex& a = part.vertices[part.indices[i]];
                const Vertex& b = part.vertices[part.indices[i + 1]];
                const Vertex& c = part.vertices[part.indices[i + 2]];
                if (std::fabs(a.position.y - ySlab) > 1e-4 || std::fabs(b.position.y - ySlab) > 1e-4 ||
                    std::fabs(c.position.y - ySlab) > 1e-4)
                    continue;
                const Poly2 tri = {{a.position.x, a.position.z}, {b.position.x, b.position.z}, {c.position.x, c.position.z}};
                if (pointInPolygon(tri, q)) return true;
            }
        }
        return false;
    };
    CHECK(!floorOver(all, inShaft));
    CHECK(floorOver(all, corridor));
    // The window [3, 6) holds storeys 3-5 only: nothing below storey 3's
    // floor, nothing above storey 5's ceiling, and it is a strict subset.
    RenderMesh colW;
    const BuildingMesh win = growInterior(plan, p, baseY, &colW, 3, 6);
    Real lo = 1e9, hi = -1e9;
    std::size_t nWin = 0, nAll = 0;
    for (const RenderMesh& part : win.parts) {
        nWin += part.vertices.size();
        for (const Vertex& v : part.vertices) { lo = std::min(lo, (Real)v.position.y); hi = std::max(hi, (Real)v.position.y); }
    }
    for (const RenderMesh& part : all.parts) nAll += part.vertices.size();
    CHECK(nWin > 0);
    CHECK(nWin < nAll);
    CHECK(lo >= baseY + storeys[3].y0 - 0.3);
    CHECK(hi <= baseY + storeys[5].y0 + storeys[5].h + 0.06);
    CHECK(floorOver(win, corridor));
    CHECK(!colW.indices.empty());
}

// Glenn's walk (2026-09-14): "sides disappear", "gaps around the stairwell
// and elevators", "the elevator door disappears and I can see the
// non-interior as we go up" — the shaft walls were the streamed window's.
// Now the exterior Full mesh carries them for EVERY storey (the top one
// here), the Flat mesh none, and the streamed interior draws none of its
// own (its colliders still cover them).
TEST_CASE(core_enclosure_is_permanent_and_the_streamed_walls_are_colliders_only) {
    const Poly2 plan = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(12, true);
    const CorePlan core = coreFor(plan, p, entranceEdgeFor(plan, p));
    CHECK(core.valid);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, p);
    const StoreyPlan& top = storeys[11];
    // The hoistway's BACK wall (no door, no plates): a point on its inner
    // skin at the top storey's mid height.
    const CoreShaft& hw = core.hoistways[0];
    const Vec3 back = hw.at(hw.width * 0.5, hw.depth, top.y0 + top.h * 0.5);
    auto touches = [&](const BuildingMesh& bm, const Vec3& q) {
        for (const RenderMesh& part : bm.parts) {
            if (part.materialIndex != static_cast<int>(PartId::Interior)) continue;
            for (std::size_t i = 0; i + 2 < part.indices.size(); i += 3) {
                const Vec3 a = part.vertices[part.indices[i]].position;
                const Vec3 b = part.vertices[part.indices[i + 1]].position;
                const Vec3 c = part.vertices[part.indices[i + 2]].position;
                // The triangle's plane must contain q, and q must be within it (bbox).
                const Vec3 n = cross(b - a, c - a);
                if (n.lengthSquared() < 1e-12) continue;
                if (std::fabs(dot(normalize(n), q - a)) > 0.01) continue;
                const Real minX = std::min({a.x, b.x, c.x}) - 0.01, maxX = std::max({a.x, b.x, c.x}) + 0.01;
                const Real minY = std::min({a.y, b.y, c.y}) - 0.01, maxY = std::max({a.y, b.y, c.y}) + 0.01;
                const Real minZ = std::min({a.z, b.z, c.z}) - 0.01, maxZ = std::max({a.z, b.z, c.z}) + 0.01;
                if (q.x >= minX && q.x <= maxX && q.y >= minY && q.y <= maxY && q.z >= minZ && q.z <= maxZ)
                    return true;
            }
        }
        return false;
    };
    const BuildingMesh fullMesh = growPlanBuilding(plan, p, 0.0, FacadeDetail::Full);
    const BuildingMesh flatMesh = growPlanBuilding(plan, p, 0.0, FacadeDetail::Flat);
    CHECK(touches(fullMesh, back));     // the enclosure reaches the top storey
    CHECK(!touches(flatMesh, back));    // the far LOD carries none of it
    RenderMesh col;
    const BuildingMesh win = growInterior(plan, p, 0.0, &col, 9, 12);
    CHECK(!touches(win, back));         // the streamed interior draws no shaft wall...
    bool colliderHasIt = false;
    for (std::size_t i = 0; i + 2 < col.indices.size() && !colliderHasIt; i += 3) {
        const Vec3 a = col.vertices[col.indices[i]].position, b = col.vertices[col.indices[i + 1]].position,
                   c = col.vertices[col.indices[i + 2]].position;
        const Vec3 n = cross(b - a, c - a);
        if (n.lengthSquared() < 1e-12 || std::fabs(dot(normalize(n), back - a)) > 0.01) continue;
        if (back.y >= std::min({a.y, b.y, c.y}) - 0.01 && back.y <= std::max({a.y, b.y, c.y}) + 0.01 &&
            back.x >= std::min({a.x, b.x, c.x}) - 0.01 && back.x <= std::max({a.x, b.x, c.x}) + 0.01 &&
            back.z >= std::min({a.z, b.z, c.z}) - 0.01 && back.z <= std::max({a.z, b.z, c.z}) + 0.01)
            colliderHasIt = true;
    }
    CHECK(colliderHasIt);               // ...but a walker still cannot pass through it
    // THE TOP STOREY TOO. storeyPlans returns floors + 1 entries, and the
    // enclosure loop used to stop at `floors`, so the topmost floor had
    // collision and nothing drawn: the cab and the stair showed through
    // (Glenn, 2026-09-15: "elevator housing... inside out or missing").
    const StoreyPlan& roof = storeys.back();
    const Vec3 backTop = hw.at(hw.width * 0.5, hw.depth, roof.y0 + roof.h * 0.5);
    CHECK(touches(fullMesh, backTop));
    // The lobby's wood sheet stops at the hoistways (pits for the cabs) and
    // runs on into the stairwells (their flights start from it).
    auto woodOver = [&](const Vec2& q) {
        for (const RenderMesh& part : fullMesh.parts) {
            if (part.materialIndex == static_cast<int>(PartId::Interior)) continue;   // the sheet is the finish part
            for (std::size_t i = 0; i + 2 < part.indices.size(); i += 3) {
                const Vec3 a = part.vertices[part.indices[i]].position;
                const Vec3 b = part.vertices[part.indices[i + 1]].position;
                const Vec3 c = part.vertices[part.indices[i + 2]].position;
                if (std::fabs(a.y - 0.07) > 0.005 || std::fabs(b.y - 0.07) > 0.005 || std::fabs(c.y - 0.07) > 0.005) continue;
                const Poly2 tri = {{a.x, a.z}, {b.x, b.z}, {c.x, c.z}};
                if (pointInPolygon(tri, q)) return true;
            }
        }
        return false;
    };
    CHECK(!woodOver(hw.frame.toWorld({hw.width * 0.5, hw.depth * 0.5})));
    CHECK(woodOver(core.stairs[0].shaft.frame.toWorld({1.3, 0.8})));
}

TEST_CASE(core_window_grow_cost_is_bounded) {
    // The performance census (Glenn: "we do have to figure out how to keep
    // the city performant"): one streamed window of a 40-storey curtain-wall
    // tower — five storeys with their core — must stay small. Printed so the
    // numbers travel with the run.
    const Poly2 plan = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(40, true);
    CHECK(coreFor(plan, p, entranceEdgeFor(plan, p)).valid);
    RenderMesh col;
    const auto t0 = std::chrono::steady_clock::now();
    const BuildingMesh win = growInterior(plan, p, 0.0, &col, 18, 23);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::size_t tris = 0, bytes = 0;
    for (const RenderMesh& part : win.parts) {
        tris += part.indices.size() / 3;
        bytes += part.vertices.size() * sizeof(Vertex) + part.indices.size() * sizeof(uint32_t);
    }
    std::printf("    [core-census] window [18, 23) of 41 storeys: %zu tris, %zu KB, collider %zu tris, grow %.2f ms\n",
                tris, bytes / 1024, col.indices.size() / 3, ms);
    CHECK(tris > 0);
    // Re-based 2026-09-15 for the rooms (M7) and the inner mullion grid,
    // re-measured 2026-09-16: ~1870 tris bare, ~7500 with rooms and grid,
    // 10380 once arched openings and wall finishes landed. That is 86% of
    // the cap — the next storey of content needs a real budget, not a
    // bigger number here.
    // FURNITURE (buildings M4b) does not count here: the kit's pieces are drawn INSTANCED (PlacedPiece), so a
    // furnished floor adds transforms, not merged triangles -- re-measured 10 940 with every office furnished.
    CHECK(tris < 12000);
    CHECK(col.indices.size() / 3 < 10000);
    (void)ms;   // printed, not asserted: wall-clock on a shared desktop is not a gate
}

TEST_CASE(lobby_gets_a_desk_and_call_buttons) {
    // The lobby's storey carries a reception desk with a collider between the
    // entrance and the bank, and every hoistway door a call button plate; an
    // upper storey has the plates but no desk.
    const Poly2 plan = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(20, true);
    const CorePlan core = coreFor(plan, p, entranceEdgeFor(plan, p));
    CHECK(core.valid);
    RenderMesh col0, col5;
    const BuildingMesh lobby = growInterior(plan, p, 0.0, &col0, 0, 1);
    const BuildingMesh upper = growInterior(plan, p, 0.0, &col5, 5, 6);
    auto countAt = [](const BuildingMesh& bm, Real y0, Real y1) {
        std::size_t n = 0;
        for (const RenderMesh& part : bm.parts)
            if (part.materialIndex == static_cast<int>(PartId::Interior))
                for (const Vertex& v : part.vertices)
                    if (v.position.y > y0 && v.position.y < y1) ++n;
        return n;
    };
    // The call button plate at 1.05-1.22 over the storey base — on both.
    CHECK(countAt(lobby, 1.04, 1.06) > 0);
    CHECK(countAt(upper, 4.5 + 4 * 3.2 + 1.04, 4.5 + 4 * 3.2 + 1.06) > 0);
    // The desk has a COLLIDER (the plates do not): triangles at its counter
    // top (1.12 over the 0.07 overlay) in the lobby, none at that height on
    // an upper storey.
    auto trisAt = [](const RenderMesh& col, Real y0, Real y1) {
        std::size_t n = 0;
        for (std::size_t i = 0; i + 2 < col.indices.size(); i += 3) {
            const Real y = col.vertices[col.indices[i]].position.y;
            if (y > y0 && y < y1) ++n;
        }
        return n;
    };
    CHECK(trisAt(col0, 1.15, 1.25) >= 2);
    CHECK(trisAt(col5, 4.5 + 4 * 3.2 + 1.15, 4.5 + 4 * 3.2 + 1.25) == 0);
}

// #60 (Glenn: "in some buildings there's a flattened reception desk and it clips into the stairs"). Over
// towers of several sizes and aspects, turned through several angles, with the entrance on every edge: every
// lobby piece has its full footprint (the desk's width is square to the way it faces -- it ran along the
// core's axis and collapsed to a line where the door lay along that axis), none overlaps the core (its stair
// shafts included), and all stand inside the plan.
namespace {
bool overlapsConvex(const Poly2& A, const Poly2& B) {
    for (const Poly2* P : {&A, &B})
        for (std::size_t i = 0; i < P->size(); ++i) {
            const Vec2 e = (*P)[(i + 1) % P->size()] - (*P)[i];
            const Vec2 ax(-e.y, e.x);
            Real a0 = 1e300, a1 = -1e300, b0 = 1e300, b1 = -1e300;
            for (const Vec2& q : A) { const Real t = dot(q, ax); a0 = std::min(a0, t); a1 = std::max(a1, t); }
            for (const Vec2& q : B) { const Real t = dot(q, ax); b0 = std::min(b0, t); b1 = std::max(b1, t); }
            if (a1 <= b0 + 1e-6 || b1 <= a0 + 1e-6) return false;
        }
    return true;
}
Real areaOf(const Poly2& p) { Real a = 0; for (std::size_t i = 0; i < p.size(); ++i) a += p[i].x * p[(i + 1) % p.size()].y - p[(i + 1) % p.size()].x * p[i].y; return std::fabs(a) * 0.5; }
}  // namespace

TEST_CASE(lobby_desks_have_their_size_clear_the_core_and_stay_inside) {
    BuildingParams p;
    p.floors = 30;
    p.openDoorway = true;
    p.walkableGround = true;
    int lobbies = 0, dressed = 0, flat = 0, onCore = 0, outside = 0;
    for (const Vec2 dims : {Vec2(40, 40), Vec2(60, 30), Vec2(30, 60), Vec2(45, 28), Vec2(80, 40)})
        for (int turn = 0; turn < 6; ++turn) {
            const Real a = turn * 0.5236;   // 30 degrees
            const Vec2 ax(std::cos(a), std::sin(a)), ay(-std::sin(a), std::cos(a));
            Poly2 plan;
            for (const Vec2 q : {Vec2(0, 0), Vec2(dims.x, 0), Vec2(dims.x, dims.y), Vec2(0, dims.y)})
                plan.push_back(ax * q.x + ay * q.y);
            for (std::size_t edge = 0; edge < plan.size(); ++edge) {
                const CorePlan core = coreFor(plan, p, edge);
                if (!core.valid) continue;
                ++lobbies;
                const std::vector<LobbyPiece> pieces = lobbyDressing(plan, edge, core);
                if (!pieces.empty()) ++dressed;
                for (const LobbyPiece& pc : pieces) {
                    const Poly2 fp = pc.footprint();
                    if (areaOf(fp) < pc.w * pc.d * 0.99) ++flat;
                    if (overlapsConvex(fp, core.rect())) ++onCore;
                    for (const Vec2& q : fp) if (!pointInPolygon(plan, q)) { ++outside; break; }
                }
            }
        }
    std::printf("    %d lobbies, %d dressed; pieces flattened %d, on the core %d, outside the plan %d\n", lobbies, dressed,
                flat, onCore, outside);
    CHECK(lobbies > 20);
    CHECK(flat == 0 && onCore == 0 && outside == 0);
    CHECK(dressed * 2 > lobbies);   // most lobbies still get their desk
}

// THE STAIRWELL FACES THE STAIRWELL (Glenn, 2026-09-30: "in the building stairwells the wall separating the stairs
// seems to have inverted normals"). Every drywall and stair face whose centre lies inside a stair shaft must face
// INTO the shaft: a probe a few cm along its normal stays inside the shaft's rectangle.
TEST_CASE(stairwell_faces_point_into_the_stairwell) {
    const Poly2 plan = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(20, true);
    const CorePlan core = coreFor(plan, p, entranceEdgeFor(plan, p));
    CHECK(core.valid);
    RenderMesh col;
    const BuildingMesh bm = growInterior(plan, p, 0.0, &col, 3, 6);
    int checked = 0, wrong = 0;
    for (const CoreStair& st : core.stairs) {
        const Poly2 r = st.shaft.rect();
        Poly2 inner = r;   // 3 cm in from the shaft's edges: the skins themselves lie ON the edge
        const Vec2 c = centroid(r);
        for (Vec2& v : inner) v = v + normalize(c - v) * 0.03;
        for (const RenderMesh& part : bm.parts) {
            if (part.materialIndex == static_cast<int>(PartId::GlassClear)) continue;
            for (std::size_t i = 0; i + 2 < part.indices.size(); i += 3) {
                const Vertex& A = part.vertices[part.indices[i]];
                const Vertex& B = part.vertices[part.indices[i + 1]];
                const Vertex& C = part.vertices[part.indices[i + 2]];
                const Vec3 m = (A.position + B.position + C.position) * (1.0 / 3.0);
                if (!pointInPolygon(inner, Vec2(m.x, m.z))) continue;
                const Vec3 n = A.normal;
                if (std::fabs(n.y) > 0.5) continue;   // treads, decks and soffits: not walls
                ++checked;
                const Vec3 probe = m + n * 0.02;
                if (!pointInPolygon(r, Vec2(probe.x, probe.z))) {
                    ++wrong;
                    if (wrong <= 4) std::printf("    [stair] outward face at %.2f %.2f %.2f n %.2f %.2f\n", m.x, m.y, m.z, n.x, n.z);
                }
            }
        }
    }
    std::printf("    [stair] %d wall faces inside the stair shafts, %d facing out\n", checked, wrong);
    CHECK(checked > 0);
    CHECK(wrong == 0);
}

// THE ROOF EXIT (architectural toolkit, issue #105, step 1; Glenn, 2026-10-15: "be able to exit out on the
// roof"): the top storey's flights climb to the roof deck; the bulkhead over the core has a shell, a lid, the
// stair doors open onto the deck, and each stair lands on the deck inside it; the roof slab the grammar draws is
// cut through over the stair shafts.
TEST_CASE(core_stairs_reach_the_roof_through_a_bulkhead) {
    const Poly2 plan = {{0, 0}, {40, 0}, {40, 40}, {0, 40}};
    const BuildingParams p = towerParams(12, true);
    CHECK(coreReachesRoof(p));
    const CorePlan core = coreFor(plan, p, entranceEdgeFor(plan, p));
    CHECK(core.valid);
    CHECK(coreRoofHoles(core).size() == 2);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, p);
    const Real baseY = 10.0;
    const StoreyPlan& top = storeys.back();
    const Real deckY = baseY + top.y0 + top.h + 0.05;
    // The top storey, flights up: the highest tread IS the deck.
    {
        CoreMeshes cm;
        RenderMesh col;
        emitCoreStorey(cm, &col, core, top, baseY, p, true, true);
        Real hi = -1e9;
        for (const Vertex& v : cm.stair.vertices) hi = std::max(hi, (Real)v.position.y);
        CHECK(std::fabs(hi - deckY) < 1e-6);
    }
    // The bulkhead's walls (the exterior's half): a shell whose lid tops out at kBulkheadH + 0.15 over the deck,
    // and no shell face across a stair door's opening.
    {
        CoreMeshes bk;
        emitCoreBulkhead(bk, nullptr, core, deckY, p, true);
        CHECK(!bk.shell.vertices.empty());
        CHECK(!bk.drywall.vertices.empty());
        CHECK(bk.floor.vertices.empty());
        Real lidTop = -1e9;
        for (const Vertex& v : bk.shell.vertices) lidTop = std::max(lidTop, (Real)v.position.y);
        CHECK(std::fabs(lidTop - (deckY + kBulkheadH + 0.15)) < 1e-6);
        for (const CoreStair& st : core.stairs) {
            // a probe inside the ring's front wall (a wall thickness out of the shaft), at the door's centre, 1 m up
            const Vec2 probe = st.shaft.doorFoot() + st.shaft.doorNormal() * 0.075;
            const Real py = deckY + 1.0;
            bool covered = false;
            for (std::size_t i = 0; i + 3 < bk.shell.vertices.size(); i += 4) {
                Real ylo = 1e9, yhi = -1e9;
                Vec2 a(1e9, 1e9), b(-1e9, -1e9);
                for (std::size_t j = 0; j < 4; ++j) {
                    const Vertex& v = bk.shell.vertices[i + j];
                    ylo = std::min(ylo, (Real)v.position.y);
                    yhi = std::max(yhi, (Real)v.position.y);
                    a.x = std::min(a.x, (Real)v.position.x); a.y = std::min(a.y, (Real)v.position.z);
                    b.x = std::max(b.x, (Real)v.position.x); b.y = std::max(b.y, (Real)v.position.z);
                }
                if (yhi - ylo < 0.2) continue;   // the lid
                if (py < ylo || py > yhi) continue;
                // the quad's XZ footprint is a segment: the probe within 3 cm of it (and inside its extent)
                if (probe.x < a.x - 0.03 || probe.x > b.x + 0.03 || probe.y < a.y - 0.03 || probe.y > b.y + 0.03) continue;
                covered = true;
            }
            CHECK(!covered);
        }
    }
    // The streamed half: colliders for the walls, and each stair's roof landing at the deck.
    {
        CoreMeshes land;
        RenderMesh col;
        emitCoreBulkhead(land, &col, core, deckY, p, false);
        CHECK(land.shell.vertices.empty());
        CHECK(!col.indices.empty());
        Real landTop = -1e9;
        for (const Vertex& v : land.floor.vertices) landTop = std::max(landTop, (Real)v.position.y);
        CHECK(std::fabs(landTop - deckY) < 1e-6);
    }
    // The grammar's roof slab: no Roof-part triangle at the deck contains a stair shaft's centre (the hole), and
    // the Trim part carries the bulkhead's shell (something stands above the deck).
    {
        const BuildingMesh bm = growPlanBuilding(plan, p, baseY);
        const std::vector<StoreyPlan> sps = storeyPlans(plan, p);
        const Real deck = baseY + sps.back().y0 + sps.back().h + 0.05;
        for (const CoreStair& st : core.stairs) {
            const Vec2 c = st.shaft.frame.toWorld({st.shaft.width * 0.5, st.shaft.depth * 0.5});
            bool covered = false;
            for (const RenderMesh& part : bm.parts) {
                if (part.materialIndex != static_cast<int>(PartId::Roof)) continue;
                for (std::size_t i = 0; i + 2 < part.indices.size(); i += 3) {
                    Poly2 tri;
                    bool atDeck = true;
                    for (int k = 0; k < 3; ++k) {
                        const Vertex& v = part.vertices[part.indices[i + k]];
                        if (std::fabs(v.position.y - deck) > 1e-4) atDeck = false;
                        tri.push_back(Vec2(v.position.x, v.position.z));
                    }
                    if (atDeck && pointInPolygon(tri, c)) covered = true;
                }
            }
            CHECK(!covered);
        }
        bool shellAbove = false;
        for (const RenderMesh& part : bm.parts)
            if (part.materialIndex == static_cast<int>(PartId::Trim))
                for (const Vertex& v : part.vertices) if (v.position.y > deck + kBulkheadH - 1e-3) shellAbove = true;
        CHECK(shellAbove);
    }
}

// Glenn (2026-10-28): "Sometimes for stairs and elevators the hole for the floor doesn't get cut and you end up going
// through a plane of geometry." Every recipe with a core, on three lots at two seeds: no level face of the exterior
// or the interior lies across a hoistway or a stair's flights at any storey's slab, the ground floor's ceiling
// included.
TEST_CASE(no_slab_covers_a_shaft_on_any_recipe) {
    const Poly2 lots[] = {{{0, 0}, {40, 0}, {40, 40}, {0, 40}}, {{0, 0}, {60, 0}, {60, 48}, {0, 48}},
                          {{0, 0}, {52, 0}, {52, 20}, {0, 20}}};
    int buildings = 0, probes = 0, covered = 0;
    for (int i = 0; i < architectRecipeCount(); ++i) {
        const char* name = architectRecipeName(i);
        for (uint32_t seed : {3u, 17u})
        for (const Poly2& plan : lots) {
            const OBB2 ob = orientedBoundingBox(plan);
            BuildingRecipe r;
            if (!architectRecipeByName(name, seed, 1.0, 2 * std::min(ob.half[0], ob.half[1]), area(plan), r)) continue;
            BuildingParams p = r.params;
            p.openDoorway = true;
            const std::size_t e = entranceEdgeFor(plan, p);
            const CorePlan core = coreFor(plan, p, e);
            if (!core.valid) continue;
            Vec2 at, outward;
            if (garagePortalOf(plan, p, at, outward)) continue;   // (a drivable garage builds no core: its ramps are the way up)
            ++buildings;
            const std::vector<StoreyPlan> sps = storeyPlans(plan, p);
            const BuildingMesh ext = growPlanBuilding(plan, p);
            const BuildingMesh in = growInterior(plan, p, 0.0, nullptr);
            // the points: a hoistway's middle, each flight's middle
            std::vector<Vec2> pts;
            for (const CoreShaft& h : core.hoistways) pts.push_back(h.frame.toWorld({h.width * 0.5, h.depth * 0.5}));
            for (const CoreStair& st : core.stairs) {
                pts.push_back(st.shaft.frame.toWorld({st.flightWidth * 0.5, st.shaft.depth * 0.5}));
                pts.push_back(st.shaft.frame.toWorld({st.shaft.width - st.flightWidth * 0.5, st.shaft.depth * 0.5}));
            }
            // the level triangles of both meshes once, by height (a slab's probes look only at those near its line:
            // the same test as every triangle per probe, which was most of the case's minute -- ADR-0671)
            struct Flat { Real y; Vec2 a, b, c; const char* mesh; int part; };
            std::vector<Flat> flats;
            for (const BuildingMesh* bm : {&ext, &in})
                for (const RenderMesh& part : bm->parts)
                    for (std::size_t t = 0; t + 2 < part.indices.size(); t += 3) {
                        const Vec3 a = part.vertices[part.indices[t]].position;
                        const Vec3 b = part.vertices[part.indices[t + 1]].position;
                        const Vec3 c = part.vertices[part.indices[t + 2]].position;
                        if (std::fabs(a.y - b.y) > 1e-3 || std::fabs(a.y - c.y) > 1e-3) continue;
                        flats.push_back({a.y, {a.x, a.z}, {b.x, b.z}, {c.x, c.z}, bm == &ext ? "exterior" : "interior",
                                         part.materialIndex});
                    }
            std::sort(flats.begin(), flats.end(), [](const Flat& x, const Flat& y) { return x.y < y.y; });
            for (std::size_t k = 1; k < sps.size(); ++k) {
                const Real ySlab = sps[k].y0 + 0.05;
                const Real lo = ySlab - 0.32, hi = ySlab + 0.06;
                const auto first = std::lower_bound(flats.begin(), flats.end(), lo, [](const Flat& f, Real y) { return f.y < y; });
                for (const Vec2& q : pts) {
                    ++probes;
                    const char* hit = nullptr;
                    int hitPart = -1;   // (the part and its height off the slab line say which emitter laid it)
                    Real hitDy = 0;
                    for (auto f = first; f != flats.end() && f->y <= hi && !hit; ++f)
                        if (pointInPolygon(Poly2{f->a, f->b, f->c}, q)) { hit = f->mesh; hitPart = f->part; hitDy = f->y - ySlab; }
                    if (hit) {
                        if (covered < 40)
                            std::printf("    [holes] %s seed %u lot %.0fx%.0f storey %zu/%zu: %s slab over (%.1f, %.1f) part %d dy %.2f\n", name,
                                        seed, 2 * ob.half[0], 2 * ob.half[1], k, sps.size(), hit, q.x, q.y, hitPart, hitDy);
                        ++covered;
                    }
                }
            }
        }
    }
    std::printf("    [holes] %d cored buildings, %d shaft-storey probes, %d covered\n", buildings, probes, covered);
    CHECK(buildings > 20);
    CHECK(covered == 0);
}
