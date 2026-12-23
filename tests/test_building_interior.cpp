// The streamed interior (ADR-0080 Phase 2): deterministic geometry, a stair a
// real character can climb — around the well, up the next flight — and the
// build-on-approach / release-on-leave lifecycle. Walked, not asserted.
#include "test_framework.h"
#include "../src/engine/procgen/city/building_collider.h"
#include "../src/engine/procgen/city/architect.h"
#include "../src/engine/systems/fire_escape_system.h"
#include <unordered_map>
#include "../src/engine/asset_manager.h"
#include "../src/engine/components.h"
#include "../src/engine/mesh_uploader.h"
#include "../src/engine/physics/physics_world.h"
#include "../src/engine/procgen/city/building_records.h"
#include "../src/engine/procgen/city/shape_grammar.h"
#include "../src/engine/systems/building_interior_system.h"
#include "../src/engine/systems/door_system.h"
#include "../src/engine/world.h"
#include "../src/engine/interior_occupants.h"   // planOccupants
#include "../src/engine/prefab_batch.h"         // a building's prefab copies and the places on them
#include "../src/engine/procgen/furniture_library.h"

#include <cmath>
#include <functional>
#include <utility>
#include <vector>

// Twin towers 12 m apart joined by a sky bridge, as (plan, params) per tower; returns the bridge storey.
int twinTowerCellsForTest(const engine::BuildingParams& base, std::vector<std::pair<engine::Poly2, engine::BuildingParams>>& out);

using namespace engine;

namespace {

struct StubUploader : MeshUploader {
    int uploads = 0;
    int removes = 0;
    uint32_t next = 1;
    MeshHandle uploadMesh(const RenderMesh&) override {
        uploads++;
        return MeshHandle{next++, 1};
    }
    void removeMesh(MeshHandle) override { removes++; }
    BoundingSphere getMeshBounds(MeshHandle) const override { return {}; }
};

void walk(PhysicsWorld& world, CharacterId c, const Vec3& vel, int frames) {
    for (int i = 0; i < frames; i++) world.moveCharacter(c, vel, 1.0 / 60.0);
}

BuildingParams interiorParams() {
    BuildingParams p;
    p.floors = 2;            // ground (4.5) + two upper storeys (3.2 each)
    p.groundRetail = true;
    p.walkableGround = true;
    p.openDoorway = true;
    p.seed = 77;
    return p;
}
// Entrance lands on the +Z edge (faceDir default), so the stair takes the
// z=0 edge: foot near (6.1, 1.05), climbing +X, run ~6.7 for the ground
// storey.
const Poly2 kPlan = {{0, 0}, {20, 0}, {20, 15}, {0, 15}};

}  // namespace

TEST_CASE(interior_is_deterministic_and_stays_inside_the_plan) {
    BuildingParams p = interiorParams();
    RenderMesh col1, col2;
    const BuildingMesh a = growInterior(kPlan, p, 0.0, &col1);
    const BuildingMesh b = growInterior(kPlan, p, 0.0, &col2);
    std::size_t va = 0, vb = 0;
    for (const RenderMesh& m : a.parts) va += m.vertices.size();
    for (const RenderMesh& m : b.parts) vb += m.vertices.size();
    CHECK(va > 0);
    CHECK(va == vb);
    CHECK(col1.vertices.size() == col2.vertices.size());
    // The streamed wood part carries AUTHORED, non-constant UVs (the lobby
    // overlay had this gate; the streamed slabs did not, and a flat-grey
    // second floor slipped through as a single clamped sample).
    const PartId floorPart = floorFinishPartFor(interiorParams());
    for (const RenderMesh& m : a.parts) {
        if (m.materialIndex != static_cast<int>(floorPart)) continue;
        float minU = 1e9f, maxU = -1e9f, minV = 1e9f, maxV = -1e9f;
        for (const Vertex& v : m.vertices) {
            minU = std::min(minU, v.u); maxU = std::max(maxU, v.u);
            minV = std::min(minV, v.v); maxV = std::max(maxV, v.v);
        }
        std::printf("    [uv-spread] floor u [%f, %f] v [%f, %f]\n",
                    minU, maxU, minV, maxV);
        CHECK(maxU - minU > 1.0f);
        CHECK(maxV - minV > 1.0f);
    }
    // Everything stays inside the plan bbox (inner shell, stair, slabs).
    for (const RenderMesh& m : a.parts)
        for (const Vertex& v : m.vertices) {
            CHECK(v.position.x > -0.01);
            CHECK(v.position.x < 20.01);
            CHECK(v.position.z > -0.01);
            CHECK(v.position.z < 15.01);
        }
    // One slab level per storey above ground: 4.55 and 7.75.
    for (const Real level : {Real(4.55), Real(7.75)}) {
        bool found = false;
        for (const RenderMesh& m : a.parts)
            for (const Vertex& v : m.vertices)
                if (std::fabs(v.position.y - level) < 1e-6) found = true;
        CHECK(found);
    }
}

TEST_CASE(floor_finishes_are_five_distinct_looks) {
    // Device: "all of the flooring in all of the buildings are the same"
    // and "what are some other floor materials we could create?" -- the
    // finish classes must be MATERIALLY distinct (albedo and/or surface),
    // not tones of one look, and the stone/marble/carpet classes must
    // actually be present so the bakes are reachable.
    BuildingParams p = interiorParams();
    RenderMaterial m[5];
    for (uint32_t k = 0; k < 5; ++k) {
        p.seed = (p.seed & ~uint32_t(0x1C0)) | (k << 6);
        m[k] = floorFinishFor(p);
    }
    for (int a = 0; a < 5; ++a)
        for (int b = a + 1; b < 5; ++b) {
            const bool albedoDiffers =
                std::fabs(m[a].albedo.x - m[b].albedo.x) > 0.05 ||
                std::fabs(m[a].albedo.y - m[b].albedo.y) > 0.05 ||
                std::fabs(m[a].albedo.z - m[b].albedo.z) > 0.05;
            const bool surfaceDiffers = m[a].surface() != m[b].surface();
            CHECK(albedoDiffers || surfaceDiffers);
        }
    bool tile = false, marble = false, carpet = false;
    for (int k = 0; k < 5; ++k) {
        if (m[k].surface() == RenderMaterial::Surface::Concrete) tile = true;
        if (m[k].surface() == RenderMaterial::Surface::Marble) marble = true;
        if (m[k].surface() == RenderMaterial::Surface::Carpet) carpet = true;
    }
    CHECK(tile);
    CHECK(marble);
    CHECK(carpet);
}

TEST_CASE(interior_paint_varies_and_stays_bright) {
    // Device: "not all just white walls" -- then, of the first palette,
    // "most buildings I entered they were still white": variety must be
    // READABLE, not just numerically distinct. At most ONE palette entry
    // may sit within a white-band (all channels > 0.78 and near-equal),
    // every channel stays >= 0.45, and all eight entries differ.
    BuildingParams p = interiorParams();
    int distinct = 0, whites = 0;
    Vec3 seen[8];
    for (uint32_t k = 0; k < 8; ++k) {
        p.seed = (p.seed & ~uint32_t(0x3800)) | (k << 11);
        const Vec3 c = interiorPaintFor(p);
        CHECK(c.x > 0.45);
        CHECK(c.y > 0.45);
        CHECK(c.z > 0.45);
        const Real mx = std::max(c.x, std::max(c.y, c.z));
        const Real mn = std::min(c.x, std::min(c.y, c.z));
        if (mn > 0.78 && mx - mn < 0.1) ++whites;
        bool fresh = true;
        for (int j = 0; j < distinct; ++j)
            if (std::fabs(seen[j].x - c.x) < 0.02 &&
                std::fabs(seen[j].y - c.y) < 0.02 &&
                std::fabs(seen[j].z - c.z) < 0.02)
                fresh = false;
        if (fresh) seen[distinct++] = c;
    }
    std::printf("    [paint] %d distinct paints, %d white-band\n",
                distinct, whites);
    CHECK(distinct >= 6);
    CHECK(whites <= 1);
}

TEST_CASE(stairs_pick_their_own_finish) {
    // Device: "could we apply different materials to the stairs for
    // different looks" -- the stair finish is an INDEPENDENT axis: a seed
    // exists where the stair differs from the floor (stone stair, wood
    // floor), and the matched-set class follows the floor exactly.
    BuildingParams p = interiorParams();
    // Floor class 0 (walnut wood), stair class 3 (stone).
    p.seed = (p.seed & ~uint32_t(0x1C0)) & ~uint32_t(0x600);
    p.seed |= (3u << 9);
    CHECK(floorFinishFor(p).surface() ==
          RenderMaterial::Surface::WoodSiding);
    CHECK(stairFinishFor(p).surface() ==
          RenderMaterial::Surface::Concrete);
    CHECK(stairFinishPartFor(p) == PartId::InteriorFloorTile);
    // Stair class 0 = matched set: identical material to the floor.
    p.seed &= ~uint32_t(0x600);
    const RenderMaterial f = floorFinishFor(p), st = stairFinishFor(p);
    CHECK(st.surface() == f.surface());
    CHECK(std::fabs(st.albedo.x - f.albedo.x) < 1e-9);
    CHECK(stairFinishPartFor(p) == floorFinishPartFor(p));
}

TEST_CASE(side_bay_edge_keeps_its_interior_wall) {
    // Device: "an interior wall was missing... completely see through to
    // the outside world." The attached-garage (sideBays) edge continued
    // past the inner-shell emission -- from inside, no wall at all. The
    // sealing pane replaces a RICHER shell (fewer tris than a windowed
    // wall), so a total-count census reads backwards; the honest gate is
    // COVERAGE: every edge of the rect plan must have Interior-part
    // triangles in its inset band. The broken bay edge had ZERO.
    BuildingParams p = interiorParams();
    p.floors = 1;
    p.sideBays = 1;
    const BuildingMesh bm =
        growPlanBuilding(kPlan, p, 0.0, FacadeDetail::Full);
    const Real gh = p.groundHeight;
    struct Band { int axis; Real lo, hi; };   // axis 0 = x, 1 = z
    const Band bands[4] = {{0, 0.35, 0.9}, {0, 19.1, 19.65},
                           {1, 0.35, 0.9}, {1, 14.1, 14.65}};
    int found[4] = {0, 0, 0, 0};
    for (const RenderMesh& m : bm.parts) {
        if (m.materialIndex != static_cast<int>(PartId::Interior)) continue;
        for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3) {
            bool in[4] = {true, true, true, true};
            for (int k = 0; k < 3 && (in[0] || in[1] || in[2] || in[3]);
                 ++k) {
                const Vec3& v = m.vertices[m.indices[i + k]].position;
                if (v.y > gh + 0.6) { in[0] = in[1] = in[2] = in[3] = false; }
                for (int b = 0; b < 4; ++b) {
                    const Real c = bands[b].axis == 0 ? v.x : v.z;
                    if (c < bands[b].lo || c > bands[b].hi) in[b] = false;
                }
            }
            for (int b = 0; b < 4; ++b)
                if (in[b]) ++found[b];
        }
    }
    std::printf("    [side-bay] inset-band tris %d %d %d %d\n", found[0],
                found[1], found[2], found[3]);
    for (int b = 0; b < 4; ++b) CHECK(found[b] >= 2);
}

TEST_CASE(character_climbs_the_stair_around_the_well_to_the_top) {
    BuildingParams p = interiorParams();
    const InteriorLayout il =
        interiorLayout(kPlan, p, entranceEdgeFor(kPlan, p));
    CHECK(il.hasStair);
    {   // Layout probe: pin the numbers the climb runs against.
        Real wx0 = 1e9, wx1 = -1e9, wz0 = 1e9, wz1 = -1e9;
        for (const Vec2& v : il.well) {
            wx0 = std::min(wx0, v.x); wx1 = std::max(wx1, v.x);
            wz0 = std::min(wz0, v.y); wz1 = std::max(wz1, v.y);
        }
        std::printf("    [layout] foot=(%.2f,%.2f) dir=(%.2f,%.2f) "
                    "run=%.2f tread=%.2f well x[%.2f,%.2f] z[%.2f,%.2f]\n",
                    il.stairFoot.x, il.stairFoot.y, il.stairDir.x,
                    il.stairDir.y, il.run, il.tread, wx0, wx1, wz0, wz1);
    }
    RenderMesh collider;
    growInterior(kPlan, p, 0.0, &collider);
    CHECK(!collider.indices.empty());

    PhysicsWorld world;
    world.initialize();
    world.addBox(Vec3(60, 0.5, 60), Vec3(0, -0.5, 0), Quat::identity(),
                 BodyMotion::Static);   // the ground floor stand-in
    std::vector<Vec3> verts;
    verts.reserve(collider.vertices.size());
    for (const Vertex& v : collider.vertices) verts.push_back(v.position);
    std::vector<uint32_t> idx = collider.indices;
    const std::size_t oneSided = idx.size();
    for (std::size_t i = 0; i + 2 < oneSided; i += 3) {
        idx.push_back(idx[i]);
        idx.push_back(idx[i + 2]);
        idx.push_back(idx[i + 1]);
    }
    world.addMesh(verts, idx, Vec3(), 0.85);

    // All targets derive from the layout: foot, run and arrival move with
    // the stair pitch, so re-tuning the pitch never breaks the gate.
    const Real sz = il.stairFoot.y;
    const Real sx0 = il.stairFoot.x;              // flight foot
    const Real sxT = sx0 + il.run + 1.2;          // past the top tread
    CharacterId c = world.addCharacter(0.8, 0.3, Vec3(sx0 - 1.6, 1.2, sz));
    world.optimizeBroadPhase();
    walk(world, c, Vec3(), 60);
    CHECK_APPROX(world.characterPosition(c).y, 1.1, 0.15);
    // Steer toward a waypoint instead of dead reckoning: stairs cut walking
    // speed roughly in half (measured by the climb probe below), so blind
    // fixed-frame legs overshoot on floors and stop short on flights.
    auto walkTo = [&](Real tx, Real tz, int maxFrames) {
        for (int i = 0; i < maxFrames; ++i) {
            const Vec3 p = world.characterPosition(c);
            const Real dx = tx - p.x, dz = tz - p.z;
            const Real len = std::sqrt(dx * dx + dz * dz);
            if (len < 0.15) break;
            world.moveCharacter(
                c, Vec3(dx / len * 1.2, 0, dz / len * 1.2), 1.0 / 60.0);
        }
    };

    // Up flight 1 (ground -> storey 1 at 4.55), stopping just past the top.
    walkTo(sxT, sz, 1200);
    Vec3 pos = world.characterPosition(c);
    std::printf("    [climb] flight1 end x=%.2f y=%.2f z=%.2f\n", pos.x,
                pos.y, pos.z);
    CHECK(pos.x > sxT - 0.7);
    CHECK_APPROX(pos.y, 4.55 + 1.1, 0.25);

    // Around the well on the storey-1 floor (the hole spans x 8.2..12.9,
    // z 0.4..1.7): sidestep clear of it, walk back along it, return to the
    // stair line at the flight-2 foot. Never leaves the floor.
    walkTo(sxT, sz + 2.2, 400);
    walkTo(sx0 - 0.3, sz + 2.2, 1000);
    walkTo(sx0 - 0.3, sz, 400);
    pos = world.characterPosition(c);
    std::printf("    [climb] around-well x=%.2f y=%.2f z=%.2f\n", pos.x,
                pos.y, pos.z);
    CHECK(pos.x < sx0 + 0.4);
    CHECK_APPROX(pos.y, 4.55 + 1.1, 0.25);    // still ON the floor, not down

    // Up flight 2 (storey 1 -> storey 2 at 7.75). Chunked, with probe
    // prints: when a pitch change stalls the climb, the stall point is
    // what names the obstacle.
    for (int leg = 0; leg < 8; ++leg) {
        walkTo(sxT, sz, 150);
        const Vec3 lp = world.characterPosition(c);
        std::printf("    [climb] f2 leg %d x=%.2f y=%.2f z=%.2f\n", leg,
                    lp.x, lp.y, lp.z);
    }
    pos = world.characterPosition(c);
    std::printf("    [climb] flight2 end x=%.2f y=%.2f z=%.2f\n", pos.x,
                pos.y, pos.z);
    CHECK(pos.x > sxT - 0.7);
    CHECK_APPROX(pos.y, 7.75 + 1.1, 0.25);

    // And back down flight 2 to the storey-1 floor.
    walkTo(sx0 - 1.2, sz, 1400);
    pos = world.characterPosition(c);
    std::printf("    [climb] descent x=%.2f y=%.2f z=%.2f\n", pos.x, pos.y,
                pos.z);
    CHECK_APPROX(pos.y, 4.55 + 1.1, 0.35);
    world.shutdown();
}

TEST_CASE(interior_system_builds_on_approach_and_releases_on_leave) {
    World world;
    PhysicsWorld phys;
    phys.initialize();
    StubUploader uploader;
    AssetManager assets(uploader);

    CityBuildings cb;
    BuildingRecord r;
    r.plan = kPlan;
    r.baseY = 0;
    r.groundY = -0.45;
    r.height = 12.0;
    r.params = interiorParams();
    r.doors.push_back({Vec2(10, 15), Vec2(0, 1), 2.0, 2.7});
    r.enterable = true;
    r.recipe = "lab";
    r.type = "civic";
    r.district = "test";
    cb.records.push_back(r);
    cb.buildIndex();
    world.add<CityBuildings>(world.create(), std::move(cb));

    BuildingInteriorSystem sys(nullptr);
    const int baselineBodies = phys.bodyCount();

    // Far outside: nothing builds.
    sys.step(world, &phys, assets, nullptr, Vec3(10, 1, 80));
    CHECK(sys.residentCount() == 0);

    // Walking along the street BESIDE the building, out of the door's
    // 6 m reach: never builds. (Directly in FRONT of the door a passer-by
    // DOES build — that is the approach trigger working as designed.)
    sys.step(world, &phys, assets, nullptr, Vec3(1, 1, 16.5));
    CHECK(sys.residentCount() == 0);

    // At the door, in front: resident within one step.
    sys.step(world, &phys, assets, nullptr, Vec3(10, 1, 17.5));
    CHECK(sys.residentCount() == 1);
    CHECK(phys.bodyCount() == baselineBodies + 1);
    CHECK(uploader.uploads > 0);

    // Inside: stays.
    sys.step(world, &phys, assets, nullptr, Vec3(10, 1, 8));
    CHECK(sys.residentCount() == 1);

    // 45+ m from every door: released at once (body), mesh free rate-limited.
    sys.step(world, &phys, assets, nullptr, Vec3(10, 1, 65));
    CHECK(sys.residentCount() == 0);
    CHECK(phys.bodyCount() == baselineBodies);
    CHECK(uploader.removes == 0);   // queued, not yet freed
    for (int i = 0; i < 130; ++i)
        sys.step(world, &phys, assets, nullptr, Vec3(10, 1, 65));
    CHECK(uploader.removes > 0);    // the rate limiter let one through
    phys.shutdown();
}


// A TOWER IS APPROACHED BY ITS SKY BRIDGE TOO (ADR-0179; Glenn, 2026-10-21: "I'm standing in front of a skybridge
// and I can't cross it!"): on the bridge, a few metres short of the far tower's link door, that tower is grown -- and
// round the bridge's storey, not its lobby, so there is a floor to step onto.
TEST_CASE(interior_system_builds_the_far_tower_from_its_sky_bridge) {
    World world;
    PhysicsWorld phys;
    phys.initialize();
    StubUploader uploader;
    AssetManager assets(uploader);
    std::vector<std::pair<Poly2, BuildingParams>> cells;
    const int k = twinTowerCellsForTest(interiorParams(), cells);   // test_building_collider.cpp (cells.h's Transform
                                                                   // and components.h's cannot share a file)
    CHECK(cells.size() == 2 && k > 0);
    if (cells.size() != 2) { phys.shutdown(); return; }
    CityBuildings cb;
    for (const auto& [plan, params] : cells) {
        BuildingRecord r;
        r.plan = plan;
        r.baseY = 0;
        r.groundY = -0.45;
        r.height = params.groundHeight + params.floors * params.floorHeight;
        r.params = params;
        r.enterable = true;
        r.recipe = "twin_towers";
        r.type = "commercial";
        r.district = "test";
        cb.records.push_back(r);
    }
    cb.buildIndex();
    const std::vector<LinkDoor> db = linkDoors(cells[1].first, cells[1].second, k, 0);
    CHECK(db.size() == 1);
    if (db.empty()) { phys.shutdown(); return; }
    world.add<CityBuildings>(world.create(), std::move(cb));
    BuildingInteriorSystem sys(nullptr);
    const Vec2 at = (db[0].a + db[0].b) * 0.5 + db[0].n * 3.0;   // on the bridge, 3 m short of b's door
    for (int i = 0; i < 3; ++i) sys.step(world, &phys, assets, nullptr, Vec3(at.x, db[0].y0 + 1.1, at.y));
    int k0 = 0, k1 = 0;
    sys.residentWindow(1, k0, k1);
    std::printf("    [sky bridge] the far tower resident with storeys [%d, %d) for the bridge's storey %d\n", k0, k1, k);
    CHECK(k1 != 0);                                // resident
    CHECK(k0 <= k && (k1 < 0 || k < k1));          // round the bridge's storey
    phys.shutdown();
}

TEST_CASE(jolt_mesh_cost_scales_sanely) {
    // ADR-0080 2c: the unowned number — what a MeshShape build costs at
    // interior sizes. Sanity gate is generous (< 50 us/tri); the printed
    // us/tri is the measurement. If an interior's addMesh ever exceeds ~4 ms
    // the build moves to ctx.jobs (the plan's stated threshold).
    PhysicsWorld world;
    world.initialize();
    for (const int quads : {117, 1167, 11667}) {
        std::vector<Vec3> verts;
        std::vector<uint32_t> idx;
        verts.reserve(static_cast<std::size_t>(quads) * 4);
        const int side = std::max(1, static_cast<int>(std::sqrt(quads)));
        int q = 0;
        for (int gz = 0; gz < side && q < quads; ++gz)
            for (int gx = 0; gx < side * 2 && q < quads; ++gx, ++q) {
                const uint32_t s0 = static_cast<uint32_t>(verts.size());
                const double x = gx * 1.0, z = gz * 1.0,
                             y = 0.02 * ((gx * 7 + gz * 13) % 11);
                verts.push_back(Vec3(x, y, z));
                verts.push_back(Vec3(x + 1, y, z));
                verts.push_back(Vec3(x + 1, y, z + 1));
                verts.push_back(Vec3(x, y, z + 1));
                idx.insert(idx.end(), {s0, s0 + 1, s0 + 2, s0, s0 + 2, s0 + 3});
            }
        const std::size_t tris = idx.size() / 3;
        const auto t0 = std::chrono::steady_clock::now();
        PhysicsBodyId id = world.addMesh(verts, idx, Vec3(), 0.5);
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0)
                              .count();
        std::printf("    [jolt-mesh] tris=%zu addMesh=%.3f ms (%.2f us/tri)\n",
                    tris, ms, ms * 1000.0 / static_cast<double>(tris));
        CHECK(id != INVALID_PHYSICS_BODY);
        CHECK(ms * 1000.0 / static_cast<double>(tris) < 50.0);
        world.removeBody(id);
    }
    world.shutdown();
}


TEST_CASE(door_leaf_swings_away_from_the_mover) {
    // Glenn's rule (ADR-0080): the leaf gets OUT OF THE WAY. Door at the
    // origin, outward normal +Z. -1 = swings inside, +1 = swings outside.
    const Vec2 foot(0, 0), n(0, 1);
    // Walking IN from the street (moving -Z): the leaf leads them inward.
    CHECK(doorSwingSign(Vec2(0, 1.5), Vec2(0, -1.2), foot, n) < 0);
    // Walking OUT from the lobby (moving +Z): it leads them outward.
    CHECK(doorSwingSign(Vec2(0, -1.5), Vec2(0, 1.2), foot, n) > 0);
    // Standing still OUTSIDE: it swings to the side they are not on.
    CHECK(doorSwingSign(Vec2(0, 1.0), Vec2(0, 0), foot, n) < 0);
    // Standing still INSIDE: likewise, away from them.
    CHECK(doorSwingSign(Vec2(0, -1.0), Vec2(0, 0), foot, n) > 0);
    // Sidling along the wall (tangential velocity): position decides.
    CHECK(doorSwingSign(Vec2(1.0, 0.8), Vec2(1.2, 0), foot, n) < 0);
}

// THE FIRE ESCAPE IS A WAY UP (Glenn, 2026-10-01: "different ways up to the second floor of a building"). An
// attached walk-up's steel stair, walked: from the yard up the first flight to the first floor's landing, along the
// landing to the next flight's foot, and up it to the second floor's. The colliders are the streamed interior's.
// THE STAIR MOVES INBOARD, WALKED (issue #105, step 1c): a coreless setback tower climbs by stair runs -- a new
// straight stair on each shrunken tier, its first flight leaving the storey the last run arrived at, that storey an
// open transfer floor. The walker climbs the last flight of run 0 onto the transfer storey, crosses it to run 1's
// foot and climbs run 1's first flight: three storeys, two stairs, one floor between.
TEST_CASE(character_climbs_the_straight_stair_through_a_setback) {
    const Poly2 plan = {{-12, -10}, {12, -10}, {12, 10}, {-12, 10}};
    BuildingParams p;
    p.floors = 16;
    p.curtainWall = true;
    p.walkableGround = true;
    p.openDoorway = true;
    p.seed = 5;
    p.core = 1;   // never: the straight stair is the way up
    p.setbackFloors = 5;
    p.setbackEvery = 2.0;
    const std::vector<StoreyPlan> st = storeyPlans(plan, p);
    const std::vector<StairRun> runs = stairRuns(plan, p, entranceEdgeFor(plan, p), st);
    CHECK(runs.size() >= 2);
    if (runs.size() < 2) return;
    const StairRun& r0 = runs[0];
    const StairRun& r1 = runs[1];
    const int kT = r0.k1;   // the transfer storey
    CHECK(r1.k0 == kT);
    std::printf("    [transfer] run 0 storeys %d..%d foot (%.2f,%.2f) dir (%.1f,%.1f) run %.2f; run 1 storeys %d..%d foot (%.2f,%.2f)\n",
                r0.k0, r0.k1, r0.il.stairFoot.x, r0.il.stairFoot.y, r0.il.stairDir.x, r0.il.stairDir.y, r0.il.run, r1.k0, r1.k1,
                r1.il.stairFoot.x, r1.il.stairFoot.y);
    RenderMesh collider;
    growInterior(plan, p, 0.0, &collider, kT - 1, kT + 2);   // the storeys round the transfer, as the streamer would
    CHECK(!collider.indices.empty());
    PhysicsWorld world;
    world.initialize();
    std::vector<Vec3> verts;
    for (const Vertex& v : collider.vertices) verts.push_back(v.position);
    std::vector<uint32_t> idx = collider.indices;
    const std::size_t oneSided = idx.size();
    for (std::size_t i = 0; i + 2 < oneSided; i += 3) { idx.push_back(idx[i]); idx.push_back(idx[i + 2]); idx.push_back(idx[i + 1]); }
    world.addMesh(verts, idx, Vec3(), 0.85);
    auto floorY = [&](int k) { return st[static_cast<std::size_t>(k)].y0 + 0.05; };
    // On storey kT-1's floor, 1.6 m before run 0's foot.
    const Vec2 f0 = r0.il.stairFoot, d0 = r0.il.stairDir;
    const Vec2 start = f0 - d0 * 1.6;
    CharacterId c = world.addCharacter(0.8, 0.3, Vec3(start.x, floorY(kT - 1) + 1.1 + 0.05, start.y));
    world.optimizeBroadPhase();
    walk(world, c, Vec3(), 60);
    CHECK_APPROX(world.characterPosition(c).y, floorY(kT - 1) + 1.1, 0.2);
    auto walkTo = [&](const Vec2& t, int maxFrames) {
        for (int i = 0; i < maxFrames; ++i) {
            const Vec3 q = world.characterPosition(c);
            const Real dx = t.x - q.x, dz = t.y - q.z;
            const Real len = std::sqrt(dx * dx + dz * dz);
            if (len < 0.15) break;
            world.moveCharacter(c, Vec3(dx / len * 1.2, 0, dz / len * 1.2), 1.0 / 60.0);
        }
    };
    // Up run 0's last flight onto the transfer storey.
    walkTo(f0 + d0 * (r0.il.run + 1.2), 1500);
    Vec3 pos = world.characterPosition(c);
    std::printf("    [transfer] up run 0: (%.2f, %.2f, %.2f), floor %.2f\n", pos.x, pos.y, pos.z, floorY(kT));
    CHECK_APPROX(pos.y, floorY(kT) + 1.1, 0.25);
    // Across the open transfer floor to run 1's foot, round run 1's flight (not under it: the soffit comes down to
    // the floor at the foot): inboard of its line by 1.7 m, along, then in to its foot.
    const Vec2 f1 = r1.il.stairFoot, d1 = r1.il.stairDir;
    const Vec2 n1(-d1.y, d1.x);   // inboard of the wall run 1 hugs
    const Vec2 foot1 = f1 - d1 * 1.6;
    const Vec2 top0 = f0 + d0 * (r0.il.run + 1.2);
    walkTo(top0 + n1 * (dot(f1 - top0, n1) + 1.7), 600);
    walkTo(foot1 + n1 * 1.7, 1200);
    walkTo(foot1, 400);
    pos = world.characterPosition(c);
    std::printf("    [transfer] at run 1's foot: (%.2f, %.2f, %.2f) wanted (%.2f, %.2f)\n", pos.x, pos.y, pos.z, foot1.x, foot1.y);
    CHECK_APPROX(pos.y, floorY(kT) + 1.1, 0.25);
    CHECK(std::fabs(pos.x - foot1.x) < 0.5 && std::fabs(pos.z - foot1.y) < 0.5);
    // Up run 1's first flight.
    walkTo(f1 + d1 * (r1.il.run + 1.2), 1500);
    pos = world.characterPosition(c);
    std::printf("    [transfer] up run 1: (%.2f, %.2f, %.2f), floor %.2f\n", pos.x, pos.y, pos.z, floorY(kT + 1));
    CHECK_APPROX(pos.y, floorY(kT + 1) + 1.1, 0.25);
    world.shutdown();
}

TEST_CASE(character_climbs_the_fire_escape_from_the_yard) {
    const Poly2 plan = {{-6, -9}, {6, -9}, {6, 9}, {-6, 9}};
    BuildingParams p = interiorParams();
    p.floors = 3;
    p.partyWalls = 2;
    p.partyN[0] = Vec2(-1, 0); p.partyAt[0] = 6;
    p.partyN[1] = Vec2(1, 0);  p.partyAt[1] = 6;
    p.backDoor = true;
    p.fireEscape = true;
    RenderMesh collider;
    growInterior(plan, p, 0.0, &collider);
    const std::vector<StoreyPlan> st = storeyPlans(plan, p);
    // (the escape's shape, only to find its ends; the solid one is the FireEscapeSystem's own, below)
    const RenderMesh escape = fireEscapeCollider(plan, p, 0.0);
    // The escape on the rear (z = -9) face: the back door takes the end bay (x -6..-2), the stair the rest -- flights in
    // the outer strip (z -9.95..-10.80), balconies along the wall (z -9.05..-9.95).
    Real fx0 = 1e9, fx1 = -1e9, bx0 = 1e9;   // the first step over the yard, the balconies' two ends
    for (const Vertex& v : escape.vertices) {
        if (v.position.z > -9.9 || v.position.z < -10.9) continue;
        if (v.position.y > 0.1 && v.position.y < 0.5) fx0 = std::min(fx0, v.position.x);
        if (std::fabs(v.position.y - st[1].y0) < 0.05) { fx1 = std::max(fx1, v.position.x); bx0 = std::min(bx0, v.position.x); }
    }
    std::printf("    [escape] first flight foot x %.2f, platform end x %.2f, storeys at %.2f %.2f\n", fx0, fx1,
                st[1].y0, st[2].y0);
    CHECK(fx0 > -2.5 && fx0 < 2.0);
    CHECK(bx0 > -2.5 && bx0 < fx1 - 3.0);

    PhysicsWorld world;
    world.initialize();
    world.addBox(Vec3(60, 0.5, 60), Vec3(0, -0.5, 0), Quat::identity(), BodyMotion::Static);   // the yard
    world.addBox(Vec3(6, 8, 9), Vec3(0, 8, 0), Quat::identity(), BodyMotion::Static);           // the building
    std::vector<Vec3> verts;
    for (const Vertex& v : collider.vertices) verts.push_back(v.position);
    std::vector<uint32_t> idx = collider.indices;
    const std::size_t oneSided = idx.size();
    for (std::size_t i = 0; i + 2 < oneSided; i += 3) {
        idx.push_back(idx[i]);
        idx.push_back(idx[i + 2]);
        idx.push_back(idx[i + 1]);
    }
    world.addMesh(verts, idx, Vec3(), 0.85);
    // solid as the game makes it: the system's own work, from the building's record
    CityBuildings city;
    city.records.emplace_back();
    city.records[0].plan = plan;
    city.records[0].params = p;
    std::unordered_map<std::size_t, uint64_t> escapes;
    syncFireEscapes(world, city, Vec3(0, 1, -12), escapes);
    CHECK(escapes.size() == 1 && escapes[0] != kNoEscape);
    const Real zo = -10.37, zi = -9.5;
    CharacterId c = world.addCharacter(0.8, 0.3, Vec3(fx0 - 1.2, 1.2, zo));
    world.optimizeBroadPhase();
    walk(world, c, Vec3(), 60);
    auto walkTo = [&](Real tx, Real tz, int maxFrames) {
        for (int i = 0; i < maxFrames; ++i) {
            const Vec3 q = world.characterPosition(c);
            const Real dx = tx - q.x, dz = tz - q.z;
            const Real len = std::sqrt(dx * dx + dz * dz);
            if (len < 0.15) break;
            world.moveCharacter(c, Vec3(dx / len * 1.2, 0, dz / len * 1.2), 1.0 / 60.0);
        }
    };
    const Real top = fx1 - 0.4;   // on the arrival platform
    walkTo(top, zo, 1500);
    Vec3 pos = world.characterPosition(c);
    std::printf("    [escape] flight 1 end x=%.2f y=%.2f z=%.2f\n", pos.x, pos.y, pos.z);
    CHECK_APPROX(pos.y, st[1].y0 + 1.1, 0.25);
    walkTo(top, zi, 300);                 // onto the landing along the wall
    walkTo(bx0 + 0.45, zi, 1200);          // back along it to the foot landing
    pos = world.characterPosition(c);
    std::printf("    [escape] landing 1 x=%.2f y=%.2f z=%.2f\n", pos.x, pos.y, pos.z);
    CHECK_APPROX(pos.y, st[1].y0 + 1.1, 0.25);
    CHECK(pos.x < bx0 + 0.8);
    walkTo(bx0 + 0.45, zo, 300);          // out onto it, before the first step
    CHECK_APPROX(world.characterPosition(c).y, st[1].y0 + 1.1, 0.1);
    walkTo(top, zo, 1500);
    pos = world.characterPosition(c);
    std::printf("    [escape] flight 2 end x=%.2f y=%.2f z=%.2f\n", pos.x, pos.y, pos.z);
    CHECK_APPROX(pos.y, st[2].y0 + 1.1, 0.25);
    world.shutdown();
}

// A TOWER'S OTHER STOREYS KEEP THEIR BALCONY DOORS SHUT: only the storeys round the player have rooms, so only their
// doorways open. (With any rooms at all, every balcony of the tower used to be a hole to see through.)
TEST_CASE(interior_system_keeps_a_towers_other_balcony_doors_shut) {
    int towers = 0;
    for (uint32_t seed : {3u, 8u, 21u}) {
        BuildingRecipe made;
        const Poly2 plan = {{0, 0}, {15, 0}, {15, 20}, {0, 20}};
        if (!architectRecipeByName("condo_tower", seed, 0.5, 15, 300, made)) continue;
        World world;
        PhysicsWorld phys;
        phys.initialize();
        StubUploader uploader;
        AssetManager assets(uploader);
        BuildingRecord r;
        r.plan = plan;
        r.baseY = 0;
        r.groundY = -0.45;
        r.params = made.params;
        r.params.floors = 14;
        r.params.openDoorway = true;
        r.height = r.params.groundHeight + r.params.floors * r.params.floorHeight;
        r.doors.push_back({Vec2(7.5, 20), Vec2(0, 1), 2.0, 2.7});
        r.enterable = true;
        r.recipe = "condo_tower";
        r.type = "home";
        r.district = "test";
        const std::vector<BalconyDoor> bal = balconyDoors(plan, r.params, 0.0);
        std::function<std::size_t(int, int)> outside = [&](int k0, int k1) {
            std::size_t n = 0;
            for (const BalconyDoor& d : bal) n += d.storey < k0 || (k1 >= 0 && d.storey >= k1);
            return n;
        };
        const Real sixth = r.params.groundHeight + 5 * r.params.floorHeight + 1.0;
        CityBuildings cb;
        cb.records.push_back(r);
        cb.buildIndex();
        world.add<CityBuildings>(world.create(), std::move(cb));
        BuildingInteriorSystem sys(nullptr);
        int k0 = 0, k1 = 0;
        // down the street: no rooms, every door shut
        for (int i = 0; i < 12; ++i) sys.step(world, &phys, assets, nullptr, Vec3(7.5, 1, 90));
        CHECK(sys.residentCount() == 0);
        CHECK(!bal.empty() && sys.shutDoorCount(0) == bal.size() + 1);
        // at its street door: the first storeys' rooms, the rest shut
        for (int i = 0; i < 12; ++i) sys.step(world, &phys, assets, nullptr, Vec3(7.5, 1, 22));
        sys.residentWindow(0, k0, k1);
        CHECK(k0 == 0 && k1 == 3);
        CHECK(outside(k0, k1) > 0 && sys.shutDoorCount(0) == outside(k0, k1));
        // on its sixth storey: the storeys round it
        for (int i = 0; i < 12; ++i) sys.step(world, &phys, assets, nullptr, Vec3(7.5, sixth, 10));
        sys.residentWindow(0, k0, k1);
        CHECK(k0 > 0 && k1 > k0);
        CHECK(sys.shutDoorCount(0) == outside(k0, k1));
        // and away again: all shut
        for (int i = 0; i < 12; ++i) sys.step(world, &phys, assets, nullptr, Vec3(7.5, 1, 90));
        CHECK(sys.residentCount() == 0);
        CHECK(sys.shutDoorCount(0) == bal.size() + 1);
        ++towers;
        phys.shutdown();
    }
    CHECK(towers > 0);
}

// OUT ONTO THE BALCONY AND BACK (Glenn, 2026-12-22: "There are some buildings with balconies that you can't enter ... can
// you fix them so you can enter them and go to the rooms and out onto the balcony"): every condo of every size and seed
// is one people can climb, and through each balcony door a character walks out, is held by the railing, and comes in again.
TEST_CASE(character_walks_out_onto_every_balcony_and_back) {
    int doors = 0, decks = 0, failed = 0;
    for (const char* name : {"garden_condo", "terrace_condo", "condo_tower"})
        for (const Vec2& size : {Vec2(9, 10), Vec2(11, 17), Vec2(15, 20), Vec2(20, 29)})
            for (uint32_t seed : {3u, 8u, 21u}) {
                BuildingRecipe r;
                if (!architectRecipeByName(name, seed, 0.5, size.x, size.x * size.y, r)) continue;
                const Poly2 plan = {{-size.x / 2, -size.y / 2}, {size.x / 2, -size.y / 2}, {size.x / 2, size.y / 2}, {-size.x / 2, size.y / 2}};
                BuildingParams p = r.params;
                p.openDoorway = true;
                const bool climbs = coreFor(plan, p, entranceEdgeFor(plan, p)).valid || stairReachesTop(plan, p);
                if (!climbs) { std::printf("    [balcony] %s %gx%g seed %u, %d floors: no way up\n", name, size.x, size.y, seed, p.floors); ++failed; continue; }
                const std::vector<BalconyDoor> bal = balconyDoors(plan, p, 0.0);
                if (bal.empty()) { std::printf("    [balcony] %s %gx%g seed %u: no balcony doors\n", name, size.x, size.y, seed); ++failed; continue; }
                PhysicsWorld world;
                world.initialize();
                auto solid = [&](std::vector<Vec3> v, std::vector<uint32_t> idx) {
                    const std::size_t one = idx.size();
                    for (std::size_t i = 0; i + 2 < one; i += 3) { idx.push_back(idx[i]); idx.push_back(idx[i + 2]); idx.push_back(idx[i + 1]); }
                    world.addMesh(v, idx, Vec3(), 0.85);
                };
                RenderMesh in;
                growInterior(plan, p, 0.0, &in);
                std::vector<Vec3> verts;
                for (const Vertex& v : in.vertices) verts.push_back(v.position);
                solid(verts, in.indices);
                std::vector<Vec3> V;
                std::vector<uint32_t> I;
                if (!appendBuildingTiers(V, I, plan, p, 0.0, 0.0, {}, {}, {})) {   // (a pitched roof: the one prism, as the loader does)
                    const std::vector<WallCut> cuts = balconyCuts(plan, bal);
                    appendBuildingPrism(V, I, plan, -0.5, p.groundHeight + p.floors * p.floorHeight, 0.05, {}, 0.0, {}, &cuts);
                }
                solid(V, I);
                CityBuildings city;
                city.records.emplace_back();
                city.records[0].plan = plan;
                city.records[0].params = p;
                std::unordered_map<std::size_t, uint64_t> bodies;
                syncFireEscapes(world, city, Vec3(0, 1, 0), bodies);
                world.optimizeBroadPhase();
                const std::size_t step = std::max<std::size_t>(1, bal.size() / 6);
                for (std::size_t i = seed % step; i < bal.size(); i += step) {
                    const BalconyDoor& d = bal[i];
                    const Vec2 m = (d.a + d.b) * 0.5, from = m - d.n * (interiorWallInset(p) + 0.9);
                    CharacterId c = world.addCharacter(0.8, 0.3, Vec3(from.x, d.y0 + 1.2, from.y));
                    walk(world, c, Vec3(), 30);
                    walk(world, c, Vec3(d.n.x, 0, d.n.y) * 1.2, 260);   // (out, and on against the railing)
                    const Vec3 out = world.characterPosition(c);
                    const Real far = dot(Vec2(out.x, out.z) - m, d.n);
                    walk(world, c, Vec3(d.n.x, 0, d.n.y) * -1.2, 125);   // (2.5 m: in at the door, short of the stairs)
                    const Vec3 back = world.characterPosition(c);
                    const Real home = dot(Vec2(back.x, back.z) - m, d.n);
                    const bool ok = far > 0.5 && (d.deep <= 0 || far < d.deep) && std::fabs(out.y - (d.y0 + 1.1)) < 0.35 && home < -0.5 &&
                                    std::fabs(back.y - (d.y0 + 1.1)) < 0.35;
                    if (!ok) std::printf("    [balcony] %s %gx%g seed %u storey %d deep %.1f: out %.2f at y %.2f, back %.2f at y %.2f (floor %.2f)\n", name, size.x, size.y, seed,
                                         d.storey, d.deep, far, out.y, home, back.y, d.y0);
                    failed += !ok;
                    ++doors;
                    decks += d.deep <= 0;
                    world.removeCharacter(c);
                }
                world.shutdown();
            }
    std::printf("    [balcony] %d doors walked through, %d of them onto a roof\n", doors, decks);
    CHECK(doors > 60);
    CHECK(failed == 0);
}

// A CAMPUS BUILDING'S STAIR, WALKED (Glenn, 2026-10-03: "The stairwells are inaccessible the way they are"): from the
// ground floor's corridor to the floor before the first step, up the flight, and off it onto the first floor's
// corridor -- in a teaching hall, the library and a residence hall. The stair hall used to be cut round the WELL
// only (the hole over the flight's top), which walled off the flight's foot.
TEST_CASE(character_climbs_a_campus_stair_from_the_corridor) {
    const Poly2 plans[3] = {{{-26, -11}, {26, -11}, {26, 11}, {-26, 11}}, {{-20, -12}, {20, -12}, {20, 12}, {-20, 12}},
                            {{-27, -7.5}, {27, -7.5}, {27, 7.5}, {-27, 7.5}}};
    for (int campus = 1; campus <= 3; ++campus) {
        BuildingParams p;
        p.floors = 3; p.campus = static_cast<uint8_t>(campus); p.core = 1; p.walkableGround = true; p.openDoorway = true;
        p.seed = 9;
        const Poly2& plan = plans[campus - 1];
        const InteriorLayout il = interiorLayout(plan, p, entranceEdgeFor(plan, p));
        CHECK(il.hasStair);
        if (!il.hasStair) continue;
        RenderMesh collider;
        growInterior(plan, p, 0.0, &collider);
        PhysicsWorld world;
        world.initialize();
        world.addBox(Vec3(80, 0.5, 80), Vec3(0, -0.5, 0), Quat::identity(), BodyMotion::Static);
        std::vector<Vec3> verts;
        for (const Vertex& v : collider.vertices) verts.push_back(v.position);
        std::vector<uint32_t> idx = collider.indices;
        const std::size_t oneSided = idx.size();
        for (std::size_t i = 0; i + 2 < oneSided; i += 3) { idx.push_back(idx[i]); idx.push_back(idx[i + 2]); idx.push_back(idx[i + 1]); }
        world.addMesh(verts, idx, Vec3(), 0.85);
        // start on the corridor's centre line at the plan's middle, the same side as the stair foot
        const Vec2 u = il.stairDir, nrm(-u.y, u.x);
        const Vec2 foot = il.stairFoot;
        // the corridor runs the long axis through the plan's centre line: start 8 m along it past the stair, walk
        // along it to level with the floor before the first step, then turn in to the stair
        const Vec2 before = foot - u * 1.0;
        const Vec2 start = u * 8.0;
        const Vec2 turn = u * dot(before, u);
        CharacterId c = world.addCharacter(0.8, 0.3, Vec3(start.x, 1.2, start.y));
        world.optimizeBroadPhase();
        walk(world, c, Vec3(), 60);
        auto walkTo = [&](Real tx, Real tz, int maxFrames) {
            for (int i = 0; i < maxFrames; ++i) {
                const Vec3 q = world.characterPosition(c);
                const Real dx = tx - q.x, dz = tz - q.z, len = std::sqrt(dx * dx + dz * dz);
                if (len < 0.15) break;
                world.moveCharacter(c, Vec3(dx / len * 1.2, 0, dz / len * 1.2), 1.0 / 60.0);
            }
        };
        walkTo(turn.x, turn.y, 1200);
        walkTo(before.x, before.y, 1200);
        Vec3 q = world.characterPosition(c);
        const bool reachedFoot = std::hypot(q.x - before.x, q.z - before.y) < 0.4;
        const Vec2 top = foot + u * (il.run + 1.2);
        walkTo(top.x, top.y, 1600);
        q = world.characterPosition(c);
        std::printf("    [campus %d] start (%.1f, %.1f) -> before the foot %s -> top at y %.2f\n", campus, start.x, start.y,
                    reachedFoot ? "reached" : "NOT reached", q.y);
        CHECK(reachedFoot);
        CHECK(q.y > 3.0);   // on the first floor
        world.shutdown();
    }
}

// THE LECTURE HALL'S AISLE, WALKED (Glenn, 2026-10-03: "there should be stairs that allow you to access the raised
// auditorium chairs"): from the front of the hall up an aisle stair, two 9 cm steps a tier, to the back row's height.
#include "../src/engine/procgen/furniture_kit.h"
#include "../src/engine/procgen/furniture_library.h"
#include "../src/engine/scripting/furniture_library_lua.h"
TEST_CASE(character_climbs_the_lecture_hall_aisle_to_the_back_row) {
    ensureFurnitureLibraryLoaded();
    const Poly2 plan = {{-26, -11}, {26, -11}, {26, 11}, {-26, 11}};
    BuildingParams p;
    p.floors = 3; p.campus = 1; p.core = 1; p.walkableGround = true; p.openDoorway = true; p.seed = 9;
    RenderMesh collider;
    const BuildingMesh bm = growInterior(plan, p, 0.0, &collider, 0, 1);
    // the aisle steps of one aisle: the column (same x along the hall) with the most tiers
    struct Step { Vec2 at; Vec2 z; int tier; };
    std::vector<Step> steps;
    for (const PlacedPiece& pp : bm.furniture)
        if (pp.piece == static_cast<uint8_t>(Piece::AisleStep))
            steps.push_back({Vec2(pp.xform.m[0][3], pp.xform.m[2][3]), Vec2(pp.xform.m[0][2], pp.xform.m[2][2]),
                             static_cast<int>((pp.variant >> 5) & 7u)});
    std::printf("    [aisle] library %zu programs; %zu pieces on the floor, %zu aisle steps\n",
                FurnitureLibrary::global().programCount(), bm.furniture.size(), steps.size());
    CHECK(steps.size() >= 4);
    if (steps.size() < 4) return;
    std::vector<Step> col;
    for (const Step& a : steps) {
        std::vector<Step> c;
        for (const Step& b : steps)
            if (std::fabs(dot(b.at - a.at, Vec2(a.z.y, -a.z.x))) < 0.2) c.push_back(b);
        if (c.size() > col.size()) col = c;
    }
    std::sort(col.begin(), col.end(), [](const Step& a, const Step& b) { return a.tier < b.tier; });
    const int topTier = col.back().tier;
    PhysicsWorld world;
    world.initialize();
    world.addBox(Vec3(80, 0.5, 80), Vec3(0, -0.5, 0), Quat::identity(), BodyMotion::Static);
    std::vector<Vec3> verts;
    for (const Vertex& v : collider.vertices) verts.push_back(v.position);
    std::vector<uint32_t> idx = collider.indices;
    const std::size_t oneSided = idx.size();
    for (std::size_t i = 0; i + 2 < oneSided; i += 3) { idx.push_back(idx[i]); idx.push_back(idx[i + 2]); idx.push_back(idx[i + 1]); }
    world.addMesh(verts, idx, Vec3(), 0.85);
    // the step's footprint centre: half its depth out along its z, half its width along its x... the piece's origin
    // is the back-centre of its footprint (x centred, z from 0 to 1)
    auto centre = [](const Step& s) { return s.at + s.z * 0.5; };
    const Vec2 start = centre(col.front()) - (centre(col.back()) - centre(col.front())) * (1.5 / std::max(1, topTier));
    CharacterId c = world.addCharacter(0.8, 0.3, Vec3(start.x, 1.2, start.y));
    world.optimizeBroadPhase();
    walk(world, c, Vec3(), 60);
    for (const Step& s : col) {
        const Vec2 t = centre(s);
        for (int i = 0; i < 400; ++i) {
            const Vec3 q = world.characterPosition(c);
            const Real dx = t.x - q.x, dz = t.y - q.z, len = std::sqrt(dx * dx + dz * dz);
            if (len < 0.15) break;
            world.moveCharacter(c, Vec3(dx / len * 1.0, 0, dz / len * 1.0), 1.0 / 60.0);
        }
    }
    const Vec3 q = world.characterPosition(c);
    const Real feet = q.y - 1.1;   // the capsule centre stands 1.1 m over the floor (the ground walk above)
    std::printf("    [aisle] %zu steps in the aisle, top tier %d (%.2f m): feet at %.2f m\n", col.size(), topTier, topTier * 0.18, feet);
    CHECK(topTier >= 3);
    CHECK(feet > topTier * 0.18 - 0.12);
    world.shutdown();
}

// PEOPLE ON A HOME'S PREFAB COPIES (#315, ADR-0522), through the real path: a block of flats is streamed in round an
// upper storey, its children's rooms stand their small beds and bunk beds as prefab copies of the building's holder,
// and the indoor planner, asked to put a night's sleepers in, lies some of them on those copies.
TEST_CASE(a_streamed_homes_sleepers_lie_on_its_prefab_beds) {
    int withChildBeds = 0, onCopies = 0;
    for (uint32_t seed : {33u, 34u, 35u}) {
        World world;
        PhysicsWorld phys;
        phys.initialize();
        StubUploader uploader;
        AssetManager assets(uploader);
        const Poly2 plan = {{0, 0}, {44, 0}, {44, 32}, {0, 32}};
        BuildingParams p;
        p.floors = 24; p.curtainWall = false; p.walkableGround = true; p.openDoorway = true; p.seed = seed;
        p.residential = true;
        CityBuildings cb;
        BuildingRecord r;
        r.plan = plan;
        r.baseY = 0;
        r.groundY = -0.45;
        r.height = p.groundHeight + p.floors * p.floorHeight;
        r.params = p;
        r.doors.push_back({Vec2(22, 32), Vec2(0, 1), 2.0, 2.7});
        r.enterable = true;
        r.recipe = "apartment_tower";
        r.type = "home";
        r.district = "test";
        cb.records.push_back(r);
        cb.buildIndex();
        world.add<CityBuildings>(world.create(), std::move(cb));
        BuildingInteriorSystem sys(nullptr);
        // inside, on the sixth storey (the window is round the storey the player stands in)
        const Real y = p.groundHeight + 5 * p.floorHeight + 1.0;
        sys.step(world, &phys, assets, nullptr, Vec3(22, y, 16));
        CHECK(sys.residentCount() == 1);
        Entity holder;
        world.each<PrefabBatches>([&](Entity e, PrefabBatches& b) { if (b.building == 0) holder = e; });
        CHECK(holder.valid());
        if (!holder.valid()) { phys.shutdown(); continue; }
        std::vector<BatchSpot> spots;
        batchSpots(world, holder, spots);
        int lie = 0;
        for (const BatchSpot& sp : spots) lie += sp.pose == 1;
        Interactables none;
        const Interactables* set = &none;
        world.each<Interactables>([&](Entity, Interactables& in) { set = &in; });
        OccupantPlan night;
        night.people = 400;   // (more than the beds: every bed is taken)
        night.night = true;
        night.seed = 0;
        const std::vector<Occupant> asleep = planOccupants(*set, FurnitureLibrary::global(), night, &spots);
        int here = 0;
        for (const Occupant& o : asleep) here += o.batchSpot >= 0 && o.pose == Occupant::Pose::Lie;
        std::printf("    [home] seed %u: %zu prefab copies, %d places to lie on them; %zu asleep, %d on prefab copies\n", seed,
                    world.get<PrefabBatches>(holder)->copies.size(), lie, asleep.size(), here);
        if (lie > 0) { ++withChildBeds; CHECK(here == lie); }
        onCopies += here;
        phys.shutdown();
    }
    CHECK(withChildBeds > 0 && onCopies > 0);   // a tower of family flats has children's rooms
}

