#include "test_framework.h"

#include "../src/engine/procgen/scatter.h"
#include "../src/engine/components.h"
#include "../src/engine/world.h"
#include "../src/engine/systems/render_system.h"   // frustumCullInstances
#include "../src/renderer/renderer.h"
#include "../src/rt_math.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace engine;  // namespace migration (ADR-0015)

namespace {

// Minimal Renderer that counts draws, to verify the default drawMeshInstanced.
struct CountingRenderer : Renderer {
    int meshDraws = 0;
    bool initialize(void*, int, int) override { return true; }
    void shutdown() override {}
    void resize(int, int) override {}
    MeshHandle uploadMesh(const RenderMesh&) override { return MeshHandle{1, 1}; }
    void removeMesh(MeshHandle) override {}
    BoundingSphere getMeshBounds(MeshHandle) const override { return {}; }
    TextureHandle uploadTexture(int, int, int, const uint8_t*) override { return {}; }
    void removeTexture(TextureHandle) override {}
    RenderStats getRenderStats() const override { return {}; }
    void beginFrame() override {}
    void setCamera(const CameraState&) override {}
    void setLights(const SceneLighting&) override {}
    void drawMesh(MeshHandle, const Mat4&, const RenderMaterial&) override { meshDraws++; }
    void endFrame() override {}
};

}  // namespace

TEST_CASE(scatter_buckets_lose_no_placements_and_are_deterministic) {
    std::vector<Placement> ps;
    for (int i = 0; i < 200; ++i)
        ps.push_back({Vec3(static_cast<Real>(i), 0, 0), 0.0f, 1.0f});

    auto a = bucketPlacementsBySpecies(ps, 4, 7);
    CHECK(a.size() == 4);
    std::size_t total = 0;
    for (const auto& b : a) total += b.size();
    CHECK(total == 200);                 // every placement lands in exactly one bucket

    auto b = bucketPlacementsBySpecies(ps, 4, 7);
    for (std::size_t i = 0; i < 4; ++i) CHECK(a[i].size() == b[i].size());  // deterministic

    int nonEmpty = 0;
    for (const auto& bucket : a) if (!bucket.empty()) nonEmpty++;
    CHECK(nonEmpty >= 2);                // species actually mix
}

TEST_CASE(scatter_bucket_bakes_position_yaw_scale_into_the_matrix) {
    std::vector<Placement> ps = {{Vec3(5, 2, -3), 0.0f, 2.0f}};
    auto buckets = bucketPlacementsBySpecies(ps, 1, 1);
    CHECK(buckets[0].size() == 1);
    const Mat4& m = buckets[0][0];
    CHECK_APPROX(m.m[0][3], 5.0, 1e-9);   // translation column = position
    CHECK_APPROX(m.m[1][3], 2.0, 1e-9);
    CHECK_APPROX(m.m[2][3], -3.0, 1e-9);
    // uniform scale 2 -> each rotation column has length 2 (yaw=0 here)
    Vec3 col0(m.m[0][0], m.m[1][0], m.m[2][0]);
    CHECK_APPROX(col0.length(), 2.0, 1e-9);
}

TEST_CASE(instance_group_collapses_entities) {
    // 1000 placements over 3 species become at most 3 InstanceGroup entities,
    // not 1000 — the whole point of the path.
    std::vector<Placement> ps;
    for (int i = 0; i < 1000; ++i)
        ps.push_back({Vec3(static_cast<Real>(i % 50), 0, static_cast<Real>(i / 50)), 0.0f, 1.0f});
    auto buckets = bucketPlacementsBySpecies(ps, 3, 42);

    World world;
    std::size_t instances = 0;
    for (auto& bucket : buckets) {
        if (bucket.empty()) continue;
        InstanceGroup g;
        g.mesh = MeshHandle{1, 1};
        g.transforms = bucket;
        instances += g.transforms.size();
        world.add<InstanceGroup>(world.create(), g);
    }
    CHECK(world.entityCount() <= 3);     // a handful of groups, not 1000 entities
    CHECK(instances == 1000);            // but all 1000 plants are represented
}

TEST_CASE(instance_group_culls_per_instance) {
    // Restores per-plant culling lost when scatter collapsed to one group: only
    // instances inside the frustum survive (not the whole region every frame).
    Mat4 view = Mat4::lookAt(Vec3(0, 0, 5), Vec3(0, 0, 0), Vec3(0, 1, 0));
    Mat4 proj = Mat4::perspective(degreesToRadians(60), 1.0, 0.1, 100.0);
    Frustum f = Frustum::fromViewProjection(proj * view);

    std::vector<Mat4> xf = {
        Mat4::translate(0, 0, 0),      // in front of the camera -> visible
        Mat4::translate(0, 0, 50),     // behind the camera -> culled
        Mat4::translate(200, 0, 0),    // far to the side -> culled
    };
    auto vis = frustumCullInstances(xf, f, Vec3(0, 0, 0), 0.5);
    CHECK(vis.size() == 1);
    CHECK_APPROX(vis[0].m[2][3], 0.0, 1e-9);   // the one at the origin survived
}

TEST_CASE(cull_into_scratch_reuses_the_buffer) {
    // The draw path culls into a reused buffer instead of returning a fresh
    // vector sized to the FULL instance count every group every frame. Reusing
    // it only works if the callee clears first — otherwise groups accumulate
    // into each other and the second group draws the first group's plants too.
    Mat4 view = Mat4::lookAt(Vec3(0, 0, 5), Vec3(0, 0, 0), Vec3(0, 1, 0));
    Mat4 proj = Mat4::perspective(degreesToRadians(60), 1.0, 0.1, 100.0);
    Frustum f = Frustum::fromViewProjection(proj * view);

    std::vector<Mat4> xf = {Mat4::translate(0, 0, 0), Mat4::translate(0, 0, 50)};
    std::vector<Mat4> scratch;
    frustumCullInstances(xf, f, Vec3(0, 0, 0), 0.5, Vec3(0, 0, 5), 0, scratch);
    CHECK(scratch.size() == 1);
    const size_t cap = scratch.capacity();
    frustumCullInstances(xf, f, Vec3(0, 0, 0), 0.5, Vec3(0, 0, 5), 0, scratch);
    CHECK(scratch.size() == 1);          // cleared, not appended
    CHECK(scratch.capacity() == cap);    // and no reallocation the second time
}

TEST_CASE(a_caster_behind_the_camera_still_reaches_the_shadow_pass) {
    // ADR-0581, the pop: the camera's cull dropped everything outside its view, so a building or a car behind the
    // camera threw no shadow, and shadows came and went as the camera turned. Out of view but in the sun's cascades
    // (fitted as the backend fits them, cascade_fit.h), a caster is kept shadow-only; out of both, it is dropped.
    const Vec3 eye(0, 2, 0);
    const Mat4 proj = Mat4::perspective(degreesToRadians(60), 16.0 / 9.0, 0.1, 2000.0);
    const Mat4 vp = proj * Mat4::lookAt(eye, Vec3(0, 2, -10), Vec3(0, 1, 0));   // looking down -z
    const Frustum f = Frustum::fromViewProjection(vp);
    CascadeFitInput in;
    in.camViewProj = vp;
    in.cameraEye = eye;
    in.sunDir = normalize(Vec3(0.3, 0.8, 0.4));
    in.camNear = 0.1;
    in.camFar = 2000.0;
    in.shadowDistance = 150.0;
    in.cascadeCount = 3;
    CascadeFit fits[4];
    const int n = computeCascadeFits(in, fits);
    CHECK(n == 3);

    // a house-sized box 20 m ahead, 20 m behind, and 3 km behind
    auto box = [](Real z, Vec3& lo, Vec3& hi) { lo = Vec3(-4, 0, z - 4); hi = Vec3(4, 8, z + 4); };
    Vec3 lo, hi;
    box(-20, lo, hi);
    CHECK(cameraCullBox(f, fits, n, lo, hi) == CameraCull::Drawn);
    box(20, lo, hi);
    CHECK(cameraCullBox(f, fits, n, lo, hi) == CameraCull::ShadowOnly);
    CHECK(cameraCullBox(f, fits, 0, lo, hi) == CameraCull::Skipped);   // no cascades this frame: as before
    box(3000, lo, hi);
    CHECK(cameraCullBox(f, fits, n, lo, hi) == CameraCull::Skipped);

    // the same for an instanced group's members: in view drawn, behind kept for the shadows, far behind dropped
    std::vector<Mat4> xf = {Mat4::translate(0, 0, -20), Mat4::translate(0, 0, 20), Mat4::translate(0, 0, 3000)};
    std::vector<Mat4> drawn, shadowOnly;
    frustumCullInstances(xf, f, Vec3(0, 1, 0), 1.0, eye, 0, drawn, 0, fits, n, &shadowOnly);
    CHECK(drawn.size() == 1);
    CHECK(shadowOnly.size() == 1);
    if (drawn.size() == 1) CHECK_APPROX(drawn[0].m[2][3], -20.0, 1e-9);
    if (shadowOnly.size() == 1) CHECK_APPROX(shadowOnly[0].m[2][3], 20.0, 1e-9);
    // a member past the draw distance is not kept for its shadow either (the nearer tier draws there)
    frustumCullInstances(xf, f, Vec3(0, 1, 0), 1.0, eye, 10.0, drawn, 0, fits, n, &shadowOnly);
    CHECK(drawn.empty());
    CHECK(shadowOnly.empty());
}

TEST_CASE(a_moving_group_draws_the_same_when_only_its_likely_members_are_blended) {
    // ADR-0583: blendLikelyMembers tests each member at its blended centre before blending it; what the camera's cull
    // then keeps (and what it keeps for the shadows) must be exactly what it kept when every member was blended first.
    // A city's worth of cars over a square kilometre, each a step's move and turn from its last pose; some new this step,
    // some jumped, the order shuffled between the steps.
    uint32_t seed = 12345;
    auto rnd = [&]() { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 16777216.0; };
    InstanceGroup g;
    for (uint64_t id = 0; id < 4000; ++id) {
        const Real x = (rnd() - 0.5) * 1000.0, z = (rnd() - 0.5) * 1000.0, yaw = rnd() * 6.2831853;
        g.prevIds.push_back(id);
        g.prevTransforms.push_back(Mat4::translate(x, 0.3, z) * Mat4::rotateY(yaw));
        if (id % 97 == 0) continue;   // gone this step
        const bool jump = id % 53 == 0;
        g.ids.push_back(id + (id % 211 == 0 ? 100000 : 0));   // (a new id: no last pose)
        g.transforms.push_back(Mat4::translate(x + (jump ? 40.0 : rnd() * 0.6), 0.3 + (jump ? 3.0 : 0.0), z + rnd() * 0.6) *
                               Mat4::rotateY(yaw + rnd() * 0.05));
    }
    for (std::size_t i = 0; i + 7 < g.ids.size(); i += 13) {   // shuffled: the look-up by id
        std::swap(g.ids[i], g.ids[i + 7]);
        std::swap(g.transforms[i], g.transforms[i + 7]);
    }
    // the reference: every member blended (the walk before ADR-0583)
    auto blendAll = [&](Real alpha) {
        std::unordered_map<uint64_t, std::size_t> byId;
        for (std::size_t j = 0; j < g.prevIds.size(); ++j) byId[g.prevIds[j]] = j;
        std::vector<Mat4> all = g.transforms;
        for (std::size_t i = 0; i < all.size(); ++i) {
            const auto it = byId.find(g.ids[i]);
            if (it == byId.end()) continue;
            const Mat4& from = g.prevTransforms[it->second];
            const Real jx = all[i].m[0][3] - from.m[0][3], jz = all[i].m[2][3] - from.m[2][3];
            if (jx * jx + jz * jz > 25.0) continue;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 4; ++c) all[i].m[r][c] = from.m[r][c] + (all[i].m[r][c] - from.m[r][c]) * alpha;
        }
        return all;
    };
    auto same = [](const std::vector<Mat4>& a, const std::vector<Mat4>& b) {
        if (a.size() != b.size()) return false;
        for (std::size_t i = 0; i < a.size(); ++i)
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c)
                    if (a[i].m[r][c] != b[i].m[r][c]) return false;
        return true;
    };
    const Vec3 eye(30, 2, -40);
    const Mat4 vp = Mat4::perspective(degreesToRadians(60), 16.0 / 9.0, 0.1, 2000.0) * Mat4::lookAt(eye, eye + Vec3(0.3, -0.05, -1), Vec3(0, 1, 0));
    const Frustum f = Frustum::fromViewProjection(vp);
    CascadeFitInput in;
    in.camViewProj = vp;
    in.cameraEye = eye;
    in.sunDir = normalize(Vec3(-0.4, 0.5, 0.6));
    in.camFar = 2000.0;
    in.cascadeCount = 3;
    CascadeFit fits[4];
    const int n = computeCascadeFits(in, fits);
    std::unordered_map<uint64_t, std::size_t> scratch;
    std::vector<Mat4> likely, drawnA, drawnB, shadowA, shadowB;
    int kept = 0;
    for (Real alpha : {0.0, 0.25, 0.5, 0.9}) {
        for (Real maxDist : {0.0, 60.0, 150.0}) {
            for (Real minDist : {0.0, 50.0}) {
                const std::vector<Mat4> all = blendAll(alpha);
                frustumCullInstances(all, f, Vec3(0, 0.7, 0), 2.4, eye, maxDist, drawnA, minDist, fits, n, &shadowA);
                blendLikelyMembers(g, alpha, Vec3(0, 0.7, 0), 2.4, f, eye, maxDist, minDist, fits, n, scratch, likely);
                frustumCullInstances(likely, f, Vec3(0, 0.7, 0), 2.4, eye, maxDist, drawnB, minDist, fits, n, &shadowB);
                CHECK(same(drawnA, drawnB));
                CHECK(same(shadowA, shadowB));
                CHECK(likely.size() < all.size() / 2);   // (most are never blended)
                kept += static_cast<int>(drawnB.size() + shadowB.size());
            }
        }
    }
    CHECK(kept > 100);   // (the cases draw something)
}

TEST_CASE(a_car_behind_a_wall_is_tested_on_its_own_and_hidden) {
    // ADR-0585: the sim's bodies are tested for occlusion member by member (their groups' spheres span the island, so
    // the group test never hid one). Here a "wall" hides everything with x < 0: the members behind it leave the drawn
    // list for the shadow-only one, the rest stay drawn and in their order; with no shadow list they are just dropped.
    std::vector<Mat4> drawn = {Mat4::translate(-10, 0, -30), Mat4::translate(5, 0, -30), Mat4::translate(-3, 0, -50),
                               Mat4::translate(12, 0, -40)};
    const std::vector<Mat4> all = drawn;
    auto behindWall = [](const Vec3&, const Vec3& hi) { return hi.x < 0.0; };   // (box wholly at x < 0)
    std::vector<Mat4> shadowOnly;
    occlusionCullMembers(drawn, Vec3(0, 0.7, 0), 2.4, behindWall, &shadowOnly);
    CHECK(drawn.size() == 2);
    CHECK(shadowOnly.size() == 2);
    if (drawn.size() == 2) { CHECK_APPROX(drawn[0].m[0][3], 5.0, 1e-9); CHECK_APPROX(drawn[1].m[0][3], 12.0, 1e-9); }
    if (shadowOnly.size() == 2) { CHECK_APPROX(shadowOnly[0].m[0][3], -10.0, 1e-9); CHECK_APPROX(shadowOnly[1].m[0][3], -3.0, 1e-9); }
    // a member straddling the wall (its box reaches x >= 0) is not hidden: the test is conservative
    drawn = {Mat4::translate(-1, 0, -30)};
    occlusionCullMembers(drawn, Vec3(0, 0.7, 0), 2.4, behindWall, nullptr);
    CHECK(drawn.size() == 1);
    // no shadow list: the hidden ones are simply not drawn
    drawn = all;
    occlusionCullMembers(drawn, Vec3(0, 0.7, 0), 2.4, behindWall, nullptr);
    CHECK(drawn.size() == 2);
}

TEST_CASE(a_group_laid_out_by_area_tests_only_the_runs_it_may_draw) {
    // ADR-0587: the city's car groups hold a model's cars across the island; laid out area by area, each run of members
    // carries its own sphere (InstanceGroup::runs), and only the members of runs that may be drawn are tested. What is
    // drawn is what testing every member draws.
    InstanceGroup g;
    auto area = [&](Real x, Real z) {
        const uint32_t b = static_cast<uint32_t>(g.transforms.size());
        for (int i = 0; i < 5; ++i) g.transforms.push_back(Mat4::translate(x + i * 3.0, 0, z - i * 2.0));
        InstanceGroup::Run r;
        r.begin = b;
        r.end = static_cast<uint32_t>(g.transforms.size());
        r.centre = Vec3(x + 6.0, 0, z - 4.0);
        r.radius = 20.0;
        g.runs.push_back(r);
    };
    area(0, -40);      // ahead: in view
    area(0, 400);      // behind the camera
    area(900, -900);   // far off, past the draw distance
    g.transforms.push_back(Mat4::translate(2, 0, -30));   // (one no run holds: always tested)
    Mat4 view = Mat4::lookAt(Vec3(0, 2, 0), Vec3(0, 2, -1), Vec3(0, 1, 0));
    Mat4 proj = Mat4::perspective(degreesToRadians(60), 1.0, 0.1, 2000.0);
    const Frustum f = Frustum::fromViewProjection(proj * view);
    std::vector<std::pair<uint32_t, uint32_t>> ranges;
    CHECK(groupRunsToTest(g, f, Vec3(0, 2, 0), 1000.0, 0.0, nullptr, 0, ranges));
    CHECK(ranges.size() == 2);   // the run ahead, and the member past the runs
    if (ranges.size() == 2) {
        CHECK(ranges[0].first == 0 && ranges[0].second == 5);
        CHECK(ranges[1].first == 15 && ranges[1].second == 16);
    }
    std::vector<Mat4> left, byRuns, every;
    for (const auto& rg : ranges) left.insert(left.end(), g.transforms.begin() + rg.first, g.transforms.begin() + rg.second);
    frustumCullInstances(left, f, Vec3(0, 0.7, 0), 2.4, Vec3(0, 2, 0), 1000.0, byRuns);
    frustumCullInstances(g.transforms, f, Vec3(0, 0.7, 0), 2.4, Vec3(0, 2, 0), 1000.0, every);
    CHECK(byRuns.size() == every.size());
    for (std::size_t i = 0; i < std::min(byRuns.size(), every.size()); ++i) CHECK_APPROX(byRuns[i].m[0][3], every[i].m[0][3], 1e-12);
    // a run wholly nearer than the minimum distance (a farther form's) is passed over too
    CHECK(groupRunsToTest(g, f, Vec3(0, 2, 0), 1000.0, 200.0, nullptr, 0, ranges));
    CHECK(ranges.size() == 1 && ranges[0].first == 15);
    // the blend takes the same ranges: members outside them are never blended
    g.ids.clear();
    for (std::size_t i = 0; i < g.transforms.size(); ++i) g.ids.push_back(i + 1);
    g.prevTransforms = g.transforms;
    g.prevIds = g.ids;
    std::unordered_map<uint64_t, std::size_t> prevById;
    std::vector<Mat4> blended;
    CHECK(groupRunsToTest(g, f, Vec3(0, 2, 0), 1000.0, 0.0, nullptr, 0, ranges));
    blendLikelyMembers(g, 0.5, Vec3(0, 0.7, 0), 2.4, f, Vec3(0, 2, 0), 1000.0, 0.0, nullptr, 0, prevById, blended, &ranges);
    CHECK(blended.size() == every.size());
    // no runs: the group is tested member by member, as before
    g.runs.clear();
    CHECK(!groupRunsToTest(g, f, Vec3(0, 2, 0), 1000.0, 0.0, nullptr, 0, ranges) && ranges.empty());
}

TEST_CASE(draw_policy_resolves_distance_by_class) {
    // The whole point of DrawClass: the distance for a class is stated ONCE and
    // every drawable of that class inherits it, while a site that computed its
    // own distance (the HLOD building chunks) keeps it.
    DrawPolicy p;
    p.distance[static_cast<int>(DrawClass::Scenery)] = 600.0;
    p.distance[static_cast<int>(DrawClass::GroundPaint)] = 220.0;

    CHECK_APPROX(p.distanceFor(DrawClass::Scenery), 600.0, 1e-9);
    CHECK_APPROX(p.distanceFor(DrawClass::GroundPaint), 220.0, 1e-9);
    // Unlimited is explicit and stays unlimited; Unset resolves to the same
    // thing (0), which is what every drawable did before the class existed —
    // so adding the class to the engine changes nothing until a level opts in.
    CHECK_APPROX(p.distanceFor(DrawClass::Unlimited), 0.0, 1e-9);
    CHECK_APPROX(p.distanceFor(DrawClass::Unset), 0.0, 1e-9);
    // A class the level did not mention is unlimited, not accidentally zero-range.
    CHECK_APPROX(p.distanceFor(DrawClass::Structure), 0.0, 1e-9);
}

TEST_CASE(renderer_default_instanced_draw_loops_draw_mesh) {
    CountingRenderer r;
    std::vector<Mat4> xf = {Mat4::identity(), Mat4::translate(1, 0, 0),
                            Mat4::translate(2, 0, 0)};
    r.drawMeshInstanced(MeshHandle{1, 1}, xf, RenderMaterial{});
    CHECK(r.meshDraws == 3);             // default fans out to drawMesh (Metal then batches)
}

// #50: an instance matrix's bottom row can carry data (the grass clump's thinning rank). The cull must
// not divide the world position by it: a clump 2.6 km from the origin whose mesh bounds sit off-centre
// was culled from a view looking straight down at it.
TEST_CASE(instance_cull_is_affine_bottom_row_data_does_not_move_the_sphere) {
    const Vec3 eye(-2600, 21.7, -2300);
    const Mat4 view = Mat4::lookAt(eye, Vec3(-2600, 20, -2299.99), Vec3(0, 0, -1));
    const Mat4 proj = Mat4::perspective(1.2, 16.0 / 9.0, 0.1, 2000.0);
    const Frustum f = Frustum::fromViewProjection(proj * view);
    Mat4 m = Mat4::trs(Vec3(-2600, 20, -2300), Quat(), Vec3(1, 1, 1));
    m.m[3][0] = 0.9;   // the rank
    std::vector<Mat4> out;
    frustumCullInstances({m}, f, Vec3(0.05, 0.3, 0.0), 0.4, eye, 0, out);   // bounds centre a little off x = 0
    CHECK(out.size() == 1);
}

TEST_CASE(a_tier_crossfade_splits_every_pixel_between_the_two_tiers) {
    // mesh.frag's FLAG_LOD_BAND test, at each of the 4x4 Bayer thresholds: kept or discarded
    auto smooth = [](float e0, float e1, float x) { const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f); return t * t * (3.0f - 2.0f * t); };
    auto kept = [&](const RenderMaterial& m, float d, float thr) {
        if (m.lodIn1 > m.lodIn0 && smooth(m.lodIn0, m.lodIn1, d) <= 1.0f - thr) return false;
        if (m.lodOut1 > m.lodOut0 && 1.0f - smooth(m.lodOut0, m.lodOut1, d) <= thr) return false;
        return true;
    };
    for (double dist : {80.0, 300.0, 950.0, 2400.0})
        for (float a : {0.03f, 0.25f, 0.5f, 0.71f, 0.97f}) {
            RenderMaterial in, out;
            tierFadeBand(in, dist, a, true);
            tierFadeBand(out, dist, 1.0f - a, false);
            CHECK((in.flags & RenderMaterial::FLAG_LOD_BAND) && (out.flags & RenderMaterial::FLAG_LOD_BAND));
            for (float dd : {-170.0f, 0.0f, 170.0f}) {   // the whole of a 250 m cell reads the same share
                int keptIn = 0, both = 0, neither = 0;
                for (int q = 0; q < 16; ++q) {
                    const float thr = (q + 0.5f) / 16.0f;
                    const bool i = kept(in, static_cast<float>(dist) + dd, thr), o = kept(out, static_cast<float>(dist) + dd, thr);
                    keptIn += i; both += i && o; neither += !i && !o;
                }
                CHECK(both == 0 && neither == 0);   // each pixel one tier's
                CHECK(std::abs(keptIn - a * 16.0f) <= 1.0f);   // the incoming tier's share is the fade's
            }
        }
}

TEST_CASE(a_near_far_shadow_pair_leaves_the_widest_cascade_to_its_far_half) {
    // ADR-0584: a forest's near models (FLAG_SHADOW_NEAR_HALF) cast into every cascade but the widest; their impostor's
    // crossed cards (FLAG_SHADOW_FAR_HALF) cast into the widest from the camera out (their fade-in ignored), and into the
    // others as before. Anything else, and every cascade when there is only one, as before.
    const uint32_t nearHalf = RenderMaterial::FLAG_SHADOW_NEAR_HALF | RenderMaterial::FLAG_LOD_BAND;
    const uint32_t farHalf = RenderMaterial::FLAG_SHADOW_FAR_HALF | RenderMaterial::FLAG_LOD_BAND | RenderMaterial::FLAG_SHADOW_ONLY;
    const uint32_t plain = RenderMaterial::FLAG_LOD_BAND;
    for (int count = 1; count <= 4; ++count)
        for (int c = 0; c < count; ++c) {
            const bool widest = count > 1 && c == count - 1;
            CHECK(RenderMaterial::castsInCascade(nearHalf, c, count) == !widest);
            CHECK(RenderMaterial::castsInCascade(farHalf, c, count));
            CHECK(RenderMaterial::fadesInInCascade(farHalf, c, count) == !widest);
            CHECK(RenderMaterial::fadesInInCascade(nearHalf, c, count));
            CHECK(RenderMaterial::castsInCascade(plain, c, count) && RenderMaterial::fadesInInCascade(plain, c, count));
        }
    // the two flags are bits of their own (nothing else in the material's flags or surface id)
    CHECK((RenderMaterial::FLAG_SHADOW_NEAR_HALF & RenderMaterial::FLAG_SHADOW_FAR_HALF) == 0);
    CHECK((RenderMaterial::FLAG_SHADOW_NEAR_HALF & (RenderMaterial::FLAG_INDOOR | RenderMaterial::FLAG_LAMP_STATE)) == 0);
}

TEST_CASE(a_far_half_inside_its_minimum_distance_is_kept_for_the_shadows) {
    // ADR-0584: a lot tree's light level (the far half) draws from 70 m; nearer, its members are not drawn -- the hero and
    // mid levels draw those trees -- but they cast for them in the widest cascade, so the camera's cull keeps them
    // shadow-only (frustumCullInstances' shadowOnlyInside), seen or not. Past 70 m they are drawn as before; without the
    // shadows' list nothing changes.
    const Vec3 eye(0, 2, 0);
    const Mat4 vp = Mat4::perspective(degreesToRadians(60), 16.0 / 9.0, 0.1, 2000.0) * Mat4::lookAt(eye, Vec3(0, 2, -10), Vec3(0, 1, 0));
    const Frustum f = Frustum::fromViewProjection(vp);
    CascadeFitInput in;
    in.camViewProj = vp;
    in.cameraEye = eye;
    in.sunDir = normalize(Vec3(0.3, 0.8, 0.4));
    in.camFar = 2000.0;
    in.cascadeCount = 3;
    CascadeFit fits[4];
    const int n = computeCascadeFits(in, fits);
    // a tree 20 m ahead (in view, inside 70 m), one 20 m behind (out of view, inside), one 100 m ahead (in view, past)
    const std::vector<Mat4> xf = {Mat4::translate(0, 0, -20), Mat4::translate(0, 0, 20), Mat4::translate(0, 0, -100)};
    std::vector<Mat4> drawn, shadowOnly;
    frustumCullInstances(xf, f, Vec3(0, 3, 0), 4.0, eye, 0, drawn, 0, fits, n, &shadowOnly, 70.0);
    CHECK(drawn.size() == 1);
    if (drawn.size() == 1) CHECK_APPROX(drawn[0].m[2][3], -100.0, 1e-9);
    CHECK(shadowOnly.size() == 2);   // both near ones, the one in view too
    // the cull as it was (the minimum distance drops the near ones): only the far one, drawn
    frustumCullInstances(xf, f, Vec3(0, 3, 0), 4.0, eye, 0, drawn, 70.0, fits, n, &shadowOnly);
    CHECK(drawn.size() == 1);
    CHECK(shadowOnly.empty());
    // no shadows' list: nothing is kept shadow-only, and an in-view near one is drawn (the caller asks only with cascades)
    frustumCullInstances(xf, f, Vec3(0, 3, 0), 4.0, eye, 0, drawn, 0, fits, n, nullptr, 70.0);
    CHECK(drawn.size() == 2);
}

TEST_CASE(cover_behind_the_camera_reaches_the_rain_map_by_night) {
    // #377 review 1: the rain map took its casters from what the camera drew, so a roof behind or beside the camera
    // covered nothing, and at night (no sun cascades) only what was on screen did. Its box rides after the cascades as one
    // of its own: what stands in it is kept shadow-only, by day or night; past it, dropped.
    const Vec3 eye(0, 2, 0);
    const Mat4 proj = Mat4::perspective(degreesToRadians(60), 16.0 / 9.0, 0.1, 2000.0);
    const Mat4 vp = proj * Mat4::lookAt(eye, Vec3(0, 2, -10), Vec3(0, 1, 0));   // looking down -z
    const Frustum f = Frustum::fromViewProjection(vp);
    CascadeFit fits[5];
    int n = 0;   // (night: no sun cascades)
    fits[n] = computeRainFit(eye, 160.0, 16.0, 600.0, 600.0, nullptr, 2048);
    fits[n].own = true;
    ++n;
    auto box = [](Real x, Real z, Vec3& lo, Vec3& hi) { lo = Vec3(x - 4, 0, z - 4); hi = Vec3(x + 4, 8, z + 4); };
    Vec3 lo, hi;
    box(0, 40, lo, hi);    // behind
    CHECK(cameraCullBox(f, fits, n, lo, hi) == CameraCull::ShadowOnly);
    box(120, 0, lo, hi);   // beside
    CHECK(cameraCullBox(f, fits, n, lo, hi) == CameraCull::ShadowOnly);
    box(0, 400, lo, hi);   // past the box
    CHECK(cameraCullBox(f, fits, n, lo, hi) == CameraCull::Skipped);
    box(0, -40, lo, hi);   // in view
    CHECK(cameraCullBox(f, fits, n, lo, hi) == CameraCull::Drawn);
    // ...and by day, after the sun's cascades: the cascades' own early out does not hide the box
    CascadeFitInput in;
    in.camViewProj = vp;
    in.cameraEye = eye;
    in.sunDir = normalize(Vec3(0.3, 0.8, 0.4));
    in.camNear = 0.1;
    in.camFar = 2000.0;
    in.shadowDistance = 40.0;   // (short: the box reaches past the widest cascade)
    in.cascadeCount = 3;
    CascadeFit day[5];
    const int c = computeCascadeFits(in, day);
    day[c] = fits[0];
    box(150, 150, lo, hi);   // in the rain box's corner, past every cascade
    CHECK(!sphereInAnyCascade(day, c, (lo + hi) * 0.5, (hi - lo).length() * 0.5));
    CHECK(cameraCullBox(f, day, c + 1, lo, hi) == CameraCull::ShadowOnly);
    // the members of a group alike
    std::vector<Mat4> xf = {Mat4::translate(0, 0, 40), Mat4::translate(0, 0, 400)};
    std::vector<Mat4> drawn, shadowOnly;
    frustumCullInstances(xf, f, Vec3(0, 1, 0), 1.0, eye, 0, drawn, 0, fits, n, &shadowOnly);
    CHECK(drawn.empty());
    CHECK(shadowOnly.size() == 1);
}

TEST_CASE(a_moving_groups_last_frame_poses_ride_row_for_row_through_the_culls) {
    // ADR-0662: the temporal resolve's motion needs each drawn member's pose LAST FRAME beside this frame's. The
    // blend hands it out at last frame's alpha, and the camera's cull and the occlusion cull keep the two lists in step.
    InstanceGroup g;
    for (uint64_t id = 0; id < 300; ++id) {
        const Real x = static_cast<Real>(id % 20) * 6.0 - 60.0, z = -static_cast<Real>(id / 20) * 8.0 - 5.0;
        g.prevIds.push_back(id);
        g.prevTransforms.push_back(Mat4::translate(x, 0.3, z));
        g.ids.push_back(id);
        g.transforms.push_back(Mat4::translate(x + 0.4, 0.3, z - 0.2) * Mat4::rotateY(0.03));
    }
    const Vec3 eye(0, 2, 0);
    const Mat4 vp = Mat4::perspective(degreesToRadians(60), 16.0 / 9.0, 0.1, 2000.0) * Mat4::lookAt(eye, eye + Vec3(0, 0, -1), Vec3(0, 1, 0));
    const Frustum f = Frustum::fromViewProjection(vp);
    const Real alpha = 0.6, prevAlpha = 0.6 - 0.75;   // (last frame was before this step's start: the blend runs back)
    std::unordered_map<uint64_t, std::size_t> scratch;
    std::vector<Mat4> blended, prevBlended, drawn, prevDrawn;
    blendLikelyMembers(g, alpha, Vec3(0, 0.7, 0), 2.4, f, eye, 0.0, 0.0, nullptr, 0, scratch, blended, nullptr, &prevBlended,
                       prevAlpha);
    CHECK(blended.size() == prevBlended.size());
    frustumCullInstances(blended, f, Vec3(0, 0.7, 0), 2.4, eye, 0.0, drawn, 0.0, nullptr, 0, nullptr, 0.0, &prevBlended, &prevDrawn);
    CHECK(drawn.size() == prevDrawn.size());
    CHECK(!drawn.empty() && drawn.size() < g.transforms.size());   // (the cull dropped some: the test means something)
    occlusionCullMembers(drawn, Vec3(0, 0.7, 0), 2.4, [](const Vec3& lo, const Vec3&) { return lo.x > 0.0; }, nullptr, &prevDrawn);
    CHECK(drawn.size() == prevDrawn.size());
    int checked = 0;
    for (std::size_t i = 0; i < drawn.size(); ++i) {
        // the member's own two poses: the one drawn and the one last frame are the same member's
        const Real x0 = drawn[i].m[0][3] - (0.4 * alpha), x1 = prevDrawn[i].m[0][3] - (0.4 * prevAlpha);
        CHECK(std::fabs(x0 - x1) < 1e-9);
        const Real z0 = drawn[i].m[2][3] + (0.2 * alpha), z1 = prevDrawn[i].m[2][3] + (0.2 * prevAlpha);
        CHECK(std::fabs(z0 - z1) < 1e-9);
        ++checked;
    }
    CHECK(checked > 10);
}
