#include "render_system.h"
#include "../terrain_ground.h"
#include "../asset_manager.h"
#include "../components.h"
#include "../../profile.h"
#include "../occlusion.h"
#include "../lights/light_kinds.h"   // lightBook().raytrace (ADR-0376)

#include <chrono>
#include <algorithm>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <array>
#include <cstdlib>
#include <vector>

namespace engine {

// Cull one group's instances into `out`. `out` is a caller-owned scratch buffer
// reused across groups and frames: this used to return by value with
// reserve(transforms.size()), so every group heap-allocated its FULL instance
// count every frame (~510 KB for the 7964-instance parking-bay group) and then
// copied the survivors again into the draw.
void frustumCullInstances(const std::vector<Mat4>& transforms,
                          const Frustum& frustum,
                          const Vec3& meshCenter, Real meshRadius,
                          const Vec3& cameraPos, Real maxDistance,
                          std::vector<Mat4>& out, Real minDistance,
                          const CascadeFit* fits, int fitCount, std::vector<Mat4>* shadowOut, Real shadowOnlyInside,
                          const std::vector<Mat4>* prevIn, std::vector<Mat4>* prevOut) {
    out.clear();
    if (shadowOut) shadowOut->clear();
    const bool prev = prevIn && prevOut && prevIn->size() == transforms.size();
    if (prevOut) prevOut->clear();
    std::size_t index = 0;
    Real maxDistSq = maxDistance * maxDistance;
    const Real minDistSq = minDistance * minDistance;
    const Real insideSq = shadowOnlyInside * shadowOnlyInside;
    for (const Mat4& m : transforms) {
        const std::size_t i = index++;
        const Vec3 center = instanceCentre(m, meshCenter);   // affine: the bottom row is data (rt_math.h)
        const Real d2 = (center - cameraPos).lengthSquared();
        if (maxDistance > 0 && d2 > maxDistSq)
            continue;
        if (minDistance > 0 && d2 < minDistSq)   // (a nearer level of detail draws it there)
            continue;
        const Real radius = meshRadius * instanceScale(m);
        const bool nearShadowOnly = shadowOut && shadowOnlyInside > 0 && d2 < insideSq;   // (a far half's, ADR-0584)
        if (!nearShadowOnly && frustum.containsSphere(center, radius)) {
            out.push_back(m);
            if (prev) prevOut->push_back((*prevIn)[i]);
        } else if (shadowOut && sphereInAnyCascade(fits, fitCount, center, radius))
            shadowOut->push_back(m);
    }
}

CameraCull cameraCullBox(const Frustum& frustum, const CascadeFit* fits, int fitCount, const Vec3& lo, const Vec3& hi) {
    if (frustum.containsAABB(lo, hi)) return CameraCull::Drawn;
    if (fitCount > 0 && sphereInAnyCascade(fits, fitCount, (lo + hi) * 0.5, (hi - lo).length() * 0.5)) return CameraCull::ShadowOnly;
    return CameraCull::Skipped;
}

bool castsShadow(const RenderMaterial& m) {
    if (m.noShadow) return false;
    // (a pane casts too, into the glass map: ADR-0658 -- a window behind the camera still lets the sun in tinted)
    return (m.opacity >= 1.0f && !(m.flags & (RenderMaterial::FLAG_GRASS | RenderMaterial::FLAG_OVERLAY))) ||
           RenderMaterial::castsGlassShadow(m.opacity, m.flags);
}

void blendLikelyMembers(const InstanceGroup& g, Real alpha, const Vec3& meshCenter, Real meshRadius, const Frustum& frustum,
                        const Vec3& cameraPos, Real maxDistance, Real minDistance, const CascadeFit* fits, int fitCount,
                        std::unordered_map<uint64_t, std::size_t>& prevById, std::vector<Mat4>& out,
                        const std::vector<std::pair<uint32_t, uint32_t>>* ranges, std::vector<Mat4>* prevOut, Real prevAlpha) {
    if (prevOut) prevOut->clear();
    // (m) how far the pre-blend test is widened: the blended centre worked out two ways differs only by rounding, and a
    // member on the edge must reach the exact test, not be dropped before it
    constexpr Real kBlendSlack = 0.01;
    out.clear();
    bool mapped = false;
    const Real maxD = maxDistance > 0 ? maxDistance + kBlendSlack : 0.0;
    const Real minD = minDistance > 0 ? std::max<Real>(0.0, minDistance - kBlendSlack) : 0.0;
    const std::vector<std::pair<uint32_t, uint32_t>> all = {{0u, static_cast<uint32_t>(g.transforms.size())}};
    for (const std::pair<uint32_t, uint32_t>& range : ranges ? *ranges : all)
    for (std::size_t i = range.first; i < range.second && i < g.transforms.size(); ++i) {
        const Mat4* from = nullptr;
        if (i < g.prevIds.size() && g.prevIds[i] == g.ids[i]) {
            from = &g.prevTransforms[i];
        } else {
            if (!mapped) {
                prevById.clear();
                for (std::size_t j = 0; j < g.prevIds.size(); ++j) prevById[g.prevIds[j]] = j;
                mapped = true;
            }
            const auto it = prevById.find(g.ids[i]);
            if (it != prevById.end()) from = &g.prevTransforms[it->second];
        }
        const Mat4& to = g.transforms[i];
        // a step apart is a few centimetres and a degree or two: blending the matrix is the blend of the poses (the
        // columns stay a rotation to well within a pixel); a jump (a placement, a teleport) is drawn where it landed,
        // as is a member new this step
        if (from) {
            const Real jx = to.m[0][3] - from->m[0][3], jz = to.m[2][3] - from->m[2][3];
            if (jx * jx + jz * jz > 25.0) from = nullptr;
        }
        Vec3 centre = instanceCentre(to, meshCenter);
        if (from) {
            const Vec3 fromCentre = instanceCentre(*from, meshCenter);
            centre = fromCentre + (centre - fromCentre) * alpha;
        }
        const Real d2 = (centre - cameraPos).lengthSquared();
        if (maxD > 0 && d2 > maxD * maxD) continue;
        if (minD > 0 && d2 < minD * minD) continue;
        const Real radius = meshRadius * (from ? std::max(instanceScale(to), instanceScale(*from)) : instanceScale(to)) + kBlendSlack;
        if (!frustum.containsSphere(centre, radius) && !(fitCount > 0 && sphereInAnyCascade(fits, fitCount, centre, radius)))
            continue;
        out.push_back(to);
        if (!from) {
            if (prevOut) prevOut->push_back(to);
            continue;
        }
        Mat4& blended = out.back();
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 4; ++c)
                blended.m[r][c] = from->m[r][c] + (blended.m[r][c] - from->m[r][c]) * alpha;
        if (prevOut) {   // (last frame: the same two poses at last frame's alpha; may run back past `from`)
            prevOut->push_back(to);
            Mat4& was = prevOut->back();
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 4; ++c) was.m[r][c] = from->m[r][c] + (was.m[r][c] - from->m[r][c]) * prevAlpha;
        }
    }
}

bool groupRunsToTest(const InstanceGroup& g, const Frustum& frustum, const Vec3& cameraPos, Real maxDistance, Real minDistance,
                     const CascadeFit* fits, int fitCount, std::vector<std::pair<uint32_t, uint32_t>>& out, Real meshPad) {
    out.clear();
    if (g.runs.empty()) return false;
    const uint32_t n = static_cast<uint32_t>(g.transforms.size());
    uint32_t covered = 0;
    for (const InstanceGroup::Run& r : g.runs) {
        if (r.begin >= n) continue;
        const uint32_t end = std::min(r.end, n);
        covered = std::max(covered, end);
        const Real d = (r.centre - cameraPos).length();
        if (maxDistance > 0 && d - r.radius > maxDistance) continue;   // (distances by the origins, as members are)
        if (minDistance > 0 && d + r.radius < minDistance) continue;   // (all of it nearer: a nearer form draws it)
        const Real reach = r.radius + meshPad;
        if (!frustum.containsSphere(r.centre, reach) && !(fitCount > 0 && sphereInAnyCascade(fits, fitCount, r.centre, reach)))
            continue;
        if (!out.empty() && out.back().second == r.begin) out.back().second = end;   // (runs side by side: one range)
        else out.push_back({r.begin, end});
    }
    if (covered < n) out.push_back({covered, n});   // (members no run holds: tested one by one)
    return true;
}

std::vector<Mat4> frustumCullInstances(const std::vector<Mat4>& transforms,
                                       const Frustum& frustum,
                                       const Vec3& meshCenter, Real meshRadius,
                                       const Vec3& cameraPos, Real maxDistance) {
    std::vector<Mat4> visible;
    frustumCullInstances(transforms, frustum, meshCenter, meshRadius, cameraPos,
                         maxDistance, visible);
    return visible;
}

void RenderSystem::onStart(FrameContext& ctx) {
    // Adopt the level's exposure (set by the level loader from JSON) rather than
    // forcing our own value — other owners (level JSON, the ImGui slider) drive it.
    exposure = ctx.view.lighting.exposure;
}

void tierFadeBand(RenderMaterial& m, double dist, float share, bool coming) {
    // the dither's share as a band so wide (kBand) that it reads the same at every pixel of a cell: smoothstep(e0,
    // e0 + kBand, d) = s at d = dist when e0 = dist - t kBand, t = smoothstep^-1(s). Coming in keeps the pixels the
    // band's fade-in keeps (a share `share`), going out those its fade-out keeps: complementary thresholds
    // (mesh.frag), so a pair at shares a and 1 - a covers every pixel once.
    constexpr double kBand = 1.0e5;
    auto inv = [](double s) { return 0.5 - std::sin(std::asin(1.0 - 2.0 * s) / 3.0); };
    m.flags |= RenderMaterial::FLAG_LOD_BAND;
    const double e0 = dist - inv(coming ? share : 1.0 - share) * kBand;
    if (coming) { m.lodIn0 = static_cast<float>(e0); m.lodIn1 = static_cast<float>(e0 + kBand); m.lodOut0 = m.lodOut1 = 0.0f; }
    else { m.lodOut0 = static_cast<float>(e0); m.lodOut1 = static_cast<float>(e0 + kBand); m.lodIn0 = m.lodIn1 = 0.0f; }
}

void RenderSystem::update(FrameContext& ctx) {
    // Track the current exposure (the level JSON or the ImGui slider may have set
    // it) so the Up/Down keys ramp from there. Only write back when a key is
    // actually held, so we don't stomp the slider/JSON value every frame.
    exposure = ctx.view.lighting.exposure;
    if (ctx.input.keyUp || ctx.input.keyDown) {
        if (ctx.input.keyUp)   exposure *= 1.0f + 2.0f * static_cast<float>(ctx.frameDelta);
        if (ctx.input.keyDown) exposure *= 1.0f - 2.0f * static_cast<float>(ctx.frameDelta);
        exposure = std::clamp(exposure, 0.05f, 20.0f);
        ctx.view.lighting.exposure = exposure;
    }
}

void RenderSystem::render(FrameContext& ctx) {
    RT_PROFILE_ZONE_NAMED("renderSubmit");
    const std::chrono::steady_clock::time_point encTStart = std::chrono::steady_clock::now();   // (RT_DUMP_STATS' parts)
    ctx.renderer.setCamera(ctx.view.camera);
    // THE FRAME'S LIGHTS (ADR-0362): the level's own, then what LightSystem picked from everything that gives off
    // light (lamps, rooms, beacons, headlights, the flashlight), on a COPY so the level's are never displaced
    if (ctx.view.lights.points.empty() && ctx.view.lights.spots.empty()) {
        ctx.renderer.setLights(ctx.view.lighting);
    } else {
        SceneLighting withLights = ctx.view.lighting;
        withLights.pointLights.insert(withLights.pointLights.end(), ctx.view.lights.points.begin(), ctx.view.lights.points.end());
        withLights.spotLights.insert(withLights.spotLights.end(), ctx.view.lights.spots.begin(), ctx.view.lights.spots.end());
        ctx.renderer.setLights(withLights);
    }
    // THE SHADOWS' REACH (ADR-0581): the cascades just fitted. What the camera does not see but is in one of them is
    // drawn shadow-only. RT_NO_SHADOW_REACH=1: the camera's view only, as before (the A/B).
    static const bool noShadowReach = std::getenv("RT_NO_SHADOW_REACH") != nullptr;
    CascadeFit shadowFits[5];
    int shadowFitCount = noShadowReach ? 0 : ctx.renderer.shadowCascades(shadowFits);
    const int sunFitCount = shadowFitCount;   // (the sun's cascades alone: the bodies moving through, a far half's pair)
    // ...and THE RAIN MAP'S (#377 review 1): what stands in its box round the camera is kept for it, shadow-only, though
    // the camera does not see it and no sun cascade reaches it (behind, beside, at night) -- a box of its own after them
    if (ctx.renderer.rainReach(shadowFits[shadowFitCount])) ++shadowFitCount;
    const std::chrono::steady_clock::time_point encTLights = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point encTRefresh = encTLights, encTRefreshEnd = encTLights;

    const auto& cam = ctx.view.camera;
    Mat4 view = Mat4::lookAt(cam.position, cam.target, cam.up);
    Mat4 proj = (cam.projection == CameraProjection::Perspective)
        ? Mat4::perspective(degreesToRadians(cam.fovDegrees), cam.aspectRatio,
                            cam.nearPlane, cam.farPlane)
        : Mat4::orthographic(cam.orthoHeight, cam.aspectRatio,
                              cam.nearPlane, cam.farPlane);
    Frustum frustum = Frustum::fromViewProjection(proj * view);
    // OCCLUSION (engine/occlusion.h): a recent frame's depth, while it still stands for this view
    const OcclusionDepth* occ = ctx.renderer.occlusionDepth();
    Vec3 camFwd = cam.target - cam.position;
    camFwd = camFwd.length() > 1e-9 ? camFwd * (1.0 / camFwd.length()) : Vec3(0, 0, -1);
    if (occ && (cam.projection != CameraProjection::Perspective || !occlusionUsable(*occ, cam.position, camFwd))) occ = nullptr;
    const double occSlack = occ ? (cam.position - occ->eye).length() + 0.25 : 0.0;
    static const bool occStats = std::getenv("RT_OCC_STATS") != nullptr;
    long occTested = 0, occCulled = 0, grpTested = 0, grpCulled = 0;
    long memberOccTested = 0, memberOccHidden = 0;   // the sim's bodies one by one (ADR-0585)

    // RT_DUMP_DRAWS=1: one-shot draw audit — every Renderable's bounds and the
    // cull verdict, printed once around frame ~60. The tool that ends "the mesh
    // exists but nothing shows" mysteries.
    static int auditFrame = std::getenv("RT_DUMP_DRAWS") ? 60 : -1;
    const bool audit = auditFrame >= 0 && --auditFrame == 0;
    // RT_DUMP_DRAWS_NEAR=x,z,r[,every]: every `every` frames (30), each drawable whose bounds come within r m of (x, z) -- its class,
    // mesh and world bounds, and every verdict on it (the frustum, the occlusion, the distance tiers) -- one line each:
    // what drops a draw out depending on the camera (Glenn, Manoa Market: "the whole front facade seems to vanish")
    static const std::array<double, 4> dumpNear = [] {
        std::array<double, 4> v{0, 0, -1, 30};
        if (const char* e = std::getenv("RT_DUMP_DRAWS_NEAR")) std::sscanf(e, "%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3]);
        return v;
    }();
    static long dumpFrame = 0;
    const bool dumpNow = dumpNear[2] > 0 && (++dumpFrame % std::max<long>(1, static_cast<long>(dumpNear[3]))) == 0;

    // CONTENT GATES for attribution: hide a whole class of geometry and read the
    // triangle/draw delta off the next [stats] line. `hiddenLayers` was already
    // honoured below (and by the InstanceGroup pass), but nothing anywhere set
    // it — so the cheapest attribution tool in the engine was unreachable
    // outside an ImGui build. Parsed here rather than in the renderer, which
    // treats the mask as opaque and does not know the RenderLayer bits.
    //
    // Read before trusting a subtraction: terrain, trees, lot pads, street
    // lamps, signal posts and road paint are all layer 0, so they are never
    // hidden and always land in the residual.
    static const uint32_t envHidden = []() {
        uint32_t m = 0;
        if (std::getenv("RT_NO_ROADS"))     m |= LayerRoads;
        if (std::getenv("RT_NO_BUILDINGS")) m |= LayerBuildings;
        if (std::getenv("RT_NO_SIM"))       m |= LayerSim;
        if (std::getenv("RT_NO_FOLIAGE"))   m |= LayerFoliage;
        return m;
    }();
    ctx.renderer.hiddenLayers |= envHidden;

    // THE draw-distance owner. Every drawable states a DrawClass; this table
    // turns the class into metres, once, with the level's scale in hand. A
    // level that stamps no policy resolves everything to unlimited, which is
    // byte-for-byte the behaviour before DrawClass existed — so opting in is
    // per level and nothing else moves.
    const DrawPolicy* policy = nullptr;
    ctx.world.each<DrawPolicy>(
        [&](Entity, DrawPolicy& p) { if (!policy) policy = &p; });
    // An explicit drawDistance at the site still wins: the HLOD building chunks
    // and their mass-box proxies compute a matched pair and must stay matched.
    auto resolveDistance = [&](Real explicitDist, DrawClass cls) -> Real {
        if (explicitDist > 0) return explicitDist;
        return policy ? policy->distanceFor(cls) : Real(0);
    };

    if (audit)
        std::fprintf(stderr,
                     "[draw-audit] cam (%.0f,%.0f,%.0f) fov %.1f far %.0f\n",
                     cam.position.x, cam.position.y, cam.position.z,
                     cam.fovDegrees, cam.farPlane);

    Real alpha = ctx.interpolation;
    // LAST FRAME'S ALPHA (ADR-0662): what a moving thing's pose was then, between the same two step poses -- this frame's
    // alpha less the simulated time since last frame, in steps (below 0: last frame was before the earlier pose, and the
    // blend runs back past it). A paused clock: the same alpha, no motion. A first frame or a skip: none either
    const double fixedStep = ctx.clock.fixedStep();
    const double drawnTime = ctx.clock.simulatedTime() + alpha * fixedStep;
    Real prevAlpha = alpha;
    if (haveLastDrawn_ && fixedStep > 0) {
        const double back = (drawnTime - lastDrawnTime_) / fixedStep;
        if (back >= 0.0 && back <= 4.0) prevAlpha = alpha - back;
    }
    lastDrawnTime_ = drawnTime;
    haveLastDrawn_ = true;
    static const bool noMotionEnv = std::getenv("RT_NO_MOTION") != nullptr;   // (the A/B: every draw still, ADR-0662)
    const bool noMotion = noMotionEnv || (ctx.renderer.motionSources & 1) == 0;        // (entities)
    const bool noGroupMotion = noMotionEnv || (ctx.renderer.motionSources & 2) == 0;   // (instance groups)
    // the tier crossfade (TierFade): a fade's step this frame; RT_NO_TIER_FADE=1 pops as before (A/B)
    static const bool noTierFade = std::getenv("RT_NO_TIER_FADE") != nullptr;
    // s; RT_TIER_FADE_S=<s> to look at one (a slow fade shows in a screenshot)
    static const double kTierFade = std::getenv("RT_TIER_FADE_S") ? std::max(0.01, std::atof(std::getenv("RT_TIER_FADE_S"))) : 0.35;
    const bool tierFades = !noTierFade && ctx.renderer.supportsLodBand();
    const auto now = std::chrono::steady_clock::now();   // (frameDelta is update()'s: render keeps its own clock)
    const double renderDt = frameNo_ ? std::chrono::duration<double>(now - lastRender_).count() : 0.0;
    lastRender_ = now;
    const float fadeStep = static_cast<float>(std::clamp(renderDt / kTierFade, 0.0, 1.0));
    ++frameNo_;
    SparseSet<SourceSpec>* sourceSpecs = ctx.world.componentPool<SourceSpec>();   // (once, not per entity)
    // RT_DUMP_STATS: the encode walk's two halves timed and counted (entities visited / drawn, groups and instances
    // visited / drawn), every 120 frames
    static const bool encStats = std::getenv("RT_DUMP_STATS") != nullptr;
    static double encEntMs = 0, encGrpMs = 0;
    static long encEnt = 0, encEntDrawn = 0, encGrp = 0, encGrpIn = 0, encInst = 0, encInstDrawn = 0, encFrames = 0, encFading = 0;
    static long encShadowOnly = 0, encInstShadow = 0;   // out of view, drawn shadow-only (ADR-0581): entities, instances
    static long encRuns = 0, encRunMembers = 0;   // groups laid out by area (ADR-0587): their runs, and the members left
    // RT_GROUP_STATS=1 (with RT_DUMP_STATS): the group walk by draw class -- groups visited, empty, instances past the
    // group tests, all members, ms. Its own switch: a clock read round every group costs ~1 ms of the walk it measures
    static const bool grpStats = encStats && std::getenv("RT_GROUP_STATS") != nullptr;
    static long grpN[static_cast<int>(DrawClass::Count)] = {}, grpEmpty[static_cast<int>(DrawClass::Count)] = {};
    static long grpInst[static_cast<int>(DrawClass::Count)] = {}, grpAll[static_cast<int>(DrawClass::Count)] = {};
    static double grpMs[static_cast<int>(DrawClass::Count)] = {};
    static long entN[static_cast<int>(DrawClass::Count)] = {}, entDrawn[static_cast<int>(DrawClass::Count)] = {};   // (the entities)
    static double rayStaticMs = 0, rayMoverMs = 0;
    static long rayStaticPicks = 0;
    const auto encT0 = std::chrono::steady_clock::now();
    // One drawable's cull + draw (reached through the draw index's visible cells, or the ECS walk with
    // RT_NO_DRAW_INDEX=1): the same tests whichever way it is found.
    auto drawEntity = [&](uint32_t entityIndex, Transform& t, PrevTransform& prev, Renderable& r) {
            // (the camera's own body is not drawn -- but only when there IS a camera entity: an empty handle's index is
            // 0, the first entity a level makes, and skipping that hid every lab's ground in play since 28fc0763)
            if (ctx.view.activeCameraEntity.valid() && entityIndex == ctx.view.activeCameraEntity.index) return;
            ++encEnt;
            if (grpStats) ++entN[static_cast<int>(r.drawClass)];
            ctx.renderer.drawClassHint = static_cast<uint8_t>(r.drawClass);
            if (audit) {
                BoundingSphere ab = ctx.renderer.getMeshBounds(r.mesh);
                std::fprintf(stderr,
                             "[draw-audit] e%u mesh %u layer %u hidden %d aabb "
                             "(%.0f,%.0f,%.0f)-(%.0f,%.0f,%.0f)\n",
                             entityIndex, r.mesh.index, r.renderLayer,
                             (r.renderLayer & ctx.renderer.hiddenLayers) ? 1 : 0,
                             ab.boxMin.x, ab.boxMin.y, ab.boxMin.z, ab.boxMax.x,
                             ab.boxMax.y, ab.boxMax.z);
            }
            if (r.renderLayer & ctx.renderer.hiddenLayers) return;   // debug layer hidden
            // Interpolated local matrix, then composed through any parent
            // chain (editor only — PLAY flattens parenting at load, so there
            // parentId is 0 and this is just the interpolated local).
            // (a drawable that stood still since the last step -- nearly every one -- is drawn at its pose, without
            // the blend's slerp: ADR-0624)
            const bool stood = std::memcmp(&prev.value, &t, sizeof(Transform)) == 0;
            Mat4 model = stood ? t.matrix() : lerp(prev.value, t, alpha).matrix();
            // ...and where it stood LAST FRAME (ADR-0662): the same two poses at last frame's alpha
            const bool moving = !stood && !noMotion && prevAlpha != alpha;
            Mat4 prevModel = moving ? lerp(prev.value, t, prevAlpha).matrix() : model;
            SourceSpec* s = sourceSpecs ? sourceSpecs->get(entityIndex) : nullptr;
            if (s && s->parentId != 0) {
                Entity parent = findByDocumentId(ctx.world, s->parentId);
                if (parent.valid()) {
                    const Mat4 pw = worldMatrix(ctx.world, parent);
                    model = pw * model;
                    prevModel = pw * prevModel;
                }
            }
            // Cull against the world-space AABB (tight for large/flat meshes like
            // terrain chunks, where a bounding sphere swallows the sky and culls
            // wrongly — ADR-0034 Phase 1).
            BoundingSphere bounds = ctx.renderer.getMeshBounds(r.mesh);
            Vec3 worldMin, worldMax;
            transformedAABB(model, bounds.boxMin, bounds.boxMax, worldMin, worldMax);
            // out of view but in the shadows' reach: drawn shadow-only, through the same tests as the rest (ADR-0581)
            // (a body moving through is no cover from the rain: the sun's reach alone)
            CameraCull cull = cameraCullBox(frustum, shadowFits, r.drawClass == DrawClass::SimBody ? sunFitCount : shadowFitCount,
                                            worldMin, worldMax);
            if (cull == CameraCull::ShadowOnly && !castsShadow(r.material)) cull = CameraCull::Skipped;
            // (a draw whose BOX comes within r of the point: a building's shell or a tile's merged mesh has its centre far off)
            const Real dumpDx = std::max<Real>({worldMin.x - dumpNear[0], Real(0), dumpNear[0] - worldMax.x});
            const Real dumpDz = std::max<Real>({worldMin.z - dumpNear[1], Real(0), dumpNear[1] - worldMax.z});
            const bool dumpThis = dumpNow && dumpDx * dumpDx + dumpDz * dumpDz <= dumpNear[2] * dumpNear[2];
            if (dumpThis) {
                const char* cn = drawClassName(r.drawClass);
                std::fprintf(stderr, "[draw-near] f%ld e%u %s mesh %u local (%.2f,%.2f,%.2f)-(%.2f,%.2f,%.2f) world (%.2f,%.2f,%.2f)-(%.2f,%.2f,%.2f) "
                             "frustum %s min %.1f draw %.1f anchored %d cell %.0f flags %08x cam (%.2f,%.2f,%.2f)\n",
                             dumpFrame, entityIndex, cn ? cn : "-", r.mesh.index, bounds.boxMin.x, bounds.boxMin.y, bounds.boxMin.z,
                             bounds.boxMax.x, bounds.boxMax.y, bounds.boxMax.z, worldMin.x, worldMin.y, worldMin.z, worldMax.x,
                             worldMax.y, worldMax.z, cull == CameraCull::Skipped ? "OUT" : cull == CameraCull::ShadowOnly ? "shadow-only" : "in",
                             r.minDistance, resolveDistance(r.drawDistance, r.drawClass), r.lodAnchored ? 1 : 0, r.lodCell,
                             r.material.flags, cam.position.x, cam.position.y, cam.position.z);
            }
            if (cull == CameraCull::Skipped) {
                if (audit)
                    std::fprintf(stderr, "[draw-audit] e%u FRUSTUM-CULLED world "
                                 "(%.0f,%.0f,%.0f)-(%.0f,%.0f,%.0f)\n",
                                 entityIndex, worldMin.x, worldMin.y, worldMin.z,
                                 worldMax.x, worldMax.y, worldMax.z);
                return;
            }
            const bool shadowOnly = cull == CameraCull::ShadowOnly;
            if (shadowOnly) ++encShadowOnly;
            if (audit)
                std::fprintf(stderr, "[draw-audit] e%u %s world "
                             "(%.0f,%.0f,%.0f)-(%.0f,%.0f,%.0f)\n",
                             entityIndex, shadowOnly ? "SHADOW-ONLY (out of view)" : "DRAWN", worldMin.x, worldMin.y, worldMin.z,
                             worldMax.x, worldMax.y, worldMax.z);
            if (!shadowOnly && occ && !(r.material.flags & RenderMaterial::FLAG_OVERLAY)) {
                ++occTested;
                if (occludedBox(*occ, worldMin, worldMax, occSlack)) {
                    ++occCulled;
                    if (dumpThis) std::fprintf(stderr, "[draw-near] f%ld e%u OCCLUDED\n", dumpFrame, entityIndex);
                    // hidden from the camera, but its shadow may fall where the camera sees
                    if (castsShadow(r.material)) {
                        RenderMaterial shadowOnly = r.material;
                        shadowOnly.flags |= RenderMaterial::FLAG_SHADOW_ONLY;
                        ctx.renderer.drawMesh(r.mesh, model, shadowOnly);
                    }
                    return;
                }
            }
            // HLOD distance policy (P1.2): detail chunks fade out past
            // drawDistance, their mass-box proxies fade IN at minDistance —
            // measured to the bounds centre so the pair swaps in lockstep.
            const Real drawDist = resolveDistance(r.drawDistance, r.drawClass);
            if (drawDist > 0 || r.minDistance > 0) {
                Vec3 c = (worldMin + worldMax) * 0.5;
                if (r.lodCell > 0) {
                    // the cell's centre, the camera's own height clamped into the chunk's span
                    c.x = (std::floor(c.x / r.lodCell) + 0.5) * r.lodCell;
                    c.z = (std::floor(c.z / r.lodCell) + 0.5) * r.lodCell;
                    c.y = std::clamp(cam.position.y, worldMin.y, worldMax.y);
                }
                if (r.lodAnchored) c = r.lodAnchor;   // one model, one distance: every piece measures to the model's point
                const Real dist = (c - cam.position).length();
                const bool want = !(drawDist > 0 && dist > drawDist) && !(r.minDistance > 0 && dist <= r.minDistance);
                if (dumpThis)
                    std::fprintf(stderr, "[draw-near] f%ld e%u tier: measured to (%.1f,%.1f,%.1f), %.2f m, %s\n", dumpFrame, entityIndex,
                                 c.x, c.y, c.z, dist, want ? "wanted" : "NOT WANTED");
                const bool fades = (r.lodCell > 0 || r.lodAnchored) && tierFades && !(r.material.flags & (RenderMaterial::FLAG_LOD_BAND | RenderMaterial::FLAG_GRASS));
                if (!fades) {
                    if (!want) return;
                } else {
                    if (tierFade_.size() <= entityIndex) tierFade_.resize(entityIndex + 1);
                    TierFade& f = tierFade_[entityIndex];
                    // off screen last frame, or another drawable in this slot: no fade, it is simply what it is now
                    // (the mesh by its whole handle: a slot freed and given to another tile's mesh is another drawable, ADR-0641)
                    if (f.mesh != r.mesh.index || f.meshGeneration != r.mesh.generation || f.seen + 1 != frameNo_) f.a = want ? 1.0f : 0.0f;
                    else f.a = std::clamp(f.a + (want ? 1.0f : -1.0f) * fadeStep, 0.0f, 1.0f);
                    f.mesh = r.mesh.index;
                    f.meshGeneration = r.mesh.generation;
                    f.seen = frameNo_;
                    if (f.a <= 0.0f) return;
                    if (f.a < 1.0f) {
                        RenderMaterial m = r.material;
                        tierFadeBand(m, dist, f.a, want);
                        if (shadowOnly) m.flags |= RenderMaterial::FLAG_SHADOW_ONLY;
                        if (moving && !shadowOnly) ctx.renderer.drawMeshMoving(r.mesh, model, prevModel, m);
                        else ctx.renderer.drawMesh(r.mesh, model, m);
                        ++encEntDrawn;
                        if (grpStats) ++entDrawn[static_cast<int>(r.drawClass)];
                        ++encFading;
                        return;
                    }
                }
            }
            if (r.instanceData != 0.0f) model.m[3][0] = r.instanceData;   // (after the culls: data, not geometry)
            if (r.instanceWet != 0.0f) model.m[3][2] = r.instanceWet;     // (a person's wetness, ADR-0616)
            if (shadowOnly) {
                RenderMaterial m = r.material;
                m.flags |= RenderMaterial::FLAG_SHADOW_ONLY;
                ctx.renderer.drawMesh(r.mesh, model, m);
                return;
            }
            if (moving) ctx.renderer.drawMeshMoving(r.mesh, model, prevModel, r.material);
            else ctx.renderer.drawMesh(r.mesh, model, r.material);
            ++encEntDrawn;
            if (grpStats) ++entDrawn[static_cast<int>(r.drawClass)];
        };

    // Instanced groups (static scatter — the forest). Cheap coarse reject on the
    // group's bounds, then PER-INSTANCE frustum cull so only the on-screen plants
    // draw (not the whole region) — then one instanced draw of the visible subset.
    auto drawGroup = [&](InstanceGroup& g) {

            if (g.transforms.empty()) return;
            ctx.renderer.drawClassHint = static_cast<uint8_t>(g.drawClass);
            if (g.renderLayer & ctx.renderer.hiddenLayers) return;   // debug layer hidden
            // in view, or (some of it) in the shadows' reach (ADR-0581)
            // (the sim's bodies moving through are no cover from the rain: the sun's reach alone, #377 review 1)
            const int fitsHere = g.drawClass == DrawClass::SimBody ? sunFitCount : shadowFitCount;
            const bool groupShadows = fitsHere > 0 && castsShadow(g.material);
            const bool groupInView = frustum.containsSphere(g.boundsCenter, g.boundsRadius);
            if (!groupInView && !(groupShadows && sphereInAnyCascade(shadowFits, fitsHere, g.boundsCenter, g.boundsRadius))) return;
            // Live override (slider) wins over the level's per-group value, which
            // in turn wins over the class policy. Lets draw distance be balanced
            // against fog at runtime.
            Real drawDist = ctx.renderer.vegetationDrawDistance > 0.0f
                                ? static_cast<Real>(ctx.renderer.vegetationDrawDistance)
                                : resolveDistance(g.drawDistance, g.drawClass);
            // Whole-group distance reject: skip if the nearest point of the group's
            // bounds is beyond the draw distance (cheap before the per-instance pass).
            if (drawDist > 0 &&
                (g.boundsCenter - cam.position).length() - g.boundsRadius > drawDist)
                return;
            bool hidden = false;
            if (occ && groupInView) {
                ++grpTested;
                const Vec3 rr(g.boundsRadius, g.boundsRadius, g.boundsRadius);
                if (occludedBox(*occ, g.boundsCenter - rr, g.boundsCenter + rr, occSlack)) {
                    ++grpCulled;
                    hidden = true;
                    if (g.material.flags & RenderMaterial::FLAG_GRASS) return;   // grass casts no shadow
                }
            }
            BoundingSphere mb = ctx.renderer.getMeshBounds(g.mesh);
            ++encGrpIn;
            encInst += static_cast<long>(g.transforms.size());
            // MOVING: each instance drawn between its last step's pose and this one's (InstanceGroup::ids), as an
            // entity is between PrevTransform and Transform -- the same `alpha`, so a bus and the rider pinned in it
            // move together
            const std::vector<Mat4>* drawn = &g.transforms;
            // A SHADOW PAIR'S FAR HALF (ADR-0584): its members nearer than its own draw range are not drawn, but cast for
            // their trees in the widest cascade (the shadow pass keeps them out of the others), so they are kept,
            // shadow-only
            const Real farHalfInside = groupShadows && sunFitCount > 1 && (g.material.flags & RenderMaterial::FLAG_SHADOW_FAR_HALF)
                                           ? g.minDistance : 0.0;
            const Real minDist = farHalfInside > 0 ? 0.0 : g.minDistance;
            static const bool noLerp = std::getenv("RT_NO_INSTANCE_LERP") != nullptr;   // the A/B: as baked
            // ITS AREAS (ADR-0587): a group laid out area by area is tested a run at a time first, and only the members
            // of the runs that may be drawn go on (RT_NO_GROUP_RUNS=1: every member, the A/B)
            static const bool noRuns = std::getenv("RT_NO_GROUP_RUNS") != nullptr;
            const bool byRuns = !noRuns && groupRunsToTest(g, frustum, cam.position, drawDist, minDist, shadowFits,
                                                           groupShadows ? fitsHere : 0, runRanges_,
                                                           mb.radius > 0 ? mb.radius + mb.center.length() : 0.0);
            if (byRuns) {
                encRuns += static_cast<long>(g.runs.size());
                for (const std::pair<uint32_t, uint32_t>& rg : runRanges_) encRunMembers += static_cast<long>(rg.second - rg.first);
            }
            // (a moving group's members' poses last frame, row for row: ADR-0662)
            const bool groupMoves = !noGroupMotion && !hidden && prevAlpha != alpha;
            bool withPrev = false;
            if (!noLerp && !g.ids.empty() && g.ids.size() == g.transforms.size() && !g.prevTransforms.empty() &&
                g.prevIds.size() == g.prevTransforms.size() && alpha < 1.0) {
                blendLikelyMembers(g, alpha, mb.center, mb.radius, frustum, cam.position, drawDist, minDist, shadowFits,
                                   groupShadows ? fitsHere : 0, prevById_, lerpScratch_, byRuns ? &runRanges_ : nullptr,
                                   groupMoves ? &prevLerpScratch_ : nullptr, prevAlpha);
                withPrev = groupMoves;
                drawn = &lerpScratch_;
            } else if (byRuns) {
                lerpScratch_.clear();
                for (const std::pair<uint32_t, uint32_t>& rg : runRanges_)
                    lerpScratch_.insert(lerpScratch_.end(), g.transforms.begin() + rg.first, g.transforms.begin() + rg.second);
                drawn = &lerpScratch_;
            }
            frustumCullInstances(*drawn, frustum, mb.center, mb.radius, cam.position, drawDist, instanceScratch_, minDist,
                                 shadowFits, fitsHere, groupShadows ? &shadowScratch_ : nullptr, farHalfInside,
                                 withPrev ? &prevLerpScratch_ : nullptr, withPrev ? &prevScratch_ : nullptr);
            // the sim's bodies, each tested for occlusion by its own box (their groups span the island, ADR-0585)
            if (occ && !hidden && g.drawClass == DrawClass::SimBody && !instanceScratch_.empty()) {
                const std::size_t before = instanceScratch_.size();
                occlusionCullMembers(instanceScratch_, mb.center, mb.radius,
                                     [&](const Vec3& lo, const Vec3& hi) { return occludedBox(*occ, lo, hi, occSlack); },
                                     groupShadows ? &shadowScratch_ : nullptr, withPrev ? &prevScratch_ : nullptr);
                memberOccTested += static_cast<long>(before);
                memberOccHidden += static_cast<long>(before - instanceScratch_.size());
            }
            encInstDrawn += static_cast<long>(instanceScratch_.size());
            RenderMaterial shadowOnly = g.material;
            shadowOnly.flags |= RenderMaterial::FLAG_SHADOW_ONLY;
            if (!instanceScratch_.empty()) {
                // (hidden from the camera, but its shadow may fall where the camera sees)
                if (withPrev && prevScratch_.size() == instanceScratch_.size())
                    ctx.renderer.drawMeshInstancedMoving(g.mesh, instanceScratch_, prevScratch_, g.material);
                else
                    ctx.renderer.drawMeshInstanced(g.mesh, instanceScratch_, hidden ? shadowOnly : g.material);
            }
            if (groupShadows && !shadowScratch_.empty()) {   // out of view, in the shadows' reach
                encInstShadow += static_cast<long>(shadowScratch_.size());
                ctx.renderer.drawMeshInstanced(g.mesh, shadowScratch_, shadowOnly);
            }
        };
    // THE DRAW INDEX (Glenn: "see what kind of performance you can eke out"): the island visited ~27,000 entities
    // and ~50,000 instance groups a frame to draw ~340 and ~410 -- 6 ms of encode. Static drawables (terrain,
    // structure, scenery, furniture, ground paint) live in 70 m cells (ADR-0625); a frame tests the cells and visits only
    // the members of the visible ones, plus a short list of the rest (bodies, effects, the unclassed). It keeps
    // itself right without help: each frame re-classifies a slice of the pools (new, moved, gone, reclassed), so
    // anything changes cell within a few frames; a member whose index no longer holds a drawable is dropped.
    static const bool noIndex = std::getenv("RT_NO_DRAW_INDEX") != nullptr;
    SparseSet<Transform>* tPool = ctx.world.componentPool<Transform>();
    SparseSet<PrevTransform>* pPool = ctx.world.componentPool<PrevTransform>();
    SparseSet<Renderable>* rPool = ctx.world.componentPool<Renderable>();
    SparseSet<InstanceGroup>* gPool = ctx.world.componentPool<InstanceGroup>();
    std::chrono::steady_clock::time_point encT1;
    if (noIndex || !tPool || !pPool || !rPool) {
        ctx.world.each<Transform, PrevTransform, Renderable>(
            [&](Entity e, Transform& t, PrevTransform& prev, Renderable& r) { drawEntity(e.index, t, prev, r); });
        encT1 = std::chrono::steady_clock::now();
        ctx.world.each<InstanceGroup>([&](Entity, InstanceGroup& g) { ++encGrp; drawGroup(g); });
    } else {
        encTRefresh = std::chrono::steady_clock::now();
        drawIndex_.refresh(*tPool, *rPool, gPool, ctx.renderer, policy);
        encTRefreshEnd = std::chrono::steady_clock::now();
        auto entityAt = [&](uint32_t i) {
            Transform* t = tPool->get(i);
            PrevTransform* pv = t ? pPool->get(i) : nullptr;
            Renderable* r = pv ? rPool->get(i) : nullptr;
            if (r) drawEntity(i, *t, *pv, *r);
            return r != nullptr;
        };
        auto groupAt = [&](uint32_t i) {
            InstanceGroup* g = gPool ? gPool->get(i) : nullptr;
            if (g && grpStats) {   // (the measure, by draw class: groups, empty ones, instances, time)
                const int cls = static_cast<int>(g->drawClass);
                const long inst0 = encInst;
                const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
                ++encGrp;
                drawGroup(*g);
                grpMs[cls] += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                ++grpN[cls];
                if (g->transforms.empty()) ++grpEmpty[cls];
                grpInst[cls] += encInst - inst0;
                grpAll[cls] += static_cast<long>(g->transforms.size());
            } else if (g) {
                ++encGrp;
                drawGroup(*g);
            }
            return g != nullptr;
        };
        // a cell whose members' shadows can fall in the sun's cascades (ADR-0581), out of view or not
        auto inReach = [&](const Vec3& lo, const Vec3& hi) {
            return shadowFitCount > 0 && sphereInAnyCascade(shadowFits, shadowFitCount, (lo + hi) * 0.5, (hi - lo).length() * 0.5);
        };
        // a cell hidden whole behind nearer geometry (the occlusion depth), and out of the shadows' reach, is skipped
        // whole -- its members would only have drawn shadow-only. (Without cascades to ask: past 400 m of the camera,
        // which leaves room for a tall building's evening shadow.)
        auto cellOk = [&](const Vec3& lo, const Vec3& hi, Real dist) {
            if (!occ) return true;
            if (sunFitCount > 0 ? inReach(lo, hi) : dist < 400.0 || inReach(lo, hi)) return true;
            return !occludedBox(*occ, lo, hi, occSlack);
        };
        drawIndex_.visit(frustum, cam.position, static_cast<Real>(ctx.renderer.vegetationDrawDistance), entityAt, groupAt,
                         cellOk, inReach, encT1);
        // (RT_DUMP_DRAWS_NEAR: the big static drawables near the point, as the index has them -- visited or not)
        if (dumpNow)
            ctx.world.each<Transform, Renderable>([&](Entity e, Transform& t, Renderable& r) {
                if (r.drawClass != DrawClass::Structure) return;
                const BoundingSphere b = ctx.renderer.getMeshBounds(r.mesh);
                Vec3 lo, hi;
                transformedAABB(t.matrix(), b.boxMin, b.boxMax, lo, hi);
                if (std::max(hi.x - lo.x, hi.z - lo.z) < 60.0) return;
                const Real dx = std::max<Real>({lo.x - dumpNear[0], Real(0), dumpNear[0] - hi.x});
                const Real dz = std::max<Real>({lo.z - dumpNear[1], Real(0), dumpNear[1] - hi.z});
                if (dx * dx + dz * dz > dumpNear[2] * dumpNear[2]) return;
                std::fprintf(stderr, "[draw-index] f%ld e%u box (%.0f,%.0f)-(%.0f,%.0f) centre cell (%d,%d): %s\n", dumpFrame, e.index, lo.x,
                             lo.z, hi.x, hi.z, static_cast<int>(std::floor((lo.x + hi.x) * 0.5 / DrawIndex::kCell)),
                             static_cast<int>(std::floor((lo.z + hi.z) * 0.5 / DrawIndex::kCell)), drawIndex_.explain(e.index, cam.position).c_str());
            });
    }
    ctx.renderer.drawClassHint = 0;   // (what follows -- terrain, probe faces, debug -- is not the world walk's)
    const std::chrono::steady_clock::time_point encTWalk = std::chrono::steady_clock::now();   // (the walk's end)

    // REFLECTION PROBES (ADR-0372/0374): ProbeSystem's slots, handed over when they change, and this frame's faces --
    // the static world only (the structures, scenery, furniture and ground paint within the board's reach), culled
    // against the face's own frustum.
    const ProbeBoard& probeBoard = ctx.view.probes;
    if (probeBoard.revision != probeRevision_) {
        probeRevision_ = probeBoard.revision;
        ctx.renderer.setReflectionProbes(probeBoard.slots);
    }
    if (!probeBoard.captures.empty() && ctx.renderer.supportsProbeCapture()) {
        const auto capT0 = std::chrono::steady_clock::now();
        const Real reach = probeBoard.reach;
        // A FACE IS 64 PIXELS ACROSS: of a building's tiers it takes the last, the pictures of its walls, which is always
        // loaded and has no far end. Not from indoors, where the near one is what is round the probe.
        // RT_PROBE_NEAR_BUILDINGS=1: by distance, as the camera does, the A/B.
        static const bool nearBuildings = [] { const char* e = std::getenv("RT_PROBE_NEAR_BUILDINGS"); return e && e[0] == '1'; }();
        for (const ProbeBoard::Face& pf : probeBoard.captures) {
            if (pf.slot >= probeBoard.slots.size()) continue;
            const int face = pf.face;
            const Vec3 eye = probeBoard.slots[pf.slot].position;
            const bool lastTier = !nearBuildings && !probeBoard.slots[pf.slot].indoor;
            Vec3 fwd, up;
            probeFaceBasis(face, fwd, up);
            const Frustum ff = Frustum::fromViewProjection(Mat4::perspective(degreesToRadians(90.0), 1.0, 0.1, reach) *
                                                           Mat4::lookAt(eye, eye + fwd, up));
            ctx.renderer.beginProbeFace(pf.slot, face, eye);
            ctx.world.each<Transform, Renderable>([&](Entity, Transform& t, Renderable& r) {
                if (r.drawClass == DrawClass::SimBody || r.drawClass == DrawClass::Effect || r.drawClass == DrawClass::Terrain) return;
                if (r.renderLayer & ctx.renderer.hiddenLayers) return;
                if (r.material.flags & (RenderMaterial::FLAG_SHADOW_ONLY | RenderMaterial::FLAG_OVERLAY | RenderMaterial::FLAG_GRASS)) return;
                const bool tiered = lastTier && r.lodCell > 0;
                if (tiered && r.drawDistance > 0) return;
                const Mat4 model = t.matrix();
                const BoundingSphere b = ctx.renderer.getMeshBounds(r.mesh);
                Vec3 lo, hi;
                transformedAABB(model, b.boxMin, b.boxMax, lo, hi);
                const Vec3 c = (lo + hi) * 0.5;
                const Real d = ((r.lodAnchored ? r.lodAnchor : c) - eye).length();
                const Real dd = std::min(reach, resolveDistance(r.drawDistance, r.drawClass) > 0 ? resolveDistance(r.drawDistance, r.drawClass) : reach);
                if (!tiered && (d > dd || (r.minDistance > 0 && d < r.minDistance))) return;
                if (!ff.containsAABB(lo, hi)) return;
                ctx.renderer.drawMesh(r.mesh, model, r.material);
            });
            ctx.world.each<InstanceGroup>([&](Entity, InstanceGroup& g) {
                if (g.drawClass == DrawClass::SimBody || g.drawClass == DrawClass::Effect || g.transforms.empty()) return;
                if (g.material.flags & (RenderMaterial::FLAG_SHADOW_ONLY | RenderMaterial::FLAG_OVERLAY | RenderMaterial::FLAG_GRASS)) return;
                if ((g.boundsCenter - eye).length() - g.boundsRadius > reach) return;
                if (!ff.containsSphere(g.boundsCenter, g.boundsRadius)) return;
                const BoundingSphere mb = ctx.renderer.getMeshBounds(g.mesh);
                const Real dd = std::min(reach, resolveDistance(g.drawDistance, g.drawClass) > 0 ? resolveDistance(g.drawDistance, g.drawClass) : reach);
                frustumCullInstances(g.transforms, ff, mb.center, mb.radius, eye, dd, instanceScratch_, g.minDistance);
                if (!instanceScratch_.empty()) ctx.renderer.drawMeshInstanced(g.mesh, instanceScratch_, g.material);
            });
            ctx.renderer.endProbeFace();
        }
        // RT_DUMP_STATS: what the probe faces cost the CPU (each walks the world), every 120 faces
        if (encStats) {
            static double capMs = 0;
            static int capFaces = 0;
            capMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - capT0).count();
            capFaces += static_cast<int>(probeBoard.captures.size());
            if (capFaces >= 120) {
                std::fprintf(stderr, "[probes] capture: %.2f ms a face on the CPU (%d faces)\n", capMs / capFaces, capFaces);
                capMs = 0;
                capFaces = 0;
            }
        }
    }

    // THE GROUND UNDER THE LIGHT PROBES (ADR-0627): each box's probe columns' ground heights, sampled anew when the box
    // has moved a column (terrain_ground.h: the one ground rule); the renderer lands the probes' downward rays on them
    {
        const TerrainLodConfig* tcfg = nullptr;
        ctx.world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) { if (!tcfg) tcfg = &c; });
        for (int box = 0; box < 2 && tcfg; ++box) {
            double x0, z0, sp;
            int nx, nz;
            if (!ctx.renderer.giGroundColumns(box, cam.position, x0, z0, sp, nx, nz)) continue;
            const double key[5] = {x0, z0, sp, static_cast<double>(nx), static_cast<double>(nz)};
            if (std::equal(key, key + 5, giGroundSent_[box])) continue;
            std::copy(key, key + 5, giGroundSent_[box]);
            std::vector<float> h(static_cast<std::size_t>(nx * nz));
            for (int j = 0; j < nz; ++j)
                for (int i = 0; i < nx; ++i)
                    h[static_cast<std::size_t>(j * nx + i)] = static_cast<float>(giGround_.at(*tcfg, x0 + i * sp, z0 + j * sp));
            ctx.renderer.setGiGround(box, x0, z0, sp, nx, nz, h);
        }
    }

    // RAY-TRACED REFLECTIONS' NEAR SCENE (ADR-0376): what a reflection ray may hit -- the instances of lights.lua's
    // raytrace `hits` classes within `near`, every way round (a reflection sees behind you), nearest first. The static
    // world again once the camera has moved 5 m, or every 60 frames; what MOVES (simBody: the city's cars, ADR-0381) every
    // frame, at its pose this frame. Transparent parts (a car's glass) stay out: a ray goes into the car, as an eye
    // would. The renderer builds the structures within its memory budget (a car's model once, its instances each frame).
    const std::chrono::steady_clock::time_point encTProbes = std::chrono::steady_clock::now();   // (the probes' end)
    if (ctx.renderer.supportsRayQuery()) {
        const LightBook::RayTrace& rules = lightBook().raytrace;
        bool hits[static_cast<int>(DrawClass::Count)] = {};
        for (int c = 0; c < static_cast<int>(DrawClass::Count); ++c)
            if (const char* name = drawClassName(static_cast<DrawClass>(c)))
                hits[c] = std::find(rules.hits.begin(), rules.hits.end(), name) != rules.hits.end();
        const Real near = rules.near;
        const Vec3 eye = cam.position;
        auto moves = [](DrawClass c) { return c == DrawClass::SimBody; };
        auto takes = [&](DrawClass c, const RenderMaterial& m) {
            // (glass -- a transparent part -- is in too since ADR-0648, under its own mask bit: the reflections and the sun's
            // shadow rays pass it, the light probes' rays stop at it, so a probe outside a facade does not see the rooms)
            return hits[static_cast<int>(c)] &&
                   !(m.flags & (RenderMaterial::FLAG_SHADOW_ONLY | RenderMaterial::FLAG_OVERLAY | RenderMaterial::FLAG_GRASS));
        };
        // (the moving or the static ones, into `out`)
        auto pick = [&](bool moving, std::vector<std::pair<Real, Renderer::RayInstance>>& out) {
            out.clear();
            auto takeEntity = [&](Transform& t, Renderable& r) {
                if (moves(r.drawClass) != moving || !takes(r.drawClass, r.material) || (r.renderLayer & ctx.renderer.hiddenLayers)) return;
                const Mat4 model = t.matrix();
                const BoundingSphere b = ctx.renderer.getMeshBounds(r.mesh);
                Vec3 lo, hi;
                transformedAABB(model, b.boxMin, b.boxMax, lo, hi);
                const Real d = std::max<Real>(0.0, ((lo + hi) * 0.5 - eye).length() - (hi - lo).length() * 0.5);
                // the tier you would see from here, as the draw picks it (a building's far models stay out)
                const Real c = ((r.lodAnchored ? r.lodAnchor : (lo + hi) * 0.5) - eye).length();
                const Real dd = resolveDistance(r.drawDistance, r.drawClass);
                if ((dd > 0 && c > dd) || (r.minDistance > 0 && c < r.minDistance)) return;
                if (d <= near) out.emplace_back(d, Renderer::RayInstance{r.mesh, model, r.material});
            };
            auto takeGroup = [&](InstanceGroup& g) {
                if (moves(g.drawClass) != moving || !takes(g.drawClass, g.material) || g.transforms.empty()) return;
                if ((g.boundsCenter - eye).length() - g.boundsRadius > near) return;
                const BoundingSphere mb = ctx.renderer.getMeshBounds(g.mesh);
                const Real dd = resolveDistance(g.drawDistance, g.drawClass);
                for (const Mat4& m : g.transforms) {
                    const Real c = (instanceCentre(m, mb.center) - eye).length();   // (affine: a car's lamp mask rides the row)
                    if ((dd > 0 && c > dd) || (g.minDistance > 0 && c < g.minDistance)) continue;
                    const Real d = std::max<Real>(0.0, c - mb.radius);
                    if (d <= near) out.emplace_back(d, Renderer::RayInstance{g.mesh, m, g.material});
                }
            };
            // WHERE THEY ARE LOOKED FOR (ADR-0583): the draw index's own lists -- the movers (sim bodies) are all on its
            // short list of non-static drawables, the rest are in its cells within `near` or on that list -- rather than
            // a walk of every entity and group in the world every frame (2.5 ms at the Saltwood start). Without the
            // index (RT_NO_DRAW_INDEX=1, or no pools), the world as before; RT_RAYS_WORLD=1 too (the A/B: the same
            // instances, counted on the RT_DUMP_STATS line)
            static const bool raysWorld = std::getenv("RT_RAYS_WORLD") != nullptr;
            if (raysWorld || noIndex || !tPool || !rPool) {
                ctx.world.each<Transform, Renderable>([&](Entity, Transform& t, Renderable& r) { takeEntity(t, r); });
                ctx.world.each<InstanceGroup>([&](Entity, InstanceGroup& g) { takeGroup(g); });
                return;
            }
            auto entityAt = [&](uint32_t i) {
                Transform* t = tPool->get(i);
                Renderable* r = t ? rPool->get(i) : nullptr;
                if (r) takeEntity(*t, *r);
            };
            auto groupAt = [&](uint32_t i) {
                if (InstanceGroup* g = gPool ? gPool->get(i) : nullptr) takeGroup(*g);
            };
            if (moving) drawIndex_.visitDynamic(entityAt, groupAt);
            else drawIndex_.visitNear(eye, near, entityAt, groupAt);
        };
        const bool staticDue = (cam.position - rayEye_).length() > 5.0 || frameNo_ >= rayFrame_ + 60;
        auto nearer = [](const std::pair<Real, Renderer::RayInstance>& x, const std::pair<Real, Renderer::RayInstance>& y) {
            return x.first < y.first;
        };
        const std::chrono::steady_clock::time_point rt0 = std::chrono::steady_clock::now();
        if (staticDue) {
            rayEye_ = cam.position;
            rayFrame_ = frameNo_;
            pick(false, rayNear_);
            std::sort(rayNear_.begin(), rayNear_.end(), nearer);   // (once a pick, not every frame: ADR-0583)
            ++rayStaticPicks;
        }
        const std::chrono::steady_clock::time_point rt1 = std::chrono::steady_clock::now();
        rayStaticMs += std::chrono::duration<double, std::milli>(rt1 - rt0).count();
        const bool movers = hits[static_cast<int>(DrawClass::SimBody)];
        if (movers) {
            pick(true, rayMoving_);
            std::sort(rayMoving_.begin(), rayMoving_.end(), nearer);
        }
        rayMoverMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - rt1).count();
        if (staticDue || movers) {
            // THE TWO HALVES HANDED OVER AS THEY ARE (ADR-0623): the static one with a revision the backend resolves it
            // again by (only at a pick), the movers every frame; the backend merges them nearest first. (They were merged
            // here into one list, copied whole and resolved whole every frame: 15,800 instances at the tower view.)
            if (staticDue) ++rayStaticRevision_;
            static const std::vector<std::pair<Real, Renderer::RayInstance>> kNone;
            const float rayRules[7] = {static_cast<float>(rules.near), static_cast<float>(rules.fade), static_cast<float>(rules.maxRoughness),
                                       static_cast<float>(rules.glassNear), static_cast<float>(rules.glassFade),
                                       static_cast<float>(rules.lamps), static_cast<float>(rules.lampShare)};
            ctx.renderer.setRayScene(rayNear_, rayStaticRevision_, movers ? rayMoving_ : kNone, static_cast<float>(rules.memoryShare), rayRules);
        }
    }

    if (encStats) {
        const auto encT2 = std::chrono::steady_clock::now();
        static double encLightsMs = 0, encRefreshMs = 0, encProbesMs = 0, encRaysMs = 0;
        encLightsMs += std::chrono::duration<double, std::milli>(encTLights - encTStart).count();
        encRefreshMs += std::chrono::duration<double, std::milli>(encTRefreshEnd - encTRefresh).count();
        encEntMs += std::chrono::duration<double, std::milli>(encT1 - encT0).count() -
                    std::chrono::duration<double, std::milli>(encTRefreshEnd - encTRefresh).count();
        encGrpMs += std::chrono::duration<double, std::milli>(encTWalk - encT1).count();
        encProbesMs += std::chrono::duration<double, std::milli>(encTProbes - encTWalk).count();
        encRaysMs += std::chrono::duration<double, std::milli>(encT2 - encTProbes).count();
        if (++encFrames == 120) {
            std::fprintf(stderr, "[encode] per frame: entities %.2f ms (%ld visited, %ld drawn) | instance groups %.2f ms (%ld groups, "
                         "%ld in view; %ld instances tested, %ld drawn); tier fades: %ld draws over the 120 frames | out of view, "
                         "shadow-only: %ld entities, %ld instances | camera + lights %.2f ms, the draw index's refresh %.2f, "
                         "probe faces %.2f, the rays' near scene %.2f\n", encEntMs / 120,
                         encEnt / 120, encEntDrawn / 120, encGrpMs / 120, encGrp / 120, encGrpIn / 120, encInst / 120, encInstDrawn / 120, encFading,
                         encShadowOnly / 120, encInstShadow / 120, encLightsMs / 120, encRefreshMs / 120, encProbesMs / 120,
                         encRaysMs / 120);
            for (int c = 0; c < static_cast<int>(DrawClass::Count); ++c) {
                if (entN[c] == 0) continue;
                const char* name = drawClassName(static_cast<DrawClass>(c));
                std::fprintf(stderr, "[encode]   entities of class %s: %ld visited a frame, %ld drawn\n",
                             name ? name : (c == 0 ? "unset" : "unlimited"), entN[c] / 120, entDrawn[c] / 120);
                entN[c] = entDrawn[c] = 0;
            }
            for (int c = 0; c < static_cast<int>(DrawClass::Count); ++c) {
                if (grpN[c] == 0) continue;
                const char* name = drawClassName(static_cast<DrawClass>(c));
                std::fprintf(stderr, "[encode]   groups of class %s: %ld visited a frame (%ld empty), %ld members (%ld past the "
                             "group's own tests), %.2f ms\n", name ? name : (c == 0 ? "unset" : "unlimited"), grpN[c] / 120,
                             grpEmpty[c] / 120, grpAll[c] / 120, grpInst[c] / 120, grpMs[c] / 120);
                grpN[c] = grpEmpty[c] = grpInst[c] = grpAll[c] = 0;
                grpMs[c] = 0;
            }
            std::fprintf(stderr, "[encode]   the rays' near scene: the static world %.2f ms a frame (%ld picks in 120 frames, "
                         "%zu instances), the movers %.2f ms a frame (%zu instances)\n", rayStaticMs / 120, rayStaticPicks,
                         rayNear_.size(), rayMoverMs / 120, rayMoving_.size());
            rayStaticMs = rayMoverMs = 0;
            rayStaticPicks = 0;
            encLightsMs = encRefreshMs = encProbesMs = encRaysMs = 0;
            encEntMs = encGrpMs = 0;
            encEnt = encEntDrawn = encGrp = encGrpIn = encInst = encInstDrawn = encFrames = encFading = 0;
            if (encRuns) std::fprintf(stderr, "[encode]   groups laid out by area: %ld runs a frame, %ld of their members left to test\n",
                                      encRuns / 120, encRunMembers / 120);
            encShadowOnly = encInstShadow = 0;
            encRuns = encRunMembers = 0;
        }
    }
    // RT_OCC_STATS=1: what the occlusion test saved, every 120 frames
    if (occStats) {
        static long frames = 0, t = 0, c = 0, gt = 0, gc = 0, used = 0, mt = 0, mh = 0;
        t += occTested; c += occCulled; gt += grpTested; gc += grpCulled; used += occ ? 1 : 0;
        mt += memberOccTested; mh += memberOccHidden;
        if (++frames % 120 == 0) {
            std::fprintf(stderr, "[occlusion] %ld/120 frames used it; entities %ld/%ld culled, groups %ld/%ld culled, the sim's bodies "
                         "%ld/%ld culled one by one (per frame)\n",
                         used, c / 120, t / 120, gc / 120, gt / 120, mh / 120, mt / 120);
            t = c = gt = gc = used = mt = mh = 0;
        }
    }
}

void RenderSystem::onStop(FrameContext& /*ctx*/) {
    // Exposure is owned by the level (cascade: defaults -> level -> runtime), so it
    // is no longer persisted to settings.json — that key used to stomp the level on
    // load. The Up/Down keys still ramp the live value within a session.
}

}  // namespace engine

