#ifndef RAYTRACER_ENGINE_RENDER_SYSTEM_H
#define RAYTRACER_ENGINE_RENDER_SYSTEM_H

#include "../system.h"
#include "../event_bus.h"
#include "../properties.h"
#include "draw_index.h"
#include "../terrain_ground.h"

#include <chrono>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace engine {

// Cull a group's instance transforms against the frustum (per instance), using
// the shared mesh's local bounds (center + radius). With maxDistance > 0, also drop
// instances farther than that from cameraPos (cheap LOD-0 distance cull). Returns
// the visible subset's world matrices. Free + pure so the draw path is unit-testable.
std::vector<Mat4> frustumCullInstances(const std::vector<Mat4>& transforms,
                                       const Frustum& frustum,
                                       const Vec3& meshCenter, Real meshRadius,
                                       const Vec3& cameraPos = Vec3(),
                                       Real maxDistance = 0);

// Same, writing into a caller-owned scratch buffer instead of allocating. The
// draw path uses this one; the returning overload above stays for the tests.
// With `shadowOut` (ADR-0581): an instance outside the frustum whose shadow can fall in one of the `fitCount` cascades
// (sphereInAnyCascade) goes there instead, to be drawn shadow-only.
// `shadowOnlyInside` (ADR-0584): an instance nearer than that goes to `shadowOut` (shadow-only) whether the camera sees
// it or not -- a shadow pair's far half (FLAG_SHADOW_FAR_HALF) casts for its near trees in the widest cascade, where the
// nearer levels that draw them do not.
void frustumCullInstances(const std::vector<Mat4>& transforms,
                          const Frustum& frustum,
                          const Vec3& meshCenter, Real meshRadius,
                          const Vec3& cameraPos, Real maxDistance,
                          std::vector<Mat4>& out, Real minDistance = 0,
                          const CascadeFit* fits = nullptr, int fitCount = 0, std::vector<Mat4>* shadowOut = nullptr,
                          Real shadowOnlyInside = 0, const std::vector<Mat4>* prevIn = nullptr,
                          std::vector<Mat4>* prevOut = nullptr);
// (`prevIn`/`prevOut`, ADR-0662: each instance's pose last frame, row for row with `transforms`; the ones kept for `out`
// are kept for `prevOut` in the same order)

// THE CAMERA'S CULL (ADR-0581): a box the camera sees is drawn; one it does not see, but whose shadow can fall in this
// frame's cascades (the casters' volume, sphereInAnyCascade round the box's sphere), is drawn shadow-only -- so a
// caster behind or beside the camera still throws its shadow, and shadows no longer come and go as the camera turns;
// any other is skipped.
enum class CameraCull { Drawn, ShadowOnly, Skipped };
CameraCull cameraCullBox(const Frustum& frustum, const CascadeFit* fits, int fitCount, const Vec3& lo, const Vec3& hi);
// ...and what may be drawn shadow-only at all: opaque, not ground cover, not a debug overlay
bool castsShadow(const RenderMaterial& m);

// A MOVING GROUP'S MEMBERS, BLENDED, BUT ONLY THOSE THAT MAY BE DRAWN (ADR-0583): each member is drawn between its last
// step's pose and this one's (InstanceGroup::ids, prevIds) at `alpha`. The island's car groups hold ~60,000 members,
// nearly all far or out of view, and every one used to be blended, then tested. A blended pose's centre is the blend of
// the two poses' centres (the matrix blends linearly) and its scale no more than the larger of theirs, so each member is
// first tested there -- its draw distances, then the frustum or (with `fitCount` cascades) the shadows' reach -- and only
// one that may pass is blended into `out`. frustumCullInstances then tests the blended poses exactly, as before: what
// it keeps is what it kept from every member blended. `prevById`: the caller's scratch.
// `ranges` (ADR-0587): only the members in these [begin, end) runs of g.transforms, in order (null: every member).
void blendLikelyMembers(const InstanceGroup& g, Real alpha, const Vec3& meshCenter, Real meshRadius, const Frustum& frustum,
                        const Vec3& cameraPos, Real maxDistance, Real minDistance, const CascadeFit* fits, int fitCount,
                        std::unordered_map<uint64_t, std::size_t>& prevById, std::vector<Mat4>& out,
                        const std::vector<std::pair<uint32_t, uint32_t>>* ranges = nullptr, std::vector<Mat4>* prevOut = nullptr,
                        Real prevAlpha = 0);
// (`prevOut`, ADR-0662: each kept member's pose LAST FRAME, row for row with `out` -- the same blend at `prevAlpha`, the
// frame's alpha less the steps since last frame; a member new this step, or one that jumped, stood where it is drawn)

// THE AREAS A GROUP'S RUNS LEAVE TO BE TESTED (ADR-0587, InstanceGroup::runs): each run whose sphere may be drawn --
// within `maxDistance` (0: any), not wholly nearer than `minDistance` (0: none), and seen by the camera or (with
// `fitCount` cascades) in the shadows' reach -- as its [begin, end) in `out`, in order; members past the last run's
// end are always left in. False (and `out` empty): the group has no runs, test every member. `meshPad`: how far the
// mesh reaches past an instance's origin (its bounds' radius plus their centre's offset): a run's sphere holds only
// the origins, so a lone bus or semi was dropped while its ends were still on screen
bool groupRunsToTest(const InstanceGroup& g, const Frustum& frustum, const Vec3& cameraPos, Real maxDistance, Real minDistance,
                     const CascadeFit* fits, int fitCount, std::vector<std::pair<uint32_t, uint32_t>>& out, Real meshPad = 0);

// THE OCCLUSION TEST, MEMBER BY MEMBER (ADR-0585; Glenn: "A lot of them should be occluded?"): a group is tested for
// occlusion by its one sphere, and the city's car groups span the island, so none was ever hidden. Each member the camera
// sees (`drawn`, frustumCullInstances' list) is tested by its own box (`hidden(lo, hi)`: occludedBox on the recent depth):
// a hidden one leaves `drawn` -- for `shadowOut` (drawn shadow-only: its shadow may still fall where the camera sees),
// or for nothing. The rest keep their order.
// (`prevDrawn`, ADR-0662: last frame's poses row for row with `drawn`, kept alongside)
template <typename Hidden>
void occlusionCullMembers(std::vector<Mat4>& drawn, const Vec3& meshCenter, Real meshRadius, Hidden&& hidden,
                          std::vector<Mat4>* shadowOut, std::vector<Mat4>* prevDrawn = nullptr) {
    std::size_t kept = 0;
    const bool prev = prevDrawn && prevDrawn->size() == drawn.size();
    for (std::size_t i = 0; i < drawn.size(); ++i) {
        const Vec3 c = instanceCentre(drawn[i], meshCenter);
        const Real r = meshRadius * instanceScale(drawn[i]);
        if (hidden(c - Vec3(r, r, r), c + Vec3(r, r, r))) {
            if (shadowOut) shadowOut->push_back(drawn[i]);
            continue;
        }
        if (kept != i) {
            drawn[kept] = drawn[i];
            if (prev) (*prevDrawn)[kept] = (*prevDrawn)[i];
        }
        ++kept;
    }
    drawn.resize(kept);
    if (prev) prevDrawn->resize(kept);
}

// The tier crossfade's dither (FLAG_LOD_BAND, ADR-0226): `m` drawn at `share` of its pixels, uniformly over a
// drawable `dist` metres away -- coming in, or going out on the complementary pixels.
void tierFadeBand(RenderMaterial& m, double dist, float share, bool coming);

// Draws the world each frame using the RenderView's camera and lights, with
// per-entity interpolation for smooth motion. Also ramps exposure from input.
// Application brackets render() with begin/endFrame, so this only emits draws.
// LampLightsRequest: the street lamps' POINT LIGHTS on or off; their emissive heads stay lit either way, so it is
// the A/B for whether a night artifact is the lights or something they merely reveal. The socket's
// `overlay lamplights on|off`; LightSystem hears it (ADR-0362).
struct LampLightsRequest {
    bool on = true;
};
inline void describeProperties(LampLightsRequest& r, PropertyVisitor& v) {
    v.field(FieldMeta("on"), r.on);
}
// A LIGHT POOL ON OR OFF (lights.lua `pools`: street, rooms, beacons, cabins...), live -- the lights of that pool are
// not published while it is off (their fittings stay lit). For A/Bs: `overlay roomlights off` (ADR-0627's night test).
struct LightPoolRequest {
    std::string pool;
    bool on = true;
};
inline void describeProperties(LightPoolRequest& r, PropertyVisitor& v) {
    v.field(FieldMeta("pool"), r.pool);
    v.field(FieldMeta("on"), r.on);
}

class RenderSystem : public System {
public:
    void onStart(FrameContext& ctx) override;
    void update(FrameContext& ctx) override;
    void render(FrameContext& ctx) override;
    void onStop(FrameContext& ctx) override;

private:
    float exposure = 0.5f;
    // Reused across groups and frames so per-instance culling stops heap-
    // allocating the full instance count every group every frame.
    std::vector<Mat4> instanceScratch_;
    std::vector<Mat4> shadowScratch_;   // ...a group's instances out of view but in the shadows' reach (ADR-0581)
    // a moving group's instances between their last step and this one (InstanceGroup::ids), and the lookup by id when
    // the order changed between bakes
    std::vector<Mat4> lerpScratch_;
    // THE MOTION (ADR-0662): a moving group's members' poses LAST FRAME, row for row with lerpScratch_, then with
    // instanceScratch_; and the drawn moment last frame (sim seconds), which says how far back that is
    std::vector<Mat4> prevLerpScratch_, prevScratch_;
    double lastDrawnTime_ = 0.0;
    bool haveLastDrawn_ = false;
    std::vector<std::pair<uint32_t, uint32_t>> runRanges_;   // (a group's runs left to test, ADR-0587)
    std::unordered_map<uint64_t, std::size_t> prevById_;
    DrawIndex drawIndex_;   // static drawables by world cell (draw_index.h)
    // THE TIER CROSSFADE (ADR-0226): a lodCell drawable whose distance test flips while it is on screen fades over
    // kTierFade instead of popping -- a cell's detail out as its facades come in, a stand-in box out as a streamed
    // tier lands. Per entity index: the fade (0 hidden .. 1 drawn), the mesh it was for, the frame last seen.
    struct TierFade { float a = 0.0f; uint32_t mesh = ~0u, meshGeneration = 0; uint64_t seen = 0; };
    std::vector<TierFade> tierFade_;
    uint64_t frameNo_ = 0;
    uint64_t probeRevision_ = 0;
    // the ray-traced reflections' near scene (ADR-0376): where and when it was last picked, and the lists (reused)
    Vec3 rayEye_{1e30, 0, 0};
    uint64_t rayFrame_ = 0;
    std::vector<std::pair<Real, Renderer::RayInstance>> rayNear_, rayMoving_;   // static, moving: each nearest first
    uint64_t rayStaticRevision_ = 0;
    // the light probes' ground (ADR-0627): what each box's columns were last sampled for, and the ground rule's state
    double giGroundSent_[2][5] = {};
    TerrainGround giGround_;   // (bumped at each static pick: the backend resolves the static half again, ADR-0623)
    std::chrono::steady_clock::time_point lastRender_;
};


}  // namespace engine

#endif
