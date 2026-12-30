#ifdef __APPLE__

#import "metal_renderer.h"
#import <TargetConditionals.h>
#import <Metal/Metal.h>
#import <QuartzCore/CABase.h>   // CACurrentMediaTime (wind sway clock)
#import <simd/simd.h>

// Presentation differs by platform, and so do the frameworks that carry it.
// These guards are for AVAILABILITY only — CAMetalLayer/AppKit simply do not
// exist in the visionOS SDK, and CompositorServices does not exist on macOS.
// Behavioural differences stay behind PresentationSurface (AGENTS.md, Platform
// Abstraction); nothing below threads a platform conditional through the pass
// graph.
#if TARGET_OS_OSX
#import <QuartzCore/CAMetalLayer.h>
#import <AppKit/AppKit.h>
#import <MetalFX/MetalFX.h>     // Apple's temporal upscaler and anti-aliasing (a headset's two eyes do without)
#elif TARGET_OS_VISION
#import <CompositorServices/CompositorServices.h>
#import <ARKit/ARKit.h>
#endif

#include "../../profile.h"
#include "../gpu_vertex.h"
#include "../posed_mesh.h"
#include "../../slot_map.h"
#include "../../engine/asset_root.h"
#include "../../engine/xr/xr_backend.h"
#include "../../engine/components.h"   // DrawClass: what the rain map leaves out
#include "../cube_faces.h"
#include "../cloud_march_params.h"    // what the clouds' passes are given: the march, its history, their shadow
#include "../glass_look.h"    // glassLook: the panes' mode, the facades' reflectance, the viewer's box
#include "../light_clusters.h"       // the lamps' froxel grid (ADR-0361)
#include "../gpu_pass_times.h"       // RT_GPU_TIMES' arithmetic: whose time each moment was
#include "../luminance_meter.h"      // the brightness histogram's bins and its reading (ADR-0368)
#include "../physical_sky_params.h"  // what the physical sky's passes are given (ADR-0367)
#include "../high_cloud_noise.h"
#include "../cloud_noise.h"   // Perlin-Worley 3D noise bake (volumetric clouds)
#include "ray_scene.h"
#include "light_probes.h"
#include "reflect_probes.h"
#include "scene_capture.h"
#include "../light_jump.h"
#include "../temporal_aa.h"   // the jitter, the reprojection, a camera cut, the upscaling presets (ADR-0661, 0664)

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <algorithm>
#include <cstdlib>
#include <cstring>

// Headless frame capture (declaration only — the implementation is compiled
// into model_importer.cpp alongside the glTF importer's stb usage).
#include "../../../third_party/tinygltf/stb_image_write.h"

// GPU-shared struct layouts (CameraUniforms, LightUniforms, …) — one header
// included by both this file and the MSL source (ADR-0017 Phase 0).
#include "../../../shaders/metal/shader_types.h"

#ifdef RT_ENABLE_IMGUI
#include "imgui.h"
#include "backends/imgui_impl_metal.h"
#endif

namespace engine {

// simd -> engine Mat4 (transpose + widen): the inverse of toSimd below
static Mat4 fromSimd(simd_float4x4 m) {
    Mat4 r;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            r.m[i][j] = static_cast<Real>(m.columns[j][i]);
    return r;
}

struct GPUMesh {
    id<MTLBuffer> vertexBuffer;
    id<MTLBuffer> indexBuffer;
    uint32_t indexCount;
    uint32_t vertexFloats;   // which of gpu_vertex.h's layouts, as its length in floats (common.metal's vertexAt)
    int materialIndex;
    BoundingSphere bounds;
    std::vector<MeshCluster> clusters;   // its indices in groups, when it is big (mesh_clusters.h)
    // It follows bones (posed.metal; ADR-0821): `vertexBuffer` is written over each frame it is posed, its vertices and
    // then last frame's points, from the body at rest
    struct Posed {
        id<MTLBuffer> rest, influences;
        std::vector<JointReach> reaches;
        uint32_t vertexCount = 0, joints = 0;
        std::shared_ptr<const std::vector<float>> rows;   // its body's pose, still to be moved to; null: it is there
        bool fresh = true;             // it jumps to that pose, and does not move there from the one it is in
        uint64_t frame = UINT64_MAX;   // the last it was moved in
        uint64_t shape = 1;            // counts the shapes it has had
        uint32_t lastAt(uint32_t vertexFloats) const { return vertexCount * vertexFloats; }   // where those points are, in floats
    };
    std::shared_ptr<Posed> posed;
};

// A mesh's vertices and which layout they are in, for any vertex stage
static void bindVertices(id<MTLRenderCommandEncoder> encoder, const GPUMesh& mesh) {
    [encoder setVertexBuffer:mesh.vertexBuffer offset:0 atIndex:0];
    [encoder setVertexBytes:&mesh.vertexFloats length:sizeof(mesh.vertexFloats) atIndex:RT_VERTEX_FLOATS_SLOT];
}

// Default per-frame instance capacities; setInstanceCapacities raises them per
// level (ring buffers are reallocated — in-flight command buffers retain the
// old ones, so a mid-session swap is safe).
static constexpr uint32_t MAX_INSTANCES = 4096;

// Shadow casters for every cascade share one buffer encoded into a single
// command buffer, so their instance data must all coexist until commit (a
// cascade can't reuse the region an earlier cascade's draws still reference) —
// size it for the summed caster count across all cascades, not just one.
static constexpr uint32_t SHADOW_MAX_INSTANCES = 16384;

// Dynamic per-frame GPU buffers (instance transforms) are ring-buffered this
// many deep so the CPU writing frame N+1 never stomps data the GPU is still
// reading for frame N. beginFrame waits for the frame that last used the slot:
// nextDrawable alone mostly holds the CPU back that far, but not always (four
// frames were seen unfinished while a level loaded on a busy machine).
static constexpr int MAX_FRAMES_IN_FLIGHT = 3;

// What the lit pass writes beside the colour, and the prepass before it (shaders/metal/gbuffer.metal packs it)
static constexpr MTLPixelFormat GBUFFER_FORMAT = MTLPixelFormatRGBA16Unorm;

// Where the composited frame goes, and how it reaches the display.
//
// This is the ONLY part of the Metal backend that knows what it is presenting
// to. The pass graph does not: the scene, shadow and post passes all render to
// textures this backend owns, and the drawable is touched in exactly four
// places — the composite target, the lens-warp target, the frame-dump source,
// and present. Everything else is surface-agnostic, which is why visionOS can
// reuse this renderer instead of growing a parallel one (AGENTS.md: "Use the
// technology you already have").
//
// macOS presents through a CAMetalLayer. visionOS has no layer and no window at
// all — CompositorServices hands out drawables — so it implements this instead.
struct PresentationSurface {
    virtual ~PresentationSurface() = default;

    // Acquire this frame's target. False means "skip the frame": a layer can
    // fail to vend a drawable, and a compositor can be paused.
    virtual bool acquire() = 0;

    // Where the composite pass writes. Valid only between acquire() and
    // present(); nil if acquire() failed.
    virtual id<MTLTexture> colorTarget() const = 0;

    // Hand the finished frame to the display. Runs BEFORE the command buffer is
    // committed, so implementations encode rather than submit.
    // sceneDepth is the frame's rendered depth buffer (reverse-Z). Surfaces
    // that reproject (CompositorServices) hand it to the compositor; window
    // surfaces ignore it.
    virtual void present(id<MTLCommandBuffer> commandBuffer,
                         id<MTLTexture> sceneDepth) = 0;

    // The target's true pixel dimensions. The engine cannot infer these: on
    // visionOS there is no window to measure, and the compositor picks the
    // per-eye size itself. Returns false if it is not yet knowable.
    virtual bool drawableSize(int& width, int& height) const = 0;

    // The colour target's pixel format. Must be known at initialize() time,
    // BEFORE any drawable exists, because the composite and lens pipelines are
    // built against it — a pipeline whose attachment format disagrees with the
    // texture it renders into is invalid in Metal.
    virtual MTLPixelFormat colorPixelFormat() const = 0;

    // Whether the display transform is applied AFTER the shader — by the
    // hardware on write (sRGB formats) or by the presentation stack reading
    // LINEAR values (float formats; the visionOS compositor applies the
    // display transform itself). Either way the composite pass must NOT encode
    // in-shader, so the transform is applied exactly once. Shader-encoding
    // into a float target reads as washed out: the compositor treats the
    // already-encoded values as linear.
    bool targetEncodesSRGB() const {
        const MTLPixelFormat f = colorPixelFormat();
        return f == MTLPixelFormatBGRA8Unorm_sRGB || f == MTLPixelFormatRGBA8Unorm_sRGB
            || f == MTLPixelFormatRGBA16Float;
    }

    // XR head-tracked camera. When the surface tracks a headset, this returns
    // the eye pose in WORLD space (tracking pose composed with the surface's
    // locomotion base) and the compositor's own projection for the composited
    // view — the engine camera then follows the user's head instead of the
    // game camera. baseHint seeds the locomotion base the first time tracking
    // is live (the game camera's position, dropped to the floor, so the user
    // stands where the level intended). Surfaces that don't track return
    // false and the engine camera is used as-is.
    virtual bool xrView(simd_float3 /*baseHint*/, simd_float4x4& /*worldFromEye*/,
                        simd_float4x4& /*projection*/) {
        return false;
    }

    // True once xrView has a live tracked pose. Lets the renderer re-derive
    // the camera each frame from the fresh pose without disturbing surfaces
    // (macOS) that don't track.
    virtual bool xrTracking() const { return false; }

    // Number of XR views to render this frame. 0 = not an XR surface (or
    // tracking not live): endFrame runs its single mono pass, untouched.
    virtual int xrViewCount() const { return 0; }

    // Camera for view v: eye pose in world space (tracking pose composed with
    // the locomotion base) and the compositor's projection for that view.
    virtual bool xrViewCamera(int /*v*/, simd_float3 /*baseHint*/,
                              simd_float4x4& /*worldFromEye*/,
                              simd_float4x4& /*projection*/) { return false; }

    // Where view v's content goes: color/depth textures, array slice, and the
    // viewport within them. The texture map is the contract — never assume
    // view v lands in slice v or covers the full texture. (__strong on the
    // out-params: ARC defaults id& parameters to __autoreleasing, which
    // cannot bind to strong locals at the call site.)
    virtual bool xrViewTarget(int /*v*/, id<MTLTexture> __strong& /*color*/,
                              id<MTLTexture> __strong& /*depth*/,
                              NSUInteger& /*slice*/,
                              MTLViewport& /*viewport*/) { return false; }

    // World units per real meter for head-tracked composition (see
    // Renderer::xrWorldScale). No-op for non-tracking surfaces.
    virtual void setXrWorldScale(float /*scale*/) {}

    // Present without waiting for the display refresh (Renderer::
    // setPresentSync). Only a surface that owns its pacing can honour this;
    // returning false says "pacing isn't mine", which is the truth for a
    // compositor-driven surface.
    virtual bool setPresentSync(bool /*enabled*/) { return false; }

    // Runs AFTER the command buffer is committed, for surfaces that bracket a
    // frame rather than just handing over a texture.
    //
    // A CAMetalLayer has nothing to do here — presentDrawable: was simply
    // another encoded command, and once committed the layer is done. Nothing on
    // macOS overrides this.
    //
    // CompositorServices does bracket the frame, with start_submission /
    // end_submission around the GPU work. Those are not bookkeeping: per
    // frame.h, "Compositor uses the time difference to improve its predictions
    // for when to start the frame submission process." Closing the frame inside
    // present() instead would time the interval EXCLUDING commit, so the
    // compositor would mis-schedule the next frame — a latency and dropped-frame
    // problem that looks fine in the simulator and shows up on device.
    //
    // Hence a hook rather than a preprocessor branch: platform differences
    // belong behind this seam, not threaded through endFrame (AGENTS.md,
    // Platform Abstraction).
    virtual void frameSubmitted() {}

    // Backing-store size changed (window resize). Compositor-driven surfaces
    // choose their own size, so this is a no-op there.
    virtual void resize(int /*width*/, int /*height*/) {}
};

#if TARGET_OS_OSX
// The desktop surface: a CAMetalLayer attached to the host's NSView.
struct LayerSurface final : PresentationSurface {
    CAMetalLayer* layer = nil;
    NSWindow* window = nil;              // nil when a host owns the window
    id<CAMetalDrawable> drawable = nil;

    bool acquire() override {
        drawable = [layer nextDrawable];
        return drawable != nil;
    }
    // CAMetalLayer paces presentation itself, so this layer CAN honour it:
    // with displaySync off, nextDrawable stops blocking on the refresh and
    // frame time becomes a measure of work instead of a multiple of 16.67 ms.
    bool setPresentSync(bool enabled) override {
        layer.displaySyncEnabled = enabled ? YES : NO;
        return true;
    }
    id<MTLTexture> colorTarget() const override { return drawable.texture; }
    void present(id<MTLCommandBuffer> commandBuffer, id<MTLTexture>) override {
        if (drawable) [commandBuffer presentDrawable:drawable];
        drawable = nil;
    }
    void resize(int width, int height) override {
        if (window)   // hosted mode: keep the scale set at initialize
            layer.contentsScale = window.backingScaleFactor;
        layer.drawableSize = CGSizeMake(width, height);
    }
    MTLPixelFormat colorPixelFormat() const override { return layer.pixelFormat; }
    bool drawableSize(int& width, int& height) const override {
        width  = static_cast<int>(layer.drawableSize.width);
        height = static_cast<int>(layer.drawableSize.height);
        return width > 0 && height > 0;
    }
};
#endif  // TARGET_OS_OSX

#if TARGET_OS_VISION
// The immersive surface: CompositorServices vends drawables; there is no layer,
// no window, and no swapchain we own.
//
// MONOSCOPIC FOR NOW. A drawable exposes one view per eye, but this composites
// the single rendered image into view 0 only. It is head-tracked and correctly
// projected, but the eyes do not disagree, so there is no parallax — it reads as
// a flat image floating in space. Real per-eye rendering means running the pass
// graph per view, which restructures endFrame, and that is its own change.
// Calling this "stereo" before then would be exactly the smoke and mirrors the
// Engineering Ethos rules out.
struct CompositorSurface final : PresentationSurface {
    cp_layer_renderer_t layerRenderer = nullptr;
    ar_session_t arSession = nullptr;   // owns the session: under ARC a local
                                        // would be released on return, which
                                        // STOPS the provider — device anchors
                                        // then fail and no frame presents
    ar_world_tracking_provider_t worldTracking = nullptr;
    ar_hand_tracking_provider_t handTracking = nullptr;

    cp_frame_t frame = nullptr;
    cp_drawable_array_t drawables = nullptr;  // all targets for this frame
    cp_drawable_t drawable = nullptr;         // the built_in (display) drawable

    // Starts world tracking. Without a device anchor on every drawable the
    // compositor refuses to present on real hardware ("Presenting a drawable
    // without a device anchor. On device this drawable won't be presented.") —
    // the simulator draws it anyway, which makes this an easy thing to get
    // wrong and only discover on the headset.
    bool startTracking() {
        if (!ar_world_tracking_provider_is_supported()) return false;
        ar_world_tracking_configuration_t config = ar_world_tracking_configuration_create();
        worldTracking = ar_world_tracking_provider_create(config);
        ar_data_providers_t providers = ar_data_providers_create();
        ar_data_providers_add_data_provider(providers, worldTracking);
        // Hand skeletons (27 joints per hand). The first run prompts the user
        // for permission; until granted the anchors just report untracked —
        // world tracking is unaffected either way.
        if (ar_hand_tracking_provider_is_supported()) {
            handTracking = ar_hand_tracking_provider_create(
                ar_hand_tracking_configuration_create());
            ar_data_providers_add_data_provider(providers, handTracking);
            NSLog(@"[xr] hand tracking provider added");
        }
        arSession = ar_session_create();
        // Name the failure instead of guessing at it: if the provider never
        // reaches running, every anchor query fails and the device presents
        // nothing — the handler's error is the only place the OS says why.
        ar_session_set_data_provider_state_change_handler(
            arSession, dispatch_get_global_queue(QOS_CLASS_DEFAULT, 0),
            ^(ar_data_providers_t, ar_data_provider_state_t newState,
              ar_error_t error, ar_data_provider_t) {
                NSLog(@"[vision] AR provider state -> %d%s", (int)newState,
                      newState == ar_data_provider_state_running ? " (running)" : "");
                if (error) {
                    CFErrorRef cf = ar_error_copy_cf_error(error);
                    NSLog(@"[vision] AR provider ERROR: %@", (__bridge NSError*)cf);
                    if (cf) CFRelease(cf);
                }
            });
        ar_session_run(arSession, providers);
        return true;
    }

    bool acquire() override {
        switch (cp_layer_renderer_get_state(layerRenderer)) {
            case cp_layer_renderer_state_paused:
                cp_layer_renderer_wait_until_running(layerRenderer);
                return false;
            case cp_layer_renderer_state_invalidated:
                return false;
            case cp_layer_renderer_state_running:
                break;
        }

        frame = cp_layer_renderer_query_next_frame(layerRenderer);
        if (!frame) return false;

        cp_frame_timing_t timing = cp_frame_predict_timing(frame);
        if (!timing) { frame = nullptr; return false; }

        cp_frame_start_update(frame);
        cp_frame_end_update(frame);

        // Latch input as late as the compositor allows, so the pose we render
        // against is the freshest one available.
        cp_time_wait_until(cp_frame_timing_get_optimal_input_time(timing));

        // visionOS 26 drawable contract: a frame carries an ARRAY of drawables
        // (built_in = the displays, capture = recording). The pre-26 singular
        // cp_frame_query_drawable is deprecated and its drawable never reaches
        // the displays on the 26 runtime — the whole protocol runs cleanly and
        // the view stays black, which cost a full night to trace. Query the
        // array BEFORE start_submission (the 26 ordering); an empty array is a
        // cancelled frame that must be discarded without submission.
        drawables = cp_frame_query_drawables(frame);
        if (cp_drawable_array_get_count(drawables) == 0) {
            drawables = nullptr;
            frame = nullptr;
            return false;
        }
        cp_frame_start_submission(frame);

        // The pass graph composites into the built_in (display) drawable;
        // present() copies that image into any other targets.
        size_t count = cp_drawable_array_get_count(drawables);
        drawable = cp_drawable_array_get_drawable(drawables, 0);
        for (size_t d = 0; d < count; d++) {
            cp_drawable_t dr = cp_drawable_array_get_drawable(drawables, d);
            if (cp_drawable_get_target(dr) == cp_drawable_target_built_in) {
                drawable = dr;
                break;
            }
        }

        // Pose for the moment this frame is actually SHOWN — each drawable's
        // own timing. Sampling "now" instead would anchor to a pose already a
        // frame stale at display time, which reads as the world swimming
        // against head motion. Every drawable needs its anchor; an unanchored
        // one is silently never displayed on device.
        for (size_t d = 0; d < count; d++) {
            cp_drawable_t dr = cp_drawable_array_get_drawable(drawables, d);
            cp_frame_timing_t finalTiming = cp_drawable_get_frame_timing(dr);
            ar_device_anchor_t anchor = ar_device_anchor_create();
            if (ar_world_tracking_provider_query_device_anchor_at_timestamp(
                    worldTracking,
                    cp_time_to_cf_time_interval(
                        cp_frame_timing_get_presentation_time(finalTiming)),
                    anchor) == ar_device_anchor_query_status_success) {
                cp_drawable_set_device_anchor(dr, anchor);
                if (dr == drawable) {
                    // Capture the head pose + BOTH views' geometry for
                    // xrView() and the XR backend. The pose is STICKY — a
                    // frame with a failed anchor query keeps rendering from
                    // the last good pose instead of snapping back to the game
                    // camera.
                    originFromDevice = ar_anchor_get_origin_from_anchor_transform(anchor);
                    trackedViewCount =
                        (int)MIN((size_t)2, cp_drawable_get_view_count(dr));
                    for (int v = 0; v < trackedViewCount; v++) {
                        deviceFromEye[v] =
                            cp_view_get_transform(cp_drawable_get_view(dr, v));
                        eyeProjection[v] = cp_drawable_compute_projection(
                            dr, cp_axis_direction_convention_right_up_back, v);
                    }
                    id<MTLTexture> tex0 = cp_drawable_get_color_texture(dr, 0);
                    trackedViewWidth = (int)tex0.width;
                    trackedViewHeight = (int)tex0.height;
                    trackedPoseValid = true;
                    if (anchorFails > 0 || !anchorEverSucceeded) {
                        NSLog(@"[vision] device anchor OK (after %d failures)", anchorFails);
                        anchorEverSucceeded = true;
                        anchorFails = 0;
                    }
                }
            } else if (dr == drawable) {
                if ((anchorFails++ % 90) == 0)
                    NSLog(@"[vision] device anchor query FAILED (%d so far)", anchorFails);
            }
        }
        return true;
    }

    id<MTLTexture> colorTarget() const override {
        return cp_drawable_get_color_texture(drawable, 0);
    }

    bool drawableSize(int& width, int& height) const override {
        if (!drawable) return false;
        id<MTLTexture> tex = cp_drawable_get_color_texture(drawable, 0);
        width  = static_cast<int>(tex.width);
        height = static_cast<int>(tex.height);
        return width > 0 && height > 0;
    }

    // From the layer CONFIGURATION, not a drawable: pipelines are built during
    // initialize(), long before the first frame is queried.
    MTLPixelFormat colorPixelFormat() const override {
        return cp_layer_renderer_configuration_get_color_format(
            cp_layer_renderer_get_configuration(layerRenderer));
    }

    void present(id<MTLCommandBuffer> commandBuffer,
                 id<MTLTexture> /*sceneDepth*/) override {
        if (!drawable || !drawables) return;
        // Color AND depth for every view are written by endFrame's per-view
        // passes (composite + depth blit through xrViewTarget's texture map).
        // All that remains here is presenting every drawable target.
        size_t count = cp_drawable_array_get_count(drawables);
        for (size_t d = 0; d < count; d++) {
            cp_drawable_t dr = cp_drawable_array_get_drawable(drawables, d);
            if (!loggedLayout) {
                NSLog(@"[vision] drawable %zu target=%d views=%zu textures=%zu "
                      @"tex0 %lux%lu (slices %lu)",
                      d, (int)cp_drawable_get_target(dr),
                      cp_drawable_get_view_count(dr),
                      cp_drawable_get_texture_count(dr),
                      static_cast<unsigned long>(cp_drawable_get_color_texture(dr, 0).width),
                      static_cast<unsigned long>(cp_drawable_get_color_texture(dr, 0).height),
                      static_cast<unsigned long>(cp_drawable_get_color_texture(dr, 0).arrayLength));
            }
            cp_drawable_encode_present(dr, commandBuffer);
        }
        loggedLayout = true;
    }
    bool loggedLayout = false;
    int anchorFails = 0;
    bool anchorEverSucceeded = false;

    // Head-tracked camera state for xrView() and the XR backend adapter.
    // Sticky: a frame with a failed anchor query keeps the last good pose.
    bool trackedPoseValid = false;
    simd_float4x4 originFromDevice;      // tracking origin -> headset
    int trackedViewCount = 0;
    simd_float4x4 deviceFromEye[2];      // headset -> each eye
    simd_float4x4 eyeProjection[2];      // compositor projection per eye
    int trackedViewWidth = 0, trackedViewHeight = 0;
    bool xrBaseValid = false;
    simd_float3 xrBase = {0, 0, 0};   // locomotion base: tracking origin in world
    simd_float3 baseHintPrev = {0, 0, 0};  // last game-camera position seen
    float worldScale = 1.0f;   // world units per real meter (Renderer::xrWorldScale)

    // Scale a rigid ORIGIN-space transform's translation by worldScale —
    // rotation (and therefore IPD *direction*) is untouched; the distances
    // the head and eyes travel are what make the user feel larger.
    simd_float4x4 scaledOriginTransform(simd_float4x4 m) const {
        m.columns[3].x *= worldScale;
        m.columns[3].y *= worldScale;
        m.columns[3].z *= worldScale;
        return m;
    }

    void setXrWorldScale(float scale) override {
        worldScale = (scale > 0.01f) ? scale : 1.0f;
    }

    bool xrTracking() const override { return trackedPoseValid; }

    int xrViewCount() const override {
        return (drawable && trackedPoseValid) ? trackedViewCount : 0;
    }

    bool xrViewCamera(int v, simd_float3 baseHint, simd_float4x4& worldFromEye,
                      simd_float4x4& projection) override {
        if (!trackedPoseValid || v < 0 || v >= trackedViewCount) return false;
        if (!xrBaseValid) {
            // Stand where the level's player stood, feet on the ground. In
            // play mode the game camera IS the player's eye, ~1.6m above
            // whatever it stands on — so ground ≈ hint.y - 1.6, which also
            // works on terrain and elevated city decks where the old
            // "Y = 0" seed buried the user under the world. (Arena floor is
            // at 0 with an eye ~1.6, so this changes nothing there.)
            xrBase = simd_make_float3(baseHint.x, baseHint.y - 1.6f, baseHint.z);
            baseHintPrev = baseHint;
            xrBaseValid = true;
        } else {
            // FOLLOW the game camera by deltas: when gameplay moves the
            // camera (teleport, vehicles, elevators), the tracking origin
            // moves with it — otherwise a teleport moves the character but
            // the user stays put, which reads as "I pinched and the world
            // glitched but I didn't go anywhere". Deltas (not absolutes)
            // keep the user's real head motion free, and re-applying a zero
            // delta is harmless, so no per-frame gating is needed.
            xrBase.x += baseHint.x - baseHintPrev.x;
            xrBase.y += baseHint.y - baseHintPrev.y;
            xrBase.z += baseHint.z - baseHintPrev.z;
            baseHintPrev = baseHint;
        }
        simd_float4x4 base = matrix_identity_float4x4;
        base.columns[3] = simd_make_float4(xrBase.x, xrBase.y, xrBase.z, 1.0f);
        worldFromEye = simd_mul(base, scaledOriginTransform(
            simd_mul(originFromDevice, deviceFromEye[v])));
        projection = eyeProjection[v];
        return true;
    }

    bool xrView(simd_float3 baseHint, simd_float4x4& worldFromEye,
                simd_float4x4& projection) override {
        return xrViewCamera(0, baseHint, worldFromEye, projection);
    }

    bool xrViewTarget(int v, id<MTLTexture> __strong& color,
                      id<MTLTexture> __strong& depth,
                      NSUInteger& slice, MTLViewport& viewport) override {
        if (!drawable || v < 0
            || v >= (int)cp_drawable_get_view_count(drawable)) return false;
        cp_view_t view = cp_drawable_get_view(drawable, v);
        cp_view_texture_map_t map = cp_view_get_view_texture_map(view);
        size_t texIndex = cp_view_texture_map_get_texture_index(map);
        slice = cp_view_texture_map_get_slice_index(map);
        viewport = cp_view_texture_map_get_viewport(map);
        color = cp_drawable_get_color_texture(drawable, texIndex);
        depth = cp_drawable_get_depth_texture(drawable, texIndex);
        return color != nil;
    }

    void frameSubmitted() override {
        if (frame) cp_frame_end_submission(frame);
        frame = nullptr;
        drawable = nullptr;
        drawables = nullptr;
    }
};

// The engine-facing XR backend (engine/xr/xr_backend.h) for CompositorServices.
// Owned by MetalRenderer::Impl, wraps the CompositorSurface's tracking session.
// beginFrame answers with a PREDICTED head pose (the render still late-latches
// against the drawable's own timing); input is a thread-safe queue the Swift
// host pushes spatial events into (Phase 3).
struct CompositorXrBackend final : engine::XrBackend {
    CompositorSurface* surface = nullptr;
    uint64_t frameCounter = 0;
    std::mutex inputMutex;
    std::vector<engine::XrInputEvent> inputQueue;
    // Reused hand-anchor scratch objects for get_latest_anchors.
    ar_hand_anchor_t handAnchorLeft = nullptr;
    ar_hand_anchor_t handAnchorRight = nullptr;

    // Fill one XrHand from an ARKit hand anchor, mapping the runtime's named
    // joints onto the engine's canonical XrHandJointId order. Joint transforms
    // land in ORIGIN space with the world scale already applied.
    void fillHand(engine::XrHand& out, ar_hand_anchor_t anchor) {
        out.tracked = anchor && ar_hand_anchor_is_tracked(anchor);
        if (!out.tracked) return;
        static const ar_hand_skeleton_joint_name_t kJointNames[
            engine::XR_HAND_JOINT_COUNT] = {
            ar_hand_skeleton_joint_name_wrist,
            ar_hand_skeleton_joint_name_forearm_wrist,
            ar_hand_skeleton_joint_name_forearm_arm,
            ar_hand_skeleton_joint_name_thumb_knuckle,
            ar_hand_skeleton_joint_name_thumb_intermediate_base,
            ar_hand_skeleton_joint_name_thumb_intermediate_tip,
            ar_hand_skeleton_joint_name_thumb_tip,
            ar_hand_skeleton_joint_name_index_finger_metacarpal,
            ar_hand_skeleton_joint_name_index_finger_knuckle,
            ar_hand_skeleton_joint_name_index_finger_intermediate_base,
            ar_hand_skeleton_joint_name_index_finger_intermediate_tip,
            ar_hand_skeleton_joint_name_index_finger_tip,
            ar_hand_skeleton_joint_name_middle_finger_metacarpal,
            ar_hand_skeleton_joint_name_middle_finger_knuckle,
            ar_hand_skeleton_joint_name_middle_finger_intermediate_base,
            ar_hand_skeleton_joint_name_middle_finger_intermediate_tip,
            ar_hand_skeleton_joint_name_middle_finger_tip,
            ar_hand_skeleton_joint_name_ring_finger_metacarpal,
            ar_hand_skeleton_joint_name_ring_finger_knuckle,
            ar_hand_skeleton_joint_name_ring_finger_intermediate_base,
            ar_hand_skeleton_joint_name_ring_finger_intermediate_tip,
            ar_hand_skeleton_joint_name_ring_finger_tip,
            ar_hand_skeleton_joint_name_little_finger_metacarpal,
            ar_hand_skeleton_joint_name_little_finger_knuckle,
            ar_hand_skeleton_joint_name_little_finger_intermediate_base,
            ar_hand_skeleton_joint_name_little_finger_intermediate_tip,
            ar_hand_skeleton_joint_name_little_finger_tip,
        };
        ar_hand_skeleton_t skeleton = ar_hand_anchor_get_hand_skeleton(anchor);
        simd_float4x4 originFromAnchor =
            ar_hand_anchor_get_origin_from_anchor_transform(anchor);
        for (int j = 0; j < engine::XR_HAND_JOINT_COUNT; j++) {
            ar_skeleton_joint_t joint =
                ar_hand_skeleton_get_joint_named(skeleton, kJointNames[j]);
            if (!joint) { out.joints[j].tracked = false; continue; }
            out.joints[j].tracked = ar_skeleton_joint_is_tracked(joint);
            out.joints[j].originFromJoint =
                fromSimd(surface->scaledOriginTransform(simd_mul(
                    originFromAnchor,
                    ar_skeleton_joint_get_anchor_from_joint_transform(joint))));
        }
    }

    bool active() const override { return surface && surface->trackedPoseValid; }

    bool beginFrame(engine::XrState& out) override {
        out.active = false;
        if (!surface || !surface->worldTracking || !surface->trackedPoseValid)
            return false;

        // Predict roughly a frame ahead; if the query misses (tracking
        // momentarily paused), fall back to the sticky pose so the view
        // degrades to "held still", never to garbage.
        simd_float4x4 head = surface->originFromDevice;
        ar_device_anchor_t anchor = ar_device_anchor_create();
        if (ar_world_tracking_provider_query_device_anchor_at_timestamp(
                surface->worldTracking, CACurrentMediaTime() + 0.033, anchor)
            == ar_device_anchor_query_status_success) {
            head = ar_anchor_get_origin_from_anchor_transform(anchor);
        }

        out.frameIndex = ++frameCounter;
        // World scale applies at the source so all XrState consumers see
        // world-metric values (matching what the render path composes).
        out.originFromHead = fromSimd(surface->scaledOriginTransform(head));
        // The locomotion base: where the tracking origin sits in the world.
        // Gameplay composes world-space rays from it (teleport targeting).
        out.originBaseValid = surface->xrBaseValid;
        out.originBase = Vec3(surface->xrBase.x, surface->xrBase.y,
                              surface->xrBase.z);
        out.viewCount = surface->trackedViewCount;
        for (int v = 0; v < out.viewCount; v++) {
            // ORIGIN-space eye pose for the predicted head (scaled as one
            // rigid transform so the IPD scales with the stride).
            out.views[v].originFromEye = fromSimd(surface->scaledOriginTransform(
                simd_mul(head, surface->deviceFromEye[v])));
            out.views[v].projection = fromSimd(surface->eyeProjection[v]);
            out.views[v].targetIndex = v;
            out.views[v].width = surface->trackedViewWidth;
            out.views[v].height = surface->trackedViewHeight;
        }
        // Hand skeletons: latest tracked pose for both hands. Reports
        // untracked until the user grants the hands permission.
        out.hands[0].tracked = false;
        out.hands[1].tracked = false;
        if (surface->handTracking) {
            if (!handAnchorLeft) handAnchorLeft = ar_hand_anchor_create();
            if (!handAnchorRight) handAnchorRight = ar_hand_anchor_create();
            if (ar_hand_tracking_provider_get_latest_anchors(
                    surface->handTracking, handAnchorLeft, handAnchorRight)) {
                fillHand(out.hands[0], handAnchorLeft);
                fillHand(out.hands[1], handAnchorRight);
            }
        }

        out.active = true;

        if ((frameCounter % 90) == 0) {
            NSLog(@"[xr] predict #%llu head(%.2f %.2f %.2f) fwd(%.2f %.2f %.2f) views %d hands L%d R%d",
                  (unsigned long long)out.frameIndex,
                  out.originFromHead.m[0][3], out.originFromHead.m[1][3],
                  out.originFromHead.m[2][3],
                  -out.originFromHead.m[0][2], -out.originFromHead.m[1][2],
                  -out.originFromHead.m[2][2], out.viewCount,
                  out.hands[0].tracked ? 1 : 0, out.hands[1].tracked ? 1 : 0);
        }
        return true;
    }

    void pushInput(const engine::XrInputEvent& event) override {
        std::lock_guard<std::mutex> lock(inputMutex);
        inputQueue.push_back(event);
    }

    void pollInput(std::vector<engine::XrInputEvent>& out) override {
        std::lock_guard<std::mutex> lock(inputMutex);
        out.insert(out.end(), inputQueue.begin(), inputQueue.end());
        inputQueue.clear();
    }
};
#endif  // TARGET_OS_VISION

static simd_float4x4 toSimd(const Mat4& m) {
    simd_float4x4 result;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            result.columns[j][i] = static_cast<float>(m.m[i][j]);
    return result;
}

// A MODEL matrix: its bottom row is DATA (rt_math.h -- a grass clump's rank and ground, a signal's state, a vehicle's
// lit-lamp mask), never a projective row, so it goes to the GPU as (0, 0, 0, 1). The data itself rides
// GPUInstanceData::rowData.
static simd_float4x4 toSimdModel(const Mat4& m) {
    simd_float4x4 r = toSimd(m);
    r.columns[0][3] = 0.0f; r.columns[1][3] = 0.0f; r.columns[2][3] = 0.0f; r.columns[3][3] = 1.0f;
    return r;
}

// A street that reads its distance from its kerbs off a map in its occlusion slot (ADR-0805)
static bool hasKerbMap(const RenderMaterial& m) {
    return m.surface() == RenderMaterial::Surface::Carriageway && m.aoMap.valid() && m.worldMapCell > 0.0f;
}
// The shaders' names for the flags they read (shader_types.h) are the engine's bits.
static_assert(MaterialFlag_Checkerboard == RenderMaterial::FLAG_CHECKERBOARD);
static_assert(MaterialFlag_AlphaTest == RenderMaterial::FLAG_ALPHA_TEST);
static_assert(MaterialFlag_Wind == RenderMaterial::FLAG_WIND);
static_assert(MaterialFlag_EmissiveVertexTint == RenderMaterial::FLAG_EMISSIVE_VERTEX_TINT);
static_assert(MaterialFlag_AlphaFromMap == RenderMaterial::FLAG_ALPHA_FROM_MAP);
static_assert(MaterialFlag_FrontOnly == RenderMaterial::FLAG_FRONT_ONLY);
static_assert(MaterialFlag_InteriorMap == RenderMaterial::FLAG_INTERIOR_MAP);
static_assert(MaterialFlag_Grass == RenderMaterial::FLAG_GRASS);
static_assert(MaterialFlag_LodBand == RenderMaterial::FLAG_LOD_BAND);
static_assert(MaterialFlag_SignalState == RenderMaterial::FLAG_SIGNAL_STATE);
static_assert(MaterialFlag_EmissionFollowsPaint == RenderMaterial::FLAG_EMISSION_FOLLOWS_PAINT);
static_assert(MaterialFlag_Foliage == RenderMaterial::FLAG_FOLIAGE);
static_assert(MaterialFlag_Clutter == RenderMaterial::FLAG_CLUTTER);
static_assert(MaterialFlag_LampState == RenderMaterial::FLAG_LAMP_STATE);
static_assert(MaterialFlag_Indoor == RenderMaterial::FLAG_INDOOR);
static_assert(MaterialFlag_UvBlend == RenderMaterial::FLAG_UV_BLEND);
static_assert(MaterialFlag_ImpostorViews == RenderMaterial::FLAG_IMPOSTOR_VIEWS);
static_assert(MaterialFlag_Terrain == RenderMaterial::FLAG_TERRAIN);
static_assert(RT_SURFACE_ROAD_MARKINGS == static_cast<uint32_t>(RenderMaterial::Surface::RoadMarkings));
static_assert(RT_SURFACE_RAIN_DROP == static_cast<uint32_t>(RenderMaterial::Surface::RainDrop));
static_assert(RT_SURFACE_RAIN_SHEET == static_cast<uint32_t>(RenderMaterial::Surface::RainSheet));
static_assert(RT_SURFACE_WATER == static_cast<uint32_t>(RenderMaterial::Surface::Water));
static_assert(RT_SURFACE_TERRAIN_LAYERS == static_cast<uint32_t>(RenderMaterial::Surface::TerrainLayers));
static_assert(RT_SURFACE_RIVER == static_cast<uint32_t>(RenderMaterial::Surface::River));
// ...and what the physical sky's passes and the brightness count are given is what the shared headers fill
static_assert(sizeof(SkyViewUniforms) == sizeof(SkyViewParams));
static_assert(sizeof(AerialVolumeUniforms) == sizeof(AerialVolumeParams));
static_assert(RT_LUMINANCE_BINS == LuminanceMeter::BINS);
// ...and what only the instanced vertex stage does: a lone draw with one of these takes that path too, one instance
static constexpr uint32_t kInstancedOnlyFlags = RenderMaterial::FLAG_WIND | RenderMaterial::FLAG_LAMP_STATE |
                                                RenderMaterial::FLAG_SIGNAL_STATE | RenderMaterial::FLAG_GRASS |
                                                RenderMaterial::FLAG_UV_BLEND | RenderMaterial::FLAG_IMPOSTOR_VIEWS;

static DrawUniforms drawUniformsOf(const RenderMaterial& m) {
    DrawUniforms d = {};
    if (m.flags & RenderMaterial::FLAG_LOD_BAND)
        d.lodBand = simd_make_float4(m.lodIn0, m.lodIn1, m.lodOut0, m.lodOut1);
    if (m.flags & RenderMaterial::FLAG_GRASS) {
        d.grassFade = simd_make_float4(m.fadeStart, m.fadeEnd, m.fadeInStart, m.fadeInEnd);
        d.grassThin = simd_make_float4(m.thinStart, m.thinEnd, m.keepFar, m.growFar);
    }
    d.featureMap = simd_make_float4(m.triplanarScale, m.variation, m.topAmount, m.topThreshold);
    d.featureTop = simd_make_float4(static_cast<float>(m.topColor.x), static_cast<float>(m.topColor.y),
                                    static_cast<float>(m.topColor.z), m.topNoiseScale);
    d.featureStrength = simd_make_float4(m.normalStrength, m.seaLevelOver, m.clearCoat, m.clearCoatRoughness);
    if (m.tangentIsStrand) d.strands = simd_make_float4(1.0f, m.strandStretch, 0.0f, 0.0f);
    d.scatter = simd_make_float4(m.scatterRed, m.scatterGreen, m.scatterBlue, 0.0f) * 0.001f;   // (mm to m)
    if (m.flags & RenderMaterial::FLAG_CAMERA_GRID) {
        d.seaRings = simd_make_float4(m.gridCell, m.gridCells, m.gridLevels, m.emissiveMap.valid() ? 1.0f : 0.0f);
        d.seaMap = simd_make_float4(m.worldMapOrigin[0], m.worldMapOrigin[1], m.aoMap.valid() ? m.worldMapCell : 0.0f,
                                    m.metallicRoughnessMap.valid() ? m.waterOuterCell : 0.0f);
        d.seaTint = simd_make_float4(m.seaTint[0], m.seaTint[1], m.seaTint[2], 0.0f);
        d.seaClock = simd_make_float4(m.seaWaveTime, m.seaSurfPhase, 0.0f, 0.0f);
    }
    if (hasKerbMap(m)) d.kerbMap = simd_make_float4(m.worldMapOrigin[0], m.worldMapOrigin[1], m.worldMapCell, 0.0f);
    return d;
}

// The ground's surface relief and the snow's depth: RT_TERRAIN_DETAIL=0 for the smooth ground, as on Vulkan
static bool terrainDetail() {
    static const bool on = [] { const char* e = std::getenv("RT_TERRAIN_DETAIL"); return !(e && std::string(e) == "0"); }();
    return on;
}
static bool layeredGround(const RenderMaterial& m) { return m.surface() == RenderMaterial::Surface::TerrainLayers; }
// One CDLOD node's vertex uniforms, the same for its drawing and its shadow
static TerrainUniforms terrainUniformsOf(const RenderMaterial& m, float morphStart, float morphEnd) {
    return {morphStart, morphEnd, layeredGround(m) && terrainDetail() ? 1.0f : 0.0f, 0.0f};
}

static simd_float4x4 inverseTranspose(simd_float4x4 m) {
    return simd_transpose(simd_inverse(m));
}

// Which of a material's maps the shaders read (the bits of textureFlags)
static uint32_t textureFlagsOf(const RenderMaterial& mat) {
    uint32_t tf = 0;
    if (mat.albedoMap.valid())            tf |= 1u;
    if (mat.metallicRoughnessMap.valid()) tf |= 2u;
    if (mat.normalMap.valid())            tf |= 4u;
    if (mat.aoMap.valid())                tf |= 8u;
    if (mat.emissiveMap.valid())          tf |= 16u;
    // The sea's rings carry the sea's maps in these three slots (metres, and the wind): the water reads them by
    // DrawUniforms::seaMap and seaRings, and they are no roughness, occlusion or glow.
    if (mat.flags & RenderMaterial::FLAG_CAMERA_GRID) tf &= ~(2u | 8u | 16u);
    // ...and a street its distance from its kerbs in one of them (DrawUniforms::kerbMap)
    if (hasKerbMap(mat)) tf &= ~8u;
    return tf;
}

// ...and which of them a ray's hit reads, at the mesh's own coordinates: none where the slots hold something else (a room
// behind a window, a far tree's views, the ground's layers, the water's maps) or the picture is laid on in the world's.
static uint32_t rayPicturesOf(const RenderMaterial& mat) {
    const uint32_t surface = (mat.flags >> 8) & 0xFFu;
    if ((mat.flags & (RenderMaterial::FLAG_INTERIOR_MAP | RenderMaterial::FLAG_IMPOSTOR_VIEWS)) || mat.triplanarScale > 0 ||
        surface == RT_SURFACE_TERRAIN_LAYERS || surface == RT_SURFACE_WATER || surface == RT_SURFACE_RIVER)
        return 0;
    return textureFlagsOf(mat);
}

// How far water leaves the upscaler's history for the new frame, before the reactive pull (as Vulkan's water blend)
static constexpr float WATER_REACTIVE = 0.35f;

// Is a scaler wanted: to make a smaller picture bigger, or to smooth one the window's own size (RT_TAA=0: not for that)
static bool wantsScaler(int upscaleMode, bool temporalAA) {
    static const bool taaOff = [] { const char* e = std::getenv("RT_TAA"); return e && e[0] == '0'; }();
    return upscaleMode > 0 || (temporalAA && !taaOff);
}

static simd_float3 toSimd3(const Vec3& v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y),
            static_cast<float>(v.z)};
}

// Room for `bytes` in one of the crowd's buffers, with some to spare. True: it is a new one, and empty.
static bool roomFor(id<MTLDevice> device, id<MTLBuffer> __strong& buffer, size_t bytes,
                    MTLResourceOptions where = MTLResourceStorageModeShared) {
    if (buffer && buffer.length >= bytes) return false;
    buffer = [device newBufferWithLength:std::max<size_t>(bytes + bytes / 2, 256) options:where];
    return true;
}

static MaterialUniforms materialUniformsOf(const RenderMaterial& m) {
    MaterialUniforms u;
    u.albedo = {static_cast<float>(m.albedo.x), static_cast<float>(m.albedo.y), static_cast<float>(m.albedo.z)};
    u.metallic = m.metallic;
    u.roughness = m.roughness;
    u.opacity = m.opacity;
    u.flags = m.flags;
    u.textureFlags = textureFlagsOf(m);
    u.emission = {static_cast<float>(m.emission.x), static_cast<float>(m.emission.y), static_cast<float>(m.emission.z)};
    return u;
}

static MTLCullMode cullModeOf(const RenderMaterial& mat) {
    return (mat.flags & RenderMaterial::FLAG_TWO_SIDED) ? MTLCullModeNone : MTLCullModeBack;
}

// Threadgroup count covering `threads` (ceiling division). All compute
// dispatches go through dispatchThreadgroups: — dispatchThreads: (non-uniform
// threadgroups) is unsupported on visionOS-class GPU families, so kernels must
// bounds-check against the real grid size.
static MTLSize threadgroupsCovering(MTLSize threads, MTLSize group) {
    return MTLSizeMake((threads.width  + group.width  - 1) / group.width,
                       (threads.height + group.height - 1) / group.height,
                       (threads.depth  + group.depth  - 1) / group.depth);
}

// The local exposure's grid (local_exposure.glsl LOCAL_GRID_W, _H, _D)
static constexpr NSUInteger kLocalGrid[3] = {40, 24, 32};

struct MetalRenderer::Impl {
    id<MTLDevice> device;
    id<MTLCommandQueue> commandQueue;
    id<MTLRenderPipelineState> opaquePipeline;
    id<MTLRenderPipelineState> terrainPipeline;   // CDLOD vertex morph (ADR-0036)
    id<MTLRenderPipelineState> transparentPipeline;
    id<MTLRenderPipelineState> opaqueInstancedPipeline;
    id<MTLRenderPipelineState> transparentInstancedPipeline;
    // WATER: blended over its bed like glass, but it writes depth and its normal: it is what the reflections start from
    id<MTLRenderPipelineState> waterPipeline;
    id<MTLDepthStencilState> depthStateWater;         // reverse-Z: GreaterEqual (the far sea lies ON the far plane), write
    // THE DEPTH PREPASS (ADR-0651, lighting_prepass.metal): solid instances, those with something to cut, the ground
    id<MTLRenderPipelineState> prepassSolidPipeline, prepassCutPipeline, prepassTerrainPipeline;
    // ...and the lit pass over it, the depth tested before the shading (depthStateEqual)
    id<MTLRenderPipelineState> litInstancedPipeline, litTerrainPipeline;
    id<MTLRenderPipelineState> foliageDepthPipeline;   // depth alone, inside the lit pass: what the prepass left out
    id<MTLDepthStencilState> depthStateOpaque;        // reverse-Z: Greater, write
    id<MTLDepthStencilState> depthStateEqual;         // reverse-Z: Equal, no write (the depth is already there)
    id<MTLDepthStencilState> depthStateTransparent;   // reverse-Z: Greater, no write
    id<MTLDepthStencilState> depthStateWireOverlay;   // reverse-Z: GreaterEqual, no write
    id<MTLDepthStencilState> depthStateOverlay;       // Always pass, no write (debug gizmos on top)
    id<MTLDepthStencilState> depthStateOpaqueForwardZ; // probe bake: Less, write
    id<MTLBuffer> instanceBuffers[MAX_FRAMES_IN_FLIGHT];  // ring; see frameIndex
    id<MTLBuffer> shadowInstanceBuffers[MAX_FRAMES_IN_FLIGHT];  // ring; shadow caster models
    id<MTLBuffer> lastModelBuffers[MAX_FRAMES_IN_FLIGHT]; // ring; where the frame's movers stood last frame
    std::vector<simd_float4x4> lastModels;                // ...as they are queued (DrawCall::lastModel)
    uint32_t maxInstances = MAX_INSTANCES;                // live capacities; see
    uint32_t shadowMaxInstances = SHADOW_MAX_INSTANCES;   // setInstanceCapacities
    uint64_t lastOverflowWarnFrame = 0;                   // rate-limits the log
    int frameIndex = 0;                                   // advances each beginFrame
    id<MTLCommandBuffer> frameCommands[MAX_FRAMES_IN_FLIGHT];   // each slot's last frame, waited for before it is written again
    uint64_t frameCount = 0;                              // monotonic; drives SSAO jitter
    // Measured GPU time of the last COMPLETED frame (ms), written from Metal's
    // completion handler on an arbitrary thread and read by the frame ledger on
    // the main thread — hence atomic. Held by shared_ptr so a frame still in
    // flight when the renderer is destroyed writes to live storage, not a
    // dangling Impl (completion handlers outlive commit by design).
    std::shared_ptr<std::atomic<float>> gpuFrameMs =
        std::make_shared<std::atomic<float>>(0.0f);

    // GPU PASS TIMES (RT_GPU_TIMES=1, as on Vulkan): the GPU stamps the start and end of each pass's work, and every 120
    // frames the log says where the time went. Every pass of the frame is opened through the three functions below, which
    // name it (Xcode's GPU capture shows the names too) and, while timing, give it its stamps.
    struct PassClock {   // shared with the completion handlers, which outlive the renderer (see gpuFrameMs)
        std::mutex lock;
        std::vector<id<MTLCounterSampleBuffer>> spare;   // those no frame in flight is writing
        GpuPassTimes times;
        double commandBufferMs = 0;
    };
    struct PassMark {
        const char* pass;
        GpuSpan::Part part;
        NSUInteger begin, end;   // its two stamps' places in the sample buffer
    };
    static constexpr NSUInteger PASS_STAMPS = 512;
    std::shared_ptr<PassClock> passClock;             // null: not timing
    id<MTLCounterSampleBuffer> passStamps;            // this frame's; nil: this frame goes untimed
    NSUInteger passStampsUsed = 0;
    std::vector<PassMark> passMarks;
    const char* unmarkedPass = nullptr;               // see passWithoutEncoder
    void createPassClock();
    void beginPassTimes();                            // with the frame's command buffer made
    void endPassTimes();                              // before it is committed
    void markPass(const char* pass, GpuSpan::Part part, NSUInteger begin);
    id<MTLRenderCommandEncoder> renderPass(const char* name, MTLRenderPassDescriptor* desc);
    id<MTLComputeCommandEncoder> computePass(const char* name);
    id<MTLBlitCommandEncoder> blitPass(const char* name);
    id<MTLAccelerationStructureCommandEncoder> rayPass(const char* name);
    // Work whose encoder is Apple's (MetalFX), which takes no stamps: timed from the end of the pass before it to the
    // start of the one after, which waits for it.
    void passWithoutEncoder(const char* name) { unmarkedPass = name; }

    // How this frame reaches the display. The pass graph never looks at it —
    // see PresentationSurface above.
    std::unique_ptr<PresentationSurface> surface;
#if TARGET_OS_VISION
    // Engine-facing XR backend (engine/xr/): wraps the surface's tracking.
    // Points INTO `surface` — declared after it so it destructs first.
    std::unique_ptr<CompositorXrBackend> xrAdapter;
#endif
    id<MTLTexture> depthTexture;

    SlotMap<GPUMesh, MeshTag> meshes;
    SlotMap<id<MTLTexture>, TextureTag> textures;
    id<MTLSamplerState> linearWrapSampler;
    id<MTLTexture> defaultWhiteTexture;

    CameraUniforms cameraUniforms;
    LightUniforms lightUniforms;
    // LIGHT UNIFORMS ARE RING-BUFFERED. This was ONE buffer that setLights
    // memcpy'd every frame with no frames-in-flight tracking of any kind —
    // and Metal lets the CPU run ahead, so that memcpy landed in the exact
    // buffer the GPU was still reading for the PREVIOUS frame's shading. The
    // tiles it had already shaded kept the old lights, the rest got the new
    // ones, and the tear showed up as transient screen-aligned rectangles of
    // differently-lit scene (device: "I see that for a frame and then it
    // disappears... parts of the screen can't update fast enough").
    //
    // It only ever showed at NIGHT because that is the only time the array
    // CHANGES per frame: by day the list is just the sun, so a torn read is
    // byte-identical to a clean one. Street lamps made it visible, they did
    // not cause it — the race has been here as long as this buffer has.
    //
    // Three deep, as every ring: beginFrame waits for the frame three back, and
    // setLights moves on once a frame, so it never lands on a buffer still read.
    static constexpr int kLightRing = 3;
    id<MTLBuffer> lightRing[kLightRing];
    int lightRingIndex = 0;
    id<MTLBuffer> lightBufferCurrent() const { return lightRing[lightRingIndex]; }

    // CLUSTERED LIGHTS (ADR-0361, shaders/metal/cluster_bin.metal): every lamp of the frame, and for each froxel of the
    // view the list of those that reach it, made on the GPU at the head of the frame. RT_CLUSTERED=0 goes back to the 32
    // of LightUniforms, as on Vulkan; a headset's two views and the reflection probes' faces are always lit by those.
    static constexpr int CLUSTER_MAX_LIGHTS = 4096, CLUSTER_SLOTS = 64;   // (the slots: as cluster_bin.metal has them)
    // ...and for the boxes of the world round the camera (ADR-0640), 128 m across and 48 m high, for what a ray hits
    static constexpr int WORLD_BOXES_ACROSS = 16, WORLD_BOXES_UP = 6;
    static constexpr int WORLD_BOXES = WORLD_BOXES_ACROSS * WORLD_BOXES_UP * WORLD_BOXES_ACROSS;
    static constexpr float WORLD_BOX_SIDE = 8.0f;
    id<MTLComputePipelineState> clusterPipeline;          // nil: off
    std::vector<GPUClusterLight> clusterLights;           // this frame's, from setLights
    id<MTLBuffer> clusterLightRing[kLightRing];           // ...on the GPU; see lightRingIndex
    id<MTLBuffer> clusterCells[MAX_FRAMES_IN_FLIGHT];     // the lists; see frameIndex
    id<MTLBuffer> clusterIndices[MAX_FRAMES_IN_FLIGHT];
    ClusterGrid clusterGrid;
    ClusterUniforms clusterUniforms = {};                 // `on` only where the lists are this frame's and this view's
    void createClusters(id<MTLLibrary> library);
    void binLights();
    void checkClusters();
    // THE MESHES THAT FOLLOW BONES (ADR-0821; posed.metal)
    id<MTLComputePipelineState> posePipeline;
    id<MTLBuffer> poseRowRing[MAX_FRAMES_IN_FLIGHT];   // the poses of the frame, one after another
    std::vector<MeshHandle> posing;                    // the ones with a pose to be moved to, each once
    void createPosed(id<MTLLibrary> library);
    void encodePose(id<MTLComputeCommandEncoder> enc, const GPUMesh& mesh, id<MTLBuffer> rows, size_t rowsAt);
    void poseMeshesNow();
    void checkPoses();
    // THE CROWD ON THE GPU (ADR-0495, ADR-0528, ADR-0691; shaders/metal/crowd.metal): far travellers placed from their
    // routes and the clock, near walkers slid along their step and posed, each kind one indirect draw. RT_NO_GPU_CROWD=1:
    // the CPU places them, as in a headset (its two views are not the camera they are culled to).
    struct Crowd {
        id<MTLComputePipelineState> place;                          // nil: off
        id<MTLRenderPipelineState> prepass, lit, alone, shadow;     // (`alone`: no prepass drew its depth)
        std::vector<Renderer::CrowdKind> kinds;
        std::vector<Renderer::CrowdPosed> walkers;
        std::vector<uint32_t> farCount, nearCount, base;            // each kind's travellers, walkers and first row
        uint32_t agentCount = 0, live = 0, runRows = 1, skinStart = 0, drawn = 0;
        float clock = 0, clockBefore = 0, tick = 0, tickBefore = 0, step = 0, stepBefore = 0;
        bool newTick = false, hasBefore = false;
        // As the game last gave them. A whole new set goes into a new buffer (a frame in flight keeps the one it has);
        // one traveller's new trip is written where its last one was.
        id<MTLBuffer> links, routes, agents, frames, clips;
        id<MTLBuffer> kindRing[MAX_FRAMES_IN_FLIGHT], walkerRing[MAX_FRAMES_IN_FLIGHT], drawRing[MAX_FRAMES_IN_FLIGHT];
        uint32_t drawKinds[MAX_FRAMES_IN_FLIGHT] = {};              // how many of each drawRing's were asked for
        id<MTLBuffer> rows;                                         // the GPU's own, made and read within a frame
        struct Draw {                                               // this frame's, by kind
            const GPUMesh* mesh;
            const RenderMaterial* material;
            GPUInstanceData instance;
            DrawUniforms draw;
            uint32_t kind;
            bool skinned, castsShadow;
        };
        std::vector<Draw> draws;
    } crowd;
    void createCrowd(id<MTLLibrary> library);
    void layOutCrowd();
    void placeCrowd();
    enum class CrowdPass { DEPTH, LIT, SHADOW };
    uint32_t drawCrowd(id<MTLRenderCommandEncoder> encoder, CrowdPass pass);   // returns how many draws it made
    // Every lit encoder binds the lists, used or not: the lit fragment stages name their slots.
    void bindLampLists(id<MTLRenderCommandEncoder> encoder, bool use) {
        ClusterUniforms u = clusterUniforms;
        if (!use) u.on = 0;
        const bool made = clusterPipeline != nil;
        [encoder setFragmentBytes:&u length:sizeof(u) atIndex:11];
        [encoder setFragmentBuffer:made ? clusterLightRing[lightRingIndex] : lightBufferCurrent() offset:0 atIndex:12];
        [encoder setFragmentBuffer:made ? clusterCells[frameIndex] : lightBufferCurrent() offset:0 atIndex:13];
        [encoder setFragmentBuffer:made ? clusterIndices[frameIndex] : lightBufferCurrent() offset:0 atIndex:14];
    }

    // THE NEAR SCENE FOR RAYS (ray_scene.h; ADR-0376) and what is traced in it. `raysOn`: the GPU has the hardware for it
    // (an M3 or later), or RT_RAYS=1 asked for it anyway; RT_RAYS=0 does without.
    bool raysOn = false;
    RayScene rayScene;
    uint64_t rayStillRevision = ~0ull;
    float rayNear = 0.0f, rayFade = 0.0f;
    // ...the lamps' shadows (ADR-0667; lamp_shadow.metal): the mask, half the render size; one texel of "none" without them
    id<MTLComputePipelineState> lampShadowPipeline, lampSmoothPipeline;
    id<MTLTexture> lampShadowTraced, lampShadowMask, noLampShadows;   // as the rays found it; made smooth; none
    id<MTLTexture> lampShadowKept[2];   // what lampShadowSmooth keeps for the next frame, this one's and the last's in turn
    uint64_t lampShadowKeptAt = 0;      // the frame it last did; 0: nothing kept
    int lampShadowCount = 0;
    float lampShadowShare = 0.0f;
    bool lampsShadow = false;               // one of the frame's lamps casts
    // ...the reflections near the camera (ADR-0376; ray_reflect.metal), at the screen-space ones' size
    id<MTLComputePipelineState> rayReflectPipeline, rayReflectSmoothPipeline;
    id<MTLRenderPipelineState> rayReflectAddPipeline;
    id<MTLTexture> rayReflectRaw, rayReflectOut;
    float rayRoughest = 0.0f;
    bool reflectionsDue(bool wanted) const;
    void traceReflections(const CameraUniforms& camera, id<MTLTexture> gbuffer, id<MTLTexture> depth, const char* pass, const char* addPass);
    // ...the room in the viewer's own panes (ADR-0649; window.metal): the panes' own G-buffer and depth, to trace from
    id<MTLTexture> windowGbuffer, windowDepth;
    id<MTLRenderPipelineState> windowPipeline, windowInstancedPipeline;
    float windowNear = 0.0f, windowFade = 0.0f;
    bool windowsDue() const;
    id<MTLRenderCommandEncoder> windowPass();
    void createRays(id<MTLLibrary> library);
    void buildRayScene();
    // ...the light probes (ADR-0627; light_probes.h, gi_update.metal). `probesHeld`: they were gathered last, so what reads
    // them may; without them `noProbes` stands in, a state that is all zero.
    LightProbes lightProbes;
    id<MTLComputePipelineState> giPipeline;
    id<MTLRenderPipelineState> probesShownPipeline;   // `overlay probes`
    id<MTLBuffer> noProbes;
    bool probesHeld = false;
    TextureHandle groundLayers[4];          // the layered ground's (grass, dirt, sand, rock), as last drawn
    simd_float3 sunBefore = {0, 0, 0}, moonBefore = {0, 0, 0};
    bool lightBeforeValid = false, clockJumped = false;   // (ADR-0644: the clock skipped, and last frame's light is no guide)
    bool probesDue() const { return raysOn && giPipeline && lightProbes.on() && physicalOn && rayScene.ready(); }
    void gatherProbes(bool onSurfaces, int debugView);
    void noteGround(const RenderMaterial& m) {   // (for the probes' rays that land on it)
        if (m.surface() != RenderMaterial::Surface::TerrainLayers) return;
        const TextureHandle layers[4] = {m.albedoMap, m.metallicRoughnessMap, m.normalMap, m.aoMap};
        std::copy(layers, layers + 4, groundLayers);
    }
    // Every lit encoder binds them, gathered or not: the lit fragment stages name their slots.
    void bindProbes(id<MTLRenderCommandEncoder> encoder, bool use) {
        use = use && probesHeld;
        [encoder setFragmentBuffer:use ? lightProbes.state() : noProbes offset:0 atIndex:16];
        [encoder setFragmentBuffer:use ? lightProbes.slots : noProbes offset:0 atIndex:17];
        [encoder setFragmentTexture:use ? lightProbes.light : defaultWhiteTexture atIndex:24];
        [encoder setFragmentTexture:use ? lightProbes.reach : defaultWhiteTexture atIndex:25];
    }
    bool lampShadowsDue(bool averaged) const;
    void traceLampShadows(bool keepHistory);   // (off with a headset's two eyes, as the occlusion's)


    // THE RAIN (shaders/metal/rain.metal; ADR-0612 to 0619, 0633, 0634, 0668). The rain map is the depth of what stands
    // round the camera seen straight down, kept while it rains there or the ground is still wet.
    static constexpr int RAIN_MAP_SIZE = 2048;
    id<MTLTexture> rainMap;                 // (one texel until it first rains)
    id<MTLTexture> rainLightTexture;        // the far rain's near light: an eighth of the picture each way, a ring each
    id<MTLComputePipelineState> rainLightPipeline, rainCoverPipeline;
    RainUniforms rain = {};
    CascadeFit rainFit;
    Vec3 rainCentre;
    bool rainRedraw = false;                // the map is due this frame
    std::chrono::steady_clock::time_point rainDrawnAt;
    std::vector<Renderer::RainQuery> rainAsked;
    struct RainAnswers {                    // (filled as each frame's GPU work ends, on Metal's own thread)
        std::mutex lock;
        std::vector<Renderer::RainAnswer> ready;
    };
    std::shared_ptr<RainAnswers> rainAnswers = std::make_shared<RainAnswers>();
    bool raining() const { return rain.rainMap.x > 0.5f; }
    void createRain(id<MTLLibrary> library);
    id<MTLTexture> depthPicture(int size);

    // THE SUN THROUGH GLASS (ADR-0658; shadows.metal): the nearest pane's depth and what it lets through, a layer a cascade.
    static constexpr int SUN_GLASS_MAP_SIZE = 1024;
    id<MTLTexture> sunGlass, sunGlassDepth;
    id<MTLRenderPipelineState> sunGlassPipeline;
    bool sunGlassDrawn[RT_MAX_CASCADES] = {};   // a layer holds panes, so it wants clearing though none is left to draw
    void createSunGlass(id<MTLLibrary> library);
    MTLRenderPassDescriptor* sunGlassPass(int cascade);
    void rainHere(const Renderer& weather);
    void lightTheFarRain();
    void askRainCover();
    RainUniforms rainAsSeen() const;
    // Every lit encoder binds it, wet or dry: the lit fragment stages name its slots.
    void bindRain(id<MTLRenderCommandEncoder> encoder, bool use) {
        const RainUniforms u = use ? rainAsSeen() : RainUniforms{};
        [encoder setFragmentBytes:&u length:sizeof(u) atIndex:15];
        [encoder setFragmentTexture:rainMap atIndex:19];
        [encoder setFragmentTexture:(rainLightTexture ?: defaultWhiteTexture) atIndex:20];
        [encoder setFragmentTexture:sunGlass atIndex:22];   // (the sun's, not the rain's, but as every lit encoder needs it)
    }

    // Skybox
    id<MTLRenderPipelineState> skyboxPipeline;
    id<MTLDepthStencilState> skyboxDepthState;

    // XR depth carry (depth-only fullscreen pass): moves scene depth into the
    // compositor drawable while clamping the reverse-Z far background to a
    // finite virtual sky plane — see the endFrame pass for the why.
    id<MTLRenderPipelineState> depthCarryPipeline;
    id<MTLDepthStencilState> depthCarryDepthState;

    // Environment (ADR-0016): an equirectangular HDR map drives the skybox and,
    // via the probe bake, IBL. nil => procedural sky.
    bool skyCloudsEnabled = true;  // mirrors SceneLighting::sky.cloudsEnabled
    id<MTLTexture> environmentTexture;     // equirect RGBA16Float source, nil if procedural
    id<MTLTexture> environmentCubemap;     // equirect baked to a cube (ADR-0016), nil if procedural
    id<MTLTexture> defaultCubemap;         // 1×1 dummy cube for the procedural binding
    id<MTLRenderPipelineState> equirectBakePipeline;  // equirect → cube face
    id<MTLSamplerState> equirectSampler;   // linear, wrap-U / clamp-V
    static constexpr int ENV_CUBEMAP_SIZE = 1024;
    void bakeEnvironmentCubemap();         // (re)bake environmentCubemap from environmentTexture

    // IBL cubes derived from the environment cube (ADR-0017 Phase 3):
    // GGX-prefiltered radiance (mips linear in roughness) + cosine-convolved
    // irradiance. nil in procedural mode (the shader evaluates the analytic
    // sky instead).
    id<MTLTexture> envPrefilteredCube;
    id<MTLTexture> envIrradianceCube;
    id<MTLComputePipelineState> irradiancePipeline;
    id<MTLSamplerState> mipClampSampler;   // linear min/mag/MIP — level() lookups
    static constexpr int ENV_PREFILTER_SIZE = 128;
    static constexpr int ENV_PREFILTER_MIPS = 5;   // roughness 0..1 → mip 0..4
    static constexpr int ENV_IRRADIANCE_SIZE = 32;
    void bakeEnvironmentIBL();             // (re)build both from environmentCubemap
    // Hardware ground truth for the bake: read faces back and compare against
    // CPU-sampled equirect under eight orientation hypotheses, then hardware-
    // sample the cube along known directions — together they pin down whether
    // a mismatch lives in the bake or in the sampler convention.
    id<MTLComputePipelineState> cubeValidatePipeline;
    id<MTLRenderPipelineState> dirDebugPipeline;
    void validateBakedCube(id<MTLTexture> cube);

    // Post-processing: offscreen HDR target + G-buffer normals + composite pass
    id<MTLTexture> sceneColorTexture;
    id<MTLTexture> viewNormalTexture;   // the prepass's normals (gbuffer.metal prepassEncode), then the lit pass's G-buffer (gbuffer.metal)
    id<MTLRenderPipelineState> compositePipeline;
    id<MTLSamplerState> linearClampSampler;

    // Planetary atmosphere glow (procedural-planet-plan P3): a fullscreen additive
    // pass over the HDR scene, driven by setAtmosphere(). `atmosphere` holds the
    // scene-set params (centre/radii/coeffs); camera + sun are filled per frame.
    id<MTLRenderPipelineState> atmospherePipeline;
    AtmosphereRenderParams atmosphere;

    // Scattering sky (cinematic-sky phase): Hillaire-style transmittance +
    // sky-view LUTs (compute), baked into a cubemap + IBL cubes that ride the
    // exact machinery a captured HDR uses (skybox/composite sky pixels, GGX
    // prefilter + irradiance, the probe bake) — so lighting matches the
    // backdrop by construction. Recomputed only when the cache key (sun
    // direction, camera altitude band, params) changes; textures are allocated
    // lazily so levels that don't opt in pay nothing.
    id<MTLComputePipelineState> skyTransmittancePipeline;
    id<MTLComputePipelineState> skyViewPipeline;
    id<MTLRenderPipelineState> skyCubeBakePipeline;   // vertexSkybox + LUT sample
    id<MTLTexture> skyTransmittanceLUT;   // 256x64 RGBA16Float
    id<MTLTexture> skyViewLUT;            // 192x108 RGBA16Float
    id<MTLTexture> skyCubemap;            // 512^3 faces RGBA16Float + mips
    id<MTLTexture> skyPrefilteredCube;    // ENV_PREFILTER_* (shared constants)
    id<MTLTexture> skyIrradianceCube;
    static constexpr int SKY_TRANS_W = 256, SKY_TRANS_H = 64;
    static constexpr int SKY_VIEW_W = 192, SKY_VIEW_H = 108;
    static constexpr int SKY_CUBE_SIZE = 512;
    SkyScatteringParams skyParams;        // level opt-in, copied in setLights
    bool skyActive = false;               // params.enabled && gate && no real HDR
    float skyCamHeightQ = 0.0f;           // quantized camera height the LUTs use
    struct SkyKey { simd_float3 sunDir; float camH; SkyScatteringParams p; };
    SkyKey skyKey = {};                   // last-baked key
    float skyLastSunIntensity = -1.0f;    // sun illuminance is part of the key
    bool skyBaked = false;
    void updateSkyResources();

    // THE PHYSICAL SKY (ADR-0367, sky_physical_bake.metal): the real air's own pictures, drawn afresh each frame from
    // the two tables setSkyTables gave. While it is on, the scattering sky above is not.
    id<MTLComputePipelineState> physicalViewPipeline;
    id<MTLComputePipelineState> physicalCubePipeline;
    id<MTLComputePipelineState> physicalPrefilterPipeline;
    id<MTLComputePipelineState> physicalAerialPipeline;
    TextureHandle physicalTransmittance, physicalMultiScatter;   // the tables, as textures
    id<MTLTexture> physicalView;          // the dome from the camera's height
    id<MTLTexture> physicalCube;          // the dome as a cubemap, and its plain halvings
    id<MTLTexture> physicalRoughCube;     // ...blurred for each roughness: what surfaces reflect
    id<MTLTexture> physicalRoughMips[PhysicalSkySizes::CUBE_ROUGH_MIPS];   // each of its levels, to write
    id<MTLTexture> physicalAirLight;      // the air in front of the camera: the light it adds
    id<MTLTexture> physicalAirThrough;    // ...and the share it lets through
    id<MTLTexture> defaultVolume;         // a 1x1x1 stand-in for the last two
    PhysicalSkyFrame physicalFrame;       // this frame's sun, moon and air
    bool physicalOn = false;
    bool physicalSkyBuilt() const {
        return physicalViewPipeline && physicalCubePipeline && physicalPrefilterPipeline && physicalAerialPipeline;
    }
    void createPhysicalSky(id<MTLLibrary> library);
    void drawPhysicalSky();        // the view and the cubemap: once a frame
    void drawPhysicalAir();        // the air in front of this view's camera

    // AUTO EXPOSURE's measurement (ADR-0368): the finished scene's pixels counted by brightness, read when the GPU is
    // done with the frame. The reading is held by shared_ptr for the same reason gpuFrameMs is.
    struct MeteredFrame {
        std::mutex lock;
        LuminanceReading reading;
        bool valid = false;
    };
    id<MTLComputePipelineState> luminancePipeline;
    // LOCAL EXPOSURE (ADR-0812): the picture's surroundings by place and brightness, filled and then blurred
    id<MTLComputePipelineState> localFillPipeline, localBlurPipeline;
    id<MTLTexture> localGrid[2];
    void fillLocalGrid(id<MTLTexture> scene);
    id<MTLBuffer> luminanceBins[MAX_FRAMES_IN_FLIGHT];   // ring; see frameIndex
    std::shared_ptr<MeteredFrame> metered = std::make_shared<MeteredFrame>();
    void meterLuminance(float low, float high, float centre);

    // OCCLUSION DEPTH (engine/occlusion.h, ADR-0100): the scene's depth reduced to 16 px tiles for the CPU, which then
    // leaves out what was hidden behind them. Each slot of the ring says which frame wrote it and from where; the frame
    // begins with the newest one the GPU has finished, one or two old when it keeps up.
    static constexpr int OCCLUSION_TILE = 16;
    static constexpr int OCCLUSION_MAX_TILES = 320 * 320;   // (as on Vulkan: 5120 x 5120 pixels)
    id<MTLComputePipelineState> occlusionPipeline;
    id<MTLBuffer> occlusionTiles[MAX_FRAMES_IN_FLIGHT];     // ring; see frameIndex
    OcclusionDepth occlusionWritten[MAX_FRAMES_IN_FLIGHT];  // what each holds, but for the depths themselves
    OcclusionDepth occlusionNewest;                         // the finished one the CPU reads
    // The last frame the GPU finished (shared with the completion handlers, as gpuFrameMs is)
    std::shared_ptr<std::atomic<uint64_t>> occlusionFinished = std::make_shared<std::atomic<uint64_t>>(0);
    void createOcclusion(id<MTLLibrary> library);
    void reduceOcclusion();
    void readOcclusion();

    // Volumetric clouds (cinematic-sky phase): a half-res march, blended with last frame's result, then composited
    // onto the HDR scene with One+SourceAlpha blending (shaders/metal/clouds.metal). The targets are made on first use.
    id<MTLRenderPipelineState> cloudPipeline;
    id<MTLRenderPipelineState> cloudResolvePipeline;
    id<MTLRenderPipelineState> cloudCompositePipeline;
    id<MTLTexture> cloudTexture;          // half-res RGBA16Float: this frame's march (S.rgb, T.a)
    id<MTLTexture> cloudDepthTexture;     // half-res R32Float: the distance to each pixel's cloud (-1: none)
    id<MTLTexture> cloudHistTexture[2];   // half-res RGBA16Float: the resolved clouds, this frame's and last frame's
    int cloudHistCur = 0;                 // ...which of the two was written last
    CloudHistory cloudHistory;            // last frame's camera; not valid: the next frame starts afresh
    // Tileable Perlin-Worley noise set the march samples (cloud_noise.h):
    // 128^3 RGBA8 base shape + 32^3 RGBA8 detail erosion + a 512^2 weather
    // map, baked CPU-side at init (disk-cached).
    id<MTLTexture> cloudBaseNoise;
    id<MTLTexture> cloudDetailNoise;
    id<MTLTexture> cloudWeatherNoise;
    MeshHandle uploadBytes(const PreparedMesh& p, const std::vector<uint32_t>& indices, int materialIndex);
    id<MTLTexture> mippedRgba8(const uint8_t* rgba, int width, int height, MTLPixelFormat format = MTLPixelFormatRGBA8Unorm);
    // Any channel count, spread to RGBA; `format` says whether the shaders read it as it is or decoded from sRGB.
    TextureHandle uploadRgba8(int width, int height, int channels, const uint8_t* data, MTLPixelFormat format);
    id<MTLTexture> cloudHighPatterns;   // the high clouds' (ADR-0797, high_cloud_noise.h), mipped
    // THE LIVE WEATHER MAP (ADR-0386, setCloudMap), which places the clouds instead of the baked one, and its square in
    // the air. Held here, so the map stays while a frame may still read it, whatever becomes of its handle.
    id<MTLTexture> cloudMapTexture;
    CloudMapRect cloudMap;
    VolumetricCloudParams cloudParams;    // level opt-in, copied in setLights
    bool cloudsActive = false;
    void writeCloudShadow();              // the clouds' shadow on the ground, into this frame's lights
    void drawClouds(int stepsOverride, const float* flash, bool keepHistory);

    // Screen-space reflections (SSR)
    id<MTLTexture> ssrTexture;         // RGBA16Float — SSR result (rgb=color, a=confidence)
    id<MTLComputePipelineState> ssrPipeline;

    // Bloom, each RGBA16Float at half the finished picture's size: the first is the one the composite adds
    id<MTLTexture> bloomTextures[2];
    id<MTLComputePipelineState> bloomBrightPipeline;
    id<MTLComputePipelineState> bloomBlurPipeline;

    // Lens effects (virtual-camera plan Phase 4): final image-space warp
    // (distortion + CA + vignette) and depth-of-field gather, driven by the
    // active camera's LensParams via setCamera.
    id<MTLRenderPipelineState> lensWarpPipeline;
    // The game's UI (submitUi): this frame's quads, drawn over the finished picture and then forgotten.
    id<MTLRenderPipelineState> uiPipeline;
    std::vector<Renderer::UiQuad> uiQuads;
    void createUi(id<MTLLibrary> library);
    void drawUi(id<MTLRenderCommandEncoder> encoder);
    id<MTLTexture> postLDRTexture;     // BGRA8Unorm — composite target when the warp runs
    id<MTLComputePipelineState> dofPipeline;
    id<MTLTexture> dofTexture;         // RGBA16Float — DOF gather output
    LensParams currentLens;

    // Screen-space ambient occlusion (SSAO/GTAO), each RG16Float at half size: r the share of the sky seen, g how far
    // away the surface it was worked out for is
    id<MTLTexture> aoTexture;          // the result
    id<MTLTexture> aoBlurTemp;         // blur ping-pong / temporal out
    id<MTLTexture> aoHistory;          // previous frame's resolved AO
    id<MTLComputePipelineState> aoPipeline;
    id<MTLComputePipelineState> aoBlurPipeline;
    id<MTLComputePipelineState> aoTemporalPipeline;   // reprojected history blend
    bool aoHistoryValid = false;        // false until the first resolve / after resize
    // Work it out from the prepass, before the lit pass; returns the picture the lit pass reads.
    id<MTLTexture> drawAmbientOcclusion(const SSAOParams& params, bool keepHistory);

    // THE CAMERA FROM FRAME TO FRAME. setCamera's matrices are steady; jitterCamera puts this frame's nudge
    // into the ones that draw the picture and read its depth. The shadows, the clouds and everything that compares
    // two frames keep the steady ones: jitter there would make shadows swim and smear the clouds' own history.
    simd_float4x4 steadyProjection, steadyInvProjection, steadyInvViewProjection;
    Mat4 steadyViewProjection;          // CameraUniforms::viewProjectionNoJitter, in double
    CameraUniforms lastCamera;          // the frame before's, whole: its place and its wind (the prepass's motion)
    Mat4 lastViewProjection;
    CameraState lastFrameState;
    bool lastCameraValid = false;
    void jitterCamera(double jitterX, double jitterY);   // in render pixels, x right and y down; 0, 0: steady

    // The prepass's motion target (RG16Float): how far each pixel's surface moved on the screen since last frame
    id<MTLTexture> motionTexture;

    // THE UPSCALER (MetalFX, ADR-0791): the scene is drawn at framebufferWidth x Height, a little to one side each
    // frame, and Apple's scaler builds the window-sized picture from it and the frames before. At the same size it is
    // the anti-aliasing. Not there (a Mac or a virtual one without it): the scene is drawn at the window's size.
    id<MTLComputePipelineState> upscaleInputsPipeline;
    id<MTLTexture> upscaleColor, upscaleMotion, upscaleReactive;   // what it is given (post_upscale.metal)
    id<MTLTexture> upscaledTexture;     // what it makes, the window's size
    int upscaleModeAsked = 0;           // Renderer::upscaleMode, as the targets were last made for
    bool scalerAsked = false;           // ...and whether any scaler was wanted
    uint64_t jitterPhase = 0;
    bool scalerFresh = true;            // its history is to be forgotten: the next frame starts it anew
    bool createScaler();                // for the present sizes; false: this machine has none
    void encodeScaler(double jitterX, double jitterY);
    bool scalerWorks = false;           // this machine has one (initialize asks; a failure to make it takes it back)
#if TARGET_OS_OSX
    id<MTLFXTemporalScaler> scaler;
    bool hasScaler() const { return scaler != nil; }
    void dropScaler() { scaler = nil; upscaleColor = upscaleMotion = upscaleReactive = upscaledTexture = nil; }
#else
    bool hasScaler() const { return false; }
    void dropScaler() {}
#endif
    id<MTLSamplerState> makeMaterialSampler(float mipBias);

    // Reflection probes (cubemap-based IBL)
    id<MTLTexture> probeCubemapArray;      // texturecube_array, RGBA16Float
    id<MTLTexture> brdfLUT;                // 256×256 RG16Float
    id<MTLBuffer> probeBuffer;             // GPUReflectionProbe[]
    ProbeUniforms probeUniforms = {};
    id<MTLComputePipelineState> brdfLUTPipeline;
    id<MTLComputePipelineState> prefilterPipeline;
    static constexpr int PROBE_CUBEMAP_SIZE = 256;
    static constexpr int PROBE_MIP_LEVELS = 6;  // mip 0..5
    static constexpr int MAX_PROBES = 8;
    int probeCount = 0;
    bool probesBaked = false;
    bool probesPendingBake = false;
    std::vector<ReflectionProbe> pendingProbes;

    // Shadow mapping
    id<MTLTexture> shadowMap;
    id<MTLRenderPipelineState> shadowPipeline;
    id<MTLRenderPipelineState> shadowInstancedPipeline;
    id<MTLRenderPipelineState> shadowCutPipeline;   // leaf cards: its fragment stage cuts
    id<MTLRenderPipelineState> terrainShadowPipeline;   // CDLOD morphing caster
    id<MTLDepthStencilState> shadowDepthState;
    id<MTLSamplerState> shadowSampler;
    int shadowMapSize = 2048;
    bool shadowEnabled = false;
    ShadowUniforms shadowUniforms;
    // Per-cascade light VP (for the shadow pass) and world bounds (for culling
    // casters per cascade). activeCascadeCount cascades are live this frame.
    simd_float4x4 cascadeVP[RT_MAX_CASCADES];
    // Same matrices as Mat4, kept for CPU-side caster culling (the simd form is
    // for upload). Orthographic, so clip z runs near->0, far->1 with w == 1.
    Mat4 cascadeVPMat[RT_MAX_CASCADES];
    // The postEffectScale the SSR/AO textures were actually built at, so a
    // change to the live knob can rebuild them instead of being ignored until
    // the next window resize.
    float postEffectScaleApplied = -1.0f;
    CascadeFit cascadeFits[RT_MAX_CASCADES];   // this frame's, for the engine's culling (shadowCascades)
    Vec3 cascadeCenter[RT_MAX_CASCADES];
    Real cascadeRadius[RT_MAX_CASCADES] = {0};
    int activeCascadeCount = 0;
    // Rasterization-side depth bias for the shadow pass encoder, from
    // ShadowConfig::bias (the lookup-side controls ride in shadowUniforms).
    float shadowDepthBias = 0.005f;

    // Headless visual verification: RT_FRAME_DUMP=<path.png> writes one
    // composited frame to disk (~frame 90, after probes bake and physics
    // settle) — eyes on the renderer without window capture permissions.
    const char* frameDumpPath = nullptr;
    int frameDumpCounter = 0;
    // Runtime one-shots (requestFrameDump, the control channel's `shot`):
    // owned path, fires on the NEXT frame — the caller already framed and
    // settled. Distinct from the env path so both idioms keep their timing.
    std::string runtimeDumpPath;

    // Cached once per frame from surface->colorTarget(), so the composite, lens
    // and frame-dump stages agree on the target even though they run apart.
    id<MTLTexture> currentColorTarget;
    CameraState lastCameraState;      // for the per-frame XR re-derive
    bool hasLastCamera = false;
    // Locomotion-base hint from XrCameraSystem (the GAMEPLAY camera, pre
    // head-overwrite). Preferred over lastCameraState for base following —
    // once the shared camera follows the head, using it as the hint would
    // feed head motion straight back into the base.
    simd_float3 xrBaseHint = {0, 0, 0};
    bool xrBaseHintValid = false;
    id<MTLCommandBuffer> currentCommandBuffer;
    id<MTLRenderCommandEncoder> currentEncoder;
    MTLRenderPassDescriptor* currentPassDesc;   // scene pass (HDR offscreen)
    MTLRenderPassDescriptor* compositePassDesc; // composite pass (LDR drawable)
    bool imguiInitialized = false;

    int framebufferWidth = 0;      // the size the scene is drawn at...
    int framebufferHeight = 0;
    int displayWidth = 0;          // ...and the window's, which the upscaler builds: they are one without upscaling
    int displayHeight = 0;

    struct DrawCall {
        MeshHandle meshHandle;
        Mat4 transform;           // (its bottom row plain: what rode there is rowData)
        RenderMaterial material;
        DrawUniforms draw;        // drawUniformsOf(material)
        float distanceToCamera;
        float rowData[3];         // an instance's own data (toSimdModel, above)
        uint32_t lastModel = 0;   // 1 + where it stood last frame, in lastModels; 0: it has not moved
        bool inPrepass = false;
        uint8_t drawClass = 0;    // what it is (engine/components.h DrawClass): the rain map's choice

        bool movesOrIsPaint() const {
            return drawClass == static_cast<uint8_t>(DrawClass::GroundPaint) ||
                   drawClass == static_cast<uint8_t>(DrawClass::SimBody) || drawClass == static_cast<uint8_t>(DrawClass::Effect);
        }

        GPUInstanceData instance() const {
            GPUInstanceData inst = {};
            inst.model = toSimdModel(transform);
            inst.normalMatrix = inverseTranspose(inst.model);
            inst.albedo = {static_cast<float>(material.albedo.x), static_cast<float>(material.albedo.y),
                           static_cast<float>(material.albedo.z), 0};
            inst.metallic = material.metallic;
            inst.roughness = material.roughness;
            inst.opacity = material.opacity;
            inst.flags = material.flags;
            inst.emission = {static_cast<float>(material.emission.x), static_cast<float>(material.emission.y),
                             static_cast<float>(material.emission.z), 0};
            inst.textureFlags = textureFlagsOf(material);
            for (int k = 0; k < 3; ++k) inst.rowData[k] = rowData[k];
            inst.lastModel = lastModel;
            return inst;
        }

        // One instanced draw takes one mesh and one set of bands (two LOD tiers of a cell mid-crossfade share a mesh)
        bool batchesWith(const DrawCall& o) const {
            return meshHandle == o.meshHandle && std::memcmp(&draw, &o.draw, sizeof(draw)) == 0;
        }
        // ...and the order that lays each batch in one run
        static bool byBatch(const DrawCall& a, const DrawCall& b) {
            if (!(a.meshHandle == b.meshHandle)) return a.meshHandle < b.meshHandle;
            return std::memcmp(&a.draw, &b.draw, sizeof(a.draw)) < 0;
        }
    };

    void queue(MeshHandle handle, const Mat4& transform, const Mat4* lastTransform, const RenderMaterial& material,
               uint8_t drawClass);

    // THE FRAME'S OPAQUE BATCHES, made once (layOutOpaque) and drawn by each pass that wants them: their instances stand
    // in the instance ring from its start, and every pass reads the same ones.
    enum class DepthBy {
        PREPASS,   // the prepass wrote its depth, and it is lit where that is equal
        CUT_PASS,  // it has holes and is not in the prepass (grass, far leaves): its depth first, then lit the same way
        ITSELF     // lit and depth-tested in one go
    };
    struct OpaqueBatch {
        const GPUMesh* mesh;
        const DrawCall* first;   // its material and its bands, for all of it
        uint32_t offset, count;  // its instances
        DepthBy depth;
        uint32_t firstRun, runs; // what of the mesh is in view, in opaqueRuns; the same for every pass
        uint32_t indices;        // ...and how much that is
        bool cuts() const {
            return (first->material.flags & (RenderMaterial::FLAG_ALPHA_TEST | RenderMaterial::FLAG_LOD_BAND |
                                             RenderMaterial::FLAG_IMPOSTOR_VIEWS)) != 0;
        }
    };
    std::vector<OpaqueBatch> opaqueBatches;
    std::vector<IndexRun> opaqueRuns;
    // Whether a draw of `count` copies is of a mesh in groups that stay where their boxes are: one copy, that no wind moves
    static bool drawnInClusters(const GPUMesh& mesh, const RenderMaterial& material, uint32_t count) {
        static const bool off = std::getenv("RT_NO_CLUSTERS") != nullptr;   // the A/B: every mesh whole, as before
        return !off && count == 1 && !mesh.clusters.empty() &&
               !(material.flags & (RenderMaterial::FLAG_WIND | RenderMaterial::FLAG_IMPOSTOR_VIEWS));
    }
    uint32_t layOutOpaque(bool prepass, bool cutPass);   // returns how many instances it wrote
    void drawPrepass(const CameraUniforms& last, RenderStats& stats);

    // THE REFLECTION PROBES along the streets and in the camera's storey (reflect_probes.h), under the physical sky
    ReflectProbeSet<DrawCall> streetProbes;
    id<MTLRenderPipelineState> probeFacePipeline, probeFaceGroundPipeline, probeFaceWaterPipeline;
    id<MTLComputePipelineState> probeRelightPipeline, probePrefilterPipeline;
    id<MTLTexture> noReflectLight;            // (one texel, for the slot while there are none)
    id<MTLBuffer> streetProbeState;           // this frame's
    void createStreetProbes(id<MTLLibrary> library);
    void captureProbeFaces();
    void relightProbes(const ShadowUniforms& shadows);
    void bindStreetProbes(id<MTLRenderCommandEncoder> encoder) {
        [encoder setFragmentBuffer:streetProbeState offset:0 atIndex:18];
        [encoder setFragmentTexture:(streetProbes.light ?: noReflectLight) atIndex:26];
    }

    std::vector<DrawCall> opaqueDrawCalls;
    std::vector<DrawCall> transparentDrawCalls;
    static bool isPane(const DrawCall& dc) {
        return dc.material.opacity < 0.999f && (dc.material.flags & RenderMaterial::FLAG_ALPHA_FROM_MAP) == 0 &&
               dc.material.surface() != RenderMaterial::Surface::RainSheet;
    }
    std::vector<DrawCall> unseenPanes;   // glass out of the camera's view, for the sun through it alone
    std::vector<DrawCall> waterDrawCalls;     // the sea, pools, rivers and lakes: after the ground, before the glass
    std::vector<DrawCall> overlayDrawCalls;   // FLAG_OVERLAY gizmos, issued last

    // CDLOD terrain nodes (ADR-0036): drawn with the morph pipeline after opaque.
    struct TerrainDrawCall {
        MeshHandle meshHandle;
        RenderMaterial material;
        float morphStart;
        float morphEnd;
        bool inPrepass = false;
    };
    std::vector<TerrainDrawCall> terrainDrawCalls;

    // `scene_glb` (scene_capture.h): the frame's draws, before any of them is sorted or dropped
    SceneCapturer sceneCapture;
    void captureScene();

    void bindMaterialTextures(id<MTLRenderCommandEncoder> encoder, const RenderMaterial& mat);
    void drawBatch(id<MTLRenderCommandEncoder> encoder, const OpaqueBatch& batch);
    void drawTerrainNode(id<MTLRenderCommandEncoder> encoder, const TerrainDrawCall& node, const GPUMesh& mesh);

    // The level's baked ground maps (setTerrainNormalMap, setTerrainSurfaceMaps), and where they lie. Every lit
    // encoder binds them, whatever it draws: the lit fragment stages name their slots.
    UnderwaterParams underwater;   // this frame's (setLights), for the composite
    TextureHandle terrainNormalTex, terrainCoverTex, terrainMacroTex, terrainHorizonTex;
    GroundUniforms ground = {};
    void bindGroundMaps(id<MTLRenderCommandEncoder> encoder) {
        ground.detail = terrainDetail() ? 1.0f : 0.0f;
        [encoder setFragmentBytes:&ground length:sizeof(ground) atIndex:10];
        [encoder setFragmentTexture:textureOrWhite(terrainNormalTex) atIndex:12];
        [encoder setFragmentTexture:textureOrWhite(terrainCoverTex) atIndex:13];
        [encoder setFragmentTexture:textureOrWhite(terrainMacroTex) atIndex:14];
        [encoder setFragmentTexture:textureOrWhite(terrainHorizonTex) atIndex:21];
    }
    // The texture, or plain white where there is none: a slot a shader names is never left empty.
    id<MTLTexture> textureOrWhite(TextureHandle h) {
        if (!h.valid()) return defaultWhiteTexture;
        auto* t = textures.get(h);
        return t ? *t : defaultWhiteTexture;
    }

    Vec3 currentCameraPos;
    RenderStats lastStats;
    // Monotonic resource-creation counters (see RenderStats): the ledger diffs
    // them per frame, so a hitch can be attributed to "a mesh/texture was
    // created here" instead of guessed at.
    uint64_t meshUploadsTotal = 0;
    uint64_t textureUploadsTotal = 0;

    static void bakeProbes(Impl* impl, const std::vector<ReflectionProbe>& probes);
};

MetalRenderer::MetalRenderer() : impl(std::make_unique<Impl>()) {}
MetalRenderer::~MetalRenderer() { shutdown(); }

bool MetalRenderer::initialize(void* windowHandle, int width, int height) {
    // The handle is opaque (ADR-0001) and its concrete type is per-platform:
    // the GLFW runtime passes an NSWindow*, the Qt editor passes the NSView* of
    // its viewport widget, and visionOS passes the cp_layer_renderer_t handed
    // to it by the SwiftUI immersive space. Unwrapping it is the one place that
    // has to know which platform it is on; everything after this point does not.
#if TARGET_OS_VISION
    // The compositor already owns a device — never create a second one, or every
    // resource below would belong to the wrong GPU object.
    cp_layer_renderer_t layerRenderer = (__bridge cp_layer_renderer_t)windowHandle;
    if (!layerRenderer) return false;

    impl->device = cp_layer_renderer_get_device(layerRenderer);
    if (!impl->device) return false;
    impl->commandQueue = [impl->device newCommandQueue];

    auto compositorSurface = std::make_unique<CompositorSurface>();
    compositorSurface->layerRenderer = layerRenderer;
    if (!compositorSurface->startTracking()) {
        NSLog(@"[MetalRenderer] world tracking unavailable — cannot present");
        return false;
    }
    impl->xrAdapter = std::make_unique<CompositorXrBackend>();
    impl->xrAdapter->surface = compositorSurface.get();
    impl->surface = std::move(compositorSurface);
#else
    NSObject* handleObj = (__bridge NSObject*)windowHandle;
    NSWindow* nsWindow = nil;
    NSView* hostView = nil;
    if ([handleObj isKindOfClass:[NSWindow class]]) {
        nsWindow = (NSWindow*)handleObj;
        hostView = nsWindow.contentView;
    } else if ([handleObj isKindOfClass:[NSView class]]) {
        hostView = (NSView*)handleObj;
        nsWindow = hostView.window;   // may be nil before the host shows it
    } else {
        return false;
    }

    impl->device = MTLCreateSystemDefaultDevice();
    if (!impl->device) return false;

    impl->commandQueue = [impl->device newCommandQueue];

    auto layerSurface = std::make_unique<LayerSurface>();
    layerSurface->layer = [CAMetalLayer layer];
    layerSurface->layer.device = impl->device;
    layerSurface->layer.pixelFormat = MTLPixelFormatBGRA8Unorm;
    // framebufferOnly drawables can't be blitted from, and the bit is fixed at
    // init — but frame capture is no longer an env-armed special case: the
    // control channel's `shot` (ADR-0078) can ask for a dump at ANY frame.
    // Keep it relaxed on macOS; the cost is a lost display-optimization hint,
    // and these are dev tools whose screenshot path is a first-class workflow.
    impl->frameDumpPath = std::getenv("RT_FRAME_DUMP");
    layerSurface->layer.framebufferOnly = NO;
    layerSurface->layer.contentsScale =
        nsWindow ? nsWindow.backingScaleFactor : 2.0;   // retina default

    hostView.wantsLayer = YES;
    hostView.layer = layerSurface->layer;
    layerSurface->window = nsWindow;
    impl->surface = std::move(layerSurface);
#endif  // TARGET_OS_VISION

    // Debug knobs, read on EVERY platform. These lived in the macOS branch until
    // visionOS arrived, which silently made every headless debug view
    // unreachable there — exactly when they were most needed for diagnosing a
    // platform-specific rendering difference.
    //   1=AO 2=SSR 3=depth 4=normals 5=shadow 6=albedo 7=facing 8=cascades
    impl->frameDumpPath = std::getenv("RT_FRAME_DUMP");
    uiHidden = std::getenv("RT_HIDE_UI") != nullptr;
    if (const char* w = std::getenv("RT_WIREFRAME")) wireframe = std::atoi(w);
    if (const char* d = std::getenv("RT_DEBUG_VIEW")) debugView = std::atoi(d);
    // PER-PASS GATES, from the environment. These already existed as ImGui
    // checkboxes, which makes them useless to the headless perf harness — and
    // the harness is the only place a GPU cost can be attributed honestly,
    // because it pins the camera and samples a fixed sim-hour window.
    //
    // Turning one pass off and re-measuring the whole-frame GPU time is a
    // complete attribution with no counter-buffer plumbing: the delta IS that
    // pass's cost, at this viewpoint, on this frame's real workload.
    if (std::getenv("RT_NO_SSAO"))   ssaoEnabled = false;
    if (std::getenv("RT_NO_SSR"))    ssrEnabled = false;
    if (std::getenv("RT_NO_PROBES")) reflectionProbesEnabled = false;
    if (std::getenv("RT_NO_CLOUDS")) volumetricCloudsEnabled = false;
    if (const char* u = std::getenv("RT_UPSCALE")) {   // (the upscaler's preset at start: ADR-0664)
        const int m = upscaleModeFromName(u);
        if (m >= 0) upscaleMode = m;
    }
    // (Content-layer gates are parsed in RenderSystem, where the RenderLayer
    //  enum lives — the renderer treats hiddenLayers as an opaque mask.)

    // Load shaders. Runtime newLibraryWithSource has no include paths, so the
    // modules are concatenated in dependency order; #line directives keep
    // compile diagnostics pointing at the right file (ADR-0017 Phase 0).
    //
    // THE ORDER IS LOAD-BEARING. Concatenation is textual with no forward
    // declarations, so every module must follow the ones it calls into. This
    // list is therefore both the build order and the dependency documentation:
    // a mistake surfaces as a compile error naming the right file via #line.
    // Subsetting it is also how a backend drops effects it never runs (these
    // compile at runtime on every launch, so a headset build should not be
    // compiling SSR/DOF/lens).
    NSError* error = nil;
    NSArray<NSString*>* shaderFiles = @[
        @"shaders/metal/shader_types.h",   // GPU structs shared with C++
        @"shaders/metal/common.metal",     // layouts, Fresnel, noise primitives
        @"shaders/metal/gbuffer.metal",    // what the lit pass writes beside the colour

        // --- surface library --- (each material owns its albedo *and* relief;
        // surfaces.metal dispatches, so it comes last)
        @"shaders/metal/glsl_shared.metal",     // (what the shaders/vulkan files below need here)
        @"shaders/vulkan/surface_ids.glsl",     // the roads' surface ids
        @"shaders/vulkan/surfaces.glsl",        // brick, concrete … asphalt, the road's paint
        @"shaders/metal/hit_surfaces_open.metal",  // ...the same again, for what a ray hits
        @"shaders/vulkan/surfaces.glsl",
        @"shaders/metal/hit_surfaces_close.metal",
        @"shaders/metal/surface_road.metal",    // the road's relief
        @"shaders/vulkan/sea_waves.glsl",       // the sea's height
        @"shaders/vulkan/sea_caps.glsl",        // its wave trains and whitecaps
        @"shaders/metal/surface_water.metal",   // the sea, rivers and lakes
        @"shaders/metal/surface_terrain.metal",
        @"shaders/metal/surfaces.metal",        // applySurface + applySurfaceRelief

        // --- lighting ---
        @"shaders/vulkan/atmosphere_common.glsl",// the air: its tables, phases and the sky view's mapping
        @"shaders/vulkan/sky_common.glsl",       // the classic sky's horizon, warm only toward a low sun
        @"shaders/metal/sky_physical.metal",     // the physical sky, sampled
        @"shaders/metal/environment.metal",// sky/HDR providers, IBL precompute
        @"shaders/metal/sky_physical_bake.metal",// ...its pictures each frame, and the brightness count
        @"shaders/metal/posed.metal",      // a character seen close, moved to its pose
        @"shaders/metal/crowd.metal",      // people placed, posed and drawn on the GPU
        @"shaders/metal/shadows.metal",    // shadow pass + PCF lookup
        @"shaders/metal/lighting_env.metal",     // IBL sampling + reflection probes
        @"shaders/metal/lamp_slots.metal",       // what the lamps' shadow mask holds: a struct opened,
        @"shaders/vulkan/lamp_shadows.glsl",     // ...filled
        @"shaders/metal/lamp_slots_close.metal", // ...and closed
        @"shaders/metal/lighting_brdf.metal",    // GGX terms, the lamps' lists + evaluateLighting
        @"shaders/metal/cluster_bin.metal",      // ...and the lists made (needs its clusterSliceOf)
        @"shaders/metal/gi_probes.metal",        // the light probes, read
        @"shaders/metal/reflect_probes.metal",   // the reflection probes, read
        @"shaders/metal/rain_open.metal",        // the rain: opens a struct whose functions rain.glsl's become
        @"shaders/vulkan/rain.glsl",             // ...streaks, veil, rings, the light on a drop
        @"shaders/metal/rain.metal",             // ...the rain map read, wet ground, puddles; closes it
        @"shaders/metal/material_features.metal",// triplanar, variation, top layer, bark blend
        @"shaders/metal/impostor_views.metal",   // far trees from their baked views
        @"shaders/metal/glass.metal",            // panes (after lighting_brdf: distanceAttenuation)
        @"shaders/vulkan/occlusion_common.glsl", // how much of the light from all round a corner keeps
        @"shaders/metal/lighting_surface.metal", // shadeSurface (needs surfaces.metal)
        @"shaders/metal/lighting_entry.metal",   // vertex/fragment entry points
        @"shaders/metal/lighting_prepass.metal", // the depth prepass (needs the entry points' vertex stages)

        // --- post stack --- (post_common first: SSR, AO *and* composite use it)
        @"shaders/metal/post_common.metal",   // unproject, linearize, bilateral
        @"shaders/metal/lamp_shadow.metal",   // the lamps' shadows, by rays
        @"shaders/metal/post_ssr.metal",      // the screen-space reflections
        @"shaders/metal/post_ao.metal",       // the ambient occlusion, its blur and its history
        @"shaders/vulkan/taa_common.glsl",    // the camera's own motion at a pixel
        @"shaders/metal/post_upscale.metal",  // what MetalFX is given
        @"shaders/metal/post_bloom.metal",    // the bright pass and its blur
        @"shaders/vulkan/lens_flare.glsl",    // what the camera's glass makes of the sun
        @"shaders/vulkan/local_exposure.glsl",  // bright parts of the picture down, dark parts up
        @"shaders/metal/local_exposure.metal",  // ...by a small grid of it
        @"shaders/metal/post_composite.metal",// tone map + grade → drawable
        @"shaders/metal/reflect_probes_relight.metal",  // the reflection probes, lit
        @"shaders/metal/ray_hit.metal",       // what a ray meets, shaded
        @"shaders/metal/gi_update.metal",    // the light probes, gathered by rays
        @"shaders/metal/probes_shown.metal", // ...and drawn, a disc each
        @"shaders/metal/window.metal",       // the real room in the viewer's own panes
        @"shaders/metal/ray_reflect.metal",   // the reflections near the camera, by rays
        @"shaders/metal/post_lens.metal",     // DOF gather + distortion/CA/vignette
        @"shaders/metal/ui.metal",            // the game's UI, over the finished picture
        @"shaders/metal/occlusion_depth.metal",// the depth the CPU culls against

        @"shaders/metal/atmosphere.metal", // planetary atmosphere glow (P3) + sky LUTs
        // --- the volumetric clouds: Vulkan's march, inside a struct the file before it opens and the next one closes ---
        @"shaders/metal/clouds_open.metal",
        @"shaders/vulkan/clouds_march.glsl",
        @"shaders/metal/clouds.metal",        // ...and the passes: march, history, composite
    ];
    NSMutableString* shaderSource = [NSMutableString string];
    for (NSString* path in shaderFiles) {
        // Resolve through the asset root so the same list works from the repo
        // root (root unset -> identity) and from inside an app bundle, whose
        // working directory is not the repo. See engine/asset_root.h.
        NSString* resolved = [NSString
            stringWithUTF8String:engine::assetPath([path UTF8String]).c_str()];
        NSString* chunk = [NSString stringWithContentsOfFile:resolved
                                                    encoding:NSUTF8StringEncoding
                                                       error:&error];
        if (!chunk) {
            NSLog(@"Failed to load shader %@: %@", resolved, error);
            return false;
        }
        [shaderSource appendFormat:@"#line 1 \"%@\"\n%@\n",
                                   [path lastPathComponent], chunk];
    }

    MTLCompileOptions* options = [[MTLCompileOptions alloc] init];
    options.preserveInvariance = YES;   // (honours [[invariant]]: the foliage's depth-EQUAL lit pass)
    id<MTLLibrary> library = [impl->device newLibraryWithSource:shaderSource
                                                        options:options
                                                          error:&error];
    if (!library) {
        NSLog(@"Shader compile error: %@", error);
        return false;
    }

    id<MTLFunction> vertexFunc = [library newFunctionWithName:@"vertexMain"];
    id<MTLFunction> fragmentFunc = [library newFunctionWithName:@"fragmentMain"];
    id<MTLFunction> vertexInstancedFunc = [library newFunctionWithName:@"vertexMainInstanced"];
    id<MTLFunction> fragmentInstancedFunc = [library newFunctionWithName:@"fragmentMainInstanced"];

    // Opaque pipeline (MRT: color + view-space normals)
    MTLRenderPipelineDescriptor* pipelineDesc = [[MTLRenderPipelineDescriptor alloc] init];
    pipelineDesc.vertexFunction = vertexFunc;
    pipelineDesc.fragmentFunction = fragmentFunc;
    pipelineDesc.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
    pipelineDesc.colorAttachments[1].pixelFormat = GBUFFER_FORMAT;
    pipelineDesc.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;

    impl->opaquePipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc
                                                                        error:&error];
    if (!impl->opaquePipeline) {
        NSLog(@"Pipeline error: %@", error);
        return false;
    }

    // CDLOD terrain pipeline (ADR-0036): the morph vertex shader feeding the shared
    // lit fragment, same MRT/depth as opaque (drawn in the opaque pass). Optional —
    // a missing function just disables CDLOD draws (drawTerrain no-ops).
    id<MTLFunction> terrainVertexFunc = [library newFunctionWithName:@"terrainVertexMain"];
    if (terrainVertexFunc) {
        pipelineDesc.vertexFunction = terrainVertexFunc;
        pipelineDesc.fragmentFunction = fragmentFunc;
        impl->terrainPipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc
                                                                             error:&error];
        if (!impl->terrainPipeline) NSLog(@"Terrain pipeline error: %@", error);
        pipelineDesc.vertexFunction = vertexFunc;   // restore for the pipelines below
    }

    // Opaque instanced pipeline
    pipelineDesc.vertexFunction = vertexInstancedFunc;
    pipelineDesc.fragmentFunction = fragmentInstancedFunc;
    impl->opaqueInstancedPipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc
                                                                                 error:&error];
    if (!impl->opaqueInstancedPipeline) {
        NSLog(@"Instanced pipeline error: %@", error);
        return false;
    }

    // The lit pass over a depth that is already there: the same vertex stages (so the Equal test is exact), and a
    // fragment stage that tests before it shades. And depth alone, for the holed things the prepass leaves out.
    {
        pipelineDesc.fragmentFunction = [library newFunctionWithName:@"fragmentMainInstancedPrepassed"];
        impl->litInstancedPipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc error:&error];
        if (!impl->litInstancedPipeline) NSLog(@"Prepassed lit pipeline error: %@", error);

        pipelineDesc.fragmentFunction = [library newFunctionWithName:@"fragmentFoliageDepthInstanced"];
        pipelineDesc.colorAttachments[0].writeMask = MTLColorWriteMaskNone;
        pipelineDesc.colorAttachments[1].writeMask = MTLColorWriteMaskNone;
        impl->foliageDepthPipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc error:&error];
        if (!impl->foliageDepthPipeline) NSLog(@"Foliage depth pipeline error: %@", error);
        pipelineDesc.colorAttachments[0].writeMask = MTLColorWriteMaskAll;
        pipelineDesc.colorAttachments[1].writeMask = MTLColorWriteMaskAll;

        pipelineDesc.vertexFunction = terrainVertexFunc;
        pipelineDesc.fragmentFunction = [library newFunctionWithName:@"fragmentMainPrepassed"];
        impl->litTerrainPipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc error:&error];
        if (!impl->litTerrainPipeline) NSLog(@"Prepassed terrain pipeline error: %@", error);
    }

    // THE DEPTH PREPASS (ADR-0651, lighting_prepass.metal): depth, the surface's normal, and its motion on the screen.
    // Any of its pipelines missing: no prepass, and no ambient occlusion, which reads it.
    {
        const auto prepassPipeline = [&](NSString* vertexStage, NSString* fragmentStage) {
            MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
            d.vertexFunction = [library newFunctionWithName:vertexStage];
            d.fragmentFunction = [library newFunctionWithName:fragmentStage];
            d.colorAttachments[0].pixelFormat = GBUFFER_FORMAT;
            d.colorAttachments[1].pixelFormat = MTLPixelFormatRG16Float;
            d.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
            NSError* why = nil;
            id<MTLRenderPipelineState> made = [impl->device newRenderPipelineStateWithDescriptor:d error:&why];
            if (!made) NSLog(@"Depth prepass pipeline error (%@): %@", vertexStage, why);
            return made;
        };
        impl->prepassSolidPipeline = prepassPipeline(@"prepassVertexInstanced", @"fragmentPrepass");
        impl->prepassCutPipeline = prepassPipeline(@"prepassVertexInstanced", @"fragmentPrepassCut");
        impl->prepassTerrainPipeline = prepassPipeline(@"prepassVertexTerrain", @"fragmentPrepass");
    }

    // What MetalFX is given (post_upscale.metal)
    if (id<MTLFunction> inputs = [library newFunctionWithName:@"upscaleInputs"]) {
        impl->upscaleInputsPipeline = [impl->device newComputePipelineStateWithFunction:inputs error:&error];
        if (!impl->upscaleInputsPipeline) NSLog(@"Upscaler inputs pipeline error: %@", error);
    }
#if TARGET_OS_OSX
    impl->scalerWorks = impl->upscaleInputsPipeline && [MTLFXTemporalScalerDescriptor supportsDevice:impl->device];
    if (!impl->scalerWorks)
        NSLog(@"[upscale] no MetalFX on this GPU: the scene is drawn at the window's size, with no anti-aliasing");
#endif

    // The light probes shown (`overlay probes`): solid discs, with a normal, as a surface has
    pipelineDesc.vertexFunction = [library newFunctionWithName:@"vertexProbes"];
    pipelineDesc.fragmentFunction = [library newFunctionWithName:@"fragmentProbes"];
    impl->probesShownPipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc error:&error];
    if (!impl->probesShownPipeline) NSLog(@"Probes overlay pipeline error: %@", error);

    // Transparent pipeline (alpha blending)
    pipelineDesc.vertexFunction = vertexFunc;
    pipelineDesc.fragmentFunction = fragmentFunc;
    pipelineDesc.colorAttachments[0].blendingEnabled = YES;
    pipelineDesc.colorAttachments[0].sourceRGBBlendFactor = MTLBlendFactorSourceAlpha;
    pipelineDesc.colorAttachments[0].destinationRGBBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
    // THE REACTIVE MASK (ADR-0663), in the picture's alpha: the opaque scene and the sky write 1, and each layer of glass
    // or particles over it multiplies it by (1 - its own alpha), so 1 - alpha is how much of a pixel is something the
    // upscaler's history cannot follow
    pipelineDesc.colorAttachments[0].sourceAlphaBlendFactor = MTLBlendFactorZero;
    pipelineDesc.colorAttachments[0].destinationAlphaBlendFactor = MTLBlendFactorOneMinusSourceAlpha;

    // (a pane writes no normal, as it writes no depth: the occlusion and the reflections are the surface's behind it)
    pipelineDesc.colorAttachments[1].writeMask = MTLColorWriteMaskNone;
    impl->transparentPipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc
                                                                             error:&error];

    // Water: the same blend through its own vertex stage, and its normal with its depth. It marks the reactive mask by a
    // fixed share (the blend colour's alpha, WATER_REACTIVE), not its own alpha: its waves move with no motion written,
    // but a near-opaque sea would otherwise lose all its history and shimmer.
    pipelineDesc.colorAttachments[1].writeMask = MTLColorWriteMaskAll;
    pipelineDesc.colorAttachments[0].destinationAlphaBlendFactor = MTLBlendFactorOneMinusBlendAlpha;
    pipelineDesc.vertexFunction = [library newFunctionWithName:@"vertexWater"];
    impl->waterPipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc error:&error];
    if (!impl->waterPipeline) {
        NSLog(@"Water pipeline error: %@", error);
        return false;
    }
    pipelineDesc.colorAttachments[0].destinationAlphaBlendFactor = MTLBlendFactorOneMinusSourceAlpha;

    // Transparent instanced pipeline
    pipelineDesc.colorAttachments[1].writeMask = MTLColorWriteMaskNone;
    pipelineDesc.vertexFunction = vertexInstancedFunc;
    pipelineDesc.fragmentFunction = fragmentInstancedFunc;
    impl->transparentInstancedPipeline = [impl->device newRenderPipelineStateWithDescriptor:pipelineDesc
                                                                                      error:&error];
    // The viewer's own panes, for the rays (window.metal): which way each faces, and how deep it lies
    {
        MTLRenderPipelineDescriptor* window = [[MTLRenderPipelineDescriptor alloc] init];
        window.colorAttachments[0].pixelFormat = GBUFFER_FORMAT;
        window.colorAttachments[1].pixelFormat = MTLPixelFormatR32Float;
        window.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        window.vertexFunction = vertexFunc;
        window.fragmentFunction = [library newFunctionWithName:@"fragmentWindow"];
        impl->windowPipeline = [impl->device newRenderPipelineStateWithDescriptor:window error:&error];
        window.vertexFunction = vertexInstancedFunc;
        window.fragmentFunction = [library newFunctionWithName:@"fragmentWindowInstanced"];
        impl->windowInstancedPipeline = [impl->device newRenderPipelineStateWithDescriptor:window error:&error];
        if (!impl->windowPipeline || !impl->windowInstancedPipeline) NSLog(@"Window pipeline error: %@", error);
    }

    // Skybox pipeline
    {
        id<MTLFunction> skyVert = [library newFunctionWithName:@"vertexSkybox"];
        id<MTLFunction> skyFrag = [library newFunctionWithName:@"fragmentSkybox"];
        MTLRenderPipelineDescriptor* skyDesc = [[MTLRenderPipelineDescriptor alloc] init];
        skyDesc.vertexFunction = skyVert;
        skyDesc.fragmentFunction = skyFrag;
        skyDesc.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
        skyDesc.colorAttachments[1].pixelFormat = GBUFFER_FORMAT;
        skyDesc.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        impl->skyboxPipeline = [impl->device newRenderPipelineStateWithDescriptor:skyDesc
                                                                            error:&error];
        if (!impl->skyboxPipeline) NSLog(@"Skybox pipeline error: %@", error);

        MTLDepthStencilDescriptor* skyDepthDesc = [[MTLDepthStencilDescriptor alloc] init];
        skyDepthDesc.depthCompareFunction = MTLCompareFunctionAlways;
        skyDepthDesc.depthWriteEnabled = NO;
        impl->skyboxDepthState = [impl->device newDepthStencilStateWithDescriptor:skyDepthDesc];

        // Equirect → cubemap bake pipeline: vertexSkybox + a raw-radiance frag,
        // single color attachment, no depth/normal MRT (renders to one cube face).
        id<MTLFunction> bakeFrag = [library newFunctionWithName:@"fragmentEquirectBake"];
        if (bakeFrag) {
            MTLRenderPipelineDescriptor* bakeDesc = [[MTLRenderPipelineDescriptor alloc] init];
            bakeDesc.vertexFunction = skyVert;
            bakeDesc.fragmentFunction = bakeFrag;
            bakeDesc.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
            impl->equirectBakePipeline = [impl->device newRenderPipelineStateWithDescriptor:bakeDesc
                                                                                      error:&error];
            if (!impl->equirectBakePipeline) NSLog(@"Equirect bake pipeline error: %@", error);
        }
    }

    // Composite pipeline (fullscreen triangle, reads HDR scene texture, writes to drawable)
    {
        id<MTLFunction> compVert = [library newFunctionWithName:@"vertexComposite"];
        id<MTLFunction> compFrag = [library newFunctionWithName:@"fragmentComposite"];
        MTLRenderPipelineDescriptor* compDesc = [[MTLRenderPipelineDescriptor alloc] init];
        compDesc.vertexFunction = compVert;
        compDesc.fragmentFunction = compFrag;
        compDesc.colorAttachments[0].pixelFormat = impl->surface->colorPixelFormat();
        // No depth attachment for the composite pass
        impl->compositePipeline = [impl->device newRenderPipelineStateWithDescriptor:compDesc
                                                                               error:&error];
        if (!impl->compositePipeline) NSLog(@"Composite pipeline error: %@", error);
    }

    // XR depth-carry pipeline: depth-only, no color attachments. Replaces the
    // plain depth blit into the compositor drawable so the far background can
    // be clamped to a finite plane (endFrame has the full story).
    {
        id<MTLFunction> dcVert = [library newFunctionWithName:@"vertexComposite"];
        id<MTLFunction> dcFrag = [library newFunctionWithName:@"fragmentDepthCarry"];
        if (dcVert && dcFrag) {
            MTLRenderPipelineDescriptor* dcDesc = [[MTLRenderPipelineDescriptor alloc] init];
            dcDesc.vertexFunction = dcVert;
            dcDesc.fragmentFunction = dcFrag;
            dcDesc.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
            impl->depthCarryPipeline =
                [impl->device newRenderPipelineStateWithDescriptor:dcDesc error:&error];
            if (!impl->depthCarryPipeline)
                NSLog(@"Depth-carry pipeline error: %@", error);
            MTLDepthStencilDescriptor* dcDepth = [[MTLDepthStencilDescriptor alloc] init];
            dcDepth.depthCompareFunction = MTLCompareFunctionAlways;
            dcDepth.depthWriteEnabled = YES;
            impl->depthCarryDepthState =
                [impl->device newDepthStencilStateWithDescriptor:dcDepth];
        }
    }

    // Atmosphere-glow pipeline (procedural-planet-plan P3): a fullscreen triangle
    // that raymarches the atmosphere shell and ADDITIVELY blends the in-scattered
    // light over the HDR scene target (One+One), so the limb halo blooms in post.
    // No depth attachment — it draws everywhere the shell is hit.
    {
        id<MTLFunction> atmVert = [library newFunctionWithName:@"vertexAtmosphere"];
        id<MTLFunction> atmFrag = [library newFunctionWithName:@"fragmentAtmosphereGlow"];
        MTLRenderPipelineDescriptor* atmDesc = [[MTLRenderPipelineDescriptor alloc] init];
        atmDesc.vertexFunction = atmVert;
        atmDesc.fragmentFunction = atmFrag;
        atmDesc.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;   // the HDR scene
        atmDesc.colorAttachments[0].blendingEnabled = YES;
        atmDesc.colorAttachments[0].rgbBlendOperation = MTLBlendOperationAdd;
        atmDesc.colorAttachments[0].alphaBlendOperation = MTLBlendOperationAdd;
        atmDesc.colorAttachments[0].sourceRGBBlendFactor = MTLBlendFactorOne;
        atmDesc.colorAttachments[0].destinationRGBBlendFactor = MTLBlendFactorOne;
        atmDesc.colorAttachments[0].sourceAlphaBlendFactor = MTLBlendFactorZero;
        atmDesc.colorAttachments[0].destinationAlphaBlendFactor = MTLBlendFactorOne;
        impl->atmospherePipeline = [impl->device newRenderPipelineStateWithDescriptor:atmDesc
                                                                                error:&error];
        if (!impl->atmospherePipeline) NSLog(@"Atmosphere pipeline error: %@", error);
    }

    // Scattering-sky pipelines (cinematic-sky phase): the two LUT compute
    // kernels, plus the sky->cube bake (vertexSkybox reconstruction + LUT
    // sample) that feeds the shared HDR-cube machinery. Missing functions just
    // leave the scattering opt-in inert (logged), like every optional pass.
    {
        id<MTLFunction> transFunc = [library newFunctionWithName:@"skyTransmittanceLut"];
        if (transFunc) {
            impl->skyTransmittancePipeline =
                [impl->device newComputePipelineStateWithFunction:transFunc error:&error];
            if (!impl->skyTransmittancePipeline)
                NSLog(@"Sky transmittance pipeline error: %@", error);
        }
        id<MTLFunction> skyViewFunc = [library newFunctionWithName:@"skyViewLut"];
        if (skyViewFunc) {
            impl->skyViewPipeline =
                [impl->device newComputePipelineStateWithFunction:skyViewFunc error:&error];
            if (!impl->skyViewPipeline) NSLog(@"Sky-view pipeline error: %@", error);
        }
        id<MTLFunction> skyVert = [library newFunctionWithName:@"vertexSkybox"];
        id<MTLFunction> skyBakeFrag = [library newFunctionWithName:@"fragmentScatteringSkyBake"];
        if (skyVert && skyBakeFrag) {
            MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
            d.vertexFunction = skyVert;
            d.fragmentFunction = skyBakeFrag;
            d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
            impl->skyCubeBakePipeline =
                [impl->device newRenderPipelineStateWithDescriptor:d error:&error];
            if (!impl->skyCubeBakePipeline) NSLog(@"Sky cube bake pipeline error: %@", error);
        }
    }

    impl->createPhysicalSky(library);
    impl->createOcclusion(library);
    impl->createClusters(library);
    impl->createCrowd(library);
    impl->createPosed(library);
    impl->createRain(library);

    // Volumetric cloud pipelines (cinematic-sky phase): the half-res march and
    // its full-res composite onto the HDR scene. The composite blends
    // dest * transmittance + scattered via One + SourceAlpha.
    {
        id<MTLFunction> cloudVert = [library newFunctionWithName:@"vertexClouds"];
        id<MTLFunction> cloudFrag = [library newFunctionWithName:@"fragmentClouds"];
        if (cloudVert && cloudFrag) {
            MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
            d.vertexFunction = cloudVert;
            d.fragmentFunction = cloudFrag;
            d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
            d.colorAttachments[1].pixelFormat = MTLPixelFormatR32Float;
            impl->cloudPipeline = [impl->device newRenderPipelineStateWithDescriptor:d
                                                                               error:&error];
            if (!impl->cloudPipeline) NSLog(@"Cloud pipeline error: %@", error);
        }
        id<MTLFunction> cloudResolveFrag = [library newFunctionWithName:@"fragmentCloudsResolve"];
        if (cloudVert && cloudResolveFrag) {
            MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
            d.vertexFunction = cloudVert;
            d.fragmentFunction = cloudResolveFrag;
            d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
            impl->cloudResolvePipeline = [impl->device newRenderPipelineStateWithDescriptor:d error:&error];
            if (!impl->cloudResolvePipeline) NSLog(@"Cloud history pipeline error: %@", error);
        }
        id<MTLFunction> cloudCompFrag = [library newFunctionWithName:@"fragmentCloudComposite"];
        if (cloudVert && cloudCompFrag) {
            MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
            d.vertexFunction = cloudVert;
            d.fragmentFunction = cloudCompFrag;
            d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
            d.colorAttachments[0].blendingEnabled = YES;
            d.colorAttachments[0].rgbBlendOperation = MTLBlendOperationAdd;
            d.colorAttachments[0].alphaBlendOperation = MTLBlendOperationAdd;
            d.colorAttachments[0].sourceRGBBlendFactor = MTLBlendFactorOne;
            d.colorAttachments[0].destinationRGBBlendFactor = MTLBlendFactorSourceAlpha;
            d.colorAttachments[0].sourceAlphaBlendFactor = MTLBlendFactorZero;
            d.colorAttachments[0].destinationAlphaBlendFactor = MTLBlendFactorOne;
            impl->cloudCompositePipeline =
                [impl->device newRenderPipelineStateWithDescriptor:d error:&error];
            if (!impl->cloudCompositePipeline) NSLog(@"Cloud composite pipeline error: %@", error);
        }
        // Perlin-Worley 3D noise set the march samples (cloud_noise.h). The
        // bake is deterministic and disk-cached (cache/clouds/), so only the
        // very first run on a machine pays the few-hundred-ms CPU cost.
        if (impl->cloudPipeline) {
            cloudnoise::NoiseSet nz = cloudnoise::generateOrLoad();
            auto make3D = [&](int n, const std::vector<uint8_t>& bytes) {
                MTLTextureDescriptor* d = [[MTLTextureDescriptor alloc] init];
                d.textureType = MTLTextureType3D;
                d.pixelFormat = MTLPixelFormatRGBA8Unorm;
                d.width = d.height = d.depth = (NSUInteger)n;
                d.usage = MTLTextureUsageShaderRead;
                id<MTLTexture> t = [impl->device newTextureWithDescriptor:d];
                [t replaceRegion:MTLRegionMake3D(0, 0, 0, n, n, n)
                     mipmapLevel:0
                           slice:0
                       withBytes:bytes.data()
                     bytesPerRow:(NSUInteger)n * 4
                   bytesPerImage:(NSUInteger)n * n * 4];
                return t;
            };
            impl->cloudBaseNoise = make3D(nz.baseSize, nz.base);
            impl->cloudDetailNoise = make3D(nz.detailSize, nz.detail);
            const NSUInteger n = static_cast<NSUInteger>(nz.weatherSize);
            MTLTextureDescriptor* weather = [MTLTextureDescriptor
                texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:n height:n mipmapped:NO];
            weather.usage = MTLTextureUsageShaderRead;
            const std::vector<uint8_t> high = cloudnoise::highClouds();
            impl->cloudHighPatterns = impl->mippedRgba8(high.data(), cloudnoise::kHighSize, cloudnoise::kHighSize);
            impl->cloudWeatherNoise = [impl->device newTextureWithDescriptor:weather];
            [impl->cloudWeatherNoise replaceRegion:MTLRegionMake2D(0, 0, n, n)
                                       mipmapLevel:0
                                         withBytes:nz.weather.data()
                                       bytesPerRow:n * 4];
        }
    }

    // Lens-warp pipeline (virtual-camera plan Phase 4): fullscreen resample of
    // the composited LDR image (distortion + CA + vignette), writes the drawable.
    {
        id<MTLFunction> lensVert = [library newFunctionWithName:@"vertexComposite"];
        id<MTLFunction> lensFrag = [library newFunctionWithName:@"fragmentLensWarp"];
        if (lensVert && lensFrag) {
            MTLRenderPipelineDescriptor* lensDesc = [[MTLRenderPipelineDescriptor alloc] init];
            lensDesc.vertexFunction = lensVert;
            lensDesc.fragmentFunction = lensFrag;
            lensDesc.colorAttachments[0].pixelFormat = impl->surface->colorPixelFormat();
            // No depth attachment, same as the composite pass
            impl->lensWarpPipeline = [impl->device newRenderPipelineStateWithDescriptor:lensDesc
                                                                                   error:&error];
            if (!impl->lensWarpPipeline) NSLog(@"Lens warp pipeline error: %@", error);
        }
    }

    impl->createUi(library);
    impl->createSunGlass(library);
    impl->createStreetProbes(library);
    impl->createRays(library);

    // Linear clamp sampler (for post-processing texture reads)
    {
        MTLSamplerDescriptor* sampDesc = [[MTLSamplerDescriptor alloc] init];
        sampDesc.minFilter = MTLSamplerMinMagFilterLinear;
        sampDesc.magFilter = MTLSamplerMinMagFilterLinear;
        sampDesc.sAddressMode = MTLSamplerAddressModeClampToEdge;
        sampDesc.tAddressMode = MTLSamplerAddressModeClampToEdge;
        impl->linearClampSampler = [impl->device newSamplerStateWithDescriptor:sampDesc];
    }

    // Mip-filtering clamp sampler for IBL level() lookups (prefiltered env,
    // probe roughness mips). Without a mip filter, level() clamps to mip 0 —
    // which is why probe roughness blur silently never worked.
    {
        MTLSamplerDescriptor* sampDesc = [[MTLSamplerDescriptor alloc] init];
        sampDesc.minFilter = MTLSamplerMinMagFilterLinear;
        sampDesc.magFilter = MTLSamplerMinMagFilterLinear;
        sampDesc.mipFilter = MTLSamplerMipFilterLinear;
        sampDesc.sAddressMode = MTLSamplerAddressModeClampToEdge;
        sampDesc.tAddressMode = MTLSamplerAddressModeClampToEdge;
        impl->mipClampSampler = [impl->device newSamplerStateWithDescriptor:sampDesc];
    }

    // Equirectangular environment sampler: wrap horizontally (longitude is
    // periodic), clamp vertically (poles), linear filtering (ADR-0016).
    {
        MTLSamplerDescriptor* sampDesc = [[MTLSamplerDescriptor alloc] init];
        sampDesc.minFilter = MTLSamplerMinMagFilterLinear;
        sampDesc.magFilter = MTLSamplerMinMagFilterLinear;
        sampDesc.sAddressMode = MTLSamplerAddressModeRepeat;
        sampDesc.tAddressMode = MTLSamplerAddressModeClampToEdge;
        impl->equirectSampler = [impl->device newSamplerStateWithDescriptor:sampDesc];
    }

    // 1x1 white default texture (bound when no material texture is set)
    {
        MTLTextureDescriptor* desc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                                         width:1 height:1 mipmapped:NO];
        desc.usage = MTLTextureUsageShaderRead;
        impl->defaultWhiteTexture = [impl->device newTextureWithDescriptor:desc];
        uint8_t white[] = {255, 255, 255, 255};
        [impl->defaultWhiteTexture replaceRegion:MTLRegionMake2D(0, 0, 1, 1)
                                     mipmapLevel:0
                                       withBytes:white
                                     bytesPerRow:4];
    }

    // Compute pipelines for IBL (reflection probes)
    {
        id<MTLFunction> brdfFunc = [library newFunctionWithName:@"integrateBRDF"];
        if (brdfFunc) {
            impl->brdfLUTPipeline = [impl->device newComputePipelineStateWithFunction:brdfFunc
                                                                                error:&error];
            if (!impl->brdfLUTPipeline) NSLog(@"BRDF LUT pipeline error: %@", error);
        }
        id<MTLFunction> prefilterFunc = [library newFunctionWithName:@"prefilterEnvMap"];
        if (prefilterFunc) {
            impl->prefilterPipeline = [impl->device newComputePipelineStateWithFunction:prefilterFunc
                                                                                  error:&error];
            if (!impl->prefilterPipeline) NSLog(@"Prefilter pipeline error: %@", error);
        }
        id<MTLFunction> irradianceFunc = [library newFunctionWithName:@"convolveIrradiance"];
        if (irradianceFunc) {
            impl->irradiancePipeline = [impl->device newComputePipelineStateWithFunction:irradianceFunc
                                                                                   error:&error];
            if (!impl->irradiancePipeline) NSLog(@"Irradiance pipeline error: %@", error);
        }
        id<MTLFunction> validateFunc = [library newFunctionWithName:@"sampleCubeForValidation"];
        if (validateFunc) {
            impl->cubeValidatePipeline = [impl->device newComputePipelineStateWithFunction:validateFunc
                                                                                     error:&error];
            if (!impl->cubeValidatePipeline) NSLog(@"Cube validation pipeline error: %@", error);
        }
        id<MTLFunction> skyVertForDebug = [library newFunctionWithName:@"vertexSkybox"];
        id<MTLFunction> dirDebugFunc = [library newFunctionWithName:@"fragmentDirectionDebug"];
        if (skyVertForDebug && dirDebugFunc) {
            MTLRenderPipelineDescriptor* dd = [[MTLRenderPipelineDescriptor alloc] init];
            dd.vertexFunction = skyVertForDebug;
            dd.fragmentFunction = dirDebugFunc;
            dd.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
            impl->dirDebugPipeline = [impl->device newRenderPipelineStateWithDescriptor:dd
                                                                                  error:&error];
            if (!impl->dirDebugPipeline) NSLog(@"Direction debug pipeline error: %@", error);
        }
    }

    // SSR compute pipelines
    {
        id<MTLFunction> ssrFunc = [library newFunctionWithName:@"ssrRayMarch"];
        if (ssrFunc) {
            impl->ssrPipeline = [impl->device newComputePipelineStateWithFunction:ssrFunc
                                                                            error:&error];
            if (!impl->ssrPipeline) NSLog(@"SSR pipeline error: %@", error);
        }
    }

    // SSAO compute pipelines
    {
        id<MTLFunction> aoFunc = [library newFunctionWithName:@"gtaoCompute"];
        if (aoFunc) {
            impl->aoPipeline = [impl->device newComputePipelineStateWithFunction:aoFunc
                                                                           error:&error];
            if (!impl->aoPipeline) NSLog(@"GTAO pipeline error: %@", error);
        }
        id<MTLFunction> aoBlurFunc = [library newFunctionWithName:@"aoBlur"];
        if (aoBlurFunc) {
            impl->aoBlurPipeline = [impl->device newComputePipelineStateWithFunction:aoBlurFunc error:&error];
            if (!impl->aoBlurPipeline) NSLog(@"AO blur pipeline error: %@", error);
        }
        id<MTLFunction> aoTemporalFunc = [library newFunctionWithName:@"aoTemporal"];
        if (aoTemporalFunc) {
            impl->aoTemporalPipeline = [impl->device newComputePipelineStateWithFunction:aoTemporalFunc
                                                                                  error:&error];
            if (!impl->aoTemporalPipeline) NSLog(@"AO temporal pipeline error: %@", error);
        }
    }

    // Bloom compute pipelines
    {
        id<MTLFunction> brightFunc = [library newFunctionWithName:@"bloomBright"];
        if (brightFunc) {
            impl->bloomBrightPipeline = [impl->device newComputePipelineStateWithFunction:brightFunc error:&error];
            if (!impl->bloomBrightPipeline) NSLog(@"Bloom bright pass pipeline error: %@", error);
        }
        id<MTLFunction> bloomBlurFunc = [library newFunctionWithName:@"bloomBlur"];
        if (bloomBlurFunc) {
            impl->bloomBlurPipeline = [impl->device newComputePipelineStateWithFunction:bloomBlurFunc error:&error];
            if (!impl->bloomBlurPipeline) NSLog(@"Bloom blur pipeline error: %@", error);
        }
    }

    // DOF gather compute pipeline (virtual-camera plan Phase 4)
    {
        id<MTLFunction> dofFunc = [library newFunctionWithName:@"dofGather"];
        if (dofFunc) {
            impl->dofPipeline = [impl->device newComputePipelineStateWithFunction:dofFunc
                                                                            error:&error];
            if (!impl->dofPipeline) NSLog(@"DOF pipeline error: %@", error);
        }
    }

    // Generate BRDF integration LUT (one-time, 256×256)
    {
        MTLTextureDescriptor* brdfDesc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRG16Float
                                         width:256
                                        height:256
                                     mipmapped:NO];
        brdfDesc.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        brdfDesc.storageMode = MTLStorageModePrivate;
        impl->brdfLUT = [impl->device newTextureWithDescriptor:brdfDesc];

        if (impl->brdfLUTPipeline) {
            id<MTLCommandBuffer> cmdBuf = [impl->commandQueue commandBuffer];
            id<MTLComputeCommandEncoder> enc = [cmdBuf computeCommandEncoder];
            [enc setComputePipelineState:impl->brdfLUTPipeline];
            [enc setTexture:impl->brdfLUT atIndex:0];
            MTLSize grid = MTLSizeMake(256, 256, 1);   // threads, not threadgroups
            MTLSize group = MTLSizeMake(16, 16, 1);
            [enc dispatchThreadgroups:threadgroupsCovering(grid, group)
                threadsPerThreadgroup:group];
            [enc endEncoding];
            [cmdBuf commit];
            [cmdBuf waitUntilCompleted];
        }
    }

    // Probe buffer (GPU-side probe metadata)
    impl->probeBuffer = [impl->device newBufferWithLength:Impl::MAX_PROBES * sizeof(GPUReflectionProbe)
                                                  options:MTLResourceStorageModeShared];

    // Dummy 1×1 cubemap array for when no probes are baked (shader requires valid binding)
    {
        MTLTextureDescriptor* dummyCubeDesc = [[MTLTextureDescriptor alloc] init];
        dummyCubeDesc.textureType = MTLTextureTypeCubeArray;
        dummyCubeDesc.pixelFormat = MTLPixelFormatRGBA16Float;
        dummyCubeDesc.width = 1;
        dummyCubeDesc.height = 1;
        dummyCubeDesc.arrayLength = 1;
        dummyCubeDesc.mipmapLevelCount = 1;
        dummyCubeDesc.usage = MTLTextureUsageShaderRead;
        dummyCubeDesc.storageMode = MTLStorageModePrivate;
        impl->probeCubemapArray = [impl->device newTextureWithDescriptor:dummyCubeDesc];
    }

    // Dummy 1×1 cubemap for the procedural-sky binding (env cube is sampled only
    // when env.mode == 1, but a valid cube must always be bound to the skybox).
    {
        MTLTextureDescriptor* dc = [[MTLTextureDescriptor alloc] init];
        dc.textureType = MTLTextureTypeCube;
        dc.pixelFormat = MTLPixelFormatRGBA16Float;
        dc.width = 1;
        dc.height = 1;
        dc.mipmapLevelCount = 1;
        dc.usage = MTLTextureUsageShaderRead;
        dc.storageMode = MTLStorageModePrivate;
        impl->defaultCubemap = [impl->device newTextureWithDescriptor:dc];
    }

    if (std::getenv("RT_GPU_TIMES")) impl->createPassClock();

    // Instance data buffer
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; i++) {
        impl->instanceBuffers[i] =
            [impl->device newBufferWithLength:impl->maxInstances * sizeof(GPUInstanceData)
                                      options:MTLResourceStorageModeShared];
        impl->shadowInstanceBuffers[i] =
            [impl->device newBufferWithLength:impl->shadowMaxInstances * sizeof(GPUInstanceData)
                                     options:MTLResourceStorageModeShared];
        impl->lastModelBuffers[i] = [impl->device newBufferWithLength:256 * sizeof(simd_float4x4)   // (grown as needed)
                                                              options:MTLResourceStorageModeShared];
    }

    // Light uniform buffers (exceed the setBytes 4KB limit with 32 lights), one
    // per frame in flight — see Impl::lightRing for why a single one tears.
    for (int i = 0; i < Impl::kLightRing; ++i)
        impl->lightRing[i] = [impl->device newBufferWithLength:sizeof(LightUniforms)
                                                       options:MTLResourceStorageModeShared];

    // Shadow map: a depth-texture array, one slice per shadow cascade.
    {
        MTLTextureDescriptor* shadowDesc = [[MTLTextureDescriptor alloc] init];
        shadowDesc.textureType = MTLTextureType2DArray;
        shadowDesc.pixelFormat = MTLPixelFormatDepth32Float;
        shadowDesc.width = impl->shadowMapSize;
        shadowDesc.height = impl->shadowMapSize;
        shadowDesc.arrayLength = RT_MAX_CASCADES;
        shadowDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        shadowDesc.storageMode = MTLStorageModePrivate;
        impl->shadowMap = [impl->device newTextureWithDescriptor:shadowDesc];
    }

    // Shadow depth-only pipelines
    {
        id<MTLFunction> shadowVertFunc = [library newFunctionWithName:@"vertexShadow"];
        id<MTLFunction> shadowVertInstFunc = [library newFunctionWithName:@"vertexShadowInstanced"];

        MTLRenderPipelineDescriptor* shadowPipeDesc = [[MTLRenderPipelineDescriptor alloc] init];
        shadowPipeDesc.vertexFunction = shadowVertFunc;
        shadowPipeDesc.fragmentFunction = nil;
        shadowPipeDesc.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        // No color attachment for shadow pass

        impl->shadowPipeline = [impl->device newRenderPipelineStateWithDescriptor:shadowPipeDesc
                                                                            error:&error];
        if (!impl->shadowPipeline) {
            NSLog(@"Shadow pipeline error: %@", error);
        }

        shadowPipeDesc.vertexFunction = shadowVertInstFunc;
        impl->shadowInstancedPipeline = [impl->device newRenderPipelineStateWithDescriptor:shadowPipeDesc
                                                                                     error:&error];
        if (!impl->shadowInstancedPipeline) {
            NSLog(@"Shadow instanced pipeline error: %@", error);
        }

        shadowPipeDesc.vertexFunction = [library newFunctionWithName:@"vertexShadowCutInstanced"];
        shadowPipeDesc.fragmentFunction = [library newFunctionWithName:@"fragmentShadowCut"];
        impl->shadowCutPipeline = [impl->device newRenderPipelineStateWithDescriptor:shadowPipeDesc
                                                                               error:&error];
        if (!impl->shadowCutPipeline) NSLog(@"Shadow cut pipeline error: %@", error);
        shadowPipeDesc.fragmentFunction = nil;

        // CDLOD terrain shadow caster (ADR-0036): morphs the caster like the
        // receiver so sun-facing slopes don't self-shadow. Absent function ->
        // terrain just won't cast (the loop checks the pipeline).
        id<MTLFunction> terrainShadowFunc = [library newFunctionWithName:@"terrainVertexShadow"];
        if (terrainShadowFunc) {
            shadowPipeDesc.vertexFunction = terrainShadowFunc;
            impl->terrainShadowPipeline =
                [impl->device newRenderPipelineStateWithDescriptor:shadowPipeDesc error:&error];
            if (!impl->terrainShadowPipeline)
                NSLog(@"Terrain shadow pipeline error: %@", error);
        }
    }

    // Shadow depth state
    {
        MTLDepthStencilDescriptor* shadowDepthDesc = [[MTLDepthStencilDescriptor alloc] init];
        shadowDepthDesc.depthCompareFunction = MTLCompareFunctionLess;
        shadowDepthDesc.depthWriteEnabled = YES;
        impl->shadowDepthState = [impl->device newDepthStencilStateWithDescriptor:shadowDepthDesc];
    }

    // Shadow comparison sampler
    {
        MTLSamplerDescriptor* samplerDesc = [[MTLSamplerDescriptor alloc] init];
        samplerDesc.compareFunction = MTLCompareFunctionLessEqual;
        samplerDesc.minFilter = MTLSamplerMinMagFilterLinear;
        samplerDesc.magFilter = MTLSamplerMinMagFilterLinear;
        samplerDesc.mipFilter = MTLSamplerMipFilterNotMipmapped;
        samplerDesc.sAddressMode = MTLSamplerAddressModeClampToEdge;
        samplerDesc.tAddressMode = MTLSamplerAddressModeClampToEdge;
        impl->shadowSampler = [impl->device newSamplerStateWithDescriptor:samplerDesc];
    }

    impl->shadowUniforms = {};
    impl->shadowUniforms.normalBias = 0.02f;
    impl->shadowUniforms.pcfRadius = 1.0f;
    impl->shadowUniforms.shadowMapSize = impl->shadowMapSize;
    impl->shadowUniforms.shadowStrength = 1.0f;
    impl->shadowUniforms.ambientStrength = 0.5f;

    // Depth states. The screen pass renders reverse-Z (ADR-0034 Phase 0): depth
    // clears to 0 (far) and nearer fragments have a Greater depth, so the test
    // is Greater (opaque/transparent) / GreaterEqual (overlay).
    MTLDepthStencilDescriptor* depthDesc = [[MTLDepthStencilDescriptor alloc] init];
    depthDesc.depthCompareFunction = MTLCompareFunctionGreater;
    depthDesc.depthWriteEnabled = YES;
    impl->depthStateOpaque = [impl->device newDepthStencilStateWithDescriptor:depthDesc];

    depthDesc.depthWriteEnabled = NO;
    impl->depthStateTransparent = [impl->device newDepthStencilStateWithDescriptor:depthDesc];

    // Lit over a depth that is already there: only the fragment whose depth equals
    // the nearest surface's passes; no write (the depth's own pass owns it).
    depthDesc.depthCompareFunction = MTLCompareFunctionEqual;
    depthDesc.depthWriteEnabled = NO;
    impl->depthStateEqual = [impl->device newDepthStencilStateWithDescriptor:depthDesc];
    depthDesc.depthCompareFunction = MTLCompareFunctionGreater;  // restore for the states below

    // Wireframe overlay: draw edges that pass an equal-or-nearer depth test
    // without writing depth, so lines sit on the visible surface they belong to.
    depthDesc.depthCompareFunction = MTLCompareFunctionGreaterEqual;
    depthDesc.depthWriteEnabled = NO;
    impl->depthStateWireOverlay = [impl->device newDepthStencilStateWithDescriptor:depthDesc];
    depthDesc.depthWriteEnabled = YES;
    impl->depthStateWater = [impl->device newDepthStencilStateWithDescriptor:depthDesc];

    // Debug-gizmo overlay: always pass, never write — FLAG_OVERLAY draws sit on
    // top of the world geometry drawn before them in the pass.
    depthDesc.depthCompareFunction = MTLCompareFunctionAlways;
    depthDesc.depthWriteEnabled = NO;
    impl->depthStateOverlay = [impl->device newDepthStencilStateWithDescriptor:depthDesc];
    depthDesc.depthCompareFunction = MTLCompareFunctionGreaterEqual;   // restore for below

    // Forward-Z opaque state for the reflection-probe bake only: that pass owns
    // a self-contained depth buffer (clearDepth 1.0, DontCare store) with a
    // forward [0,1] cube-face projection and never feeds the reverse-Z screen
    // passes, so it keeps the conventional Less test.
    depthDesc.depthCompareFunction = MTLCompareFunctionLess;
    depthDesc.depthWriteEnabled = YES;
    impl->depthStateOpaqueForwardZ = [impl->device newDepthStencilStateWithDescriptor:depthDesc];

    resize(width, height);
    return true;
}

void MetalRenderer::shutdown() {
    impl->meshes.clear();
    impl->device = nil;
}

// The materials' sampler: linear, wrapping. `mipBias` below 0 reads a sharper mip than the pixels call for: an upscaler
// makes the picture bigger than it was drawn, and the textures should be as sharp as at that size. Metal has had such a
// bias since macOS 26; before it there is none, and an upscaled picture's textures are a little softer.
id<MTLSamplerState> MetalRenderer::Impl::makeMaterialSampler(float mipBias) {
    MTLSamplerDescriptor* d = [[MTLSamplerDescriptor alloc] init];
    d.minFilter = MTLSamplerMinMagFilterLinear;
    d.magFilter = MTLSamplerMinMagFilterLinear;
    d.mipFilter = MTLSamplerMipFilterLinear;
    d.sAddressMode = MTLSamplerAddressModeRepeat;
    d.tAddressMode = MTLSamplerAddressModeRepeat;
#if TARGET_OS_OSX && defined(__MAC_26_0)
    if (@available(macOS 26.0, *)) d.lodBias = mipBias;
#else
    (void)mipBias;
#endif
    return [device newSamplerStateWithDescriptor:d];
}

// Make MetalFX's scaler for the present sizes, and the pictures it takes and makes.
bool MetalRenderer::Impl::createScaler() {
#if TARGET_OS_OSX
    scaler = nil;
    scalerFresh = true;
    MTLFXTemporalScalerDescriptor* d = [[MTLFXTemporalScalerDescriptor alloc] init];
    d.colorTextureFormat = MTLPixelFormatRGBA16Float;
    d.depthTextureFormat = MTLPixelFormatDepth32Float;
    d.motionTextureFormat = MTLPixelFormatRG16Float;
    d.outputTextureFormat = MTLPixelFormatRGBA16Float;
    d.inputWidth = static_cast<NSUInteger>(framebufferWidth);
    d.inputHeight = static_cast<NSUInteger>(framebufferHeight);
    d.outputWidth = static_cast<NSUInteger>(displayWidth);
    d.outputHeight = static_cast<NSUInteger>(displayHeight);
    if (@available(macOS 14.4, *)) {
        d.reactiveMaskTextureEnabled = YES;
        d.reactiveMaskTextureFormat = MTLPixelFormatR8Unorm;
    }
    scaler = [d newTemporalScalerWithDevice:device];
    if (!scaler) return false;

    const auto picture = [&](MTLPixelFormat format, int w, int h, MTLTextureUsage usage) {
        MTLTextureDescriptor* t = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                                                                     width:static_cast<NSUInteger>(w)
                                                                                    height:static_cast<NSUInteger>(h)
                                                                                 mipmapped:NO];
        t.usage = usage | MTLTextureUsageShaderRead;
        t.storageMode = MTLStorageModePrivate;
        return [device newTextureWithDescriptor:t];
    };
    const MTLTextureUsage write = MTLTextureUsageShaderWrite;
    upscaleColor = picture(MTLPixelFormatRGBA16Float, framebufferWidth, framebufferHeight, write | scaler.colorTextureUsage);
    upscaleMotion = picture(MTLPixelFormatRG16Float, framebufferWidth, framebufferHeight, write | scaler.motionTextureUsage);
    MTLTextureUsage reactiveUsage = write;
    if (@available(macOS 14.4, *)) reactiveUsage |= scaler.reactiveTextureUsage;
    upscaleReactive = picture(MTLPixelFormatR8Unorm, framebufferWidth, framebufferHeight, reactiveUsage);
    upscaledTexture = picture(MTLPixelFormatRGBA16Float, displayWidth, displayHeight, scaler.outputTextureUsage);

    scaler.colorTexture = upscaleColor;
    scaler.depthTexture = depthTexture;
    scaler.motionTexture = upscaleMotion;
    if (@available(macOS 14.4, *)) scaler.reactiveMaskTexture = upscaleReactive;
    scaler.outputTexture = upscaledTexture;
    scaler.inputContentWidth = d.inputWidth;
    scaler.inputContentHeight = d.inputHeight;
    scaler.depthReversed = YES;   // (ADR-0034: near is 1)
    // Ours is where a point is now less where it was, as a share of the screen; MetalFX wants the way back, in pixels
    scaler.motionVectorScaleX = -static_cast<float>(framebufferWidth);
    scaler.motionVectorScaleY = -static_cast<float>(framebufferHeight);
    return true;
#else
    return false;
#endif
}

// `jitterX`, `jitterY`: how far this frame's picture was moved, in render pixels, y down, as jitterCamera was given it.
void MetalRenderer::Impl::encodeScaler(double jitterX, double jitterY) {
#if TARGET_OS_OSX
    scaler.jitterOffsetX = static_cast<float>(jitterX);
    scaler.jitterOffsetY = static_cast<float>(jitterY);
    scaler.reset = scalerFresh;
    scalerFresh = false;
    [scaler encodeToCommandBuffer:currentCommandBuffer];
#else
    (void)jitterX; (void)jitterY;
#endif
}

void MetalRenderer::resize(int width, int height) {
    const int displayW = width, displayH = height;
    impl->displayWidth = displayW;
    impl->displayHeight = displayH;
    impl->surface->resize(displayW, displayH);

    // THE SIZE THE SCENE IS DRAWN AT (ADR-0664's presets): the window's, unless an upscaler is asked for and can run.
    // Every target below is that size but the bloom's, the lens's and the focus's, which are of the finished picture.
    impl->upscaleModeAsked = upscaleMode;
    impl->scalerAsked = wantsScaler(upscaleMode, temporalAAEnabled);
    const bool scales = impl->scalerAsked && impl->scalerWorks;
    width = scales ? upscaleRenderSide(displayW, upscaleMode) : displayW;
    height = scales ? upscaleRenderSide(displayH, upscaleMode) : displayH;
    impl->framebufferWidth = width;
    impl->framebufferHeight = height;

    MTLTextureDescriptor* depthDesc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatDepth32Float
                                     width:width
                                    height:height
                                 mipmapped:NO];
    depthDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    depthDesc.storageMode = MTLStorageModePrivate;
    impl->depthTexture = [impl->device newTextureWithDescriptor:depthDesc];

    // Offscreen HDR scene color target (Phase 0C)
    MTLTextureDescriptor* sceneColorDesc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                     width:width
                                    height:height
                                 mipmapped:NO];
    sceneColorDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    sceneColorDesc.storageMode = MTLStorageModePrivate;
    impl->sceneColorTexture = [impl->device newTextureWithDescriptor:sceneColorDesc];

    // View-space normal G-buffer for SSR
    MTLTextureDescriptor* normalDesc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:GBUFFER_FORMAT
                                     width:width
                                    height:height
                                 mipmapped:NO];
    normalDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    normalDesc.storageMode = MTLStorageModePrivate;
    impl->viewNormalTexture = [impl->device newTextureWithDescriptor:normalDesc];
    normalDesc.pixelFormat = MTLPixelFormatRG16Float;
    impl->motionTexture = [impl->device newTextureWithDescriptor:normalDesc];   // (the prepass's other target)

    // SSR + AO buffer resolution. `postEffectScale` is documented as exactly
    // this knob and is honoured by the WebGPU and web backends, but Metal read
    // it NOWHERE and hardcoded width/2 — so a level or slider setting it was
    // silently ignored on the one backend where SSAO is the measured dominant
    // cost. Clamped to a sane range; 0.5 reproduces the old hardcoded halving.
    const float peScale = std::clamp(postEffectScale, 0.25f, 1.0f);
    impl->postEffectScaleApplied = peScale;
    int halfW = std::max(static_cast<int>(width * peScale), 1);
    int halfH = std::max(static_cast<int>(height * peScale), 1);
    MTLTextureDescriptor* ssrDesc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                     width:halfW
                                    height:halfH
                                 mipmapped:NO];
    ssrDesc.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
    ssrDesc.storageMode = MTLStorageModePrivate;
    impl->ssrTexture = [impl->device newTextureWithDescriptor:ssrDesc];

    // AO textures (half resolution — SSAO is the dominant frame cost at full res;
    // ¼ the pixels across all four AO passes, upsampled by depth in the lit
    // pass. The AO kernels map their half-res coords to the full-res
    // depth/normal G-buffer.)
    MTLTextureDescriptor* aoDesc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRG16Float
                                     width:halfW
                                    height:halfH
                                 mipmapped:NO];
    aoDesc.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
    aoDesc.storageMode = MTLStorageModePrivate;
    impl->aoTexture = [impl->device newTextureWithDescriptor:aoDesc];
    impl->aoBlurTemp = [impl->device newTextureWithDescriptor:aoDesc];
    impl->aoHistory = [impl->device newTextureWithDescriptor:aoDesc];
    impl->aoHistoryValid = false;   // contents undefined until the first resolve
    impl->lampShadowMask = nil;     // (made again at the size, when next wanted)
    impl->rayReflectRaw = nil;
    impl->windowGbuffer = nil;

    // The bloom, at half the finished picture's size (the window's, whatever the scene was drawn at)
    MTLTextureDescriptor* bloomDesc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                                                                         width:std::max(displayW / 2, 1)
                                                                                        height:std::max(displayH / 2, 1)
                                                                                     mipmapped:NO];
    bloomDesc.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
    bloomDesc.storageMode = MTLStorageModePrivate;
    for (id<MTLTexture> __strong& t : impl->bloomTextures) t = [impl->device newTextureWithDescriptor:bloomDesc];

    // Lens effects (virtual-camera plan Phase 4): composite target for frames
    // where the lens-warp pass owns the drawable, + DOF gather output.
    //
    // postLDRTexture deliberately MATCHES THE SURFACE FORMAT. That makes the
    // display transform land exactly once whether or not the lens pass runs:
    // on a linear-storage target the composite encodes and the lens pass copies
    // encoded bytes through; on an sRGB target the composite stays linear, the
    // hardware encodes on write, sampling decodes back to linear for the lens
    // pass, and the hardware encodes once more on the final write — a net single
    // encode either way. Hardcoding BGRA8Unorm here would double-encode on
    // visionOS the moment lens effects were switched on.
    {
        MTLTextureDescriptor* postDesc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:impl->surface->colorPixelFormat()
                                         width:displayW
                                        height:displayH
                                     mipmapped:NO];
        postDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        postDesc.storageMode = MTLStorageModePrivate;
        impl->postLDRTexture = [impl->device newTextureWithDescriptor:postDesc];

        MTLTextureDescriptor* dofDesc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                         width:displayW
                                        height:displayH
                                     mipmapped:NO];
        dofDesc.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        dofDesc.storageMode = MTLStorageModePrivate;
        impl->dofTexture = [impl->device newTextureWithDescriptor:dofDesc];
    }

    resetTemporalHistory();   // (last frame's pictures were another size)
    const bool made = scales && impl->createScaler();
    if (scales && !made) {    // it said it could and could not: draw at the window's size, and do not ask again
        NSLog(@"[upscale] MetalFX could not be made: the scene is drawn at the window's size, with no anti-aliasing");
        impl->scalerWorks = false;
        resize(displayW, displayH);
        return;
    }
    if (!scales) impl->dropScaler();
    impl->linearWrapSampler = impl->makeMaterialSampler(width < displayW ? upscaleMipBias(width, displayW) : 0.0f);
    if (made) NSLog(@"[upscale] MetalFX: %dx%d -> %dx%d", width, height, displayW, displayH);
}

int MetalRenderer::upscaleModeRunning() const {
    if (!impl->hasScaler()) return 0;
    // (the DLSS presets are drawn at FSR 2's sizes, and DLAA at the window's: here all of them are MetalFX)
    const int asked = impl->upscaleModeAsked;
    return asked == 7 ? 0 : asked > 3 ? asked - 3 : asked;
}

MeshHandle MetalRenderer::uploadMesh(const RenderMesh& mesh) {
    PreparedMesh p;
    p.bounds = computeBoundingSphere(mesh.vertices.data(), mesh.vertices.size());
    p.layout = static_cast<uint32_t>(packVertices(mesh, p.vertexBytes));
    if (mesh.indices.size() / 3 < kClusterMeshTris) return impl->uploadBytes(p, mesh.indices, mesh.materialIndex);
    p.indices = mesh.indices;
    p.clusters = clusterMesh(mesh.vertices, p.indices);
    return impl->uploadBytes(p, p.indices, mesh.materialIndex);
}

PreparedMesh MetalRenderer::prepareMesh(RenderMesh&& mesh) const { return prepareVertices(std::move(mesh)); }

MeshHandle MetalRenderer::uploadPrepared(PreparedMesh&& p) {
    if (p.vertexBytes.empty() && !p.raw.vertices.empty()) return uploadMesh(p.raw);   // prepared elsewhere, raw
    return impl->uploadBytes(p, p.indices, 0);
}

MeshHandle MetalRenderer::Impl::uploadBytes(const PreparedMesh& p, const std::vector<uint32_t>& indices, int materialIndex) {
    const bool packed = static_cast<VertexFit>(p.layout) == VertexFit::Packed;
    GPUMesh mesh;
    mesh.materialIndex = materialIndex;
    mesh.vertexFloats = (packed ? sizeof(GpuVertexPacked) : sizeof(GpuVertex)) / sizeof(float);
    mesh.vertexBuffer = [device newBufferWithBytes:p.vertexBytes.data() length:p.vertexBytes.size() options:MTLResourceStorageModeShared];
    mesh.indexBuffer = [device newBufferWithBytes:indices.data() length:indices.size() * sizeof(uint32_t) options:MTLResourceStorageModeShared];
    mesh.indexCount = static_cast<uint32_t>(indices.size());
    mesh.bounds = p.bounds;
    mesh.clusters = p.clusters;
    meshUploadsTotal++;
    return meshes.insert(mesh);
}

void MetalRenderer::removeMesh(MeshHandle handle) {
    impl->rayScene.forget(handle);
    impl->meshes.erase(handle);
}

// An RGBA8 picture with its whole chain of mips
id<MTLTexture> MetalRenderer::Impl::mippedRgba8(const uint8_t* rgba, int width, int height, MTLPixelFormat format) {
    MTLTextureDescriptor* desc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:format
                                     width:width height:height mipmapped:YES];
    desc.usage = MTLTextureUsageShaderRead;
    desc.storageMode = MTLStorageModeShared;
    id<MTLTexture> texture = [device newTextureWithDescriptor:desc];
    [texture replaceRegion:MTLRegionMake2D(0, 0, width, height)
               mipmapLevel:0
                 withBytes:rgba
               bytesPerRow:width * 4];
    // Generate mipmaps. NOTE (ADR-0077 hitch hunt): the waitUntilCompleted here
    // drains the whole GPU pipeline on the calling thread, so a texture created
    // DURING play stalls the frame and shows up as a long acquire on the frames
    // after it. Command buffers on one queue already execute in submission
    // order, so a later render sees the mipmaps without this wait — but that is
    // a Metal change nobody can verify in this environment, so it is recorded
    // in TECH_DEBT with the counter below to prove when it fires, rather than
    // removed blind.
    id<MTLCommandBuffer> cmdBuf = [commandQueue commandBuffer];
    id<MTLBlitCommandEncoder> blit = [cmdBuf blitCommandEncoder];
    [blit generateMipmapsForTexture:texture];
    [blit endEncoding];
    [cmdBuf commit];
    [cmdBuf waitUntilCompleted];
    return texture;
}

// Past the device's limit Metal aborts the process; an invalid handle draws the material without this map.
constexpr int kMaxTextureSide = 16384;

TextureHandle MetalRenderer::uploadTextureSharp(int width, int height, const uint8_t* rgba) {
    if (!rgba || width <= 0 || height <= 0 || width > kMaxTextureSide || height > kMaxTextureSide) return TextureHandle{};
    MTLTextureDescriptor* desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                                                                                    width:width height:height mipmapped:NO];
    desc.usage = MTLTextureUsageShaderRead;
    desc.storageMode = MTLStorageModeShared;
    id<MTLTexture> texture = [impl->device newTextureWithDescriptor:desc];
    [texture replaceRegion:MTLRegionMake2D(0, 0, width, height) mipmapLevel:0 withBytes:rgba bytesPerRow:width * 4];
    impl->textureUploadsTotal++;
    return impl->textures.insert(texture);
}

TextureHandle MetalRenderer::uploadTexture(int width, int height, int channels,
                                            const uint8_t* data) {
    return impl->uploadRgba8(width, height, channels, data, MTLPixelFormatRGBA8Unorm);
}

TextureHandle MetalRenderer::uploadColorTexture(int width, int height, int channels, const uint8_t* data) {
    return impl->uploadRgba8(width, height, channels, data, MTLPixelFormatRGBA8Unorm_sRGB);
}

TextureHandle MetalRenderer::Impl::uploadRgba8(int width, int height, int channels, const uint8_t* data,
                                               MTLPixelFormat format) {
    if (width <= 0 || height <= 0 || width > kMaxTextureSide || height > kMaxTextureSide) {
        NSLog(@"uploadTexture: %d x %d refused (this GPU takes 1 to %d a side)", width, height, kMaxTextureSide);
        return TextureHandle{};
    }
    std::vector<uint8_t> rgba;
    if (channels != 4) {
        rgba.resize(static_cast<size_t>(width) * height * 4);
        for (int i = 0; i < width * height; i++) {
            rgba[i * 4 + 0] = (channels > 0) ? data[i * channels + 0] : 255;
            rgba[i * 4 + 1] = (channels > 1) ? data[i * channels + 1] : 255;
            rgba[i * 4 + 2] = (channels > 2) ? data[i * channels + 2] : 255;
            rgba[i * 4 + 3] = (channels > 3) ? data[i * channels + 3] : 255;
        }
        data = rgba.data();
    }
    id<MTLTexture> texture = mippedRgba8(data, width, height, format);
    textureUploadsTotal++;
    return textures.insert(texture);
}

TextureHandle MetalRenderer::uploadTextureHDR(int width, int height, int channels,
                                              const float* data) {
    if (!data || width <= 0 || height <= 0) return TextureHandle{};

    // Mipmapped so the lit pass can sample blurred levels for HDR image-based
    // lighting (roughness-scaled specular + a high mip approximating irradiance).
    MTLTextureDescriptor* desc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                     width:width height:height mipmapped:YES];
    desc.usage = MTLTextureUsageShaderRead;
    desc.storageMode = MTLStorageModeShared;
    id<MTLTexture> texture = [impl->device newTextureWithDescriptor:desc];

    // Expand to RGBA half-float; Metal has no 3-channel float texture format.
    const int n = width * height;
    std::vector<__fp16> rgba(static_cast<size_t>(n) * 4);
    for (int i = 0; i < n; i++) {
        const float* src = data + static_cast<size_t>(i) * channels;
        rgba[i * 4 + 0] = static_cast<__fp16>(channels > 0 ? src[0] : 0.0f);
        rgba[i * 4 + 1] = static_cast<__fp16>(channels > 1 ? src[1] : 0.0f);
        rgba[i * 4 + 2] = static_cast<__fp16>(channels > 2 ? src[2] : 0.0f);
        rgba[i * 4 + 3] = static_cast<__fp16>(channels > 3 ? src[3] : 1.0f);
    }
    [texture replaceRegion:MTLRegionMake2D(0, 0, width, height)
               mipmapLevel:0
                 withBytes:rgba.data()
               bytesPerRow:static_cast<NSUInteger>(width) * 4 * sizeof(__fp16)];

    // Build the mip chain for IBL roughness/irradiance lookups.
    if (texture.mipmapLevelCount > 1) {
        id<MTLCommandBuffer> cmd = [impl->commandQueue commandBuffer];
        id<MTLBlitCommandEncoder> blit = [cmd blitCommandEncoder];
        [blit generateMipmapsForTexture:texture];
        [blit endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];
    }

    return impl->textures.insert(texture);
}

void MetalRenderer::removeTexture(TextureHandle handle) {
    impl->textures.erase(handle);
}

// Bake the equirect HDR into a mipmapped cubemap once at load, so the skybox,
// composite, and probe bake do a cheap cube lookup instead of per-sample equirect
// math (ADR-0016). Renders 6 faces with the probe bake's per-face cameras (the
// verified cube convention), blits each into a cube slice, then builds the mips.
void MetalRenderer::Impl::bakeEnvironmentCubemap() {
    if (!environmentTexture || !equirectBakePipeline) {
        environmentCubemap = nil;
        return;
    }
    const int size = ENV_CUBEMAP_SIZE;
    NSUInteger mipCount = 1;
    for (int s = size; s > 1; s >>= 1) mipCount++;

    MTLTextureDescriptor* cubeDesc = [[MTLTextureDescriptor alloc] init];
    cubeDesc.textureType = MTLTextureTypeCube;
    cubeDesc.pixelFormat = MTLPixelFormatRGBA16Float;
    cubeDesc.width = size;
    cubeDesc.height = size;
    cubeDesc.mipmapLevelCount = mipCount;
    cubeDesc.usage = MTLTextureUsageShaderRead;
    cubeDesc.storageMode = MTLStorageModePrivate;
    id<MTLTexture> cube = [device newTextureWithDescriptor:cubeDesc];

    // Per-face temp render target, blitted into the cube (mirrors the probe bake).
    MTLTextureDescriptor* faceDesc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                     width:size height:size mipmapped:NO];
    faceDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    faceDesc.storageMode = MTLStorageModePrivate;

    for (int face = 0; face < 6; face++) {
        id<MTLTexture> faceColor = [device newTextureWithDescriptor:faceDesc];

        // Face cameras from the unit-tested convention helper (ADR-0017
        // Phase 3) — the previous lookAt-only table produced mirrored faces.
        CameraUniforms cam = {};
        cam.viewProjection = toSimd(cubeFaceViewProjection(face, Vec3(0, 0, 0), 0.1, 10.0));
        cam.invViewProjection = simd_inverse(cam.viewProjection);
        cam.cameraPosition = simd_make_float3(0.0f, 0.0f, 0.0f);  // env is position-independent

        id<MTLCommandBuffer> cmd = [commandQueue commandBuffer];
        MTLRenderPassDescriptor* rp = [MTLRenderPassDescriptor renderPassDescriptor];
        rp.colorAttachments[0].texture = faceColor;
        rp.colorAttachments[0].loadAction = MTLLoadActionClear;
        rp.colorAttachments[0].storeAction = MTLStoreActionStore;
        rp.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 0, 1);

        id<MTLRenderCommandEncoder> enc = [cmd renderCommandEncoderWithDescriptor:rp];
        [enc setRenderPipelineState:equirectBakePipeline];
        [enc setVertexBytes:&cam length:sizeof(CameraUniforms) atIndex:1];
        [enc setFragmentTexture:environmentTexture atIndex:0];
        [enc setFragmentSamplerState:equirectSampler atIndex:0];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        [enc endEncoding];

        id<MTLBlitCommandEncoder> blit = [cmd blitCommandEncoder];
        [blit copyFromTexture:faceColor
                  sourceSlice:0 sourceLevel:0
                 sourceOrigin:MTLOriginMake(0, 0, 0)
                   sourceSize:MTLSizeMake(size, size, 1)
                    toTexture:cube
             destinationSlice:face destinationLevel:0
            destinationOrigin:MTLOriginMake(0, 0, 0)];
        [blit endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];
    }

    // Mip chain so rough/distant lookups are cheap.
    {
        id<MTLCommandBuffer> cmd = [commandQueue commandBuffer];
        id<MTLBlitCommandEncoder> blit = [cmd blitCommandEncoder];
        [blit generateMipmapsForTexture:cube];
        [blit endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];
    }

    validateBakedCube(cube);
    environmentCubemap = cube;
}

void MetalRenderer::Impl::validateBakedCube(id<MTLTexture> cube) {
    const int size = ENV_CUBEMAP_SIZE;
    const int ew = static_cast<int>(environmentTexture.width);
    const int eh = static_cast<int>(environmentTexture.height);

    // CPU copy of the equirect source (uploaded with shared storage).
    std::vector<__fp16> equirect(static_cast<size_t>(ew) * eh * 4);
    [environmentTexture getBytes:equirect.data()
                     bytesPerRow:static_cast<NSUInteger>(ew) * 4 * sizeof(__fp16)
                      fromRegion:MTLRegionMake2D(0, 0, ew, eh)
                     mipmapLevel:0];

    auto equirectLum = [&](const Vec3& d) -> double {
        double u = std::atan2(d.z, d.x) / (2.0 * M_PI) + 0.5;
        double v = std::acos(std::clamp(d.y, Real(-1), Real(1))) / M_PI;
        int x = std::clamp(static_cast<int>(u * ew), 0, ew - 1);
        int y = std::clamp(static_cast<int>(v * eh), 0, eh - 1);
        const __fp16* p = &equirect[(static_cast<size_t>(y) * ew + x) * 4];
        return 0.2126 * static_cast<float>(p[0]) + 0.7152 * static_cast<float>(p[1])
             + 0.0722 * static_cast<float>(p[2]);
    };

    // Compare at low frequency: a deep cube mip vs jitter-averaged equirect,
    // so filtering differences don't drown the orientation signal. Test all
    // eight axis-aligned orientations (flips and transposes).
    const int MIP = 4;
    const int faceSize = size >> MIP;
    MTLTextureDescriptor* stageDesc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                     width:faceSize height:faceSize mipmapped:NO];
    stageDesc.storageMode = MTLStorageModeShared;
    id<MTLTexture> staging = [device newTextureWithDescriptor:stageDesc];
    std::vector<__fp16> faceData(static_cast<size_t>(faceSize) * faceSize * 4);

    // Jitter-averaged equirect luminance around a face texel's footprint.
    auto expectedLum = [&](int face, double u, double v) -> double {
        double sum = 0.0;
        const int J = 4;
        for (int jy = 0; jy < J; jy++)
            for (int jx = 0; jx < J; jx++) {
                double uu = u + ((jx + 0.5) / J - 0.5) / faceSize;
                double vv = v + ((jy + 0.5) / J - 0.5) / faceSize;
                sum += equirectLum(cubeFaceDirection(face, uu, vv));
            }
        return sum / (J * J);
    };

    static const char* HYP[8] = {"identity", "u-flip", "v-flip", "uv-flip (180)",
                                 "transpose", "rot90", "rot270", "anti-transpose"};
    bool allOk = true;
    for (int face = 0; face < 6; face++) {
        id<MTLCommandBuffer> cmd = [commandQueue commandBuffer];
        id<MTLBlitCommandEncoder> blit = [cmd blitCommandEncoder];
        [blit copyFromTexture:cube
                  sourceSlice:static_cast<NSUInteger>(face) sourceLevel:MIP
                 sourceOrigin:MTLOriginMake(0, 0, 0)
                   sourceSize:MTLSizeMake(faceSize, faceSize, 1)
                    toTexture:staging
             destinationSlice:0 destinationLevel:0
            destinationOrigin:MTLOriginMake(0, 0, 0)];
        [blit endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];
        [staging getBytes:faceData.data()
              bytesPerRow:static_cast<NSUInteger>(faceSize) * 4 * sizeof(__fp16)
               fromRegion:MTLRegionMake2D(0, 0, faceSize, faceSize)
              mipmapLevel:0];

        double err[8] = {};
        for (int ty = 0; ty < faceSize; ty += 4) {
            for (int tx = 0; tx < faceSize; tx += 4) {
                double u = (tx + 0.5) / faceSize;
                double v = (ty + 0.5) / faceSize;
                const __fp16* p = &faceData[(static_cast<size_t>(ty) * faceSize + tx) * 4];
                double baked = 0.2126 * static_cast<float>(p[0])
                             + 0.7152 * static_cast<float>(p[1])
                             + 0.0722 * static_cast<float>(p[2]);
                for (int h = 0; h < 8; h++) {
                    double uu = u, vv = v;
                    if (h & 4) std::swap(uu, vv);
                    if (h & 1) uu = 1.0 - uu;
                    if (h & 2) vv = 1.0 - vv;
                    double expected = expectedLum(face, uu, vv);
                    err[h] += std::abs(baked - expected) / (expected + 0.05);
                }
            }
        }
        int best = 0;
        for (int h = 1; h < 8; h++)
            if (err[h] < err[best]) best = h;
        NSLog(@"[ENV BAKE] face %d: best=%s  errs id=%.2f uf=%.2f vf=%.2f 180=%.2f tr=%.2f r90=%.2f r270=%.2f at=%.2f",
              face, HYP[best], err[0], err[1], err[2], err[3], err[4], err[5], err[6], err[7]);
        if (best != 0) allOk = false;
    }
    if (allOk) {
        NSLog(@"[ENV BAKE] all 6 cube faces match the sampling convention");
    }

    // RT_DUMP_ENV=<dir>: write tone-mapped PNGs of each face (mip 2) and the
    // equirect source for direct visual comparison.
    if (const char* dumpDir = std::getenv("RT_DUMP_ENV")) {
        auto tonemap8 = [](float x) -> unsigned char {
            float t = x / (1.0f + x);
            float g = std::pow(std::max(t, 0.0f), 1.0f / 2.2f);
            return static_cast<unsigned char>(std::min(g, 1.0f) * 255.0f + 0.5f);
        };
        const int DM = 2;                  // mip 2 → 256² faces
        const int ds = size >> DM;
        MTLTextureDescriptor* dDesc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                         width:ds height:ds mipmapped:NO];
        dDesc.storageMode = MTLStorageModeShared;
        id<MTLTexture> dStage = [device newTextureWithDescriptor:dDesc];
        std::vector<__fp16> dData(static_cast<size_t>(ds) * ds * 4);
        std::vector<unsigned char> png(static_cast<size_t>(ds) * ds * 3);
        for (int face = 0; face < 6; face++) {
            id<MTLCommandBuffer> cmd = [commandQueue commandBuffer];
            id<MTLBlitCommandEncoder> blit = [cmd blitCommandEncoder];
            [blit copyFromTexture:cube
                      sourceSlice:static_cast<NSUInteger>(face) sourceLevel:DM
                     sourceOrigin:MTLOriginMake(0, 0, 0)
                       sourceSize:MTLSizeMake(ds, ds, 1)
                        toTexture:dStage
                 destinationSlice:0 destinationLevel:0
                destinationOrigin:MTLOriginMake(0, 0, 0)];
            [blit endEncoding];
            [cmd commit];
            [cmd waitUntilCompleted];
            [dStage getBytes:dData.data()
                 bytesPerRow:static_cast<NSUInteger>(ds) * 4 * sizeof(__fp16)
                  fromRegion:MTLRegionMake2D(0, 0, ds, ds)
                 mipmapLevel:0];
            for (size_t i = 0, j = 0; i < dData.size(); i += 4, j += 3) {
                png[j]     = tonemap8(dData[i]);
                png[j + 1] = tonemap8(dData[i + 1]);
                png[j + 2] = tonemap8(dData[i + 2]);
            }
            char path[512];
            snprintf(path, sizeof(path), "%s/cube_face_%d.png", dumpDir, face);
            stbi_write_png(path, ds, ds, 3, png.data(), ds * 3);
        }
        // Equirect source, downsampled 2× for a manageable PNG.
        const int qw = ew / 2, qh = eh / 2;
        std::vector<unsigned char> eq(static_cast<size_t>(qw) * qh * 3);
        for (int y = 0; y < qh; y++)
            for (int x = 0; x < qw; x++) {
                const __fp16* p = &equirect[(static_cast<size_t>(y) * 2 * ew + x * 2) * 4];
                size_t j = (static_cast<size_t>(y) * qw + x) * 3;
                eq[j]     = tonemap8(p[0]);
                eq[j + 1] = tonemap8(p[1]);
                eq[j + 2] = tonemap8(p[2]);
            }
        char path[512];
        snprintf(path, sizeof(path), "%s/equirect.png", dumpDir);
        stbi_write_png(path, qw, qh, 3, eq.data(), qw * 3);
        NSLog(@"[ENV DUMP] wrote cube faces + equirect to %s", dumpDir);
    }

    // Link probe: GPU direction reconstruction. Renders each face writing the
    // reconstructed direction as color; compares numerically against the
    // convention table. Isolates rasterizer/invVP from equirect sampling.
    if (dirDebugPipeline) {
        const int DS = 32;
        MTLTextureDescriptor* dd = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                         width:DS height:DS mipmapped:NO];
        dd.usage = MTLTextureUsageRenderTarget;
        dd.storageMode = MTLStorageModeShared;
        id<MTLTexture> dirTex = [device newTextureWithDescriptor:dd];
        std::vector<__fp16> dirData(static_cast<size_t>(DS) * DS * 4);
        for (int face = 0; face < 6; face++) {
            CameraUniforms cam = {};
            cam.viewProjection = toSimd(cubeFaceViewProjection(face, Vec3(0, 0, 0), 0.1, 10.0));
            cam.invViewProjection = simd_inverse(cam.viewProjection);
            cam.cameraPosition = simd_make_float3(0, 0, 0);

            id<MTLCommandBuffer> cmd = [commandQueue commandBuffer];
            MTLRenderPassDescriptor* rp = [MTLRenderPassDescriptor renderPassDescriptor];
            rp.colorAttachments[0].texture = dirTex;
            rp.colorAttachments[0].loadAction = MTLLoadActionClear;
            rp.colorAttachments[0].storeAction = MTLStoreActionStore;
            id<MTLRenderCommandEncoder> enc = [cmd renderCommandEncoderWithDescriptor:rp];
            [enc setRenderPipelineState:dirDebugPipeline];
            [enc setVertexBytes:&cam length:sizeof(CameraUniforms) atIndex:1];
            [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
            [enc endEncoding];
            [cmd commit];
            [cmd waitUntilCompleted];
            [dirTex getBytes:dirData.data()
                 bytesPerRow:static_cast<NSUInteger>(DS) * 4 * sizeof(__fp16)
                  fromRegion:MTLRegionMake2D(0, 0, DS, DS)
                 mipmapLevel:0];

            double maxAngErr = 0.0;
            for (int ty = 0; ty < DS; ty++)
                for (int tx = 0; tx < DS; tx++) {
                    const __fp16* p = &dirData[(static_cast<size_t>(ty) * DS + tx) * 4];
                    Vec3 gpuDir(static_cast<float>(p[0]) * 2.0f - 1.0f,
                                static_cast<float>(p[1]) * 2.0f - 1.0f,
                                static_cast<float>(p[2]) * 2.0f - 1.0f);
                    gpuDir = normalize(gpuDir);
                    Vec3 want = cubeFaceDirection(face, (tx + 0.5) / DS, (ty + 0.5) / DS);
                    double d = std::clamp(dot(gpuDir, want), Real(-1), Real(1));
                    maxAngErr = std::max(maxAngErr, std::acos(d) * 180.0 / M_PI);
                }
            NSLog(@"[ENV DIR] face %d: max GPU-vs-expected direction error %.2f deg",
                  face, maxAngErr);
        }
    }

    // Second link: the hardware sampler. Sample the cube along directions from
    // the convention table and compare against the (jitter-averaged) equirect.
    if (cubeValidatePipeline) {
        const int GRID = 8;
        const int N = 6 * GRID * GRID;
        std::vector<simd_float4> dirs(N);
        int idx = 0;
        for (int face = 0; face < 6; face++)
            for (int gy = 0; gy < GRID; gy++)
                for (int gx = 0; gx < GRID; gx++) {
                    Vec3 d = cubeFaceDirection(face, (gx + 0.5) / GRID,
                                               (gy + 0.5) / GRID);
                    dirs[idx++] = simd_make_float4(static_cast<float>(d.x),
                                                   static_cast<float>(d.y),
                                                   static_cast<float>(d.z), 0);
                }
        id<MTLBuffer> dirBuf = [device newBufferWithBytes:dirs.data()
                                                   length:N * sizeof(simd_float4)
                                                  options:MTLResourceStorageModeShared];
        id<MTLBuffer> resBuf = [device newBufferWithLength:N * sizeof(simd_float4)
                                                   options:MTLResourceStorageModeShared];
        id<MTLCommandBuffer> cmd = [commandQueue commandBuffer];
        id<MTLComputeCommandEncoder> enc = [cmd computeCommandEncoder];
        [enc setComputePipelineState:cubeValidatePipeline];
        [enc setTexture:cube atIndex:0];
        [enc setBuffer:dirBuf offset:0 atIndex:0];
        [enc setBuffer:resBuf offset:0 atIndex:1];
        [enc setSamplerState:mipClampSampler atIndex:0];
        uint32_t sampleCount = static_cast<uint32_t>(N);
        [enc setBytes:&sampleCount length:sizeof(sampleCount) atIndex:2];
        MTLSize validateGroup = MTLSizeMake(64, 1, 1);
        [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(N, 1, 1), validateGroup)
            threadsPerThreadgroup:validateGroup];
        [enc endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];

        const simd_float4* res = static_cast<const simd_float4*>([resBuf contents]);
        idx = 0;
        for (int face = 0; face < 6; face++) {
            double errSum = 0.0;
            for (int g = 0; g < GRID * GRID; g++, idx++) {
                double sampled = 0.2126 * res[idx].x + 0.7152 * res[idx].y
                               + 0.0722 * res[idx].z;
                double u = (g % GRID + 0.5) / GRID;
                double v = (g / GRID + 0.5) / GRID;
                double expected = expectedLum(face, u, v);
                errSum += std::abs(sampled - expected) / (expected + 0.05);
            }
            NSLog(@"[ENV SAMPLE] face %d hardware-sample mean rel err %.3f",
                  face, errSum / (GRID * GRID));
        }
    }
}

// Build the IBL cubes from the baked environment cube (ADR-0017 Phase 3):
// GGX-prefilter each mip (roughness = mip / maxMip) and cosine-convolve a
// small irradiance cube. One command buffer; the kernels only read the source
// cube, so no inter-dispatch barriers are needed.
void MetalRenderer::Impl::bakeEnvironmentIBL() {
    if (!environmentCubemap || !prefilterPipeline || !irradiancePipeline) {
        envPrefilteredCube = nil;
        envIrradianceCube = nil;
        return;
    }

    MTLTextureDescriptor* preDesc = [[MTLTextureDescriptor alloc] init];
    preDesc.textureType = MTLTextureTypeCube;
    preDesc.pixelFormat = MTLPixelFormatRGBA16Float;
    preDesc.width = ENV_PREFILTER_SIZE;
    preDesc.height = ENV_PREFILTER_SIZE;
    preDesc.mipmapLevelCount = ENV_PREFILTER_MIPS;
    preDesc.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
    preDesc.storageMode = MTLStorageModePrivate;
    id<MTLTexture> prefiltered = [device newTextureWithDescriptor:preDesc];

    MTLTextureDescriptor* irrDesc = [[MTLTextureDescriptor alloc] init];
    irrDesc.textureType = MTLTextureTypeCube;
    irrDesc.pixelFormat = MTLPixelFormatRGBA16Float;
    irrDesc.width = ENV_IRRADIANCE_SIZE;
    irrDesc.height = ENV_IRRADIANCE_SIZE;
    irrDesc.mipmapLevelCount = 1;
    irrDesc.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
    irrDesc.storageMode = MTLStorageModePrivate;
    id<MTLTexture> irradiance = [device newTextureWithDescriptor:irrDesc];

    id<MTLCommandBuffer> cmd = [commandQueue commandBuffer];
    id<MTLComputeCommandEncoder> enc = [cmd computeCommandEncoder];
    MTLSize group = MTLSizeMake(8, 8, 1);

    [enc setComputePipelineState:prefilterPipeline];
    [enc setTexture:environmentCubemap atIndex:0];
    [enc setSamplerState:mipClampSampler atIndex:0];
    for (int mip = 0; mip < ENV_PREFILTER_MIPS; mip++) {
        id<MTLTexture> mipView =
            [prefiltered newTextureViewWithPixelFormat:MTLPixelFormatRGBA16Float
                                           textureType:MTLTextureTypeCube
                                                levels:NSMakeRange(mip, 1)
                                                slices:NSMakeRange(0, 6)];
        float roughness = static_cast<float>(mip) / (ENV_PREFILTER_MIPS - 1);
        int mipSize = ENV_PREFILTER_SIZE >> mip;
        MTLSize grid = MTLSizeMake(mipSize, mipSize, 1);
        [enc setTexture:mipView atIndex:1];
        [enc setBytes:&roughness length:sizeof(roughness) atIndex:0];
        for (int face = 0; face < 6; face++) {
            [enc setBytes:&face length:sizeof(face) atIndex:1];
            [enc dispatchThreadgroups:threadgroupsCovering(grid, group)
                threadsPerThreadgroup:group];
        }
    }

    [enc setComputePipelineState:irradiancePipeline];
    [enc setTexture:environmentCubemap atIndex:0];
    [enc setTexture:irradiance atIndex:1];
    [enc setSamplerState:mipClampSampler atIndex:0];
    MTLSize irrGrid = MTLSizeMake(ENV_IRRADIANCE_SIZE, ENV_IRRADIANCE_SIZE, 1);
    for (int face = 0; face < 6; face++) {
        [enc setBytes:&face length:sizeof(face) atIndex:0];
        [enc dispatchThreadgroups:threadgroupsCovering(irrGrid, group)
            threadsPerThreadgroup:group];
    }

    [enc endEncoding];
    [cmd commit];
    [cmd waitUntilCompleted];

    // Diagnostic scan: non-finite texels mean a kernel bug; an extreme max
    // luminance means the source sun is aliasing into fireflies.
    {
        std::vector<__fp16> texels;
        for (int mip = 0; mip < ENV_PREFILTER_MIPS; mip++) {
            int mipSize = ENV_PREFILTER_SIZE >> mip;
            MTLTextureDescriptor* stageDesc = [MTLTextureDescriptor
                texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                             width:mipSize height:mipSize mipmapped:NO];
            stageDesc.storageMode = MTLStorageModeShared;
            id<MTLTexture> staging = [device newTextureWithDescriptor:stageDesc];
            texels.resize(static_cast<size_t>(mipSize) * mipSize * 4);
            int badCount = 0;
            float maxLum = 0;
            for (int face = 0; face < 6; face++) {
                id<MTLCommandBuffer> scanCmd = [commandQueue commandBuffer];
                id<MTLBlitCommandEncoder> blit = [scanCmd blitCommandEncoder];
                [blit copyFromTexture:prefiltered
                          sourceSlice:static_cast<NSUInteger>(face) sourceLevel:static_cast<NSUInteger>(mip)
                         sourceOrigin:MTLOriginMake(0, 0, 0)
                           sourceSize:MTLSizeMake(mipSize, mipSize, 1)
                            toTexture:staging
                     destinationSlice:0 destinationLevel:0
                    destinationOrigin:MTLOriginMake(0, 0, 0)];
                [blit endEncoding];
                [scanCmd commit];
                [scanCmd waitUntilCompleted];
                [staging getBytes:texels.data()
                      bytesPerRow:static_cast<NSUInteger>(mipSize) * 4 * sizeof(__fp16)
                       fromRegion:MTLRegionMake2D(0, 0, mipSize, mipSize)
                      mipmapLevel:0];
                for (size_t i = 0; i < texels.size(); i += 4) {
                    float r = texels[i], g = texels[i + 1], b = texels[i + 2];
                    if (!std::isfinite(r) || !std::isfinite(g) || !std::isfinite(b)) {
                        badCount++;
                        continue;
                    }
                    maxLum = std::max(maxLum, 0.2126f * r + 0.7152f * g + 0.0722f * b);
                }
            }
            if (badCount > 0)
                NSLog(@"[ENV IBL] prefiltered mip %d: %d non-finite texels!", mip, badCount);
            else
                NSLog(@"[ENV IBL] prefiltered mip %d ok, max luminance %.1f", mip, maxLum);
        }
    }

    envPrefilteredCube = prefiltered;
    envIrradianceCube = irradiance;
}

// The physical sky's passes and what they draw into. Any that does not build leaves the sky off, and the day model then
// runs its classic day (supportsPhysicalSky), rather than a night in real units no shader here can show.
void MetalRenderer::Impl::createPhysicalSky(id<MTLLibrary> library) {
    const auto pipeline = [&](NSString* name) -> id<MTLComputePipelineState> {
        NSError* error = nil;
        id<MTLFunction> f = [library newFunctionWithName:name];
        id<MTLComputePipelineState> p = f ? [device newComputePipelineStateWithFunction:f error:&error] : nil;
        if (!p) NSLog(@"Physical sky: %@ did not build: %@", name, error);
        return p;
    };
    physicalViewPipeline = pipeline(@"physicalSkyView");
    physicalCubePipeline = pipeline(@"physicalSkyCube");
    physicalPrefilterPipeline = pipeline(@"physicalSkyPrefilter");
    physicalAerialPipeline = pipeline(@"physicalAerialVolume");
    luminancePipeline = pipeline(@"luminanceHistogram");
    localFillPipeline = pipeline(@"localGridFill");
    localBlurPipeline = pipeline(@"localGridBlur");
    for (auto& grid : localGrid) {
        MTLTextureDescriptor* d = [MTLTextureDescriptor new];
        d.textureType = MTLTextureType3D;
        d.pixelFormat = MTLPixelFormatRG16Float;
        d.width = kLocalGrid[0];
        d.height = kLocalGrid[1];
        d.depth = kLocalGrid[2];
        d.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        d.storageMode = MTLStorageModePrivate;
        grid = [device newTextureWithDescriptor:d];
    }
    for (auto& bins : luminanceBins)
        bins = [device newBufferWithLength:LuminanceMeter::BINS * sizeof(uint32_t) options:MTLResourceStorageModeShared];

    const auto texture = [&](MTLTextureType type, NSUInteger w, NSUInteger h, NSUInteger d, NSUInteger mips) {
        MTLTextureDescriptor* desc = [[MTLTextureDescriptor alloc] init];
        desc.textureType = type;
        desc.pixelFormat = MTLPixelFormatRGBA16Float;
        desc.width = w;
        desc.height = h;
        desc.depth = d;
        desc.mipmapLevelCount = mips;
        desc.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        desc.storageMode = MTLStorageModePrivate;
        return [device newTextureWithDescriptor:desc];
    };
    using Sizes = PhysicalSkySizes;
    defaultVolume = texture(MTLTextureType3D, 1, 1, 1, 1);
    physicalView = texture(MTLTextureType2D, Sizes::VIEW_W, Sizes::VIEW_H, 1, 1);
    physicalCube = texture(MTLTextureTypeCube, Sizes::CUBE, Sizes::CUBE, 1, Sizes::CUBE_SOURCE_MIPS);
    physicalRoughCube = texture(MTLTextureTypeCube, Sizes::CUBE, Sizes::CUBE, 1, Sizes::CUBE_ROUGH_MIPS);
    for (uint32_t mip = 0; mip < Sizes::CUBE_ROUGH_MIPS; ++mip)
        physicalRoughMips[mip] = [physicalRoughCube newTextureViewWithPixelFormat:MTLPixelFormatRGBA16Float
                                                                      textureType:MTLTextureTypeCube
                                                                           levels:NSMakeRange(mip, 1)
                                                                           slices:NSMakeRange(0, 6)];
    physicalAirLight = texture(MTLTextureType3D, Sizes::AERIAL, Sizes::AERIAL, Sizes::AERIAL, 1);
    physicalAirThrough = texture(MTLTextureType3D, Sizes::AERIAL, Sizes::AERIAL, Sizes::AERIAL, 1);
}

// --- GPU pass times (RT_GPU_TIMES) ---

void MetalRenderer::Impl::createPassClock() {
    id<MTLCounterSet> clock = nil;
    for (id<MTLCounterSet> set in device.counterSets)
        if ([set.name isEqualToString:MTLCommonCounterSetTimestamp]) clock = set;
    if (!clock || ![device supportsCounterSampling:MTLCounterSamplingPointAtStageBoundary]) {
        NSLog(@"[gpu] RT_GPU_TIMES: this GPU does not stamp its passes");
        return;
    }
    auto made = std::make_shared<PassClock>();
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        MTLCounterSampleBufferDescriptor* d = [[MTLCounterSampleBufferDescriptor alloc] init];
        d.counterSet = clock;
        d.sampleCount = PASS_STAMPS;
        d.storageMode = MTLStorageModeShared;
        NSError* error = nil;
        id<MTLCounterSampleBuffer> stamps = [device newCounterSampleBufferWithDescriptor:d error:&error];
        if (!stamps) {
            NSLog(@"[gpu] RT_GPU_TIMES: no room for the stamps: %@", error);
            return;
        }
        made->spare.push_back(stamps);
    }
    passClock = made;
}

void MetalRenderer::Impl::beginPassTimes() {
    passMarks.clear();
    passStampsUsed = 0;
    unmarkedPass = nullptr;
    passStamps = nil;
    if (!passClock) return;
    const std::lock_guard<std::mutex> hold(passClock->lock);
    if (passClock->spare.empty()) return;
    passStamps = passClock->spare.back();
    passClock->spare.pop_back();
}

// A part of the pass being opened, stamped at `begin` and at `begin + 1`.
void MetalRenderer::Impl::markPass(const char* pass, GpuSpan::Part part, NSUInteger begin) {
    // (a pass's vertices may be sorted before the work ahead of it is done; its pixels wait)
    if (unmarkedPass && part != GpuSpan::Part::VERTEX) {
        const auto before = std::find_if(passMarks.rbegin(), passMarks.rend(),
                                         [&](const PassMark& m) { return std::strcmp(m.pass, pass) != 0; });
        if (before != passMarks.rend()) {
            const PassMark between = {unmarkedPass, GpuSpan::Part::WHOLE, before->end, begin};
            passMarks.push_back(between);
        }
        unmarkedPass = nullptr;
    }
    passMarks.push_back({pass, part, begin, begin + 1});
    passStampsUsed = begin + 2;
}

id<MTLRenderCommandEncoder> MetalRenderer::Impl::renderPass(const char* name, MTLRenderPassDescriptor* desc) {
    MTLRenderPassSampleBufferAttachmentDescriptor* stamps = desc.sampleBufferAttachments[0];
    if (passStamps && passStampsUsed + 4 <= PASS_STAMPS) {
        const NSUInteger at = passStampsUsed;
        stamps.sampleBuffer = passStamps;
        stamps.startOfVertexSampleIndex = at;
        stamps.endOfVertexSampleIndex = at + 1;
        stamps.startOfFragmentSampleIndex = at + 2;
        stamps.endOfFragmentSampleIndex = at + 3;
        markPass(name, GpuSpan::Part::VERTEX, at);
        markPass(name, GpuSpan::Part::PIXELS, at + 2);
    }
    id<MTLRenderCommandEncoder> enc = [currentCommandBuffer renderCommandEncoderWithDescriptor:desc];
    stamps.sampleBuffer = nil;   // (the descriptor may open another pass)
    enc.label = @(name);
    return enc;
}

id<MTLComputeCommandEncoder> MetalRenderer::Impl::computePass(const char* name) {
    MTLComputePassDescriptor* desc = [MTLComputePassDescriptor computePassDescriptor];
    if (passStamps && passStampsUsed + 2 <= PASS_STAMPS) {
        desc.sampleBufferAttachments[0].sampleBuffer = passStamps;
        desc.sampleBufferAttachments[0].startOfEncoderSampleIndex = passStampsUsed;
        desc.sampleBufferAttachments[0].endOfEncoderSampleIndex = passStampsUsed + 1;
        markPass(name, GpuSpan::Part::WHOLE, passStampsUsed);
    }
    id<MTLComputeCommandEncoder> enc = [currentCommandBuffer computeCommandEncoderWithDescriptor:desc];
    enc.label = @(name);
    return enc;
}

id<MTLBlitCommandEncoder> MetalRenderer::Impl::blitPass(const char* name) {
    MTLBlitPassDescriptor* desc = [MTLBlitPassDescriptor blitPassDescriptor];
    if (passStamps && passStampsUsed + 2 <= PASS_STAMPS) {
        desc.sampleBufferAttachments[0].sampleBuffer = passStamps;
        desc.sampleBufferAttachments[0].startOfEncoderSampleIndex = passStampsUsed;
        desc.sampleBufferAttachments[0].endOfEncoderSampleIndex = passStampsUsed + 1;
        markPass(name, GpuSpan::Part::WHOLE, passStampsUsed);
    }
    id<MTLBlitCommandEncoder> enc = [currentCommandBuffer blitCommandEncoderWithDescriptor:desc];
    enc.label = @(name);
    return enc;
}

id<MTLAccelerationStructureCommandEncoder> MetalRenderer::Impl::rayPass(const char* name) {
    MTLAccelerationStructurePassDescriptor* desc = [MTLAccelerationStructurePassDescriptor accelerationStructurePassDescriptor];
    if (passStamps && passStampsUsed + 2 <= PASS_STAMPS) {
        desc.sampleBufferAttachments[0].sampleBuffer = passStamps;
        desc.sampleBufferAttachments[0].startOfEncoderSampleIndex = passStampsUsed;
        desc.sampleBufferAttachments[0].endOfEncoderSampleIndex = passStampsUsed + 1;
        markPass(name, GpuSpan::Part::WHOLE, passStampsUsed);
    }
    id<MTLAccelerationStructureCommandEncoder> enc = [currentCommandBuffer accelerationStructureCommandEncoderWithDescriptor:desc];
    enc.label = @(name);
    return enc;
}

void MetalRenderer::Impl::endPassTimes() {
    if (!passStamps) return;
    id<MTLCounterSampleBuffer> stamps = passStamps;
    passStamps = nil;
    const NSUInteger used = passStampsUsed;
    const std::vector<PassMark> marks = passMarks;
    auto clock = passClock;
    [currentCommandBuffer addCompletedHandler:^(id<MTLCommandBuffer> done) {
        NSData* read = used > 0 ? [stamps resolveCounterRange:NSMakeRange(0, used)] : nil;
        const std::lock_guard<std::mutex> hold(clock->lock);
        if (read && read.length >= used * sizeof(MTLCounterResultTimestamp)) {
            const auto* at = static_cast<const MTLCounterResultTimestamp*>(read.bytes);
            std::vector<GpuSpan> spans;
            for (const PassMark& m : marks)
                spans.push_back({m.pass, m.part, at[m.begin].timestamp, at[m.end].timestamp});
            clock->times.addFrame(spans);
            clock->commandBufferMs += (done.GPUEndTime - done.GPUStartTime) * 1000.0;
        }
        clock->spare.push_back(stamps);

        const double n = clock->times.frames();
        if (n < 120) return;
        std::string shares, parts;
        char text[128];
        for (const GpuPassTimes::Row& r : clock->times.rows()) {
            std::snprintf(text, sizeof text, "%s %.2f | ", r.pass, r.shareMs / n);
            shares += text;
            if (r.vertexMs + r.pixelsMs <= 0) continue;
            std::snprintf(text, sizeof text, "%s %.2f + %.2f | ", r.pass, r.vertexMs / n, r.pixelsMs / n);
            parts += text;
        }
        NSLog(@"[gpu] ms per frame: %stotal %.2f (the command buffer, waiting included: %.2f)", shares.c_str(),
              clock->times.busyMs() / n, clock->commandBufferMs / n);
        NSLog(@"[gpu] how long each was open, vertices + pixels, overlaps counted twice: %s", parts.c_str());
        clock->times.restart();
        clock->commandBufferMs = 0;
    }];
}

// The dome from the camera's height, then the same as a cubemap blurred for each roughness.
void MetalRenderer::Impl::drawPhysicalSky() {
    using Sizes = PhysicalSkySizes;
    const SkyViewParams params = skyViewParams(physicalFrame);
    const MTLSize group = MTLSizeMake(8, 8, 1);
    id<MTLComputeCommandEncoder> enc = computePass("sky");
    [enc setBytes:&params length:sizeof(params) atIndex:0];
    [enc setComputePipelineState:physicalViewPipeline];
    [enc setTexture:physicalView atIndex:0];
    [enc setTexture:textureOrWhite(physicalTransmittance) atIndex:1];
    [enc setTexture:textureOrWhite(physicalMultiScatter) atIndex:2];
    [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(Sizes::VIEW_W, Sizes::VIEW_H, 1), group)
        threadsPerThreadgroup:group];
    [enc setComputePipelineState:physicalCubePipeline];
    [enc setTexture:physicalCube atIndex:0];
    [enc setTexture:physicalView atIndex:1];
    [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(Sizes::CUBE, Sizes::CUBE, 6), group)
        threadsPerThreadgroup:group];
    [enc endEncoding];

    id<MTLBlitCommandEncoder> halve = blitPass("sky");
    [halve generateMipmapsForTexture:physicalCube];
    [halve endEncoding];

    enc = computePass("sky");
    [enc setComputePipelineState:physicalPrefilterPipeline];
    [enc setTexture:physicalCube atIndex:1];
    for (uint32_t mip = 0; mip < Sizes::CUBE_ROUGH_MIPS; ++mip) {
        const float roughness = static_cast<float>(mip) / (Sizes::CUBE_ROUGH_MIPS - 1);
        const NSUInteger side = std::max(Sizes::CUBE >> mip, 1u);
        [enc setTexture:physicalRoughMips[mip] atIndex:0];
        [enc setBytes:&roughness length:sizeof(roughness) atIndex:0];
        [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(side, side, 6), group) threadsPerThreadgroup:group];
    }
    [enc endEncoding];
}

// The air between this view's camera and what it looks at.
void MetalRenderer::Impl::drawPhysicalAir() {
    const simd_float4x4& view = cameraUniforms.view;
    const simd_float4x4& proj = cameraUniforms.projection;
    // (the view's rows: x right, y up, z back -- it looks down -Z)
    const auto row = [&](int r) { return Vec3(view.columns[0][r], view.columns[1][r], view.columns[2][r]); };
    const Vec3 right = row(0) * static_cast<Real>(1.0f / proj.columns[0][0]);
    const Vec3 up = row(1) * static_cast<Real>(1.0f / proj.columns[1][1]);
    // (an eye's picture is not centred on where it looks: its projection says by how much)
    const Vec3 forward = -row(2) + right * static_cast<Real>(proj.columns[2][0]) + up * static_cast<Real>(proj.columns[2][1]);
    const AerialVolumeParams params = aerialVolumeParams(physicalFrame, right, up, forward);
    const MTLSize group = MTLSizeMake(8, 8, 1);
    id<MTLComputeCommandEncoder> enc = computePass("sky");
    [enc setComputePipelineState:physicalAerialPipeline];
    [enc setTexture:physicalAirLight atIndex:0];
    [enc setTexture:physicalAirThrough atIndex:1];
    [enc setTexture:textureOrWhite(physicalTransmittance) atIndex:2];
    [enc setTexture:textureOrWhite(physicalMultiScatter) atIndex:3];
    [enc setBytes:&params length:sizeof(params) atIndex:0];
    [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(PhysicalSkySizes::AERIAL, PhysicalSkySizes::AERIAL, 1), group)
        threadsPerThreadgroup:group];
    [enc endEncoding];
}

// Count the scene's pixels by brightness; the reading lands when the GPU has finished the frame.
void MetalRenderer::Impl::meterLuminance(float low, float high, float centre) {
    if (!luminancePipeline || !sceneColorTexture) return;
    id<MTLBuffer> bins = luminanceBins[frameIndex];
    id<MTLBlitCommandEncoder> clear = blitPass("exposure");
    [clear fillBuffer:bins range:NSMakeRange(0, bins.length) value:0];
    [clear endEncoding];

    LuminanceUniforms u;
    u.log2Min = LuminanceMeter::LOG2_MIN;
    u.binsPerStop = LuminanceMeter::BINS / LuminanceMeter::LOG2_RANGE;
    u.stride = LuminanceMeter::STRIDE;
    u.centreWeight = LuminanceMeter::centreWeight16(centre);
    const NSUInteger stride = static_cast<NSUInteger>(LuminanceMeter::STRIDE);
    const MTLSize counted = MTLSizeMake((sceneColorTexture.width + stride - 1) / stride,
                                        (sceneColorTexture.height + stride - 1) / stride, 1);
    const MTLSize group = MTLSizeMake(16, 16, 1);   // (at least one thread to a bin: each carries one out)
    id<MTLComputeCommandEncoder> enc = computePass("exposure");
    [enc setComputePipelineState:luminancePipeline];
    [enc setTexture:sceneColorTexture atIndex:0];
    [enc setBuffer:bins offset:0 atIndex:0];
    [enc setBytes:&u length:sizeof(u) atIndex:1];
    [enc dispatchThreadgroups:threadgroupsCovering(counted, group) threadsPerThreadgroup:group];
    [enc endEncoding];

    const float exposed = lightUniforms.preExposure;
    auto slot = metered;
    [currentCommandBuffer addCompletedHandler:^(id<MTLCommandBuffer> done) {
        (void)done;
        LuminanceReading reading;
        if (!readLuminance(static_cast<const uint32_t*>([bins contents]), low, high, exposed, reading)) return;
        const std::lock_guard<std::mutex> hold(slot->lock);
        slot->reading = reading;
        slot->valid = true;
    }];
}

void MetalRenderer::Impl::fillLocalGrid(id<MTLTexture> scene) {
    const MTLSize group = MTLSizeMake(8, 8, 1), deep = MTLSizeMake(4, 4, 4);
    id<MTLComputeCommandEncoder> enc = computePass("local exposure");
    [enc setComputePipelineState:localFillPipeline];
    [enc setTexture:scene atIndex:0];
    [enc setTexture:localGrid[0] atIndex:1];
    [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(kLocalGrid[0], kLocalGrid[1], 1), group) threadsPerThreadgroup:group];
    [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
    [enc setComputePipelineState:localBlurPipeline];
    [enc setTexture:localGrid[0] atIndex:0];
    [enc setTexture:localGrid[1] atIndex:1];
    [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(kLocalGrid[0], kLocalGrid[1], kLocalGrid[2]), deep) threadsPerThreadgroup:deep];
    [enc endEncoding];
}

bool MetalRenderer::supportsPhysicalSky() const { return impl->physicalSkyBuilt(); }

void MetalRenderer::setSkyTables(const float* transmittance, int tw, int th, const float* multiScatter, int mw, int mh) {
    if (!transmittance || !multiScatter) return;
    // (a frame still drawing holds on to the textures it was given)
    if (impl->physicalTransmittance.valid()) removeTexture(impl->physicalTransmittance);
    if (impl->physicalMultiScatter.valid()) removeTexture(impl->physicalMultiScatter);
    impl->physicalTransmittance = uploadTextureHDR(tw, th, 3, transmittance);
    impl->physicalMultiScatter = uploadTextureHDR(mw, mh, 3, multiScatter);
}

// --- The volumetric clouds (shaders/metal/clouds.metal). What they are given comes from cloud_march_params.h, which
// Vulkan reads too: only where the camera and the sun are is said here.

static_assert(sizeof(CloudMarchParams) == sizeof(CloudUniforms), "the clouds' numbers, as the shader reads them");
static_assert(offsetof(CloudMarchParams, flash) == offsetof(CloudUniforms, flash), "...in the same order");
static_assert(sizeof(CloudShadowParams) == sizeof(LightUniforms) - offsetof(LightUniforms, cloudShadow),
              "the clouds' shadow, the lights' last four");

void MetalRenderer::setCloudMap(TextureHandle map, double originX, double originZ, float extent) {
    auto* t = map.valid() ? impl->textures.get(map) : nullptr;
    const bool on = t && *t && extent > 0.0f;
    impl->cloudMapTexture = on ? *t : nil;
    impl->cloudMap = cloudMapRect(on, originX, originZ, extent);
}

void MetalRenderer::resetTemporalHistory() {
    impl->occlusionNewest.valid = false;   // (another world hid other things)
    for (OcclusionDepth& o : impl->occlusionWritten) o.valid = false;
    impl->cloudHistory.valid = false;
    impl->aoHistoryValid = false;
    impl->lastCameraValid = false;
    impl->crowd.hasBefore = false;
    impl->scalerFresh = true;
}

// At the end of the frame, not in setLights: the weather map can be handed over after the lights are.
void MetalRenderer::Impl::writeCloudShadow() {
    const CloudShadowParams s = cloudShadowParams(cloudParams, cloudMap, cloudsActive);
    std::memcpy(&lightUniforms.cloudShadow, &s, sizeof(s));
    std::memcpy(static_cast<char*>([lightBufferCurrent() contents]) + offsetof(LightUniforms, cloudShadow), &s, sizeof(s));
}

// March at half size (rgb the light the clouds add, a the share of the scene that shows through), blend that with last
// frame's, and lay the result over the lit scene -- before the post computes, so SSR/bloom/DOF all see the clouded
// scene. `keepHistory` is off with a headset's two eyes: there is one history, and each eye would read the other's.
void MetalRenderer::Impl::drawClouds(int stepsOverride, const float* flash, bool keepHistory) {
    const int halfW = std::max(framebufferWidth / 2, 1), halfH = std::max(framebufferHeight / 2, 1);
    if (!cloudTexture || (int)cloudTexture.width != halfW || (int)cloudTexture.height != halfH) {
        MTLTextureDescriptor* d = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float width:halfW height:halfH mipmapped:NO];
        d.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        d.storageMode = MTLStorageModePrivate;
        cloudTexture = [device newTextureWithDescriptor:d];
        for (auto& t : cloudHistTexture) t = [device newTextureWithDescriptor:d];
        d.pixelFormat = MTLPixelFormatR32Float;
        cloudDepthTexture = [device newTextureWithDescriptor:d];
        cloudHistory.valid = false;   // (new pictures hold nothing to blend with)
    }

    const VolumetricCloudParams& cp = cloudParams;
    const auto vec = [](simd_float3 v) { return Vec3(v.x, v.y, v.z); };
    const GPULight& sun = lightUniforms.lights[0];
    CloudView view;
    // The camera's turn without its place: the view matrix with the translation left out
    simd_float4x4 turn = cameraUniforms.view;
    turn.columns[3] = simd_make_float4(0.0f, 0.0f, 0.0f, 1.0f);
    const auto wide = [](const simd_float4x4& m) {
        Mat4 out;
        for (int c = 0; c < 4; ++c)
            for (int r = 0; r < 4; ++r) out.m[r][c] = m.columns[c][r];
        return out;
    };
    view.clipFromOffset = wide(steadyProjection) * wide(turn);   // (they keep a history of their own: no jitter)
    view.eye = vec(cameraUniforms.cameraPosition);
    view.sunDirection = vec(sun.direction);
    view.sunColor = vec(sun.color);
    view.sunIntensity = sun.intensity;
    view.physicalSky = physicalOn ? &physicalFrame : nullptr;
    // Ambient reaching cloud interiors: the sky palette's zenith/horizon
    // mix, so the deck sits in the same light as the backdrop.
    view.skyLight = vec((lightUniforms.skyZenith + lightUniforms.skyHorizon) * 0.5f);
    // With the scattering sky on, redden the sun reaching the deck by the
    // per-channel Rayleigh+Mie transmittance at cloud altitude (a cheap
    // CPU air-mass integral) — sunset clouds go amber instead of staying
    // noon-white — and let the ambient sag with it toward dusk.
    if (skyActive) {
        const SkyScatteringParams& sp = skyParams;
        float h = std::max(0.5f * (cp.bottom + cp.top), 0.0f);
        float sunY = std::max(lightUniforms.skySunDir.y, 0.03f);
        float airMass = 1.0f / sunY;
        float mieExt = sp.mieBeta * 1.11f * sp.turbidity;
        float tauM = mieExt * sp.mieScaleHeight * std::exp(-h / sp.mieScaleHeight);
        float rhoR = std::exp(-h / sp.rayleighScaleHeight);
        const auto through = [&](double beta) {
            return std::exp(-(beta * sp.rayleighScaleHeight * rhoR + tauM) * airMass);
        };
        const Vec3 t(through(sp.rayleighBeta.x), through(sp.rayleighBeta.y), through(sp.rayleighBeta.z));
        view.sunColor = Vec3(view.sunColor.x * t.x, view.sunColor.y * t.y, view.sunColor.z * t.z);
        view.skyLight = view.skyLight * (0.25 + 0.75 * (0.2126 * t.x + 0.7152 * t.y + 0.0722 * t.z));
    }
    view.preExposure = lightUniforms.preExposure;
    view.time = cameraUniforms.windTime;
    view.flash = flash;
    view.map = cloudMap;
    view.sunMapCount = shadowEnabled && shadowMap ? shadowUniforms.cascadeCount : 0;
    for (int c = 0; c < view.sunMapCount; ++c)
        view.sunMaps[c] = reinterpret_cast<const float*>(&shadowUniforms.cascadeViewProjection[c]);
    view.stepsOverride = stepsOverride;
    view.keepHistory = keepHistory;
    const CloudMarchParams cu = cloudMarchParams(cp, view, cloudHistory);

    const auto fullscreen = [&](id<MTLTexture> target, id<MTLTexture> second, MTLLoadAction load,
                                id<MTLRenderPipelineState> pipeline) {
        MTLRenderPassDescriptor* pass = [MTLRenderPassDescriptor renderPassDescriptor];
        pass.colorAttachments[0].texture = target;
        pass.colorAttachments[0].loadAction = load;
        pass.colorAttachments[0].storeAction = MTLStoreActionStore;
        if (second) {
            pass.colorAttachments[1].texture = second;
            pass.colorAttachments[1].loadAction = load;
            pass.colorAttachments[1].storeAction = MTLStoreActionStore;
        }
        id<MTLRenderCommandEncoder> enc = renderPass("clouds", pass);
        [enc setRenderPipelineState:pipeline];
        return enc;
    };

    id<MTLRenderCommandEncoder> marchEnc =
        fullscreen(cloudTexture, cloudDepthTexture, MTLLoadActionDontCare, cloudPipeline);
    [marchEnc setFragmentTexture:depthTexture atIndex:0];
    [marchEnc setFragmentTexture:cloudBaseNoise atIndex:1];
    [marchEnc setFragmentTexture:cloudDetailNoise atIndex:2];
    [marchEnc setFragmentTexture:(cloudMapTexture ?: cloudWeatherNoise) atIndex:3];
    [marchEnc setFragmentTexture:cloudHighPatterns atIndex:4];
    [marchEnc setFragmentTexture:shadowMap atIndex:5];
    [marchEnc setFragmentBytes:&cu length:sizeof(cu) atIndex:0];
    [marchEnc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [marchEnc endEncoding];

    const int last = cloudHistCur;
    cloudHistCur = 1 - last;
    id<MTLRenderCommandEncoder> resolveEnc =
        fullscreen(cloudHistTexture[cloudHistCur], nil, MTLLoadActionDontCare, cloudResolvePipeline);
    [resolveEnc setFragmentTexture:cloudTexture atIndex:0];
    [resolveEnc setFragmentTexture:cloudHistTexture[last] atIndex:1];
    [resolveEnc setFragmentTexture:depthTexture atIndex:2];
    [resolveEnc setFragmentTexture:cloudDepthTexture atIndex:3];
    [resolveEnc setFragmentBytes:&cu length:sizeof(cu) atIndex:0];
    [resolveEnc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [resolveEnc endEncoding];

    id<MTLRenderCommandEncoder> compEnc =
        fullscreen(sceneColorTexture, nil, MTLLoadActionLoad, cloudCompositePipeline);   // (keep the scene)
    [compEnc setFragmentTexture:cloudHistTexture[cloudHistCur] atIndex:0];
    [compEnc setFragmentTexture:depthTexture atIndex:1];
    [compEnc setFragmentBytes:&cameraUniforms length:sizeof(CameraUniforms) atIndex:1];
    [compEnc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [compEnc endEncoding];
}

bool MetalRenderer::measuredSceneLuminance(float& log2Units) const {
    const std::lock_guard<std::mutex> hold(impl->metered->lock);
    if (impl->metered->valid) log2Units = impl->metered->reading.meanLog2;
    return impl->metered->valid;
}

bool MetalRenderer::measuredSceneLights(std::array<float, LuminanceMeter::LIGHT_SHARES.size()>& log2Units) const {
    const std::lock_guard<std::mutex> hold(impl->metered->lock);
    if (impl->metered->valid) log2Units = impl->metered->reading.lightsLog2;
    return impl->metered->valid;
}

bool MetalRenderer::measuredSceneHighlight(float& log2Units) const {
    const std::lock_guard<std::mutex> hold(impl->metered->lock);
    if (impl->metered->valid) log2Units = impl->metered->reading.highlightLog2;
    return impl->metered->valid;
}

// --- The rain (shaders/metal/rain.metal) ---

void MetalRenderer::Impl::createRain(id<MTLLibrary> library) {
    const auto kernel = [&](NSString* name) -> id<MTLComputePipelineState> {
        NSError* why = nil;
        id<MTLFunction> f = [library newFunctionWithName:name];
        id<MTLComputePipelineState> made = f ? [device newComputePipelineStateWithFunction:f error:&why] : nil;
        if (!made) NSLog(@"Rain pipeline error (%@): %@", name, why);
        return made;
    };
    rainLightPipeline = kernel(@"rainLightKernel");
    rainCoverPipeline = kernel(@"rainCover");
    rainMap = depthPicture(1);
}

id<MTLTexture> MetalRenderer::Impl::depthPicture(int size) {
    MTLTextureDescriptor* d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatDepth32Float
                                                                                width:static_cast<NSUInteger>(size)
                                                                               height:static_cast<NSUInteger>(size)
                                                                            mipmapped:NO];
    d.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    d.storageMode = MTLStorageModePrivate;
    return [device newTextureWithDescriptor:d];
}

// The weather where the camera is, and whether the rain map is due. As VulkanRenderer::setLights has it.
void MetalRenderer::Impl::rainHere(const Renderer& w) {
    const bool was = raining();
    const bool on = w.rainAtCamera > 0.0f || w.wetAtCamera > 0.0f;   // (kept while the ground dries)
    const Renderer::WetLook& look = w.wetLook;
    const simd_float4x4 vp = rain.rainVP;
    rain = {};
    rain.rainVP = vp;
    rainRedraw = false;
    if (!on) return;
    rain.rainMap = {1.0f, w.rainAtCamera, static_cast<float>(0.3 / (kRainMapAbove + kRainMapBelow)), 0.0f};
    rain.wet = {std::clamp(w.wetAtCamera, 0.0f, 1.0f), look.darken, look.soakedAt, look.filmFrom};
    rain.wetLook = {look.filmRoughness, look.wallFilm, look.porousSmooth, look.grass};
    rain.wetClass = {look.metal, look.glass, look.paint, look.foliage};
    static_assert(sizeof(rain.porosity) == sizeof(look.porosity) && sizeof(rain.film) == sizeof(look.film) &&
                  sizeof(rain.puddle) == sizeof(look.puddle));
    std::memcpy(rain.porosity, look.porosity, sizeof(look.porosity));
    std::memcpy(rain.film, look.film, sizeof(look.film));
    std::memcpy(rain.puddle, look.puddle, sizeof(look.puddle));
    rain.wetFilm = {look.filmGrass, look.filmFoliage, look.porousFilmRoughness, look.porousRelief};
    rain.puddles = {look.puddleStart, look.puddleCover, 1.0f / std::max(0.1f, look.puddleDipM), look.puddleGutter};
    rain.puddles2 = {look.puddleDarken, look.ripple, look.rippleM, look.puddleReflect};
    rain.puddles3 = {look.puddleEdge, look.puddleRim, 0.0f, 0.0f};
    rain.people = {look.clothes, look.clothesFilmRoughness, 0.0f, 0.0f};
    std::memcpy(&rain.rainDrops, w.rainDrops, sizeof(rain.rainDrops));
    std::memcpy(&rain.rainWind, w.rainWind, sizeof(rain.rainWind));
    std::memcpy(&rain.rainParts, w.rainParts, sizeof(rain.rainParts));
    std::memcpy(&rain.rainRings, w.rainRings, sizeof(rain.rainRings));
    rain.rainParts.z = std::clamp(w.puddleAtCamera, 0.0f, 1.0f);

    // Its box moves in steps, so nothing in it shimmers between; and it is drawn again every 2 s for what streams in or
    // out round a still camera.
    if (rainMap.width == 1) rainMap = depthPicture(RAIN_MAP_SIZE);
    Vec3 centre;
    const CascadeFit fit = computeRainFit(currentCameraPos, kRainMapRadius, kRainMapStep, kRainMapAbove, kRainMapBelow, &centre,
                                          RAIN_MAP_SIZE);
    const auto now = std::chrono::steady_clock::now();
    if (was && now - rainDrawnAt <= std::chrono::seconds(2) && (centre - rainCentre).length() <= 1e-6) return;
    rainDrawnAt = now;
    rainFit = fit;
    rainCentre = centre;
    rain.rainVP = toSimd(fit.viewProj);
    rainRedraw = true;
}

// ...and what the shaders read of this frame's camera and sun beside it
RainUniforms MetalRenderer::Impl::rainAsSeen() const {
    RainUniforms u = rain;
    u.cameraPosition = simd_make_float4(cameraUniforms.cameraPosition, lightUniforms.preExposure);
    u.wind1 = {0.0f, 0.0f, 0.0f, cameraUniforms.windTime};
    u.aoApply = {0.0f, cameraUniforms.screenSize.x, cameraUniforms.screenSize.y, 0.0f};
    u.skySunDir = simd_make_float4(lightUniforms.skySunDir, lightUniforms.skySunIntensity);
    u.skySunColor = simd_make_float4(lightUniforms.skySunColor, 0.0f);
    return u;
}

// The far rain's near light, a small picture a ring (rainLightKernel). Not for a headset: its two views would share it.
void MetalRenderer::Impl::lightTheFarRain() {
    static const bool off = [] { const char* v = std::getenv("RT_RAIN_LIGHT_PASS"); return v && std::string(v) == "0"; }();
    if (off || !rainLightPipeline || !raining() || rain.rainMap.y <= 0.0f || rain.rainDrops.w <= 0.0f || clusterUniforms.on == 0)
        return;
    const NSUInteger across = 4 * std::max(1, (framebufferWidth + 7) / 8), down = std::max(1, (framebufferHeight + 7) / 8);
    if (!rainLightTexture || rainLightTexture.width != across || rainLightTexture.height != down) {
        MTLTextureDescriptor* d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                                                                     width:across height:down mipmapped:NO];
        d.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        d.storageMode = MTLStorageModePrivate;
        rainLightTexture = [device newTextureWithDescriptor:d];
    }
    rain.rainLit.x = 1.0f;
    const RainUniforms u = rainAsSeen();
    id<MTLComputeCommandEncoder> enc = computePass("rain light");
    [enc setComputePipelineState:rainLightPipeline];
    [enc setBytes:&u length:sizeof(u) atIndex:0];
    [enc setBuffer:lightBufferCurrent() offset:0 atIndex:1];
    [enc setBytes:&clusterUniforms length:sizeof(clusterUniforms) atIndex:2];
    [enc setBuffer:clusterLightRing[lightRingIndex] offset:0 atIndex:3];
    [enc setBuffer:clusterCells[frameIndex] offset:0 atIndex:4];
    [enc setBuffer:clusterIndices[frameIndex] offset:0 atIndex:5];
    [enc setBytes:&cameraUniforms.invViewProjection length:sizeof(simd_float4x4) atIndex:6];
    [enc setTexture:rainMap atIndex:0];
    [enc setTexture:defaultWhiteTexture atIndex:1];
    [enc setTexture:rainLightTexture atIndex:2];
    [enc setBuffer:probesHeld ? lightProbes.state() : noProbes offset:0 atIndex:7];   // (as last frame left them)
    [enc setBuffer:probesHeld ? lightProbes.slots : noProbes offset:0 atIndex:8];
    [enc setTexture:probesHeld ? lightProbes.light : defaultWhiteTexture atIndex:3];
    [enc setTexture:probesHeld ? lightProbes.reach : defaultWhiteTexture atIndex:4];
    [enc setSamplerState:shadowSampler atIndex:0];
    const MTLSize group = MTLSizeMake(8, 8, 1);
    [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(across, down, 1), group) threadsPerThreadgroup:group];
    [enc endEncoding];
}

// Ask the rain map who is under cover (queryRainCover); the answers come back when the GPU has done this frame.
void MetalRenderer::Impl::askRainCover() {
    std::vector<Renderer::RainQuery> asked;
    asked.swap(rainAsked);
    if (!raining() || asked.empty() || !rainCoverPipeline) return;
    static_assert(sizeof(Renderer::RainQuery) == 16 && sizeof(Renderer::RainQuery) * Renderer::kRainQueriesMax <= 4096,
                  "rain.metal's RainQueryPoint, few enough to go with the commands");
    id<MTLBuffer> open = [device newBufferWithLength:asked.size() * sizeof(float) options:MTLResourceStorageModeShared];
    id<MTLComputeCommandEncoder> enc = computePass("rain cover");
    [enc setComputePipelineState:rainCoverPipeline];
    [enc setBytes:asked.data() length:asked.size() * sizeof(Renderer::RainQuery) atIndex:0];
    [enc setBuffer:open offset:0 atIndex:1];
    [enc setBytes:&rain length:sizeof(rain) atIndex:2];
    [enc setTexture:rainMap atIndex:0];
    [enc setSamplerState:shadowSampler atIndex:0];
    [enc dispatchThreads:MTLSizeMake(asked.size(), 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [enc endEncoding];
    std::shared_ptr<RainAnswers> to = rainAnswers;
    [currentCommandBuffer addCompletedHandler:^(id<MTLCommandBuffer> done) {
        if (done.status != MTLCommandBufferStatusCompleted) return;
        const float* share = static_cast<const float*>([open contents]);
        std::lock_guard<std::mutex> hold(to->lock);
        std::vector<Renderer::RainAnswer>& ready = to->ready;
        for (size_t k = 0; k < asked.size(); ++k)
            ready.push_back(Renderer::RainAnswer{asked[k].x, asked[k].y, asked[k].z, asked[k].id, share[k]});
        const size_t most = 4u * Renderer::kRainQueriesMax;   // (nobody reading: keep the newest)
        if (ready.size() > most) ready.erase(ready.begin(), ready.end() - static_cast<std::ptrdiff_t>(most));
    }];
}

int MetalRenderer::shadowCascades(CascadeFit* out) const {
    const int count = impl->shadowEnabled ? impl->activeCascadeCount : 0;
    for (int c = 0; c < count; ++c) out[c] = impl->cascadeFits[c];
    return count;
}

bool MetalRenderer::rainReach(CascadeFit& out) const {
    if (!impl->rainRedraw) return false;   // (only on a frame the map is drawn)
    out = impl->rainFit;
    out.own = true;
    return true;
}

void MetalRenderer::queryRainCover(const std::vector<RainQuery>& nearestFirst) {
    const size_t n = std::min(nearestFirst.size(), static_cast<size_t>(kRainQueriesMax));
    impl->rainAsked.assign(nearestFirst.begin(), nearestFirst.begin() + static_cast<std::ptrdiff_t>(n));
}

std::vector<Renderer::RainAnswer> MetalRenderer::rainCoverAnswers() {
    std::vector<RainAnswer> out;
    std::lock_guard<std::mutex> hold(impl->rainAnswers->lock);
    out.swap(impl->rainAnswers->ready);
    return out;
}

// --- The near scene for rays (ray_scene.h), and the lamps' shadows traced in it (shaders/metal/lamp_shadow.metal) ---

void MetalRenderer::Impl::createRays(id<MTLLibrary> library) {
    MTLTextureDescriptor* t = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRG32Uint
                                                                                width:1
                                                                               height:1
                                                                            mipmapped:NO];
    noLampShadows = [device newTextureWithDescriptor:t];
    const uint32_t none[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    [noLampShadows replaceRegion:MTLRegionMake2D(0, 0, 1, 1) mipmapLevel:0 withBytes:none bytesPerRow:sizeof(none)];
    noProbes = [device newBufferWithLength:sizeof(GiState) options:MTLResourceStorageModeShared];   // (Metal gives it zeroed)

    // (an M1 or M2 can trace, but with its ordinary cores, which have the picture to draw)
    const char* asked = std::getenv("RT_RAYS");
    const std::string rays = asked ? asked : "";
    if (rays == "0" || !device.supportsRaytracing) return;
    if (rays != "1" && ![device supportsFamily:MTLGPUFamilyApple9]) return;
    if (surface && surface->xrViewCount() > 0) return;
    NSError* error = nil;
    const auto kernel = [&](NSString* name) -> id<MTLComputePipelineState> {
        id<MTLFunction> f = [library newFunctionWithName:name];
        id<MTLComputePipelineState> made = f ? [device newComputePipelineStateWithFunction:f error:&error] : nil;
        if (!made) NSLog(@"Ray pipeline error (%@): %@", name, error);
        return made;
    };
    lampShadowPipeline = kernel(@"lampShadows");
    lampSmoothPipeline = kernel(@"lampShadowSmooth");
    raysOn = lampShadowPipeline && lampSmoothPipeline;
    giPipeline = kernel(@"giUpdate");
    if (giPipeline.maxTotalThreadsPerThreadgroup < 64) giPipeline = nil;   // (a thread a ray)

    if (device.readWriteTextureSupport != MTLReadWriteTextureTier2) return;
    rayReflectPipeline = kernel(@"rayReflect");
    rayReflectSmoothPipeline = kernel(@"rayReflectSmooth");
    MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
    d.vertexFunction = [library newFunctionWithName:@"vertexComposite"];
    d.fragmentFunction = [library newFunctionWithName:@"fragmentRayReflect"];
    MTLRenderPipelineColorAttachmentDescriptor* out = d.colorAttachments[0];
    out.pixelFormat = MTLPixelFormatRGBA16Float;
    out.blendingEnabled = YES;
    out.sourceRGBBlendFactor = out.destinationRGBBlendFactor = MTLBlendFactorOne;
    out.writeMask = MTLColorWriteMaskAll & ~MTLColorWriteMaskAlpha;
    rayReflectAddPipeline = [device newRenderPipelineStateWithDescriptor:d error:&error];
    if (!rayReflectAddPipeline) NSLog(@"Ray pipeline error (fragmentRayReflect): %@", error);
}

bool MetalRenderer::supportsRayQuery() const { return impl->raysOn; }

// What rays may meet, as the engine picked it: the still half when it was picked again, the movers every frame.
void MetalRenderer::setRayScene(const RayNear& staticNearestFirst, uint64_t staticRevision, const RayNear& moversNearestFirst,
                                float memoryShare, const float rules[7]) {
    if (!impl->raysOn) return;
    RayScene& scene = impl->rayScene;
    if (!scene.ready()) {   // a share of what is free now, and never more than 1.5 GB (as on Vulkan)
        const double advised = static_cast<double>(impl->device.recommendedMaxWorkingSetSize);
        const double spare = std::max(0.0, advised - static_cast<double>(impl->device.currentAllocatedSize));
        scene.init(impl->device, static_cast<size_t>(std::min(spare * std::clamp(memoryShare, 0.0f, 0.5f), 1536.0 * 1048576.0)));
        NSLog(@"[rt] near scene: at most %.0f MB", scene.budget() / 1048576.0);
    }
    impl->rayNear = rules[0];
    impl->rayFade = rules[1];
    impl->rayRoughest = rules[2];
    impl->windowNear = rules[3];
    impl->windowFade = rules[4];
    impl->lampShadowCount = std::clamp(static_cast<int>(rules[5]), 0, 4);
    impl->lampShadowShare = std::clamp(rules[6], 0.0f, 1.0f);
    const auto placed = [impl = impl.get()](const RayNear& from) {
        std::vector<RayScene::Instance> to;
        to.reserve(from.size());
        for (const auto& [distance, r] : from) {
            RayScene::Instance in;
            in.mesh = r.mesh;
            in.mask = r.material.opacity < 0.999f                               ? RayScene::GLASS
                      : (r.material.flags & RenderMaterial::FLAG_ALPHA_TEST) ? RayScene::CUTOUT
                                                                             : RayScene::SOLID;
            in.frontOnly = (r.material.flags & RenderMaterial::FLAG_FRONT_ONLY) != 0;
            rayTransformRows(r.transform, in.rows);
            const RenderMaterial& m = r.material;
            in.surface.albedoRough = simd_make_float4(static_cast<float>(m.albedo.x), static_cast<float>(m.albedo.y),
                                                       static_cast<float>(m.albedo.z), m.roughness);
            in.surface.emissionMetal = simd_make_float4(static_cast<float>(m.emission.x), static_cast<float>(m.emission.y),
                                                         static_cast<float>(m.emission.z), m.metallic);
            in.surface.flags = m.flags;
            in.surface.opacity = std::clamp(static_cast<float>(m.opacity), 0.0f, 1.0f);
            const uint32_t maps = rayPicturesOf(m);
            const auto picture = [&](int k, uint32_t bit, TextureHandle handle, uint64_t& name) {
                id<MTLTexture> __strong* held = (maps & bit) ? impl->textures.get(handle) : nullptr;
                if (!held || !*held) return;
                in.pictures[k] = *held;
                name = (*held).gpuResourceID._impl;
            };
            picture(0, 1u, m.albedoMap, in.surface.color);
            picture(1, 2u, m.metallicRoughnessMap, in.surface.finish);
            picture(2, 16u, m.emissiveMap, in.surface.glow);
            to.push_back(in);
        }
        return to;
    };
    if (staticRevision != impl->rayStillRevision) {
        impl->rayStillRevision = staticRevision;
        scene.setStill(placed(staticNearestFirst));
    }
    scene.setMovers(placed(moversNearestFirst));
}

void MetalRenderer::Impl::buildRayScene() {
    rayScene.record([this] { return rayPass("ray scene"); }, frameIndex, static_cast<uint64_t>(frameCount),
                    [this](MeshHandle handle, RayScene::Mesh& m) {
                        const GPUMesh* mesh = meshes.get(handle);
                        if (!mesh) return false;
                        m = {mesh->vertexBuffer, mesh->indexBuffer, mesh->indexCount, mesh->vertexFloats,
                             mesh->posed ? mesh->posed->shape : 0};
                        return true;
                    });
    static const bool log = std::getenv("RT_DUMP_STATS") != nullptr;
    if (log && frameCount % 300 == 0) {
        const RayScene::Stats& s = rayScene.stats;
        NSLog(@"[rt] near scene: %u instances (%u left out), %u meshes, %u built and %u refitted this frame; %.0f of %.0f MB", s.instances,
              s.leftOut, s.structures, s.built, s.refitted, s.bytes / 1048576.0, rayScene.budget() / 1048576.0);
    }
}

// `averaged`: something gathers the frames (MetalFX), without which a pixel in four a frame would crawl. RT_LAMP_SHADOWS=0
// is the A/B. By day no lamp shines, and nothing is built or traced for them.
bool MetalRenderer::Impl::lampShadowsDue(bool averaged) const {
    static const bool off = [] { const char* e = std::getenv("RT_LAMP_SHADOWS"); return e && std::strcmp(e, "0") == 0; }();
    return raysOn && !off && averaged && lampsShadow && lampShadowCount > 0 && physicalOn && clusterUniforms.on != 0 &&
           rayScene.ready();
}

void MetalRenderer::Impl::traceLampShadows(bool keepHistory) {
    const NSUInteger w = (depthTexture.width + 1) / 2, h = (depthTexture.height + 1) / 2;
    if (!lampShadowMask) {
        MTLTextureDescriptor* t = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRG32Uint
                                                                                    width:w
                                                                                   height:h
                                                                                mipmapped:NO];
        t.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        t.storageMode = MTLStorageModePrivate;
        lampShadowTraced = [device newTextureWithDescriptor:t];
        lampShadowMask = [device newTextureWithDescriptor:t];
        t.pixelFormat = MTLPixelFormatRGBA32Uint;
        for (id<MTLTexture> __strong& k : lampShadowKept) k = [device newTextureWithDescriptor:t];
        lampShadowKeptAt = 0;
    }
    const uint64_t now = static_cast<uint64_t>(frameCount);
    static const bool average = !cloud_params_detail::envOff("RT_LAMP_SHADOW_HISTORY");   // (=0: each frame by itself, the A/B)
    const bool past = average && keepHistory && lastCameraValid && lampShadowKeptAt != 0 && lampShadowKeptAt + 1 == now;
    const LampShadowUniforms u = {rayNear, rayFade, lampShadowCount, lampShadowShare, static_cast<uint32_t>(frameCount) & 1023u,
                                  past ? 0.9f : 0.0f, lastCamera.viewProjectionNoJitter, lastCamera.cameraPosition};
    id<MTLComputeCommandEncoder> enc = computePass("lamp shadows");
    [enc setComputePipelineState:lampShadowPipeline];
    [enc setBytes:&cameraUniforms length:sizeof(cameraUniforms) atIndex:0];
    [enc setBytes:&u length:sizeof(u) atIndex:1];
    [enc setBytes:&clusterUniforms length:sizeof(clusterUniforms) atIndex:2];
    [enc setBuffer:clusterLightRing[lightRingIndex] offset:0 atIndex:3];
    [enc setBuffer:clusterCells[frameIndex] offset:0 atIndex:4];
    [enc setBuffer:clusterIndices[frameIndex] offset:0 atIndex:5];
    rayScene.bind(enc, 6);
    [enc setTexture:depthTexture atIndex:0];
    [enc setTexture:viewNormalTexture atIndex:1];
    [enc setTexture:lampShadowTraced atIndex:2];
    const MTLSize group = MTLSizeMake(8, 8, 1);
    const MTLSize groups = threadgroupsCovering(MTLSizeMake(w, h, 1), group);
    [enc dispatchThreadgroups:groups threadsPerThreadgroup:group];
    [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
    [enc setComputePipelineState:lampSmoothPipeline];
    [enc setTexture:lampShadowMask atIndex:2];
    [enc setTexture:lampShadowTraced atIndex:3];
    [enc setTexture:lampShadowKept[(now + 1) & 1] atIndex:4];
    [enc setTexture:lampShadowKept[now & 1] atIndex:5];
    [enc dispatchThreadgroups:groups threadsPerThreadgroup:group];
    [enc endEncoding];
    lampShadowKeptAt = now;
}

// THIS FRAME'S SHARE OF THE LIGHT PROBES, before the scene reads them. (Metal waits for one pass's writes before a later
// one's reads by itself.)
void MetalRenderer::Impl::gatherProbes(bool onSurfaces, int debugView) {
    const simd_float3 eye = cameraUniforms.cameraPosition;
    id<MTLBlitCommandEncoder> copy = blitPass("light probes");
    const std::vector<GiRound> rounds = lightProbes.begin(copy, frameIndex, Vec3(eye.x, eye.y, eye.z), onSurfaces, clockJumped, debugView);
    [copy endEncoding];
    const RainUniforms wet = rainAsSeen();
    id<MTLComputeCommandEncoder> enc = computePass("light probes");
    [enc setComputePipelineState:giPipeline];
    [enc setBuffer:lightBufferCurrent() offset:0 atIndex:1];
    [enc setBytes:&clusterUniforms length:sizeof(clusterUniforms) atIndex:2];
    [enc setBuffer:clusterPipeline ? clusterLightRing[lightRingIndex] : lightBufferCurrent() offset:0 atIndex:3];
    [enc setBuffer:clusterPipeline ? clusterCells[frameIndex] : lightBufferCurrent() offset:0 atIndex:4];
    [enc setBuffer:clusterPipeline ? clusterIndices[frameIndex] : lightBufferCurrent() offset:0 atIndex:5];
    rayScene.bind(enc, 6);
    rayScene.bindSurfaces(enc, 7);
    [enc setBytes:&wet length:sizeof(wet) atIndex:8];
    [enc setBuffer:lightProbes.state() offset:0 atIndex:9];
    [enc setBuffer:lightProbes.slots offset:0 atIndex:10];
    [enc setBuffer:lightProbes.slotsBefore offset:0 atIndex:11];
    [enc setBytes:&ground length:sizeof(ground) atIndex:12];
    [enc setTexture:lightProbes.light atIndex:0];
    [enc setTexture:lightProbes.reach atIndex:1];
    [enc setTexture:lightProbes.lightBefore atIndex:2];
    [enc setTexture:lightProbes.reachBefore atIndex:3];
    [enc setTexture:(cloudMapTexture ?: defaultWhiteTexture) atIndex:4];
    [enc setTexture:rainMap atIndex:5];
    [enc setTexture:defaultWhiteTexture atIndex:6];
    [enc setTexture:physicalView atIndex:7];
    for (NSUInteger k = 0; k < 4; ++k) [enc setTexture:textureOrWhite(groundLayers[k]) atIndex:8 + k];
    [enc setTexture:textureOrWhite(terrainCoverTex) atIndex:12];
    [enc setTexture:textureOrWhite(terrainMacroTex) atIndex:13];
    [enc setSamplerState:shadowSampler atIndex:0];
    [enc setSamplerState:linearWrapSampler atIndex:1];
    for (const GiRound& r : rounds) {   // a threadgroup a probe, a thread a ray
        [enc setBytes:&r length:sizeof(r) atIndex:0];
        [enc dispatchThreadgroups:MTLSizeMake(lightProbes.countOf(r), 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    }
    [enc endEncoding];
    probesHeld = true;
    if (lightProbes.dumpWanted) {
        id<MTLBlitCommandEncoder> back = blitPass("light probes read back");
        lightProbes.dump(currentCommandBuffer, back, lightUniforms.preExposure, lightUniforms.ambientTint.x * lightUniforms.ambientMultiplier);
        [back endEncoding];
    }
}

// --- The reflection probes (reflect_probes.h) ---

void MetalRenderer::Impl::createStreetProbes(id<MTLLibrary> library) {
    MTLTextureDescriptor* t = [[MTLTextureDescriptor alloc] init];
    t.textureType = MTLTextureTypeCubeArray;
    t.pixelFormat = MTLPixelFormatRGBA16Float;
    t.width = t.height = t.arrayLength = 1;
    t.usage = MTLTextureUsageShaderRead;
    noReflectLight = [device newTextureWithDescriptor:t];

    NSError* error = nil;
    const auto face = [&](NSString* vertexStage, NSString* fragmentStage) {
        MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
        d.vertexFunction = [library newFunctionWithName:vertexStage];
        d.fragmentFunction = [library newFunctionWithName:fragmentStage];
        for (int i = 0; i < 3; ++i) d.colorAttachments[i].pixelFormat = MTLPixelFormatRGBA16Float;
        d.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        id<MTLRenderPipelineState> made = [device newRenderPipelineStateWithDescriptor:d error:&error];
        if (!made) NSLog(@"Reflection probe pipeline error (%@): %@", vertexStage, error);
        return made;
    };
    const auto kernel = [&](NSString* name) {
        id<MTLComputePipelineState> made = [device newComputePipelineStateWithFunction:[library newFunctionWithName:name] error:&error];
        if (!made) NSLog(@"Reflection probe pipeline error (%@): %@", name, error);
        return made;
    };
    probeFacePipeline = face(@"vertexMainInstanced", @"fragmentProbeCaptureInstanced");
    probeFaceGroundPipeline = face(@"terrainVertexMain", @"fragmentProbeCapture");
    probeFaceWaterPipeline = face(@"vertexWater", @"fragmentProbeCapture");
    probeRelightPipeline = kernel(@"probeRelight");
    probePrefilterPipeline = kernel(@"probePrefilter");
}

bool MetalRenderer::supportsProbeCapture() const {
    return impl->probeFacePipeline && impl->probeFaceGroundPipeline && impl->probeFaceWaterPipeline && impl->probeRelightPipeline &&
           impl->probePrefilterPipeline && impl->physicalSkyBuilt();
}
void MetalRenderer::beginProbeFace(uint32_t probe, int face, const Vec3& eye) { impl->streetProbes.beginFace(probe, face, eye); }
void MetalRenderer::endProbeFace() { impl->streetProbes.endFace(); }

// This frame's faces: what stands round a probe, drawn unlit into its layers. The picture is mirrored left to right, as a
// cubemap's faces are, so its triangles wind the other way.
void MetalRenderer::Impl::captureProbeFaces() {
    const auto faces = streetProbes.takeFaces();
    if (faces.empty() || !streetProbes.make(device)) return;
    size_t rows = 0;
    for (const auto* f : faces) rows += f->draws.size();
    roomFor(device, streetProbes.instances[frameIndex], rows * sizeof(GPUInstanceData));
    auto* out = static_cast<GPUInstanceData*>(streetProbes.instances[frameIndex].contents);
    uint32_t written = 0;
    for (auto* f : faces) {
        MTLRenderPassDescriptor* pass = [MTLRenderPassDescriptor renderPassDescriptor];
        for (int i = 0; i < 3; ++i) {
            pass.colorAttachments[i].texture = streetProbes.seen[i];
            pass.colorAttachments[i].slice = static_cast<NSUInteger>(f->probe * 6 + f->face);
            pass.colorAttachments[i].loadAction = MTLLoadActionClear;
            pass.colorAttachments[i].storeAction = MTLStoreActionStore;
            pass.colorAttachments[i].clearColor = i == 2 ? MTLClearColorMake(0, 0, 0, 1e4) : MTLClearColorMake(0, 0, 0, 0);   // (as far as the sky)
        }
        pass.depthAttachment.texture = streetProbes.faceDepth;
        pass.depthAttachment.loadAction = MTLLoadActionClear;
        pass.depthAttachment.storeAction = MTLStoreActionDontCare;
        pass.depthAttachment.clearDepth = 0.0;   // reverse-Z: far

        CameraUniforms eye = cameraUniforms;
        const CubeFaceBasis basis = cubeFaceBasis(f->face);
        eye.viewProjection = eye.viewProjectionNoJitter = toSimd(Mat4::reverseZ() * cubeFaceViewProjection(f->face, f->eye, 0.1, 600.0));
        eye.view = toSimd(Mat4::lookAt(f->eye, f->eye + basis.forward, basis.up));
        eye.cameraPosition = toSimd3(f->eye);
        eye.wireColor = eye.rays = eye.window = simd_make_float4(0.0f, 0.0f, 0.0f, 0.0f);
        ShadowUniforms noShadow = {};   // (nor a debug view: a face drawn in one would keep its colours)
        noShadow.shadowMapSize = shadowMapSize;

        id<MTLRenderCommandEncoder> enc = renderPass("probe faces", pass);
        [enc setFrontFacingWinding:MTLWindingCounterClockwise];
        [enc setDepthStencilState:depthStateOpaque];
        [enc setVertexBytes:&eye length:sizeof(eye) atIndex:1];
        [enc setFragmentBytes:&eye length:sizeof(eye) atIndex:1];
        [enc setFragmentBuffer:lightBufferCurrent() offset:0 atIndex:4];
        [enc setFragmentBytes:&noShadow length:sizeof(noShadow) atIndex:5];
        [enc setFragmentSamplerState:shadowSampler atIndex:0];
        [enc setFragmentSamplerState:mipClampSampler atIndex:1];
        bindGroundMaps(enc);
        bindRain(enc, true);
        // (and what a lit fragment stage names, though this one lights nothing)
        const ProbeUniforms noProbe = {};
        const EnvUniforms env = {0, 0, static_cast<int32_t>(PhysicalSkySizes::CUBE_ROUGH_MIPS) - 1, 2};
        [enc setFragmentBytes:&noProbe length:sizeof(noProbe) atIndex:6];
        [enc setFragmentBuffer:probeBuffer offset:0 atIndex:7];
        [enc setFragmentBytes:&env length:sizeof(env) atIndex:8];
        bindLampLists(enc, false);
        bindProbes(enc, false);
        bindStreetProbes(enc);
        for (NSUInteger slot : {2, 17, 18, 23}) [enc setFragmentTexture:defaultWhiteTexture atIndex:slot];
        [enc setFragmentTexture:shadowMap atIndex:0];
        [enc setFragmentTexture:probeCubemapArray atIndex:1];
        [enc setFragmentTexture:physicalRoughCube atIndex:8];
        [enc setFragmentTexture:physicalRoughCube atIndex:9];
        [enc setFragmentTexture:defaultVolume atIndex:15];
        [enc setFragmentTexture:defaultVolume atIndex:16];

        std::stable_sort(f->draws.begin(), f->draws.end(), DrawCall::byBatch);
        [enc setRenderPipelineState:probeFacePipeline];
        for (size_t i = 0; i < f->draws.size();) {
            const DrawCall& first = f->draws[i];
            const uint32_t from = written;
            const size_t start = i;
            for (; i < f->draws.size() && f->draws[i].batchesWith(first); ++i) out[written++] = f->draws[i].instance();
            const GPUMesh* mesh = meshes.get(first.meshHandle);
            if (!mesh) continue;
            const bool wet = first.material.surface() == RenderMaterial::Surface::Water || first.material.surface() == RenderMaterial::Surface::River;
            bindVertices(enc, *mesh);
            [enc setVertexBytes:&first.draw length:sizeof(DrawUniforms) atIndex:3];
            [enc setFragmentBytes:&first.draw length:sizeof(DrawUniforms) atIndex:9];
            [enc setCullMode:(first.material.opacity < 1.0f || wet ? MTLCullModeNone : cullModeOf(first.material))];
            bindMaterialTextures(enc, first.material);
            const auto draw = [&](NSUInteger count) {
                [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:mesh->indexCount indexType:MTLIndexTypeUInt32
                               indexBuffer:mesh->indexBuffer indexBufferOffset:0 instanceCount:count];
            };
            if (!wet) {
                [enc setVertexBuffer:streetProbes.instances[frameIndex] offset:from * sizeof(GPUInstanceData) atIndex:2];
                draw(i - start);
                continue;
            }
            // (water has a vertex stage of its own, for the sea's rings and waves: a draw each)
            [enc setRenderPipelineState:probeFaceWaterPipeline];
            [enc setVertexTexture:textureOrWhite(first.material.aoMap) atIndex:0];
            [enc setVertexTexture:textureOrWhite(first.material.metallicRoughnessMap) atIndex:1];
            [enc setVertexTexture:textureOrWhite(first.material.emissiveMap) atIndex:2];
            for (size_t k = start; k < i; ++k) {
                ModelUniforms model;
                model.model = toSimdModel(f->draws[k].transform);
                model.normalMatrix = inverseTranspose(model.model);
                const MaterialUniforms material = materialUniformsOf(f->draws[k].material);
                [enc setVertexBytes:&model length:sizeof(model) atIndex:2];
                [enc setFragmentBytes:&material length:sizeof(material) atIndex:3];
                draw(1);
            }
            [enc setRenderPipelineState:probeFacePipeline];
        }
        // the ground: the camera's own nodes (a probe near it sees the same ground, if not all of it)
        [enc setRenderPipelineState:probeFaceGroundPipeline];
        [enc setCullMode:MTLCullModeBack];
        for (const TerrainDrawCall& node : terrainDrawCalls) {
            const GPUMesh* mesh = meshes.get(node.meshHandle);
            if (!mesh) continue;
            MaterialUniforms material = materialUniformsOf(node.material);
            material.flags |= RenderMaterial::FLAG_TERRAIN;
            const DrawUniforms du = drawUniformsOf(node.material);
            bindMaterialTextures(enc, node.material);
            [enc setFragmentBytes:&material length:sizeof(material) atIndex:3];
            [enc setFragmentBytes:&du length:sizeof(du) atIndex:9];
            drawTerrainNode(enc, node, *mesh);
        }
        [enc endEncoding];
    }
}

// A few probes lit as the scene is now, then blurred into their rougher levels.
void MetalRenderer::Impl::relightProbes(const ShadowUniforms& shadows) {
    const std::vector<int> turns = streetProbes.light ? streetProbes.takeTurns() : std::vector<int>{};
    if (turns.empty()) return;
    using Set = ReflectProbeSet<DrawCall>;
    ShadowUniforms sun = shadows;
    if (!shadowEnabled) sun.cascadeCount = 0;
    const MTLSize group = MTLSizeMake(8, 8, 1);
    id<MTLComputeCommandEncoder> enc = computePass("probes relit");
    [enc setComputePipelineState:probeRelightPipeline];
    [enc setBuffer:lightBufferCurrent() offset:0 atIndex:1];
    [enc setBytes:&clusterUniforms length:sizeof(clusterUniforms) atIndex:2];
    [enc setBuffer:clusterPipeline ? clusterLightRing[lightRingIndex] : lightBufferCurrent() offset:0 atIndex:3];
    [enc setBuffer:clusterPipeline ? clusterCells[frameIndex] : lightBufferCurrent() offset:0 atIndex:4];
    [enc setBuffer:clusterPipeline ? clusterIndices[frameIndex] : lightBufferCurrent() offset:0 atIndex:5];
    [enc setBytes:&sun length:sizeof(sun) atIndex:6];
    [enc setBytes:&cameraUniforms length:sizeof(cameraUniforms) atIndex:7];
    [enc setBytes:&ground length:sizeof(ground) atIndex:8];
    for (NSUInteger k = 0; k < 3; ++k) [enc setTexture:streetProbes.seen[k] atIndex:k];
    [enc setTexture:streetProbes.levels[0] atIndex:3];
    [enc setTexture:physicalRoughCube atIndex:4];
    [enc setTexture:shadowMap atIndex:5];
    [enc setTexture:textureOrWhite(terrainHorizonTex) atIndex:6];
    [enc setTexture:(cloudMapTexture ?: defaultWhiteTexture) atIndex:7];
    [enc setSamplerState:shadowSampler atIndex:0];
    [enc setSamplerState:mipClampSampler atIndex:1];
    for (int i : turns) {
        const Vec3& at = streetProbes.probe(i).position;
        const simd_float4 probe = simd_make_float4(toSimd3(at), static_cast<float>(i));
        [enc setBytes:&probe length:sizeof(probe) atIndex:0];
        [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(Set::SIDE, Set::SIDE, 6), group) threadsPerThreadgroup:group];
    }
    [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
    [enc setComputePipelineState:probePrefilterPipeline];
    [enc setTexture:streetProbes.sharpest atIndex:1];
    for (NSUInteger mip = 1; mip < Set::MIPS; ++mip) {
        [enc setTexture:streetProbes.levels[mip] atIndex:0];
        const NSUInteger side = Set::SIDE >> mip;
        for (int i : turns) {
            const simd_float2 rule = {static_cast<float>(mip) / (Set::MIPS - 1), static_cast<float>(i)};
            [enc setBytes:&rule length:sizeof(rule) atIndex:0];
            [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(side, side, 6), group) threadsPerThreadgroup:group];
        }
    }
    [enc endEncoding];
}

// The level's (`render.gi`). Without rays for them: the sky's light alone, as before.
void MetalRenderer::setGlobalIllumination(const GiSettings& settings) {
    GiSettings s = settings;
    if (!impl->raysOn || !impl->giPipeline) s.on = false;
    impl->probesHeld = false;
    impl->lightProbes.set(impl->device, s);
    if (s.on && !impl->lightProbes.on()) NSLog(@"[gi] no memory for the light probes: off");
    if (impl->lightProbes.on())
        NSLog(@"[gi] light probes on: %dx%dx%d at %.1f m, %dx%dx%d at %.1f m, %d a frame", s.counts[0][0], s.counts[0][1], s.counts[0][2],
              s.spacing[0], s.counts[1][0], s.counts[1][1], s.counts[1][2], s.spacing[1], s.probesPerFrame);
}
bool MetalRenderer::giGroundColumns(int box, const Vec3& camera, double& x0, double& z0, double& spacing, int& nx, int& nz) const {
    return impl->lightProbes.groundColumns(box, camera, x0, z0, spacing, nx, nz);
}
void MetalRenderer::setGiGround(int box, double x0, double z0, double spacing, int nx, int nz, const std::vector<float>& heights) {
    impl->lightProbes.setGround(box, x0, z0, spacing, nx, nz, heights);
}
void MetalRenderer::setRoomProbes(const std::vector<Vec3>& positions, const std::vector<uint8_t>& placed,
                                  const std::vector<RoomProbeGrid>& grids, uint64_t key) {
    impl->lightProbes.rooms.set(positions, placed, grids, key, LightProbes::clock());
}
void MetalRenderer::requestGiDump() { impl->lightProbes.dumpWanted = true; }
bool MetalRenderer::giDump(GiProbeDump& out) const { return impl->lightProbes.dumped(out); }

// `wanted`: the picture's settings and the view being drawn have them. RT_RT_REFLECT=0 is the A/B.
bool MetalRenderer::Impl::reflectionsDue(bool wanted) const {
    static const bool off = [] { const char* e = std::getenv("RT_RT_REFLECT"); return e && std::strcmp(e, "0") == 0; }();
    return raysOn && !off && wanted && rayReflectPipeline && rayReflectSmoothPipeline && rayReflectAddPipeline && ssrTexture &&
           physicalOn && rayNear > 0.0f && rayRoughest > 0.0f && rayScene.ready();
}

// The viewer is inside something with panes of its own, and one is near enough. RT_GLASS_RAYS=0 is the A/B.
bool MetalRenderer::Impl::windowsDue() const {
    static const bool off = [] { const char* e = std::getenv("RT_GLASS_RAYS"); return e && std::strcmp(e, "0") == 0; }();
    return !off && windowPipeline && windowInstancedPipeline && windowNear > 0.0f && lightUniforms.viewerBoxA.w > 0.0f &&
           lightUniforms.glass.x == 1.0f && std::any_of(transparentDrawCalls.begin(), transparentDrawCalls.end(), isPane);
}

id<MTLRenderCommandEncoder> MetalRenderer::Impl::windowPass() {
    if (!windowGbuffer) {
        MTLTextureDescriptor* t = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:GBUFFER_FORMAT
                                                                                    width:depthTexture.width
                                                                                   height:depthTexture.height
                                                                                mipmapped:NO];
        t.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
        t.storageMode = MTLStorageModePrivate;
        windowGbuffer = [device newTextureWithDescriptor:t];
        t.pixelFormat = MTLPixelFormatR32Float;
        windowDepth = [device newTextureWithDescriptor:t];
    }
    MTLRenderPassDescriptor* pass = [MTLRenderPassDescriptor renderPassDescriptor];
    pass.colorAttachments[0].texture = windowGbuffer;
    pass.colorAttachments[1].texture = windowDepth;
    for (int i = 0; i < 2; ++i) {
        pass.colorAttachments[i].loadAction = MTLLoadActionClear;
        pass.colorAttachments[i].clearColor = MTLClearColorMake(0.0, 0.0, 0.0, 0.0);
        pass.colorAttachments[i].storeAction = MTLStoreActionStore;
    }
    pass.depthAttachment.texture = depthTexture;   // (tested, not written)
    pass.depthAttachment.loadAction = MTLLoadActionLoad;
    pass.depthAttachment.storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> enc = renderPass("windows", pass);
    [enc setFrontFacingWinding:MTLWindingClockwise];
    [enc setCullMode:MTLCullModeBack];
    return enc;
}

// Their rays, their smoothing (which holds the screen-space reflections back where they answer), and their light added to
// the scene.
void MetalRenderer::Impl::traceReflections(const CameraUniforms& camera, id<MTLTexture> gbuffer, id<MTLTexture> depth, const char* pass,
                                           const char* addPass) {
    const EnvUniforms env = {0, 0, static_cast<int32_t>(PhysicalSkySizes::CUBE_ROUGH_MIPS) - 1, 2};
    const NSUInteger w = ssrTexture.width, h = ssrTexture.height;
    if (!rayReflectRaw) {
        MTLTextureDescriptor* t = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                                                                    width:w
                                                                                   height:h
                                                                                mipmapped:NO];
        t.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        t.storageMode = MTLStorageModePrivate;
        rayReflectRaw = [device newTextureWithDescriptor:t];
        rayReflectOut = [device newTextureWithDescriptor:t];
    }
    const RainUniforms wet = rainAsSeen();
    id<MTLComputeCommandEncoder> enc = computePass(pass);
    [enc setComputePipelineState:rayReflectPipeline];
    [enc setBytes:&camera length:sizeof(camera) atIndex:0];
    [enc setBuffer:lightBufferCurrent() offset:0 atIndex:1];
    [enc setBytes:&clusterUniforms length:sizeof(clusterUniforms) atIndex:2];
    [enc setBuffer:clusterPipeline ? clusterLightRing[lightRingIndex] : lightBufferCurrent() offset:0 atIndex:3];
    [enc setBuffer:clusterPipeline ? clusterCells[frameIndex] : lightBufferCurrent() offset:0 atIndex:4];
    [enc setBuffer:clusterPipeline ? clusterIndices[frameIndex] : lightBufferCurrent() offset:0 atIndex:5];
    rayScene.bind(enc, 6);
    rayScene.bindSurfaces(enc, 7);
    [enc setBytes:&wet length:sizeof(wet) atIndex:8];
    [enc setBytes:&env length:sizeof(env) atIndex:9];
    [enc setTexture:depth atIndex:0];
    [enc setTexture:gbuffer atIndex:1];
    [enc setTexture:rayReflectRaw atIndex:2];
    [enc setTexture:(cloudMapTexture ?: defaultWhiteTexture) atIndex:3];
    [enc setTexture:rainMap atIndex:4];
    [enc setTexture:defaultWhiteTexture atIndex:5];
    [enc setTexture:physicalRoughCube atIndex:6];
    [enc setBuffer:streetProbeState offset:0 atIndex:10];
    [enc setTexture:(streetProbes.light ?: noReflectLight) atIndex:7];
    [enc setSamplerState:shadowSampler atIndex:0];
    [enc setSamplerState:mipClampSampler atIndex:1];
    const MTLSize group = MTLSizeMake(8, 8, 1);
    const MTLSize groups = threadgroupsCovering(MTLSizeMake(w, h, 1), group);
    [enc dispatchThreadgroups:groups threadsPerThreadgroup:group];
    [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
    [enc setComputePipelineState:rayReflectSmoothPipeline];
    [enc setTexture:rayReflectOut atIndex:3];
    [enc setTexture:ssrTexture atIndex:4];
    [enc dispatchThreadgroups:groups threadsPerThreadgroup:group];
    [enc endEncoding];

    MTLRenderPassDescriptor* over = [MTLRenderPassDescriptor renderPassDescriptor];
    over.colorAttachments[0].texture = sceneColorTexture;
    over.colorAttachments[0].loadAction = MTLLoadActionLoad;
    over.colorAttachments[0].storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> add = renderPass(addPass, over);
    [add setRenderPipelineState:rayReflectAddPipeline];
    [add setFragmentBytes:&camera length:sizeof(camera) atIndex:0];
    [add setFragmentTexture:depth atIndex:0];
    [add setFragmentTexture:rayReflectOut atIndex:1];
    [add drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [add endEncoding];
}

// --- The sun through glass (shaders/metal/shadows.metal) ---

void MetalRenderer::Impl::createSunGlass(id<MTLLibrary> library) {
    MTLTextureDescriptor* t = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRG32Uint
                                                                                width:SUN_GLASS_MAP_SIZE
                                                                               height:SUN_GLASS_MAP_SIZE
                                                                            mipmapped:NO];
    t.textureType = MTLTextureType2DArray;
    t.arrayLength = RT_MAX_CASCADES;
    t.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    t.storageMode = MTLStorageModePrivate;
    sunGlass = [device newTextureWithDescriptor:t];
    t.textureType = MTLTextureType2D;
    t.arrayLength = 1;
    t.pixelFormat = MTLPixelFormatDepth32Float;
    t.usage = MTLTextureUsageRenderTarget;
    // (only the pass itself wants its depth: on Apple's GPUs it never leaves the tile)
    if ([device supportsFamily:MTLGPUFamilyApple1]) t.storageMode = MTLStorageModeMemoryless;
    sunGlassDepth = [device newTextureWithDescriptor:t];

    MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
    d.vertexFunction = [library newFunctionWithName:@"vertexShadowGlass"];
    d.fragmentFunction = [library newFunctionWithName:@"fragmentShadowGlass"];
    d.colorAttachments[0].pixelFormat = MTLPixelFormatRG32Uint;
    d.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
    NSError* error = nil;
    sunGlassPipeline = [device newRenderPipelineStateWithDescriptor:d error:&error];
    if (!sunGlassPipeline) NSLog(@"Glass map pipeline error: %@", error);

    // No pane anywhere, before anything can read it.
    id<MTLCommandBuffer> clear = [commandQueue commandBuffer];
    for (int c = 0; c < RT_MAX_CASCADES; ++c)
        [[clear renderCommandEncoderWithDescriptor:sunGlassPass(c)] endEncoding];
    [clear commit];
}

// A pass over one cascade's layer, which starts with no pane.
MTLRenderPassDescriptor* MetalRenderer::Impl::sunGlassPass(int cascade) {
    MTLRenderPassDescriptor* pass = [MTLRenderPassDescriptor renderPassDescriptor];
    pass.colorAttachments[0].texture = sunGlass;
    pass.colorAttachments[0].slice = static_cast<NSUInteger>(cascade);
    pass.colorAttachments[0].loadAction = MTLLoadActionClear;
    pass.colorAttachments[0].clearColor = MTLClearColorMake(0x3F800000u, 0x3F800000u, 0, 0);   // (1.0f: no pane, all the sun)
    pass.colorAttachments[0].storeAction = MTLStoreActionStore;
    pass.depthAttachment.texture = sunGlassDepth;
    pass.depthAttachment.loadAction = MTLLoadActionClear;
    pass.depthAttachment.clearDepth = 1.0;
    pass.depthAttachment.storeAction = MTLStoreActionDontCare;
    return pass;
}

// --- The game's UI (shaders/metal/ui.metal) ---

void MetalRenderer::submitUi(const std::vector<UiQuad>& quads) {
    impl->uiQuads.insert(impl->uiQuads.end(), quads.begin(), quads.end());   // every system's, in order
}

void MetalRenderer::Impl::createUi(id<MTLLibrary> library) {
    MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
    d.vertexFunction = [library newFunctionWithName:@"vertexUi"];
    d.fragmentFunction = [library newFunctionWithName:@"fragmentUi"];
    MTLRenderPipelineColorAttachmentDescriptor* out = d.colorAttachments[0];
    out.pixelFormat = surface->colorPixelFormat();
    out.blendingEnabled = YES;
    out.sourceRGBBlendFactor = MTLBlendFactorSourceAlpha;
    out.destinationRGBBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
    out.sourceAlphaBlendFactor = MTLBlendFactorOne;
    out.destinationAlphaBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
    NSError* error = nil;
    uiPipeline = [device newRenderPipelineStateWithDescriptor:d error:&error];
    if (!uiPipeline) NSLog(@"UI pipeline error: %@", error);
}

void MetalRenderer::Impl::drawUi(id<MTLRenderCommandEncoder> encoder) {
    if (uiQuads.empty() || !uiPipeline || displayWidth <= 0 || displayHeight <= 0) return;
    id<MTLBuffer> rows = [device newBufferWithLength:uiQuads.size() * sizeof(UiQuadData)
                                             options:MTLResourceStorageModeShared];
    UiQuadData* row = static_cast<UiQuadData*>([rows contents]);
    for (const Renderer::UiQuad& q : uiQuads) {
        for (int k = 0; k < 4; ++k) row->corners[k] = simd_make_float4(q.x[k], q.y[k], q.u[k], q.v[k]);
        row->tint = simd_make_float4(q.r, q.g, q.b, q.a);
        ++row;
    }
    const simd_float2 size = simd_make_float2(static_cast<float>(displayWidth), static_cast<float>(displayHeight));
    [encoder setRenderPipelineState:uiPipeline];
    [encoder setVertexBuffer:rows offset:0 atIndex:0];
    [encoder setVertexBytes:&size length:sizeof(size) atIndex:1];
    [encoder setFragmentSamplerState:linearClampSampler atIndex:0];
    for (size_t first = 0; first < uiQuads.size();) {   // a run of one texture is one draw, and the order is kept
        size_t end = first + 1;
        while (end < uiQuads.size() && uiQuads[end].texture == uiQuads[first].texture) ++end;
        [encoder setFragmentTexture:textureOrWhite(uiQuads[first].texture) atIndex:0];
        [encoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6 instanceCount:end - first
                   baseInstance:first];
        first = end;
    }
}

std::string MetalRenderer::memoryReport() const {
    double meshBytes = 0, textureBytes = 0;
    size_t meshCount = 0, packedCount = 0, textureCount = 0;
    impl->meshes.forEach([&](MeshHandle, const GPUMesh& m) {
        ++meshCount;
        packedCount += m.vertexFloats == sizeof(GpuVertexPacked) / sizeof(float);
        meshBytes += static_cast<double>(m.vertexBuffer.allocatedSize + m.indexBuffer.allocatedSize);
    });
    impl->textures.forEach([&](TextureHandle, const id<MTLTexture>& t) {
        ++textureCount;
        textureBytes += static_cast<double>(t.allocatedSize);
    });
    char line[256];
    std::snprintf(line, sizeof(line), "meshes %zu (%zu of the standard vertex) %.0f MB, textures %zu %.0f MB; all this program holds on the GPU %.0f MB, "
                  "of %.0f MB advised", meshCount, packedCount, meshBytes / 1048576.0, textureCount, textureBytes / 1048576.0,
                  impl->device.currentAllocatedSize / 1048576.0, impl->device.recommendedMaxWorkingSetSize / 1048576.0);
    return line;
}

// --- Clustered lights (shaders/metal/cluster_bin.metal) ---

void MetalRenderer::Impl::createClusters(id<MTLLibrary> library) {
    const char* asked = std::getenv("RT_CLUSTERED");
    if (asked && std::string(asked) == "0") return;
    NSError* error = nil;
    id<MTLFunction> f = [library newFunctionWithName:@"clusterBin"];
    id<MTLComputePipelineState> made = f ? [device newComputePipelineStateWithFunction:f error:&error] : nil;
    if (!made || made.maxTotalThreadsPerThreadgroup < 64) {
        NSLog(@"Clustered lights: the binning did not build, so 32 lights a frame: %@", error);
        return;
    }
    // (RT_CLUSTER_CHECK reads the lists back, so then they lie where the CPU can)
    const MTLResourceOptions where = std::getenv("RT_CLUSTER_CHECK") ? MTLResourceStorageModeShared : MTLResourceStorageModePrivate;
    for (auto& b : clusterLightRing)
        b = [device newBufferWithLength:CLUSTER_MAX_LIGHTS * sizeof(GPUClusterLight) options:MTLResourceStorageModeShared];
    const size_t froxels = static_cast<size_t>(clusterGrid.cells()) + WORLD_BOXES;
    for (auto& b : clusterCells) b = [device newBufferWithLength:froxels * sizeof(uint32_t) options:where];
    for (auto& b : clusterIndices) b = [device newBufferWithLength:froxels * CLUSTER_SLOTS * sizeof(uint32_t) options:where];
    clusterPipeline = made;
}

// This frame's lists, from the lamps setLights was given and the camera that will draw them.
void MetalRenderer::Impl::binLights() {
    ClusterUniforms& u = clusterUniforms;
    u.on = 0;
    if (!clusterPipeline || !hasLastCamera || lastCameraState.projection == CameraProjection::Orthographic) return;
    if (surface && surface->xrViewCount() > 0) return;   // (a headset's views are not the camera the lists are made for)
    u.view = cameraUniforms.view;
    u.tilesX = clusterGrid.tilesX;
    u.tilesY = clusterGrid.tilesY;
    u.slices = clusterGrid.slices;
    u.lightCount = static_cast<int32_t>(clusterLights.size());
    u.zNear = clusterGrid.zNear;
    u.zFar = clusterGrid.zFar;
    u.tanHalfY = static_cast<float>(std::tan(degreesToRadians(lastCameraState.fovDegrees) * 0.5));
    u.tanHalfX = u.tanHalfY * static_cast<float>(lastCameraState.aspectRatio);
    u.slicesPerLog = static_cast<float>(clusterGrid.slices) / std::log(clusterGrid.zFar / clusterGrid.zNear);
    u.on = 1;
    const simd_int3 boxes = {WORLD_BOXES_ACROSS, WORLD_BOXES_UP, WORLD_BOXES_ACROSS};
    u.boxCount = simd_make_int4(boxes, raysOn ? 1 : 0);
    for (int k = 0; k < 3; ++k)   // (on the boxes' own lattice, so that none slides as the camera moves)
        u.boxes[k] = (std::floor(cameraUniforms.cameraPosition[k] / WORLD_BOX_SIDE) - static_cast<float>(boxes[k] / 2)) * WORLD_BOX_SIDE;
    u.boxes.w = WORLD_BOX_SIDE;
    id<MTLComputeCommandEncoder> enc = computePass("lights");
    [enc setComputePipelineState:clusterPipeline];
    [enc setBytes:&u length:sizeof(u) atIndex:0];
    [enc setBuffer:clusterLightRing[lightRingIndex] offset:0 atIndex:1];
    [enc setBuffer:clusterCells[frameIndex] offset:0 atIndex:2];
    [enc setBuffer:clusterIndices[frameIndex] offset:0 atIndex:3];
    [enc dispatchThreadgroups:MTLSizeMake(static_cast<NSUInteger>(clusterGrid.cells() + (raysOn ? WORLD_BOXES : 0)), 1, 1)
        threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [enc endEncoding];
    if (std::getenv("RT_CLUSTER_CHECK") && frameCount % 120 == 0) checkClusters();
}

// RT_CLUSTER_CHECK=1: every 120 frames, once the GPU has made the lists, hold them against buildClusters' from the same
// lamps and camera, froxel by froxel.
void MetalRenderer::Impl::checkClusters() {
    std::vector<ClusterLight> lights;
    for (const GPUClusterLight& l : clusterLights)
        lights.push_back({Vec3(l.positionIntensity.x, l.positionIntensity.y, l.positionIntensity.z), l.typeRange.y});
    const Mat4 view = Mat4::lookAt(lastCameraState.position, lastCameraState.target, lastCameraState.up);
    const float tanHalfY = clusterUniforms.tanHalfY, aspect = static_cast<float>(lastCameraState.aspectRatio);
    const ClusterGrid grid = clusterGrid;
    id<MTLBuffer> cells = clusterCells[frameIndex], indices = clusterIndices[frameIndex];
    [currentCommandBuffer addCompletedHandler:^(id<MTLCommandBuffer> done) {
        if (done.status != MTLCommandBufferStatusCompleted) return;
        ClusterLists cpu;
        buildClusters(grid, view, tanHalfY, aspect, lights, cpu, CLUSTER_SLOTS);
        const uint32_t* cell = static_cast<const uint32_t*>([cells contents]);
        const uint32_t* index = static_cast<const uint32_t*>([indices contents]);
        int differ = 0, missing = 0, extra = 0, differCapped = 0;
        for (int c = 0; c < grid.cells(); ++c) {
            const uint32_t want = cpu.offsetCount[static_cast<size_t>(c)];
            std::vector<uint32_t> a(cpu.indices.begin() + (want & 0xFFFFFFu), cpu.indices.begin() + (want & 0xFFFFFFu) + (want >> 24));
            std::vector<uint32_t> b(index + (cell[c] & 0xFFFFFFu), index + (cell[c] & 0xFFFFFFu) + (cell[c] >> 24));
            std::sort(a.begin(), a.end());
            if (a == b) continue;
            ++differ;
            if (a.size() == size_t(CLUSTER_SLOTS)) { ++differCapped; continue; }
            std::vector<uint32_t> only;
            std::set_difference(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(only));
            missing += static_cast<int>(only.size());
            only.clear();
            std::set_difference(b.begin(), b.end(), a.begin(), a.end(), std::back_inserter(only));
            extra += static_cast<int>(only.size());
        }
        NSLog(@"[clusters] check: %zu lights, busiest froxel %d; GPU against CPU over %d froxels: %d differ (%d lights "
              @"missing, %d extra), %d of them at the cap", lights.size(), cpu.maxInCell, grid.cells(), differ, missing, extra, differCapped);
    }];
}

int MetalRenderer::lightCapacity() const {
    const bool headset = impl->surface && impl->surface->xrViewCount() > 0;
    return impl->clusterPipeline && !headset ? Impl::CLUSTER_MAX_LIGHTS : 31;
}

// --- Meshes that follow bones (shaders/metal/posed.metal; ADR-0821) ---

void MetalRenderer::Impl::createPosed(id<MTLLibrary> library) {
    NSError* error = nil;
    id<MTLFunction> f = [library newFunctionWithName:@"posePoints"];
    posePipeline = f ? [device newComputePipelineStateWithFunction:f error:&error] : nil;
    if (!posePipeline) NSLog(@"The posing of characters did not build, so they stand still: %@", error);
}

bool MetalRenderer::supportsPosedMeshes() const { return impl->posePipeline != nil; }

MeshHandle MetalRenderer::uploadPosedMesh(const RenderMesh& mesh, const std::vector<VertexWeights>& weights) {
    // (a tangent that is data would be turned as if it were a direction)
    if (!impl->posePipeline || mesh.tangentIsData || mesh.vertices.empty() || weights.size() != mesh.vertices.size()) return uploadMesh(mesh);
    PreparedMesh p;
    p.bounds = computeBoundingSphere(mesh.vertices.data(), mesh.vertices.size());
    p.layout = static_cast<uint32_t>(packVertices(mesh, p.vertexBytes));
    const MeshHandle handle = impl->uploadBytes(p, mesh.indices, mesh.materialIndex);   // (whole: its groups' boxes would be the rest's)
    GPUMesh* made = impl->meshes.get(handle);
    if (!made) return handle;
    std::vector<PosedInfluence> influences;
    influences.reserve(weights.size());
    for (const VertexWeights& w : weights) influences.push_back(packInfluence(w));
    made->posed = std::make_shared<GPUMesh::Posed>();
    GPUMesh::Posed& posed = *made->posed;
    posed.vertexCount = static_cast<uint32_t>(mesh.vertices.size());
    posed.reaches = jointReaches(mesh.vertices, influences);
    for (const JointReach& r : posed.reaches) posed.joints = std::max(posed.joints, r.joint + 1);
    posed.rest = made->vertexBuffer;
    posed.influences = [impl->device newBufferWithBytes:influences.data() length:influences.size() * sizeof(PosedInfluence)
                                                options:MTLResourceStorageModeShared];
    made->vertexBuffer = [impl->device newBufferWithLength:p.vertexBytes.size() + mesh.vertices.size() * 3 * sizeof(float)
                                                   options:MTLResourceStorageModeShared];
    std::memcpy(made->vertexBuffer.contents, p.vertexBytes.data(), p.vertexBytes.size());   // (at rest until it is posed)
    return handle;
}

void MetalRenderer::poseMeshes(const std::vector<MeshHandle>& meshes, const std::vector<float>& rows, bool cut) {
    const auto shared = std::make_shared<const std::vector<float>>(rows);
    for (MeshHandle handle : meshes) {
        GPUMesh* mesh = impl->meshes.get(handle);
        if (!mesh || !mesh->posed || rows.size() < mesh->posed->joints * 12u) continue;
        GPUMesh::Posed& posed = *mesh->posed;
        if (!posed.rows) impl->posing.push_back(handle);   // (else a frame was not drawn, and this pose takes that one's place)
        posed.rows = shared;
        posed.fresh = posed.fresh || cut;
        mesh->bounds = posedBounds(posed.reaches, rows.data());
    }
}

void MetalRenderer::Impl::encodePose(id<MTLComputeCommandEncoder> enc, const GPUMesh& mesh, id<MTLBuffer> rows, size_t rowsAt) {
    const GPUMesh::Posed& posed = *mesh.posed;
    const PoseUniforms u = {mesh.vertexFloats, posed.lastAt(mesh.vertexFloats), posed.fresh ? 1u : 0u};
    [enc setBuffer:posed.rest offset:0 atIndex:0];
    [enc setBuffer:posed.influences offset:0 atIndex:1];
    [enc setBuffer:rows offset:rowsAt atIndex:2];
    [enc setBuffer:mesh.vertexBuffer offset:0 atIndex:3];
    [enc setBytes:&u length:sizeof(u) atIndex:4];
    [enc dispatchThreads:MTLSizeMake(posed.vertexCount, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
}

// Before anything reads a vertex this frame.
void MetalRenderer::Impl::poseMeshesNow() {
    if (posing.empty()) return;
    static const bool check = std::getenv("RT_POSE_CHECK") != nullptr;
    if (check && frameCount % 120 == 0) checkPoses();
    std::vector<std::pair<const std::vector<float>*, size_t>> bodies;   // a pose (its meshes share it), and where it goes
    size_t bytes = 0;
    const auto placeOf = [&](const std::vector<float>* rows) {
        for (const auto& [known, at] : bodies)
            if (known == rows) return at;
        bodies.push_back({rows, bytes});
        bytes += (rows->size() * sizeof(float) + 15) & ~static_cast<size_t>(15);
        return bodies.back().second;
    };
    for (MeshHandle handle : posing)
        if (const GPUMesh* mesh = meshes.get(handle)) placeOf(mesh->posed->rows.get());
    roomFor(device, poseRowRing[frameIndex], bytes);
    for (const auto& [rows, at] : bodies)
        std::memcpy(static_cast<uint8_t*>(poseRowRing[frameIndex].contents) + at, rows->data(), rows->size() * sizeof(float));
    id<MTLComputeCommandEncoder> enc = computePass("characters");
    [enc setComputePipelineState:posePipeline];
    for (MeshHandle handle : posing) {
        const GPUMesh* mesh = meshes.get(handle);
        if (!mesh) continue;   // (let go since)
        encodePose(enc, *mesh, poseRowRing[frameIndex], placeOf(mesh->posed->rows.get()));
        mesh->posed->rows = nullptr;
        mesh->posed->fresh = false;
        mesh->posed->frame = frameCount;
        ++mesh->posed->shape;
    }
    [enc endEncoding];
    posing.clear();
}

// RT_POSE_CHECK=1: the points the GPU moves against the same sum done here (posed_mesh.h), every 120 frames.
void MetalRenderer::Impl::checkPoses() {
    double worst = 0.0;
    size_t points = 0;
    for (MeshHandle handle : posing) {
        const GPUMesh* mesh = meshes.get(handle);
        if (!mesh) continue;
        const std::vector<float>& rows = *mesh->posed->rows;
        GPUMesh copy = *mesh;   // (into a buffer of its own: the real one keeps last frame's points)
        copy.vertexBuffer = [device newBufferWithLength:mesh->vertexBuffer.length options:MTLResourceStorageModeShared];
        id<MTLBuffer> given = [device newBufferWithBytes:rows.data() length:rows.size() * sizeof(float) options:MTLResourceStorageModeShared];
        id<MTLCommandBuffer> commands = [commandQueue commandBuffer];
        id<MTLComputeCommandEncoder> enc = [commands computeCommandEncoder];
        [enc setComputePipelineState:posePipeline];
        encodePose(enc, copy, given, 0);
        [enc endEncoding];
        [commands commit];
        [commands waitUntilCompleted];
        const float* rest = static_cast<const float*>(mesh->posed->rest.contents);
        const float* got = static_cast<const float*>(copy.vertexBuffer.contents);
        const PosedInfluence* on = static_cast<const PosedInfluence*>(mesh->posed->influences.contents);
        for (uint32_t i = 0; i < mesh->posed->vertexCount; ++i) {
            const float* r = rest + i * mesh->vertexFloats;
            const float* g = got + i * mesh->vertexFloats;
            const Vec3 want = posedPoint(rows.data(), on[i], Vec3(r[0], r[1], r[2]));
            worst = std::max(worst, static_cast<double>((want - Vec3(g[0], g[1], g[2])).length()));
        }
        points += mesh->posed->vertexCount;
    }
    NSLog(@"[pose] check: %zu points, the farthest %.4f mm from the processor's", points, worst * 1000.0);
}

// --- The crowd on the GPU (shaders/metal/crowd.metal) ---

void MetalRenderer::Impl::createCrowd(id<MTLLibrary> library) {
    if (std::getenv("RT_NO_GPU_CROWD")) return;   // (the A/B, as on Vulkan)
    NSError* error = nil;
    id<MTLFunction> f = [library newFunctionWithName:@"crowdPlace"];
    id<MTLComputePipelineState> place = f ? [device newComputePipelineStateWithFunction:f error:&error] : nil;
    const auto pipeline = [&](NSString* vertexStage, NSString* fragmentStage, MTLPixelFormat first, MTLPixelFormat second) {
        MTLRenderPipelineDescriptor* d = [[MTLRenderPipelineDescriptor alloc] init];
        d.vertexFunction = [library newFunctionWithName:vertexStage];
        d.fragmentFunction = fragmentStage ? [library newFunctionWithName:fragmentStage] : nil;
        d.colorAttachments[0].pixelFormat = first;
        d.colorAttachments[1].pixelFormat = second;
        d.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        return [device newRenderPipelineStateWithDescriptor:d error:&error];
    };
    const MTLPixelFormat colour = MTLPixelFormatRGBA16Float, normal = GBUFFER_FORMAT, none = MTLPixelFormatInvalid;
    crowd.prepass = pipeline(@"prepassVertexCrowd", @"fragmentPrepass", normal, MTLPixelFormatRG16Float);
    crowd.lit = pipeline(@"vertexCrowd", @"fragmentMainInstancedPrepassed", colour, normal);
    crowd.alone = pipeline(@"vertexCrowd", @"fragmentMainInstanced", colour, normal);
    crowd.shadow = pipeline(@"vertexShadowCrowd", nil, none, none);
    if (!place || !crowd.prepass || !crowd.lit || !crowd.alone || !crowd.shadow) {
        NSLog(@"The GPU crowd did not build, so the CPU places it: %@", error);
        return;
    }
    crowd.place = place;
}

bool MetalRenderer::supportsGpuCrowd() const {
    const bool headset = impl->surface && impl->surface->xrViewCount() > 0;
    return impl->crowd.place && !headset;
}

template <typename T>
static id<MTLBuffer> bufferOf(id<MTLDevice> device, const std::vector<T>& v) {
    id<MTLBuffer> b = nil;
    roomFor(device, b, v.size() * sizeof(T));
    if (!v.empty()) std::memcpy([b contents], v.data(), v.size() * sizeof(T));
    return b;
}

void MetalRenderer::setCrowdKinds(const std::vector<CrowdKind>& kinds) {
    impl->crowd.kinds = kinds;
    impl->layOutCrowd();
}

void MetalRenderer::setCrowdLinks(const std::vector<float>& sixPerLink) {
    impl->crowd.links = bufferOf(impl->device, sixPerLink);
}

void MetalRenderer::setCrowdRoutes(const std::vector<uint32_t>& pairs, std::size_t firstChanged) {
    id<MTLBuffer> __strong& routes = impl->crowd.routes;
    const size_t from = firstChanged * 2, bytes = pairs.size() * sizeof(uint32_t);
    if (from == 0 || from >= pairs.size() || !routes || routes.length < bytes) routes = bufferOf(impl->device, pairs);
    else std::memcpy(static_cast<uint32_t*>([routes contents]) + from, pairs.data() + from, bytes - from * sizeof(uint32_t));
}

void MetalRenderer::setCrowdAgents(const std::vector<CrowdAgent>& agents, const std::vector<uint32_t>& dirty, bool all) {
    static_assert(sizeof(CrowdAgent) == 32, "crowd.metal reads 32-byte travellers");
    Impl::Crowd& c = impl->crowd;
    if (all || !c.agents || c.agents.length < agents.size() * sizeof(CrowdAgent)) {
        c.agents = bufferOf(impl->device, agents);
    } else {
        CrowdAgent* out = static_cast<CrowdAgent*>([c.agents contents]);
        for (uint32_t i : dirty)
            if (i < agents.size()) out[i] = agents[i];
    }
    c.agentCount = static_cast<uint32_t>(agents.size());
    c.farCount.assign(c.kinds.size(), 0);
    for (const CrowdAgent& a : agents)
        if (a.live && a.kind < c.farCount.size()) ++c.farCount[a.kind];
    impl->layOutCrowd();
}

void MetalRenderer::setCrowdClock(float simSeconds) { impl->crowd.clock = simSeconds; }

void MetalRenderer::setCrowdPosed(const std::vector<CrowdPosed>& posed, bool newTick) {
    static_assert(sizeof(CrowdPosed) == 80, "crowd.metal reads 80-byte walkers");
    Impl::Crowd& c = impl->crowd;
    c.walkers = posed;   // (onto the GPU with the frame that draws them: placeCrowd)
    if (newTick) c.newTick = true;
    c.nearCount.assign(c.kinds.size(), 0);
    for (const CrowdPosed& p : posed)
        if (p.kind < c.nearCount.size()) ++c.nearCount[p.kind];
    impl->layOutCrowd();
}

void MetalRenderer::setCrowdPosedClock(float tickFraction, float stepFraction, float stepPrevFraction) {
    impl->crowd.tick = tickFraction;
    impl->crowd.step = stepFraction;
    impl->crowd.stepBefore = stepPrevFraction;
}

void MetalRenderer::setCrowdClips(const std::vector<float>& frames, const std::vector<CrowdClip>& clips) {
    static_assert(sizeof(CrowdClip) == 16, "crowd.metal reads 16-byte clips");
    impl->crowd.frames = bufferOf(impl->device, frames);
    impl->crowd.clips = bufferOf(impl->device, clips);
}

uint32_t MetalRenderer::crowdTravellers() const { return impl->crowd.live; }
uint32_t MetalRenderer::crowdDrawn() const { return impl->crowd.drawn; }

// Each kind's run of rows, room for all it has: the skinned kinds last, so the poses' rows are one span too.
void MetalRenderer::Impl::layOutCrowd() {
    const size_t kinds = crowd.kinds.size();
    crowd.farCount.resize(kinds, 0);
    crowd.nearCount.resize(kinds, 0);
    crowd.base.assign(kinds, 0);
    uint32_t run = 0;
    for (const bool skinned : {false, true}) {
        if (skinned) crowd.skinStart = run;
        for (size_t k = 0; k < kinds; ++k) {
            if (crowd.kinds[k].skinned != skinned) continue;
            crowd.base[k] = run;
            run += crowd.farCount[k] + crowd.nearCount[k];
        }
    }
    crowd.live = run;
    crowd.runRows = std::max(run, 1u);
}

// The frame's crowd, before any pass draws it.
void MetalRenderer::Impl::placeCrowd() {
    Crowd& c = crowd;
    c.draws.clear();
    if (c.drawKinds[frameIndex] > 0) {   // (what this slot's last frame drew, its GPU work long done)
        const auto* was = static_cast<const MTLDrawIndexedPrimitivesIndirectArguments*>([c.drawRing[frameIndex] contents]);
        c.drawn = 0;
        for (uint32_t k = 0; k < c.drawKinds[frameIndex]; ++k) c.drawn += was[k].instanceCount;
        c.drawKinds[frameIndex] = 0;
    }
    if (!c.place || c.live == 0) return;

    struct Kind { uint32_t base; float yOffset, maxDistance, minDistance; };
    const size_t kinds = c.kinds.size();
    roomFor(device, c.kindRing[frameIndex], kinds * sizeof(Kind));
    roomFor(device, c.drawRing[frameIndex], kinds * sizeof(MTLDrawIndexedPrimitivesIndirectArguments));
    roomFor(device, c.walkerRing[frameIndex], c.walkers.size() * sizeof(Renderer::CrowdPosed));
    for (id<MTLBuffer> __strong* b : {&c.links, &c.routes, &c.agents, &c.frames, &c.clips}) roomFor(device, *b, 0);
    const size_t skinnedRows = c.live - c.skinStart;
    roomFor(device, c.rows, (c.runRows + skinnedRows * Renderer::kCrowdJoints) * 2 * sizeof(simd_float4x4), MTLResourceStorageModePrivate);
    if (!c.walkers.empty())
        std::memcpy([c.walkerRing[frameIndex] contents], c.walkers.data(), c.walkers.size() * sizeof(Renderer::CrowdPosed));
    Kind* kind = static_cast<Kind*>([c.kindRing[frameIndex] contents]);
    auto* args = static_cast<MTLDrawIndexedPrimitivesIndirectArguments*>([c.drawRing[frameIndex] contents]);
    for (size_t k = 0; k < kinds; ++k) {
        const Renderer::CrowdKind& of = c.kinds[k];
        const GPUMesh* mesh = meshes.get(of.mesh);
        kind[k] = {c.base[k], of.yOffset, of.maxDistance, of.minDistance};
        args[k] = {mesh ? static_cast<uint32_t>(mesh->indexCount) : 0u, 0, 0, 0, c.base[k]};
        if (!mesh || c.farCount[k] + c.nearCount[k] == 0) continue;
        DrawCall body = {};
        body.material = of.material;
        c.draws.push_back({mesh, &of.material, body.instance(), drawUniformsOf(of.material), static_cast<uint32_t>(k),
                           of.skinned, of.castsShadow});
    }
    c.drawKinds[frameIndex] = static_cast<uint32_t>(kinds);

    CrowdUniforms u = {};
    const simd_float4x4 rowsOf = simd_transpose(cameraUniforms.viewProjection);
    const simd_float4 x = rowsOf.columns[0], y = rowsOf.columns[1], z = rowsOf.columns[2], w = rowsOf.columns[3];
    const simd_float4 planes[5] = {w + x, w - x, w + y, w - y, z};
    for (int i = 0; i < 5; ++i) u.planes[i] = planes[i] / std::max(simd_length(planes[i].xyz), 1e-10f);
    u.eye = simd_make_float4(cameraUniforms.cameraPosition, c.clock);
    u.clockBefore = c.hasBefore ? c.clockBefore : c.clock;
    u.tick = c.tick;
    u.tickBefore = !c.hasBefore ? c.tick : c.newTick ? c.tickBefore - 1.0f : c.tickBefore;
    u.step = c.step;
    u.stepBefore = c.stepBefore;
    static const bool debug = std::getenv("RT_CROWD_DEBUG") != nullptr;
    u.scale = debug ? 8.0f : 1.0f;
    u.agents = c.agentCount;
    u.walkers = static_cast<uint32_t>(c.walkers.size());
    u.runRows = c.runRows;
    u.skinStart = c.skinStart;
    c.clockBefore = c.clock;
    c.tickBefore = c.tick;
    c.hasBefore = true;
    c.newTick = false;

    id<MTLComputeCommandEncoder> enc = computePass("crowd");
    [enc setComputePipelineState:c.place];
    [enc setBytes:&u length:sizeof(u) atIndex:0];
    id<MTLBuffer> const buffers[] = {c.links, c.routes, c.agents, c.kindRing[frameIndex], c.drawRing[frameIndex],
                                     c.rows, c.walkerRing[frameIndex], c.frames, c.clips};
    for (NSUInteger i = 0; i < std::size(buffers); ++i) [enc setBuffer:buffers[i] offset:0 atIndex:i + 1];
    [enc dispatchThreadgroups:MTLSizeMake((u.agents + u.walkers + 63) / 64, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [enc endEncoding];
}

// The crowd's draws in one pass, whose pipeline and depth state are the encoder's already, as is the camera.
uint32_t MetalRenderer::Impl::drawCrowd(id<MTLRenderCommandEncoder> encoder, CrowdPass pass) {
    uint32_t made = 0;
    for (const Crowd::Draw& d : crowd.draws) {
        if (pass == CrowdPass::SHADOW && !d.castsShadow) continue;   // (far travellers: past the cascades' reach)
        const CrowdBody body = {crowd.runRows, crowd.skinStart, d.skinned ? 1u : 0u, 0u};
        bindVertices(encoder, *d.mesh);
        [encoder setVertexBuffer:crowd.rows offset:0 atIndex:6];
        [encoder setVertexBytes:&body length:sizeof(body) atIndex:7];
        if (pass != CrowdPass::SHADOW) {
            [encoder setCullMode:cullModeOf(*d.material)];
            [encoder setVertexBytes:&d.instance length:sizeof(d.instance) atIndex:2];
            [encoder setVertexBytes:&d.draw length:sizeof(d.draw) atIndex:3];
        }
        if (pass == CrowdPass::LIT) {
            [encoder setFragmentBytes:&d.draw length:sizeof(d.draw) atIndex:9];
            bindMaterialTextures(encoder, *d.material);
        }
        [encoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                             indexType:MTLIndexTypeUInt32
                           indexBuffer:d.mesh->indexBuffer
                     indexBufferOffset:0
                        indirectBuffer:crowd.drawRing[frameIndex]
                  indirectBufferOffset:d.kind * sizeof(MTLDrawIndexedPrimitivesIndirectArguments)];
        ++made;
    }
    return made;
}

// --- Occlusion depth (shaders/metal/occlusion_depth.metal) ---

void MetalRenderer::Impl::createOcclusion(id<MTLLibrary> library) {
    const char* off = std::getenv("RT_NO_OCCLUSION");   // (the A/B, as on Vulkan)
    if (off && off[0] == '1') return;
    NSError* error = nil;
    id<MTLFunction> f = [library newFunctionWithName:@"occlusionReduce"];
    occlusionPipeline = f ? [device newComputePipelineStateWithFunction:f error:&error] : nil;
    if (!occlusionPipeline) {
        NSLog(@"Occlusion depth: it did not build, so what is hidden is drawn as well: %@", error);
        return;
    }
    for (auto& tiles : occlusionTiles)
        tiles = [device newBufferWithLength:OCCLUSION_MAX_TILES * sizeof(float) options:MTLResourceStorageModeShared];
}

// Reduce the finished scene's depth into this frame's slot.
void MetalRenderer::Impl::reduceOcclusion() {
    if (!occlusionPipeline || !depthTexture) return;
    const int across = (static_cast<int>(depthTexture.width) + OCCLUSION_TILE - 1) / OCCLUSION_TILE;
    const int down = (static_cast<int>(depthTexture.height) + OCCLUSION_TILE - 1) / OCCLUSION_TILE;
    if (across * down > OCCLUSION_MAX_TILES) return;
    const simd_uint2 tiles = {static_cast<uint32_t>(across), static_cast<uint32_t>(down)};
    const MTLSize group = MTLSizeMake(8, 8, 1);
    id<MTLComputeCommandEncoder> enc = computePass("occlusion");
    [enc setComputePipelineState:occlusionPipeline];
    [enc setTexture:depthTexture atIndex:0];
    [enc setBuffer:occlusionTiles[frameIndex] offset:0 atIndex:0];
    [enc setBytes:&tiles length:sizeof(tiles) atIndex:1];
    [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(tiles.x, tiles.y, 1), group) threadsPerThreadgroup:group];
    [enc endEncoding];

    OcclusionDepth& o = occlusionWritten[frameIndex];
    o.width = across;
    o.height = down;
    o.tilePixels = OCCLUSION_TILE;
    o.viewProj = steadyViewProjection;
    for (int c = 0; c < 4; ++c) o.viewProj.m[1][c] = -o.viewProj.m[1][c];   // (row 0 is the picture's top)
    const Vec3 look = lastCameraState.target - lastCameraState.position;
    o.eye = lastCameraState.position;
    o.forward = look.length() > 1e-9 ? look * (1.0 / look.length()) : Vec3(0, 0, -1);   // (as RenderSystem has it)
    o.frame = frameCount;
    o.valid = true;
    auto finished = occlusionFinished;
    const uint64_t frame = frameCount;
    [currentCommandBuffer addCompletedHandler:^(id<MTLCommandBuffer> done) {
        if (done.status == MTLCommandBufferStatusCompleted) finished->store(frame, std::memory_order_release);
    }];
}

// Take the newest finished slot. A slot the GPU is writing again names that later, unfinished frame, so it is passed over.
void MetalRenderer::Impl::readOcclusion() {
    const uint64_t finished = occlusionFinished->load(std::memory_order_acquire);
    int newest = -1;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        const OcclusionDepth& o = occlusionWritten[i];
        if (o.valid && o.frame <= finished && (newest < 0 || o.frame > occlusionWritten[newest].frame)) newest = i;
    }
    if (newest < 0 || (occlusionNewest.valid && occlusionNewest.frame == occlusionWritten[newest].frame)) return;
    std::vector<float> depths = std::move(occlusionNewest.depth);
    occlusionNewest = occlusionWritten[newest];
    const float* tiles = static_cast<const float*>([occlusionTiles[newest] contents]);
    depths.assign(tiles, tiles + static_cast<size_t>(occlusionNewest.width) * static_cast<size_t>(occlusionNewest.height));
    occlusionNewest.depth = std::move(depths);
}

const OcclusionDepth* MetalRenderer::occlusionDepth() const {
    if (impl->sceneCapture.running()) return nullptr;   // (a hidden building is only a shadow, and the capture would lack it)
    // (none on a frame that bakes the reflection probes from its own draws: a building hidden from the camera is only a
    //  shadow in them, and would be missing from the probe for good)
    if (impl->probesPendingBake && !impl->physicalOn) return nullptr;
    return impl->occlusionNewest.valid ? &impl->occlusionNewest : nullptr;
}

// Scattering sky (cinematic-sky): recompute the LUTs and re-bake the sky cube +
// IBL cubes when the cache key (sun direction, camera altitude band, params)
// changes. One command buffer, committed without waiting — the queue is FIFO,
// so everything encoded afterwards (probe bake included) sees the new sky.
// GPU cost when it fires is ~a millisecond (tiny LUT marches + a 512 cube bake
// + the prefilter kernels); with a static sun it fires once per level.
void MetalRenderer::Impl::updateSkyResources() {
    if (!skyActive || !skyTransmittancePipeline || !skyViewPipeline ||
        !skyCubeBakePipeline || !prefilterPipeline || !irradiancePipeline) {
        skyBaked = false;
        return;
    }

    // Cache key: sun quantized to ~0.3 deg, camera height to its 100 m band
    // (already quantized in setLights), params compared field-by-field.
    SkyKey key;
    simd_float3 sd = lightUniforms.skySunDir;
    key.sunDir = simd_make_float3(std::round(sd.x * 200.0f) / 200.0f,
                                  std::round(sd.y * 200.0f) / 200.0f,
                                  std::round(sd.z * 200.0f) / 200.0f);
    key.camH = skyCamHeightQ;
    key.p = skyParams;
    auto sameParams = [](const SkyScatteringParams& a, const SkyScatteringParams& b) {
        return a.planetRadius == b.planetRadius &&
               a.atmosphereHeight == b.atmosphereHeight &&
               a.rayleighBeta.x == b.rayleighBeta.x &&
               a.rayleighBeta.y == b.rayleighBeta.y &&
               a.rayleighBeta.z == b.rayleighBeta.z &&
               a.rayleighScaleHeight == b.rayleighScaleHeight &&
               a.mieBeta == b.mieBeta && a.mieScaleHeight == b.mieScaleHeight &&
               a.mieG == b.mieG && a.turbidity == b.turbidity &&
               a.groundAlbedo.x == b.groundAlbedo.x &&
               a.groundAlbedo.y == b.groundAlbedo.y &&
               a.groundAlbedo.z == b.groundAlbedo.z &&
               a.brightness == b.brightness && a.multiScatter == b.multiScatter &&
               a.sunAngularRadius == b.sunAngularRadius;
    };
    if (skyBaked && simd_equal(key.sunDir, skyKey.sunDir) &&
        key.camH == skyKey.camH && sameParams(key.p, skyKey.p) &&
        lightUniforms.lights[0].intensity == skyLastSunIntensity)
        return;
    skyKey = key;
    skyLastSunIntensity = lightUniforms.lights[0].intensity;
    skyBaked = true;
    NSLog(@"[SKY] baking LUTs + sky cube/IBL (sun %.3f %.3f %.3f, camH %.0f)",
          sd.x, sd.y, sd.z, skyCamHeightQ);

    // Lazy texture allocation — levels that never opt in allocate nothing.
    if (!skyTransmittanceLUT) {
        MTLTextureDescriptor* d = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                         width:SKY_TRANS_W height:SKY_TRANS_H
                                     mipmapped:NO];
        d.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        d.storageMode = MTLStorageModePrivate;
        skyTransmittanceLUT = [device newTextureWithDescriptor:d];
    }
    if (!skyViewLUT) {
        MTLTextureDescriptor* d = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                         width:SKY_VIEW_W height:SKY_VIEW_H
                                     mipmapped:NO];
        d.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        d.storageMode = MTLStorageModePrivate;
        skyViewLUT = [device newTextureWithDescriptor:d];
    }
    if (!skyCubemap) {
        NSUInteger mips = 1;
        for (int s = SKY_CUBE_SIZE; s > 1; s >>= 1) mips++;
        MTLTextureDescriptor* d = [[MTLTextureDescriptor alloc] init];
        d.textureType = MTLTextureTypeCube;
        d.pixelFormat = MTLPixelFormatRGBA16Float;
        d.width = SKY_CUBE_SIZE;
        d.height = SKY_CUBE_SIZE;
        d.mipmapLevelCount = mips;
        d.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        d.storageMode = MTLStorageModePrivate;
        skyCubemap = [device newTextureWithDescriptor:d];
    }
    if (!skyPrefilteredCube) {
        MTLTextureDescriptor* d = [[MTLTextureDescriptor alloc] init];
        d.textureType = MTLTextureTypeCube;
        d.pixelFormat = MTLPixelFormatRGBA16Float;
        d.width = ENV_PREFILTER_SIZE;
        d.height = ENV_PREFILTER_SIZE;
        d.mipmapLevelCount = ENV_PREFILTER_MIPS;
        d.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        d.storageMode = MTLStorageModePrivate;
        skyPrefilteredCube = [device newTextureWithDescriptor:d];
    }
    if (!skyIrradianceCube) {
        MTLTextureDescriptor* d = [[MTLTextureDescriptor alloc] init];
        d.textureType = MTLTextureTypeCube;
        d.pixelFormat = MTLPixelFormatRGBA16Float;
        d.width = ENV_IRRADIANCE_SIZE;
        d.height = ENV_IRRADIANCE_SIZE;
        d.mipmapLevelCount = 1;
        d.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        d.storageMode = MTLStorageModePrivate;
        skyIrradianceCube = [device newTextureWithDescriptor:d];
    }

    const SkyScatteringParams& p = skyParams;
    SkyLUTUniforms su;
    su.sunDirection = simd_make_float4(sd.x, sd.y, sd.z, skyCamHeightQ);
    su.sunColor = simd_make_float4(lightUniforms.skySunColor.x,
                                   lightUniforms.skySunColor.y,
                                   lightUniforms.skySunColor.z,
                                   lightUniforms.lights[0].intensity);
    su.rayleigh = simd_make_float4(p.rayleighBeta.x, p.rayleighBeta.y,
                                   p.rayleighBeta.z, p.rayleighScaleHeight);
    su.mie = simd_make_float4(p.mieBeta * p.turbidity,
                              p.mieBeta * 1.11f * p.turbidity,
                              p.mieScaleHeight, p.mieG);
    su.planet = simd_make_float4(p.planetRadius, p.planetRadius + p.atmosphereHeight,
                                 p.brightness, p.multiScatter);
    su.ground = simd_make_float4(p.groundAlbedo.x, p.groundAlbedo.y,
                                 p.groundAlbedo.z, 0.0f);

    id<MTLCommandBuffer> cmd = [commandQueue commandBuffer];

    // 1) LUT kernels: transmittance, then the sky-view march that samples it.
    {
        id<MTLComputeCommandEncoder> enc = [cmd computeCommandEncoder];
        MTLSize group = MTLSizeMake(8, 8, 1);
        [enc setComputePipelineState:skyTransmittancePipeline];
        [enc setTexture:skyTransmittanceLUT atIndex:0];
        [enc setBytes:&su length:sizeof(su) atIndex:0];
        [enc dispatchThreads:MTLSizeMake(SKY_TRANS_W, SKY_TRANS_H, 1)
       threadsPerThreadgroup:group];
        [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
        [enc setComputePipelineState:skyViewPipeline];
        [enc setTexture:skyViewLUT atIndex:0];
        [enc setTexture:skyTransmittanceLUT atIndex:1];
        [enc setBytes:&su length:sizeof(su) atIndex:0];
        [enc dispatchThreads:MTLSizeMake(SKY_VIEW_W, SKY_VIEW_H, 1)
       threadsPerThreadgroup:group];
        [enc endEncoding];
    }

    // 2) Sky -> cube faces (the fragment reads the LightUniforms sky block,
    //    which setLights just refreshed for this frame).
    for (int face = 0; face < 6; face++) {
        CameraUniforms cam = {};
        cam.viewProjection = toSimd(cubeFaceViewProjection(face, Vec3(0, 0, 0), 0.1, 10.0));
        cam.invViewProjection = simd_inverse(cam.viewProjection);
        cam.cameraPosition = simd_make_float3(0, 0, 0);

        MTLRenderPassDescriptor* rp = [MTLRenderPassDescriptor renderPassDescriptor];
        rp.colorAttachments[0].texture = skyCubemap;
        rp.colorAttachments[0].slice = face;
        rp.colorAttachments[0].loadAction = MTLLoadActionDontCare;
        rp.colorAttachments[0].storeAction = MTLStoreActionStore;
        id<MTLRenderCommandEncoder> enc = [cmd renderCommandEncoderWithDescriptor:rp];
        [enc setRenderPipelineState:skyCubeBakePipeline];
        [enc setVertexBytes:&cam length:sizeof(cam) atIndex:1];
        [enc setFragmentBuffer:lightBufferCurrent() offset:0 atIndex:4];
        [enc setFragmentTexture:skyViewLUT atIndex:0];
        [enc setFragmentTexture:skyTransmittanceLUT atIndex:1];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        [enc endEncoding];
    }
    {
        id<MTLBlitCommandEncoder> blit = [cmd blitCommandEncoder];
        [blit generateMipmapsForTexture:skyCubemap];
        [blit endEncoding];
    }

    // 3) IBL from the sky cube: GGX prefilter mips + cosine irradiance — the
    //    same kernels the HDR path uses, so lighting matches the backdrop.
    {
        id<MTLComputeCommandEncoder> enc = [cmd computeCommandEncoder];
        MTLSize group = MTLSizeMake(8, 8, 1);
        [enc setComputePipelineState:prefilterPipeline];
        [enc setTexture:skyCubemap atIndex:0];
        [enc setSamplerState:mipClampSampler atIndex:0];
        for (int mip = 0; mip < ENV_PREFILTER_MIPS; mip++) {
            id<MTLTexture> mipView =
                [skyPrefilteredCube newTextureViewWithPixelFormat:MTLPixelFormatRGBA16Float
                                                      textureType:MTLTextureTypeCube
                                                           levels:NSMakeRange(mip, 1)
                                                           slices:NSMakeRange(0, 6)];
            float roughness = static_cast<float>(mip) / (ENV_PREFILTER_MIPS - 1);
            int mipSize = ENV_PREFILTER_SIZE >> mip;
            [enc setTexture:mipView atIndex:1];
            [enc setBytes:&roughness length:sizeof(roughness) atIndex:0];
            for (int face = 0; face < 6; face++) {
                [enc setBytes:&face length:sizeof(face) atIndex:1];
                [enc dispatchThreads:MTLSizeMake(mipSize, mipSize, 1)
               threadsPerThreadgroup:group];
            }
        }
        [enc setComputePipelineState:irradiancePipeline];
        [enc setTexture:skyCubemap atIndex:0];
        [enc setTexture:skyIrradianceCube atIndex:1];
        [enc setSamplerState:mipClampSampler atIndex:0];
        for (int face = 0; face < 6; face++) {
            [enc setBytes:&face length:sizeof(face) atIndex:0];
            [enc dispatchThreads:MTLSizeMake(ENV_IRRADIANCE_SIZE, ENV_IRRADIANCE_SIZE, 1)
           threadsPerThreadgroup:group];
        }
        [enc endEncoding];
    }

    [cmd commit];   // no wait: FIFO queue order covers this frame's consumers
}

void MetalRenderer::setEnvironmentMap(TextureHandle equirect) {
    auto* tex = impl->textures.get(equirect);
    impl->environmentTexture = tex ? *tex : nil;
    impl->bakeEnvironmentCubemap();   // builds environmentCubemap (or clears it)
    impl->bakeEnvironmentIBL();       // prefiltered + irradiance cubes (or clears)

    // If probes are already baked against the old environment, re-bake so IBL
    // tracks the new map (ADR-0016: the bake renders the skybox into the cubes).
    if (!impl->pendingProbes.empty()) {
        impl->probesBaked = false;
        impl->probesPendingBake = true;
    }
}

BoundingSphere MetalRenderer::getMeshBounds(MeshHandle handle) const {
    const GPUMesh* mesh = impl->meshes.get(handle);
    if (!mesh) return {};
    return mesh->bounds;
}

RenderStats MetalRenderer::getRenderStats() const {
    return impl->lastStats;
}

void MetalRenderer::setInstanceCapacities(uint32_t instances, uint32_t shadow,
                                          uint32_t /*foliage*/) {   // (foliage stands in the general ring)
    // Clamp up to the defaults — shrinking buys nothing and risks overflow.
    instances = std::max(instances, MAX_INSTANCES);
    shadow = std::max(shadow, SHADOW_MAX_INSTANCES);
    if (instances == impl->maxInstances && shadow == impl->shadowMaxInstances) return;
    impl->maxInstances = instances;
    impl->shadowMaxInstances = shadow;
    if (!impl->device) return;  // pre-initialize: initialize() allocates at these sizes
    // In-flight command buffers retain the old ring buffers, so replacing the
    // ivars mid-session is safe; the GPU finishes on the old storage.
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; i++) {
        impl->instanceBuffers[i] =
            [impl->device newBufferWithLength:instances * sizeof(GPUInstanceData)
                                      options:MTLResourceStorageModeShared];
        impl->shadowInstanceBuffers[i] =
            [impl->device newBufferWithLength:shadow * sizeof(GPUInstanceData)
                                     options:MTLResourceStorageModeShared];
    }
}

float MetalRenderer::lastGpuFrameMs() const {
    return impl->gpuFrameMs->load(std::memory_order_relaxed);
}

bool MetalRenderer::setPresentSync(bool enabled) {
    return impl->surface && impl->surface->setPresentSync(enabled);
}

void MetalRenderer::beginFrame() {
    // Live postEffectScale changes rebuild the SSR/AO buffers, and the upscaler's
    // and the anti-aliasing's every size. Without this the knobs would only take
    // effect on the next window resize, which is its own flavour of "the setting
    // does nothing".
    const bool postScaleMoved =
        std::abs(std::clamp(postEffectScale, 0.25f, 1.0f) - impl->postEffectScaleApplied) > 1e-4f;
    const bool scalerMoved = upscaleMode != impl->upscaleModeAsked ||
                             wantsScaler(upscaleMode, temporalAAEnabled) != impl->scalerAsked;
    if ((postScaleMoved || scalerMoved) && impl->displayWidth > 0 && impl->displayHeight > 0)
        resize(impl->displayWidth, impl->displayHeight);
    impl->lastModels.clear();
    impl->opaqueDrawCalls.clear();
    impl->transparentDrawCalls.clear();
    impl->unseenPanes.clear();
    impl->waterDrawCalls.clear();
    impl->overlayDrawCalls.clear();
    impl->terrainDrawCalls.clear();
    // Advance the dynamic-buffer ring so this frame writes a slot the GPU isn't
    // still reading for an in-flight earlier frame (fixes instance tearing —
    // trees popping to a neighbor's transform for a frame).
    impl->frameIndex = (impl->frameIndex + 1) % MAX_FRAMES_IN_FLIGHT;
    [impl->frameCommands[impl->frameIndex] waitUntilCompleted];
    impl->frameCommands[impl->frameIndex] = nil;
    impl->frameCount++;
    impl->readOcclusion();

    // Acquire the drawable and build the pass descriptor up front so the debug
    // UI's new-frame (which needs the descriptor's formats) can run before
    // systems emit ImGui widgets in their render() hooks. endFrame() reuses it.
    impl->surface->setXrWorldScale(xrWorldScale);
    impl->currentColorTarget = impl->surface->acquire() ? impl->surface->colorTarget() : nil;

    // Keep the offscreen targets made for the size of the thing we present to.
    //
    // Desktop never hit this because the window drives both. visionOS has no
    // window: HostedWindow reports a nominal size and the compositor picks the
    // real per-eye dimensions, so the two only agree if we ask.
    if (impl->currentColorTarget) {
        int targetWidth = 0, targetHeight = 0;
        if (impl->surface->drawableSize(targetWidth, targetHeight) &&
            (targetWidth != impl->displayWidth ||
             targetHeight != impl->displayHeight)) {
            resize(targetWidth, targetHeight);
        }
    }

    // Head-tracked surfaces: re-derive the camera from the pose acquire() just
    // captured. The game only calls setCamera when ITS camera changes; a
    // static game camera must not freeze the user's head. Non-tracking
    // surfaces (macOS) never enter here.
    if (impl->hasLastCamera && impl->surface->xrTracking())
        setCamera(impl->lastCameraState);

    impl->currentPassDesc = nil;
    impl->compositePassDesc = nil;
    if (impl->currentColorTarget) {
        // Main scene pass renders to offscreen HDR texture (not the drawable).
        // Tone mapping + gamma happens in a separate composite pass.
        MTLRenderPassDescriptor* passDesc = [MTLRenderPassDescriptor renderPassDescriptor];
        passDesc.colorAttachments[0].texture = impl->sceneColorTexture;
        passDesc.colorAttachments[0].loadAction = MTLLoadActionClear;
        passDesc.colorAttachments[0].storeAction = MTLStoreActionStore;
        passDesc.colorAttachments[0].clearColor = MTLClearColorMake(0.0, 0.0, 0.0, 1.0);
        passDesc.colorAttachments[1].texture = impl->viewNormalTexture;
        passDesc.colorAttachments[1].loadAction = MTLLoadActionClear;
        passDesc.colorAttachments[1].storeAction = MTLStoreActionStore;
        passDesc.colorAttachments[1].clearColor = MTLClearColorMake(0.5, 0.5, 0.5, 0.0);   // (rough, nothing to reflect)
        passDesc.depthAttachment.texture = impl->depthTexture;
        passDesc.depthAttachment.loadAction = MTLLoadActionClear;
        passDesc.depthAttachment.storeAction = MTLStoreActionStore;
        passDesc.depthAttachment.clearDepth = 0.0;   // reverse-Z: far plane = 0
        impl->currentPassDesc = passDesc;

        // Composite pass renders to the drawable (BGRA8Unorm, no depth).
        MTLRenderPassDescriptor* compDesc = [MTLRenderPassDescriptor renderPassDescriptor];
        compDesc.colorAttachments[0].texture = impl->currentColorTarget;
        compDesc.colorAttachments[0].loadAction = MTLLoadActionDontCare;
        compDesc.colorAttachments[0].storeAction = MTLStoreActionStore;
        impl->compositePassDesc = compDesc;
    }

#ifdef RT_ENABLE_IMGUI
    if (impl->imguiInitialized && impl->compositePassDesc) {
        ImGui_ImplMetal_NewFrame(impl->compositePassDesc);
        // ImGui_ImplGlfw_NewFrame() is run by Window in pollEvents.
        ImGui::NewFrame();
    }
#endif
}

XrBackend* MetalRenderer::xrBackend() {
#if TARGET_OS_VISION
    return impl->xrAdapter.get();
#else
    return nullptr;
#endif
}

void MetalRenderer::setXrBaseHint(const Vec3& worldPosition) {
    impl->xrBaseHint = simd_make_float3(static_cast<float>(worldPosition.x),
                                        static_cast<float>(worldPosition.y),
                                        static_cast<float>(worldPosition.z));
    impl->xrBaseHintValid = true;
}

void MetalRenderer::setCamera(const CameraState& camera) {
    impl->lastCameraState = camera;
    impl->hasLastCamera = true;
    float fovRad = static_cast<float>(degreesToRadians(camera.fovDegrees));

    // View and projection are both built engine-side (Mat4) and transposed into
    // Metal's column-major layout here; no matrix math lives in the backend.
    simd_float4x4 view = toSimd(Mat4::lookAt(camera.position, camera.target, camera.up));
    Mat4 projMat = (camera.projection == CameraProjection::Orthographic)
        ? Mat4::orthographic(camera.orthoHeight, camera.aspectRatio,
                             camera.nearPlane, camera.farPlane)
        : Mat4::perspective(fovRad, camera.aspectRatio,
                            camera.nearPlane, camera.farPlane);
    // Reverse-Z (ADR-0034 Phase 0): near->1, far->0 so float depth precision is
    // near-uniform across the wide far plane. The screen pass clears depth to 0
    // and tests Greater; every depth consumer (the post shader's sky test +
    // linear-depth reconstruction) is keyed to this. Inverses below derive from
    // this matrix, so SSR/SSAO/temporal-AO unprojection stay consistent.
    projMat = Mat4::reverseZ() * projMat;
    simd_float4x4 proj = toSimd(projMat);

    simd_float4x4 invView = toSimd(Mat4::lookAt(camera.position, camera.target,
                                                camera.up).inverse());
    simd_float4x4 invProj = toSimd(projMat.inverse());
    simd_float3 camPos = {static_cast<float>(camera.position.x),
                          static_cast<float>(camera.position.y),
                          static_cast<float>(camera.position.z)};

    // Head-tracked override (visionOS): when the surface tracks a headset,
    // render from the user's eye — pose from tracking, projection from the
    // compositor — instead of the game camera. The game camera still supplies
    // the locomotion base (where in the world the user stands) via baseHint.
    // Both projections are reverse-Z, so every depth consumer downstream is
    // unaffected by the swap.
    {
        simd_float4x4 worldFromEye, xrProj;
        simd_float3 baseHint = impl->xrBaseHintValid ? impl->xrBaseHint : camPos;
        if (impl->surface && impl->surface->xrView(baseHint, worldFromEye, xrProj)) {
            view = simd_inverse(worldFromEye);
            invView = worldFromEye;
            proj = xrProj;
            invProj = simd_inverse(xrProj);
            camPos = simd_make_float3(worldFromEye.columns[3].x,
                                      worldFromEye.columns[3].y,
                                      worldFromEye.columns[3].z);
            // Heartbeat stage 2/3 ("override"): proves the render camera is
            // LIVE. The forward vector must change as the user turns their
            // head — if it doesn't while "[xr] predict" moves, the sticky
            // capture in acquire() froze; if BOTH move but the display
            // doesn't, the fault is downstream (see the composite stage).
#if TARGET_OS_VISION
            static int xrCamBeat = 0;
            if ((xrCamBeat++ % 90) == 0) {
                simd_float4 fwd = worldFromEye.columns[2];
                NSLog(@"[xr] override #%llu pos(%.2f %.2f %.2f) fwd(%.2f %.2f %.2f)",
                      (unsigned long long)(impl->xrAdapter ? impl->xrAdapter->frameCounter : 0),
                      camPos.x, camPos.y, camPos.z, -fwd.x, -fwd.y, -fwd.z);
            }
#endif
        }
    }

    simd_float4x4 vp = simd_mul(proj, view);
    impl->cameraUniforms.viewProjection = vp;
    impl->cameraUniforms.viewProjectionNoJitter = vp;
    impl->steadyViewProjection = projMat * Mat4::lookAt(camera.position, camera.target, camera.up);
    impl->steadyProjection = proj;
    impl->steadyInvProjection = invProj;
    impl->steadyInvViewProjection = simd_mul(invView, invProj);
    impl->cameraUniforms.view = view;
    impl->cameraUniforms.cameraPosition = camPos;
    impl->cameraUniforms._camPad0 = 0;

    // Inverse matrices for screen-space effects (SSR, SSAO)
    // (endFrame's jitterCamera puts the frame's nudge into these four)
    impl->cameraUniforms.invViewProjection = impl->steadyInvViewProjection;
    impl->cameraUniforms.projection = proj;
    impl->cameraUniforms.invProjection = invProj;
    impl->cameraUniforms.nearPlane = static_cast<float>(camera.nearPlane);
    impl->cameraUniforms.farPlane = static_cast<float>(camera.farPlane);
    impl->currentCameraPos = Vec3(camPos.x, camPos.y, camPos.z);
    impl->currentLens = camera.lens;   // drives the lens-warp + DOF passes

    // THE WEATHER'S WIND (ADR-0337; Renderer::windDir and the rest, set by DayNightSystem), on a clock of its own.
    // The sway is 0.12 m at a moderate 6 m/s and grows with the speed, as in vulkan_renderer.cpp.
    static const double windStart = CACurrentMediaTime();
    // RT_WIND_TIME=<s> pins the clock, so two runs' pictures can be compared
    static const char* pinnedWind = std::getenv("RT_WIND_TIME");
    const float speed = std::max(windSpeed, 0.0f);
    impl->cameraUniforms.windDir = simd_make_float3(windDir[0], 0.0f, windDir[1]);
    impl->cameraUniforms.windTime = pinnedWind ? static_cast<float>(std::atof(pinnedWind))
                                               : static_cast<float>(CACurrentMediaTime() - windStart);
    impl->cameraUniforms.windDrift = simd_make_float2(windDrift[0], windDrift[1]);
    impl->cameraUniforms.windAmplitude = 0.12f * std::clamp(speed / 6.0f, 0.25f, 2.6f);
    impl->cameraUniforms.windSpeed = speed;
    impl->cameraUniforms.windGust = windGust;
}

void MetalRenderer::Impl::jitterCamera(double jitterX, double jitterY) {
    CameraUniforms& u = cameraUniforms;
    u.screenSize = {static_cast<float>(framebufferWidth), static_cast<float>(framebufferHeight)};
    // (2 clip units across the picture; clip y runs up, the picture's down)
    u.jitter = {static_cast<float>(2.0 * jitterX / std::max(framebufferWidth, 1)),
                static_cast<float>(-2.0 * jitterY / std::max(framebufferHeight, 1))};
    simd_float4x4 nudge = matrix_identity_float4x4, back = matrix_identity_float4x4;
    nudge.columns[3] = simd_make_float4(u.jitter, 0.0f, 1.0f);
    back.columns[3] = simd_make_float4(-u.jitter, 0.0f, 1.0f);
    u.viewProjection = simd_mul(nudge, u.viewProjectionNoJitter);
    u.projection = simd_mul(nudge, steadyProjection);
    u.invProjection = simd_mul(steadyInvProjection, back);
    u.invViewProjection = simd_mul(steadyInvViewProjection, back);
}

// SHADOW CASTER SELECTION — the shadow pass's own culling model, replacing a
// bounding sphere of twice the cascade radius.
//
// Why the sphere was wrong, not merely loose: a cascade is an ORTHOGRAPHIC BOX,
// and `cascadeRadius * 2` circumscribes roughly four times its footprint area,
// three cascades over. It was inflated for a real reason — a caster standing
// outside the box can still shadow INTO it — but a symmetric sphere pays that
// cost in every direction, including the two where nothing can ever cast.
//
// The correct shape is the box extended ALONG THE LIGHT only. Because the
// cascade projection is orthographic, w stays 1 through the transform, so
// clip space needs no perspective divide and the test below is exact:
//   - reject on x/y entirely outside [-1, 1]  (outside the footprint: cannot cast in)
//   - reject on z beyond the far plane        (behind the receiver set)
//   - NEVER reject on z before the near plane (that is toward the light — the
//     tall-caster case the inflation existed for, now kept for free)
static bool aabbCastsIntoCascade(const Mat4& cascadeVP, const Vec3& bmin,
                                 const Vec3& bmax) {
    Vec3 lo(1e30, 1e30, 1e30), hi(-1e30, -1e30, -1e30);
    for (int i = 0; i < 8; ++i) {
        const Vec3 corner((i & 1) ? bmax.x : bmin.x,
                          (i & 2) ? bmax.y : bmin.y,
                          (i & 4) ? bmax.z : bmin.z);
        const Vec3 c = cascadeVP.transformPoint(corner);
        lo.x = std::min(lo.x, c.x); hi.x = std::max(hi.x, c.x);
        lo.y = std::min(lo.y, c.y); hi.y = std::max(hi.y, c.y);
        lo.z = std::min(lo.z, c.z); hi.z = std::max(hi.z, c.z);
    }
    if (lo.x > 1.0 || hi.x < -1.0) return false;
    if (lo.y > 1.0 || hi.y < -1.0) return false;
    if (lo.z > 1.0) return false;   // past the far plane; nothing to shadow
    return true;                    // hi.z < 0 is deliberately KEPT
}

// World-space AABB of a mesh's local box under `m`, by transforming all eight
// corners (a transformed box is not an axis-aligned box; taking min/max of two
// transformed corners under-covers any rotation).
static void worldAABB(const Mat4& m, const Vec3& bmin, const Vec3& bmax,
                      Vec3& outMin, Vec3& outMax) {
    outMin = Vec3(1e30, 1e30, 1e30);
    outMax = Vec3(-1e30, -1e30, -1e30);
    for (int i = 0; i < 8; ++i) {
        const Vec3 corner((i & 1) ? bmax.x : bmin.x,
                          (i & 2) ? bmax.y : bmin.y,
                          (i & 4) ? bmax.z : bmin.z);
        const Vec3 w = m.transformPoint(corner);
        outMin.x = std::min(outMin.x, w.x); outMax.x = std::max(outMax.x, w.x);
        outMin.y = std::min(outMin.y, w.y); outMax.y = std::max(outMax.y, w.y);
        outMin.z = std::min(outMin.z, w.z); outMax.z = std::max(outMax.z, w.z);
    }
}

// A lamp for the GPU (GPUClusterLight says what lies where)
static GPUClusterLight lampOf(const PointLight& p) {
    GPUClusterLight l = {};
    l.positionIntensity = simd_make_float4(toSimd3(p.position), p.intensity);
    l.colorOuter = simd_make_float4(toSimd3(p.color), 0.0f);
    l.typeRange = simd_make_float4(LightType_Point, p.range, 0.0f, 0.0f);
    l.shadow.x = p.shadowSize;
    if (p.roomBox) {
        l.directionInner = simd_make_float4(p.boxCx, p.boxCz, p.boxUx, p.boxUz);
        l.colorOuter.w = p.boxFloorY;
        l.typeRange = simd_make_float4(roomLightType(p.boxFloorY, p.boxCeilY), p.range, p.boxHalfU, p.boxHalfV);
    }
    return l;
}
static GPUClusterLight lampOf(const SpotLight& s) {
    GPUClusterLight l = {};
    l.positionIntensity = simd_make_float4(toSimd3(s.position), s.intensity);
    l.directionInner = simd_make_float4(toSimd3(normalize(s.direction)), std::cos(s.innerConeAngle));
    l.colorOuter = simd_make_float4(toSimd3(s.color), std::cos(s.outerConeAngle));
    l.typeRange = simd_make_float4(LightType_Spot, s.range, 0.0f, 0.0f);
    l.shadow.x = s.shadowSize;
    return l;
}

bool MetalRenderer::requestSceneCapture(const Vec3& lo, const Vec3& hi, int frames, std::function<void(SceneCapture&&)> done) {
    return impl->sceneCapture.arm(lo, hi, frames, std::move(done));
}

void MetalRenderer::Impl::captureScene() {
    const auto take = [&](MeshHandle handle, const Mat4& transform, const RenderMaterial& material, bool terrain) {
        if (const GPUMesh* mesh = meshes.get(handle))
            sceneCapture.take(handle, {mesh->vertexBuffer, mesh->indexBuffer, mesh->indexCount, mesh->vertexFloats, mesh->bounds}, transform, material, terrain);
    };
    for (const std::vector<DrawCall>* draws : {&opaqueDrawCalls, &transparentDrawCalls, &waterDrawCalls, &overlayDrawCalls})
        for (const DrawCall& d : *draws) take(d.meshHandle, d.transform, d.material, false);
    for (const TerrainDrawCall& node : terrainDrawCalls) take(node.meshHandle, Mat4(), node.material, true);
    sceneCapture.frameDone(device, commandQueue, physicalOn ? physicalCube : nil, currentCameraPos);
}

void MetalRenderer::setLights(const SceneLighting& lighting) {
    if (impl->sceneCapture.running()) impl->sceneCapture.lights = lighting;
    auto& lu = impl->lightUniforms;
    int idx = 0;
    constexpr int MAX_LIGHTS = 32;

    // Throttled state line: the one place every platform's lighting funnels
    // through, so a headset/simulator console can answer "what light state is
    // the GPU actually being handed" without a debugger attached.
    static int lightBeat = 0;
    if ((lightBeat++ % 300) == 0) {
        NSLog(@"[lights] sunI=%.2f dir(%.2f %.2f %.2f) zen(%.2f %.2f %.2f) "
              @"hor(%.2f %.2f %.2f) ambient=%.2f exposure=%.2f debugView=%d",
              lighting.sun.intensity,
              lighting.sun.direction.x, lighting.sun.direction.y,
              lighting.sun.direction.z,
              lighting.sky.zenithColor.x, lighting.sky.zenithColor.y,
              lighting.sky.zenithColor.z,
              lighting.sky.horizonColor.x, lighting.sky.horizonColor.y,
              lighting.sky.horizonColor.z,
              lighting.ambientMultiplier, lighting.exposure, debugView);
    }

    impl->underwater = lighting.underwater;

    // Per-level cascade-fit overrides (0 = unset, keep the settings-driven value):
    // a large CDLOD world needs a far longer shadow range than the 150 m default.
    if (lighting.shadow.distance > 0.0f) shadowParams.distance = lighting.shadow.distance;
    if (lighting.shadow.cascadeCount > 0)
        shadowParams.cascadeCount = lighting.shadow.cascadeCount;

    // Directional light (sun)
    impl->shadowEnabled = false;
    if (idx < MAX_LIGHTS) {
        auto& g = lu.lights[idx];
        g.position = {};
        g.intensity = lighting.sun.intensity;
        Vec3 sunDir = normalize(lighting.sun.direction);
        g.direction = toSimd3(sunDir);
        g.innerCosAngle = 0;
        g.color = toSimd3(lighting.sun.color);
        g.outerCosAngle = 0;

        if (lighting.sun.castsShadow && lighting.shadow.enabled) {
            // The one cascade fit, every backend's (cascade_fit.h, ADR-0580). The camera's own matrix, without the
            // frame's jitter: the boxes must not shiver with it.
            CascadeFitInput in;
            in.camViewProj = impl->steadyViewProjection;
            in.cameraEye = impl->currentCameraPos;
            in.sunDir = sunDir;
            in.camNear = impl->cameraUniforms.nearPlane;
            in.camFar = impl->cameraUniforms.farPlane;
            in.shadowDistance = shadowParams.distance;
            in.splitLambda = shadowParams.splitLambda;
            in.cascadeCount = shadowParams.cascadeCount;
            in.shadowMapSize = impl->shadowMapSize;
            in.ndcNearZ = 1.0;   // reverse-Z: the near plane at z = 1, the far at z = 0
            in.ndcFarZ = 0.0;
            // (RT_NO_SHADOW_SLAB=1: a cascade keeps every caster in its box, ADR-0582's A/B)
            static const bool noSlab = std::getenv("RT_NO_SHADOW_SLAB") != nullptr;
            in.receiverSlabs = !noSlab;
            in.normalBias = lighting.shadow.normalBias;
            in.pcfRadius = lighting.shadow.pcfRadius;
            const int cascadeCount = computeCascadeFits(in, impl->cascadeFits);
            float splitArr[RT_MAX_CASCADES] = {0};
            for (int c = 0; c < cascadeCount; ++c) {
                const CascadeFit& fit = impl->cascadeFits[c];
                impl->cascadeVP[c] = toSimd(fit.viewProj);
                impl->cascadeVPMat[c] = fit.viewProj;
                impl->shadowUniforms.cascadeViewProjection[c] = toSimd(fit.viewProj);
                impl->cascadeCenter[c] = fit.center;
                impl->cascadeRadius[c] = fit.radius;
                splitArr[c] = static_cast<float>(fit.splitFar);
            }

            impl->shadowUniforms.cascadeSplit =
                simd_make_float4(splitArr[0], splitArr[1], splitArr[2], splitArr[3]);
            impl->shadowUniforms.cascadeCount = cascadeCount;
            impl->activeCascadeCount = cascadeCount;

            // The cascade matrices live in shadowUniforms (sun-only); GPULight
            // just flags the sun as a shadow caster (shadowMapIndex >= 0).
            impl->shadowEnabled = true;
            g.shadowMapIndex = 0;
            impl->shadowDepthBias = lighting.shadow.bias;
            impl->shadowUniforms.normalBias = lighting.shadow.normalBias;
            impl->shadowUniforms.pcfRadius = lighting.shadow.pcfRadius;
            // ShadowConfig::resolution had NO CONSUMER here: Metal hardcoded
            // 2048, so a level that set it was silently ignored while WebGPU
            // honoured it. Reallocate the depth array when it actually changes;
            // a knob that lies is worse than no knob.
            if (lighting.shadow.resolution > 0 &&
                lighting.shadow.resolution != impl->shadowMapSize) {
                impl->shadowMapSize = lighting.shadow.resolution;
                MTLTextureDescriptor* d = [[MTLTextureDescriptor alloc] init];
                d.textureType = MTLTextureType2DArray;
                d.pixelFormat = MTLPixelFormatDepth32Float;
                d.width = impl->shadowMapSize;
                d.height = impl->shadowMapSize;
                d.arrayLength = RT_MAX_CASCADES;
                d.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
                d.storageMode = MTLStorageModePrivate;
                impl->shadowMap = [impl->device newTextureWithDescriptor:d];
            }
            impl->shadowUniforms.shadowMapSize = impl->shadowMapSize;
        } else {
            g.shadowMapIndex = -1;
        }

        g.type = LightType_Directional;
        g.range = 0;
        g._pad[0] = 0;
        idx++;
    }

    // The lamps: the first 31 beside the sun, for what no froxel serves (a headset, a reflection probe being baked), and
    // all of them in the clusters' list. In the order they were given, points first, as on Vulkan.
    std::vector<GPUClusterLight>& lamps = impl->clusterLights;
    lamps.clear();
    const size_t lampCap = impl->clusterPipeline ? size_t(Impl::CLUSTER_MAX_LIGHTS) : size_t(MAX_LIGHTS);
    for (size_t i = 0; i < lighting.pointLights.size() && lamps.size() < lampCap; i++)
        lamps.push_back(lampOf(lighting.pointLights[i]));
    for (size_t i = 0; i < lighting.spotLights.size() && lamps.size() < lampCap; i++)
        lamps.push_back(lampOf(lighting.spotLights[i]));
    impl->lampsShadow = std::any_of(lamps.begin(), lamps.end(), [](const GPUClusterLight& l) { return l.shadow.x > 0.0f; });
    for (size_t i = 0; i < lamps.size() && idx < MAX_LIGHTS; i++, idx++) {
        GPULight& g = lu.lights[idx];
        g = {};
        g.lamp = lamps[i];
        g.type = int(lamps[i].typeRange.x) == LightType_Spot ? LightType_Spot : LightType_Point;
        g.shadowMapIndex = -1;
    }

    lu.lightCount = idx;
    impl->rainHere(*this);
    // The scene passes draw with the exposure already in, and the composite applies what is left of it: none (ADR-0366)
    lu.preExposure = preExposureOn() ? lighting.exposure : 1.0f;
    lu.exposure = preExposureOn() ? 1.0f : lighting.exposure;
    lu.ambientMultiplier = lighting.ambientMultiplier;

    // Artistic shadow response (ADR-0017 Phase 2)
    impl->shadowUniforms.shadowTint = toSimd3(lighting.shadowArtistic.tint);
    impl->shadowUniforms.shadowStrength = lighting.shadowArtistic.strength;
    impl->shadowUniforms.ambientStrength = lighting.shadowArtistic.ambientStrength;

    // Procedural sky (ADR-0016): the analytic skybox and IBL fallback read these.
    const ProceduralSky& sky = lighting.sky;
    lu.skySunDir = toSimd3(normalize(sky.sunDirection));
    lu.skySunIntensity = sky.sunDiscIntensity;
    lu.skyMoonDir = toSimd3(normalize(sky.moonDirection));
    lu.skyMoonIntensity = sky.moonDiscIntensity;
    lu.skyMoonSun = toSimd3(normalize(sky.sunTrueDirection));
    lu.skyMoonIllum = sky.moonIllumination;
    lu.skyCelX = toSimd3(sky.celestialX);
    lu.skyCelY = toSimd3(sky.celestialY);
    lu.skyCelZ = toSimd3(sky.celestialZ);
    lu.skyStarGate = sky.starVisibility;
    lu.skyMilkyWay = sky.milkyWay;
    lu._skp4 = 0;
    lu.skyCity = simd_make_float4(static_cast<float>(sky.cityDirection.x),
                                  static_cast<float>(sky.cityDirection.z),
                                  sky.lightPollution, 0.0f);
    lu.skySunColor = toSimd3(sky.sunColor);
    lu.skyZenith = toSimd3(sky.zenithColor);
    lu.skyHorizon = toSimd3(sky.horizonColor);
    lu.skyGround = toSimd3(sky.groundColor);
    lu.skySunGlow = sky.sunGlowIntensity;
    lu._skp1 = lu._skp2 = lu._skp3 = 0;
    lu.skyCloudCoverage = sky.cloudCoverage;
    lu.skyCloudDensity = sky.cloudDensity;
    lu.skyCloudScale = sky.cloudScale;
    lu.skyCloudTime = sky.cloudTime;
    lu.ambientTint = toSimd3(lighting.ambientTint);
    lu._grad0 = 0;
    const GlassLook glass = glassLook(lighting);
    lu.viewerBoxA = simd_make_float4(glass.boxA[0], glass.boxA[1], glass.boxA[2], glass.boxA[3]);
    lu.viewerBoxB = simd_make_float4(glass.boxB[0], glass.boxB[1], glass.boxB[2], glass.boxB[3]);
    static const int hitLook = [] {   // (ADR-0640; Vulkan's switches, and the pictures, which it has not)
        const auto on = [](const char* name, int bit) { const char* e = std::getenv(name); return e && e[0] == '0' ? 0 : bit; };
        return on("RT_GI_HIT_SURFACES", 1) | on("RT_GI_HIT_WET", 2) | on("RT_GI_HIT_WORLD_LIGHTS", 4) |
               on("RT_GI_HIT_PICTURES", 8);
    }();
    lu.glass = simd_make_float4(glass.mode, glass.ceilingY, glass.facadeReflect, static_cast<float>(rayHitLook ? hitLook : 0));

    // Aerial-perspective fog (mirrors the offline tracer): the lit pass fades
    // distant geometry toward fogColor. density 0 / disabled = off.
    lu.fogColor = toSimd3(lighting.fog.color);
    lu.fogDensity = lighting.fog.enabled ? lighting.fog.density : 0.0f;
    lu.fogHeightFalloff = lighting.fog.enabled ? lighting.fog.heightFalloff : 0.0f;

    // Scattering sky (cinematic-sky): active only when the level opts in, the
    // runtime gate is on, and no captured HDR owns the environment. The sun
    // disc + LUT frame follow the SCENE sun (SceneLighting::sun), so shadows,
    // direct light, and the backdrop agree; physically-based aerial perspective
    // then replaces the exp fog (fog params keep working for other levels).
    // The physical sky (ADR-0367) takes its place wherever the day model runs it.
    const PhysicalSkyFrame& air = lighting.physicalSky;
    impl->physicalFrame = air;
    impl->physicalOn = air.enabled && impl->physicalSkyBuilt() && impl->textures.get(impl->physicalTransmittance) &&
                       impl->textures.get(impl->physicalMultiScatter) &&
                       !(impl->environmentTexture && environmentMapEnabled);
    lu.skyPhysical = simd_make_float4(air.groundRadius, air.cameraHeight, air.lightTop, std::cos(air.sunAngularRadius));
    lu.skyPhysical2 = simd_make_float4(air.sunDisc, impl->physicalOn ? air.celestialScale : 1.0f, air.topRadius,
                                       PhysicalSkySizes::AERIAL_FAR);
    lu.skyPhysical3 = simd_make_float4(air.lightIsSun ? 1.0f : 0.0f, impl->physicalOn ? air.emissionScale : 1.0f,
                                       impl->physicalOn ? air.cityGlowScale : 1.0f, 0.0f);
    lu.skyMoonLook = simd_make_float4(sky.moonLook[0], sky.moonLook[1], sky.moonLook[2], sky.moonLook[3]);
    for (int k = 0; k < 9; ++k)
        lu.skySH[k] = simd_make_float4(static_cast<float>(air.irradianceSH[k].x), static_cast<float>(air.irradianceSH[k].y),
                                       static_cast<float>(air.irradianceSH[k].z), 0.0f);

    const SkyScatteringParams& sp = lighting.skyScattering;
    impl->skyParams = sp;
    impl->skyActive = sp.enabled && skyScatteringEnabled && !impl->environmentTexture && !impl->physicalOn;
    lu.skyModel = impl->physicalOn ? 2.0f : impl->skyActive ? 1.0f : 0.0f;
    if (impl->skyActive) {
        Vec3 sunDir = normalize(lighting.sun.direction);
        lu.skySunDir = toSimd3(sunDir);
        lu.skySunColor = toSimd3(lighting.sun.color);
        lu.skyMieG = sp.mieG;
        lu.skyAerial = sp.aerialDensity;
        lu.skyRayleighBeta = toSimd3(sp.rayleighBeta);
        lu.skyRayleighH = sp.rayleighScaleHeight;
        float mieExt = sp.mieBeta * 1.11f * sp.turbidity;   // scatter + absorb
        lu.skyMieBeta = simd_make_float3(mieExt, mieExt, mieExt);
        lu.skyMieH = sp.mieScaleHeight;
        lu.skyPlanetRadius = sp.planetRadius;
        lu.skyAtmosRadius = sp.planetRadius + sp.atmosphereHeight;
        // Quantize the camera altitude to 100 m bands so the sky-view LUT (and
        // the cube/IBL bake keyed on it) doesn't churn as the camera bobs.
        impl->skyCamHeightQ =
            std::round(std::max(static_cast<float>(impl->currentCameraPos.y), 0.5f)
                       / 100.0f) * 100.0f;
        lu.skyCamHeight = impl->skyCamHeightQ;
        lu.skySunDiscCos = std::cos(sp.sunAngularRadius);
        // Authored fog is NOT zeroed here anymore. P5 did ("aerial perspective
        // replaces exp fog"), but aerial at city turbidity is 5-14% where the
        // authored haze was 63% — every scattering-sky level silently lost its
        // atmosphere (docs/city-render-perf R3). The lit shader now adds the
        // fog optical depth to the aerial tau and fades toward the sky color.
    }

    // Volumetric clouds (cinematic-sky): the slab retires the 2D FBM overlay
    // while active; both honor the runtime gates on the Renderer seam.
    impl->cloudParams = lighting.volumetricClouds;
    impl->cloudsActive = lighting.volumetricClouds.enabled && volumetricCloudsEnabled;
    impl->skyCloudsEnabled = sky.cloudsEnabled && !impl->cloudsActive;

    // Advance the ring BEFORE writing: never touch the buffer the in-flight
    // frames were bound to. setLights is called once per frame (RenderSystem).
    impl->lightRingIndex = (impl->lightRingIndex + 1) % Impl::kLightRing;
    memcpy([impl->lightBufferCurrent() contents], &lu, sizeof(LightUniforms));
    if (impl->clusterPipeline)
        memcpy([impl->clusterLightRing[impl->lightRingIndex] contents], lamps.data(), lamps.size() * sizeof(GPUClusterLight));
}

void MetalRenderer::setTerrainNormalMap(TextureHandle map, float originX, float originZ, float extent,
                                        float fadeStart, float fadeEnd) {
    const bool on = map.valid() && impl->textures.get(map) && extent > 0.0f;
    impl->terrainNormalTex = on ? map : TextureHandle{};
    impl->ground.normalMap = simd_make_float4(originX, originZ, on ? 1.0f / extent : 0.0f, on ? 1.0f : 0.0f);
    impl->ground.fades.x = fadeStart;
    impl->ground.fades.y = 1.0f / std::max(1.0f, fadeEnd - fadeStart);
}

void MetalRenderer::setTerrainHorizon(TextureHandle map, float originX, float originZ, float extent, float encodeLo,
                                      float encodeHi) {
    const bool on = map.valid() && impl->textures.get(map) && extent > 0.0f;
    impl->terrainHorizonTex = on ? map : TextureHandle{};
    impl->ground.horizon = simd_make_float4(originX, originZ, on ? 1.0f / extent : 0.0f, on ? 1.0f : 0.0f);
    impl->ground.horizonLow = encodeLo;
    impl->ground.horizonSpan = encodeHi - encodeLo;
}

void MetalRenderer::setTerrainSurfaceMaps(TextureHandle cover, TextureHandle macro, float originX, float originZ,
                                          float extent, float fadeStart, float fadeEnd) {
    const bool on = cover.valid() && macro.valid() && impl->textures.get(cover) && impl->textures.get(macro) &&
                    extent > 0.0f;
    impl->terrainCoverTex = on ? cover : TextureHandle{};
    impl->terrainMacroTex = on ? macro : TextureHandle{};
    impl->ground.surfaceMaps = simd_make_float4(originX, originZ, on ? 1.0f / extent : 0.0f, on ? 1.0f : 0.0f);
    impl->ground.fades.z = fadeStart;
    impl->ground.fades.w = 1.0f / std::max(1.0f, fadeEnd - fadeStart);
}

void MetalRenderer::setAtmosphere(const AtmosphereRenderParams& atmosphere) {
    impl->atmosphere = atmosphere;
}

void MetalRenderer::setReflectionProbes(const std::vector<ReflectionProbe>& probes) {
    impl->streetProbes.set(probes);
    // (a level's own few, for the classic sky, each have a reach; ProbeSystem's have none and are for the physical one)
    if (!probes.empty() && std::none_of(probes.begin(), probes.end(), [](const ReflectionProbe& p) { return p.influenceRadius > 0; }))
        return;
    if (probes.empty()) {
        impl->probeUniforms.probeCount = 0;
        impl->probeCount = 0;
        return;
    }

    // Store probes and mark for baking on the next endFrame() when draw calls exist
    impl->pendingProbes = probes;
    impl->probesPendingBake = true;
    impl->probesBaked = false;
}

// Internal: actually bake probes (called from endFrame when draw calls are available).
void MetalRenderer::Impl::bakeProbes(Impl* impl, const std::vector<ReflectionProbe>& probes) {
    int count = std::min(static_cast<int>(probes.size()), static_cast<int>(8));
    impl->probeCount = count;

    // Create the real cubemap array if we are still holding the 1×1
    // shader-binding dummy from init, or the probe count outgrew it. (Blitting
    // 256×256 faces into the dummy is an out-of-bounds copy — the Metal debug
    // layer asserts on it, and without validation the probes silently sample
    // the dummy.)
    if (!impl->probeCubemapArray
        || impl->probeCubemapArray.width != static_cast<NSUInteger>(Impl::PROBE_CUBEMAP_SIZE)
        || impl->probeCubemapArray.arrayLength < static_cast<NSUInteger>(count)) {
        int size = Impl::PROBE_CUBEMAP_SIZE;
        MTLTextureDescriptor* cubeDesc = [[MTLTextureDescriptor alloc] init];
        cubeDesc.textureType = MTLTextureTypeCubeArray;
        cubeDesc.pixelFormat = MTLPixelFormatRGBA16Float;
        cubeDesc.width = size;
        cubeDesc.height = size;
        cubeDesc.arrayLength = count;
        cubeDesc.mipmapLevelCount = Impl::PROBE_MIP_LEVELS;
        cubeDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        cubeDesc.storageMode = MTLStorageModePrivate;
        impl->probeCubemapArray = [impl->device newTextureWithDescriptor:cubeDesc];
    }

    // Upload probe metadata
    auto* gpuProbes = static_cast<GPUReflectionProbe*>([impl->probeBuffer contents]);
    for (int i = 0; i < count; i++) {
        gpuProbes[i].position = toSimd3(probes[i].position);
        gpuProbes[i].influenceRadius = probes[i].influenceRadius;
        gpuProbes[i].boxMin = toSimd3(probes[i].boxMin);
        gpuProbes[i]._pad0 = 0;
        gpuProbes[i].boxMax = toSimd3(probes[i].boxMax);
        gpuProbes[i].probeIndex = i;
    }

    impl->probeUniforms.probeCount = count;
    impl->probeUniforms.maxMipLevel = Impl::PROBE_MIP_LEVELS - 1;
    impl->probeUniforms._pad[0] = impl->probeUniforms._pad[1] = 0;

    // Bake cubemaps: render 6 faces per probe using existing scene geometry
    if (!impl->probesBaked) {
        int size = Impl::PROBE_CUBEMAP_SIZE;

        // A probe holds the light itself, not a picture of it: this frame's lights, without its exposure
        LightUniforms bakeLights = impl->lightUniforms;
        bakeLights.exposure *= bakeLights.preExposure;
        bakeLights.preExposure = 1.0f;
        bakeLights.cloudShadow.w = 0.0f;   // (a cloud's shadow moves on: a probe that caught one would keep it)
        id<MTLBuffer> bakeLightBuffer = [impl->device newBufferWithBytes:&bakeLights
                                                                  length:sizeof(bakeLights)
                                                                 options:MTLResourceStorageModeShared];

        // Temporary per-face render target for baking (we'll blit to the array)
        MTLTextureDescriptor* faceDesc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                         width:size
                                        height:size
                                     mipmapped:NO];
        faceDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        faceDesc.storageMode = MTLStorageModePrivate;

        MTLTextureDescriptor* depthFaceDesc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatDepth32Float
                                         width:size
                                        height:size
                                     mipmapped:NO];
        depthFaceDesc.usage = MTLTextureUsageRenderTarget;
        depthFaceDesc.storageMode = MTLStorageModePrivate;
        id<MTLTexture> faceDepth = [impl->device newTextureWithDescriptor:depthFaceDesc];

        // Dummy normal attachment (pipelines now output MRT)
        MTLTextureDescriptor* faceNormalDesc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:GBUFFER_FORMAT
                                         width:size
                                        height:size
                                     mipmapped:NO];
        faceNormalDesc.usage = MTLTextureUsageRenderTarget;
        faceNormalDesc.storageMode = MTLStorageModePrivate;
        id<MTLTexture> faceNormal = [impl->device newTextureWithDescriptor:faceNormalDesc];

        for (int pi = 0; pi < count; pi++) {
            id<MTLTexture> faceColor = [impl->device newTextureWithDescriptor:faceDesc];

            for (int face = 0; face < 6; face++) {
                Vec3 eye = probes[pi].position;
                // Face cameras from the unit-tested convention helper
                // (ADR-0017 Phase 3). The mirrored projection flips winding,
                // so this pass culls with counterclockwise front faces.
                CubeFaceBasis basis = cubeFaceBasis(face);
                Mat4 viewMat = Mat4::lookAt(eye, eye + basis.forward, basis.up);

                CameraUniforms faceCam = {};
                faceCam.viewProjection = toSimd(cubeFaceViewProjection(face, eye, 0.1, 200.0));
                faceCam.view = toSimd(viewMat);
                faceCam.cameraPosition = toSimd3(eye);

                // Render scene to face
                id<MTLCommandBuffer> cmdBuf = [impl->commandQueue commandBuffer];

                MTLRenderPassDescriptor* rpDesc = [MTLRenderPassDescriptor renderPassDescriptor];
                rpDesc.colorAttachments[0].texture = faceColor;
                rpDesc.colorAttachments[0].loadAction = MTLLoadActionClear;
                rpDesc.colorAttachments[0].storeAction = MTLStoreActionStore;
                rpDesc.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 0, 1);
                rpDesc.colorAttachments[1].texture = faceNormal;
                rpDesc.colorAttachments[1].loadAction = MTLLoadActionDontCare;
                rpDesc.colorAttachments[1].storeAction = MTLStoreActionDontCare;
                rpDesc.depthAttachment.texture = faceDepth;
                rpDesc.depthAttachment.loadAction = MTLLoadActionClear;
                rpDesc.depthAttachment.storeAction = MTLStoreActionDontCare;
                rpDesc.depthAttachment.clearDepth = 1.0;

                id<MTLRenderCommandEncoder> enc = [cmdBuf renderCommandEncoderWithDescriptor:rpDesc];
                // Counterclockwise: the X-mirrored face projection flips the
                // winding of the scene's (clockwise-authored) triangles.
                [enc setFrontFacingWinding:MTLWindingCounterClockwise];
                [enc setCullMode:MTLCullModeBack];
                [enc setDepthStencilState:impl->depthStateOpaqueForwardZ];

                // Bind shadow resources (lights won't have shadows in probes, but shader expects bindings)
                [enc setFragmentTexture:impl->shadowMap atIndex:0];
                [enc setFragmentSamplerState:impl->shadowSampler atIndex:0];
                // strength/ambientStrength 0: probes bake unshadowed, as before
                ShadowUniforms noShadow = {};   // cascadeCount 0 -> no shadow
                noShadow.pcfRadius = 1.0f;
                noShadow.shadowMapSize = impl->shadowMapSize;
                [enc setFragmentBytes:&noShadow length:sizeof(ShadowUniforms) atIndex:5];

                // Bind empty probe data (no recursion)
                ProbeUniforms noProbes = {0, 0, {0, 0}};
                [enc setFragmentBytes:&noProbes length:sizeof(ProbeUniforms) atIndex:6];
                [enc setFragmentBuffer:impl->probeBuffer offset:0 atIndex:7];
                // Bind dummy textures for probe slots (shader expects them)
                [enc setFragmentTexture:impl->brdfLUT atIndex:2];
                [enc setFragmentSamplerState:impl->mipClampSampler atIndex:1];
                // IBL bindings. Procedural mode geometry in probes isn't re-lit
                // by env cubes; with the scattering sky active its baked IBL
                // cubes ARE bound (mode 1) so probe-baked geometry sits in the
                // same ambient as the live scene (cinematic-sky consistency).
                bool skyIBL = impl->skyActive && impl->skyBaked &&
                              impl->skyPrefilteredCube && impl->skyIrradianceCube;
                EnvUniforms bakeEnv = {skyIBL ? 1 : 0, 0,
                                       Impl::ENV_PREFILTER_MIPS - 1, 0};
                [enc setFragmentBytes:&bakeEnv length:sizeof(bakeEnv) atIndex:8];
                [enc setFragmentTexture:(skyIBL ? impl->skyPrefilteredCube
                                                : impl->defaultCubemap) atIndex:8];
                [enc setFragmentTexture:(skyIBL ? impl->skyIrradianceCube
                                                : impl->defaultCubemap) atIndex:9];
                [enc setFragmentTexture:impl->defaultVolume atIndex:15];   // (the physical sky's air: never on here)
                [enc setFragmentTexture:impl->defaultVolume atIndex:16];
                [enc setFragmentTexture:impl->defaultWhiteTexture atIndex:17];   // (nor the clouds' shadow, which passes)
                [enc setFragmentTexture:impl->defaultWhiteTexture atIndex:18];   // (nor any occlusion of the scene's)
                impl->bindGroundMaps(enc);
                impl->bindLampLists(enc, false);
                impl->bindProbes(enc, false);
                impl->bindRain(enc, false);
                impl->streetProbeState = impl->streetProbes.state(impl->device, impl->frameIndex, false);
                impl->bindStreetProbes(enc);

                // Draw skybox (HDR equirect or procedural — see ADR-0016). Baking
                // it into the cube faces is what makes IBL track the environment.
                if (impl->skyboxPipeline) {
                    // Same rule as the main pass: the fullscreen triangle's
                    // winding must not depend on this encoder's front-face
                    // convention. Here it happens to be front-facing (CCW
                    // triangle, CCW-front encoder) — that coincidence is what
                    // kept probe skies alive while the main-pass skybox was
                    // silently culled. Cull nothing while the sky draws.
                    [enc setCullMode:MTLCullModeNone];
                    [enc setRenderPipelineState:impl->skyboxPipeline];
                    [enc setDepthStencilState:impl->skyboxDepthState];
                    [enc setVertexBytes:&faceCam length:sizeof(CameraUniforms) atIndex:1];
                    [enc setFragmentBuffer:bakeLightBuffer offset:0 atIndex:4];
                    // cloudsEnabled = 0: clouds are never baked into probes.
                    // The scattering sky's baked cube stands in for a captured
                    // HDR here, so probes reflect the same sky the screen shows.
                    id<MTLTexture> bakeSkyCube = impl->environmentCubemap;
                    if (!bakeSkyCube && impl->skyActive && impl->skyBaked)
                        bakeSkyCube = impl->skyCubemap;
                    EnvUniforms envU = {bakeSkyCube ? 1 : 0, 0, 0, 0};
                    [enc setFragmentBytes:&envU length:sizeof(envU) atIndex:5];
                    [enc setFragmentTexture:(bakeSkyCube ? bakeSkyCube
                                                         : impl->defaultCubemap)
                                    atIndex:0];
                    // fragmentSkybox statically references the sky LUT slots.
                    [enc setFragmentTexture:impl->defaultWhiteTexture atIndex:10];
                    [enc setFragmentTexture:impl->defaultWhiteTexture atIndex:11];
                    [enc setFragmentSamplerState:impl->equirectSampler atIndex:0];
                    [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];

                    // Restore the shadow bindings the skybox clobbered
                    // (texture/sampler 0 and fragment buffer 5) before the
                    // lit geometry draws — same shared-slot hazard as the
                    // main pass.
                    [enc setFragmentTexture:impl->shadowMap atIndex:0];
                    [enc setFragmentSamplerState:impl->shadowSampler atIndex:0];
                    [enc setFragmentBytes:&noShadow length:sizeof(ShadowUniforms) atIndex:5];
                    [enc setCullMode:MTLCullModeBack];
                }

                // Draw opaque scene geometry
                [enc setDepthStencilState:impl->depthStateOpaqueForwardZ];
                for (auto& dc : impl->opaqueDrawCalls) {
                    // (nor a far tree's card: without its own vertex stage and pictures it is a slab of data)
                    if (dc.material.flags & (RenderMaterial::FLAG_SHADOW_ONLY | RenderMaterial::FLAG_IMPOSTOR_VIEWS)) continue;
                    const GPUMesh* mesh = impl->meshes.get(dc.meshHandle);
                    if (!mesh) continue;

                    ModelUniforms modelU;
                    modelU.model = toSimdModel(dc.transform);
                    modelU.normalMatrix = inverseTranspose(modelU.model);

                    MaterialUniforms matU;
                    matU.albedo = {static_cast<float>(dc.material.albedo.x),
                                   static_cast<float>(dc.material.albedo.y),
                                   static_cast<float>(dc.material.albedo.z)};
                    matU.metallic = dc.material.metallic;
                    matU.roughness = dc.material.roughness;
                    matU.opacity = dc.material.opacity;
                    matU.flags = dc.material.flags;
                    matU.textureFlags = 0;
                    matU.emission = {static_cast<float>(dc.material.emission.x),
                                     static_cast<float>(dc.material.emission.y),
                                     static_cast<float>(dc.material.emission.z)};

                    [enc setRenderPipelineState:impl->opaquePipeline];
                    bindVertices(enc, *mesh);
                    [enc setVertexBytes:&faceCam length:sizeof(CameraUniforms) atIndex:1];
                    [enc setVertexBytes:&modelU length:sizeof(ModelUniforms) atIndex:2];
                    [enc setFragmentBytes:&faceCam length:sizeof(CameraUniforms) atIndex:1];
                    [enc setFragmentBytes:&matU length:sizeof(MaterialUniforms) atIndex:3];
                    [enc setFragmentBytes:&dc.draw length:sizeof(DrawUniforms) atIndex:9];
                    [enc setFragmentBuffer:bakeLightBuffer offset:0 atIndex:4];
                    // (a probe bakes the paint alone, but the layered ground's colour IS its four textures)
                    const auto layerOr = [&](TextureHandle h) {
                        return impl->textureOrWhite(layeredGround(dc.material) ? h : TextureHandle{});
                    };
                    [enc setFragmentTexture:layerOr(dc.material.albedoMap) atIndex:3];
                    [enc setFragmentTexture:layerOr(dc.material.metallicRoughnessMap) atIndex:4];
                    [enc setFragmentTexture:layerOr(dc.material.normalMap) atIndex:5];
                    [enc setFragmentTexture:layerOr(dc.material.aoMap) atIndex:6];
                    [enc setFragmentTexture:impl->defaultWhiteTexture atIndex:7];
                    [enc setFragmentSamplerState:impl->linearWrapSampler atIndex:2];
                    [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                                    indexCount:mesh->indexCount
                                     indexType:MTLIndexTypeUInt32
                                   indexBuffer:mesh->indexBuffer
                             indexBufferOffset:0];
                }

                [enc endEncoding];

                // Blit face to cubemap array (mip 0)
                id<MTLBlitCommandEncoder> blit = [cmdBuf blitCommandEncoder];
                [blit copyFromTexture:faceColor
                          sourceSlice:0 sourceLevel:0
                         sourceOrigin:MTLOriginMake(0, 0, 0)
                           sourceSize:MTLSizeMake(size, size, 1)
                            toTexture:impl->probeCubemapArray
                     destinationSlice:pi * 6 + face destinationLevel:0
                    destinationOrigin:MTLOriginMake(0, 0, 0)];
                [blit endEncoding];

                [cmdBuf commit];
                [cmdBuf waitUntilCompleted];
            }

            // Generate mipmaps for roughness blur (box filter for now — GGX prefilter
            // upgrade is a TODO; this gives reasonable roughness blur)
            {
                id<MTLCommandBuffer> cmdBuf = [impl->commandQueue commandBuffer];
                id<MTLBlitCommandEncoder> blit = [cmdBuf blitCommandEncoder];
                // Generate mipmaps for this probe's slices in the cubemap array
                // Metal's generateMipmaps works on the entire texture
                [blit generateMipmapsForTexture:impl->probeCubemapArray];
                [blit endEncoding];
                [cmdBuf commit];
                [cmdBuf waitUntilCompleted];
            }
        }

        impl->probesBaked = true;
    }
}

void MetalRenderer::drawMesh(MeshHandle handle, const Mat4& transform, const RenderMaterial& material) {
    impl->noteGround(material);
    impl->queue(handle, transform, nullptr, material, drawClassHint);
}

// (each row with its data, which the default would drop: a blade's rank and its ground, a signal's state)
void MetalRenderer::drawMeshInstanced(MeshHandle handle, const std::vector<Mat4>& transforms,
                                      const RenderMaterial& material) {
    for (const Mat4& m : transforms) impl->queue(handle, m, nullptr, material, drawClassHint);
}

// A MOVING DRAW (ADR-0662): where it stood last frame goes with it, for the prepass's motion.
void MetalRenderer::drawMeshMoving(MeshHandle handle, const Mat4& transform, const Mat4& prevTransform,
                                   const RenderMaterial& material) {
    impl->queue(handle, transform, &prevTransform, material, drawClassHint);
}

void MetalRenderer::drawMeshInstancedMoving(MeshHandle handle, const std::vector<Mat4>& transforms,
                                            const std::vector<Mat4>& prevTransforms, const RenderMaterial& material) {
    const bool paired = prevTransforms.size() == transforms.size();
    for (size_t i = 0; i < transforms.size(); ++i)
        impl->queue(handle, transforms[i], paired ? &prevTransforms[i] : nullptr, material, drawClassHint);
}

void MetalRenderer::Impl::queue(MeshHandle handle, const Mat4& transform, const Mat4* lastTransform,
                                const RenderMaterial& material, uint8_t drawClass) {
    DrawCall dc;
    dc.drawClass = drawClass;
    dc.meshHandle = handle;
    dc.transform = transform;
    for (int k = 0; k < 3; ++k) {   // (an instance's data out of the matrix, which would take it for a perspective)
        dc.rowData[k] = static_cast<float>(transform.m[3][k]);
        dc.transform.m[3][k] = 0.0;
    }
    dc.material = material;
    dc.draw = drawUniformsOf(material);
    if (streetProbes.open()) {   // (a probe's face, not the camera's picture)
        if (!(material.flags & (RenderMaterial::FLAG_SHADOW_ONLY | RenderMaterial::FLAG_OVERLAY))) streetProbes.add(dc);
        return;
    }
    dc.distanceToCamera =
        static_cast<float>((dc.transform.transformPoint(Vec3(0, 0, 0)) - currentCameraPos).lengthSquared());
    if (lastTransform) {
        lastModels.push_back(toSimdModel(*lastTransform));
        dc.lastModel = static_cast<uint32_t>(lastModels.size());
    }

    if (material.flags & RenderMaterial::FLAG_OVERLAY) {
        // Debug gizmos must be issued LAST: they pass depth but never write it,
        // so anything drawn after them in the opaque pass — and the terrain /
        // foliage passes, which run later — painted straight over them
        // (device: "the visualization doesn't show for the agents").
        overlayDrawCalls.push_back(dc);
    } else if (material.flags & RenderMaterial::FLAG_SHADOW_ONLY) {
        // Kept with the opaque casters for the shadow pass; endFrame drops it before anything is drawn in colour.
        if (material.opacity >= 1.0f) opaqueDrawCalls.push_back(dc);
        else if (RenderMaterial::castsGlassShadow(material.opacity, material.flags)) unseenPanes.push_back(dc);
    } else if (material.surface() == RenderMaterial::Surface::Water || material.surface() == RenderMaterial::Surface::River) {
        waterDrawCalls.push_back(dc);
    } else if (material.opacity < 1.0f) {
        transparentDrawCalls.push_back(dc);
    } else {
        opaqueDrawCalls.push_back(dc);
    }
}

// Sort the frame's opaque things into batches and write their instances (OpaqueBatch). Once a frame, whatever the
// number of eyes: two would overwrite each other's, since the GPU reads the ring only when the whole frame is sent.
uint32_t MetalRenderer::Impl::layOutOpaque(bool prepass, bool cutPass) {
    opaqueBatches.clear();
    opaqueRuns.clear();
    const bool oneView = !surface || surface->xrViewCount() <= 1;   // (a headset's second eye sees past the first's edge)
    const Mat4 clipFromWorld = fromSimd(cameraUniforms.viewProjection);
    for (DrawCall& dc : opaqueDrawCalls) {
        // Never grass: a lawn's blades would occlude the ground they stand on. Nor what is drawn from the front alone:
        // it is cut by its bumped normal, which only the lit pass works out. All the rest at any distance: past the ambient
        // occlusion's reach it is for the lit pass alone, which then shades a pixel once and not what stands behind (ADR-0804).
        const GPUMesh* mesh = meshes.get(dc.meshHandle);
        dc.inPrepass = prepass && mesh &&
                       !(dc.material.flags & (RenderMaterial::FLAG_GRASS | RenderMaterial::FLAG_FRONT_ONLY));
    }
    for (TerrainDrawCall& node : terrainDrawCalls) node.inPrepass = prepass && meshes.get(node.meshHandle);
    // nearest first inside each batch, the prepass's batches before the rest
    std::sort(opaqueDrawCalls.begin(), opaqueDrawCalls.end(),
              [](const DrawCall& a, const DrawCall& b) { return a.distanceToCamera < b.distanceToCamera; });
    std::stable_sort(opaqueDrawCalls.begin(), opaqueDrawCalls.end(), [](const DrawCall& a, const DrawCall& b) {
        return a.inPrepass != b.inPrepass ? a.inPrepass : DrawCall::byBatch(a, b);
    });

    GPUInstanceData* out = static_cast<GPUInstanceData*>([instanceBuffers[frameIndex] contents]);
    uint32_t written = 0;
    for (size_t i = 0; i < opaqueDrawCalls.size();) {
        const DrawCall& first = opaqueDrawCalls[i];
        const GPUMesh* mesh = meshes.get(first.meshHandle);
        const uint32_t offset = written;
        for (; i < opaqueDrawCalls.size() && opaqueDrawCalls[i].inPrepass == first.inPrepass &&
               opaqueDrawCalls[i].batchesWith(first); ++i)
            if (mesh) out[written++] = opaqueDrawCalls[i].instance();
        if (!mesh) continue;
        const bool holed = (first.material.flags & RenderMaterial::FLAG_ALPHA_TEST) != 0;
        const uint32_t firstRun = static_cast<uint32_t>(opaqueRuns.size());
        uint32_t indices = mesh->indexCount;
        if (oneView && drawnInClusters(*mesh, first.material, written - offset)) {
            const Mat4 clipFromMesh = clipFromWorld * first.transform;
            indices = clusterRuns(mesh->clusters, [&](const MeshCluster& c) { return boxMayShow(clipFromMesh, c.boxMin, c.boxMax); },
                                  opaqueRuns);
            if (indices == 0) continue;
        } else {
            opaqueRuns.push_back({0, mesh->indexCount});
        }
        opaqueBatches.push_back({mesh, &first, offset, written - offset,
                                 first.inPrepass ? DepthBy::PREPASS : cutPass && holed ? DepthBy::CUT_PASS : DepthBy::ITSELF,
                                 firstRun, static_cast<uint32_t>(opaqueRuns.size()) - firstRun, indices});
    }

    if (!lastModels.empty()) {
        const NSUInteger bytes = lastModels.size() * sizeof(simd_float4x4);
        if (lastModelBuffers[frameIndex].length < bytes)
            lastModelBuffers[frameIndex] = [device newBufferWithLength:bytes + bytes / 2
                                                               options:MTLResourceStorageModeShared];
        std::memcpy([lastModelBuffers[frameIndex] contents], lastModels.data(), bytes);
    }
    return written;
}

void MetalRenderer::Impl::bindMaterialTextures(id<MTLRenderCommandEncoder> encoder, const RenderMaterial& mat) {
    [encoder setFragmentTexture:textureOrWhite(mat.albedoMap) atIndex:3];
    [encoder setFragmentTexture:textureOrWhite(mat.metallicRoughnessMap) atIndex:4];
    [encoder setFragmentTexture:textureOrWhite(mat.normalMap) atIndex:5];
    [encoder setFragmentTexture:textureOrWhite(mat.aoMap) atIndex:6];
    [encoder setFragmentTexture:textureOrWhite(mat.emissiveMap) atIndex:7];
    [encoder setFragmentSamplerState:linearWrapSampler atIndex:2];
}

// One batch, whatever the pass: its pipeline, its depth state and the camera are the encoder's already.
void MetalRenderer::Impl::drawBatch(id<MTLRenderCommandEncoder> encoder, const OpaqueBatch& b) {
    [encoder setCullMode:cullModeOf(b.first->material)];
    bindVertices(encoder, *b.mesh);
    [encoder setVertexBuffer:instanceBuffers[frameIndex] offset:b.offset * sizeof(GPUInstanceData) atIndex:2];
    [encoder setVertexBytes:&b.first->draw length:sizeof(DrawUniforms) atIndex:3];
    [encoder setFragmentBytes:&b.first->draw length:sizeof(DrawUniforms) atIndex:9];
    bindMaterialTextures(encoder, b.first->material);
    for (uint32_t r = b.firstRun; r < b.firstRun + b.runs; ++r)
        [encoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                            indexCount:opaqueRuns[r].indexCount
                             indexType:MTLIndexTypeUInt32
                           indexBuffer:b.mesh->indexBuffer
                     indexBufferOffset:opaqueRuns[r].firstIndex * sizeof(uint32_t)
                         instanceCount:b.count];
}

void MetalRenderer::Impl::drawTerrainNode(id<MTLRenderCommandEncoder> encoder, const TerrainDrawCall& node,
                                          const GPUMesh& mesh) {
    const TerrainUniforms tu = terrainUniformsOf(node.material, node.morphStart, node.morphEnd);
    bindVertices(encoder, mesh);
    [encoder setVertexBytes:&tu length:sizeof(TerrainUniforms) atIndex:2];
    [encoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                        indexCount:mesh.indexCount
                         indexType:MTLIndexTypeUInt32
                       indexBuffer:mesh.indexBuffer
                 indexBufferOffset:0];
}

// THE DEPTH PREPASS (ADR-0651): the near opaque scene and ground, for their depth, their normals and their motion since
// `last`, the frame before's camera.
void MetalRenderer::Impl::drawPrepass(const CameraUniforms& last, RenderStats& stats) {
    MTLRenderPassDescriptor* pass = [MTLRenderPassDescriptor renderPassDescriptor];
    pass.colorAttachments[0].texture = viewNormalTexture;
    pass.colorAttachments[0].clearColor = MTLClearColorMake(0.0, 0.0, 0.0, 0.0);
    pass.colorAttachments[1].texture = motionTexture;
    pass.colorAttachments[1].clearColor = MTLClearColorMake(RT_NO_MOTION, 0.0, 0.0, 0.0);
    for (int i = 0; i < 2; ++i) {
        pass.colorAttachments[i].loadAction = MTLLoadActionClear;
        pass.colorAttachments[i].storeAction = MTLStoreActionStore;
    }
    pass.depthAttachment.texture = depthTexture;
    pass.depthAttachment.loadAction = MTLLoadActionClear;
    pass.depthAttachment.storeAction = MTLStoreActionStore;
    pass.depthAttachment.clearDepth = 0.0;   // reverse-Z: far

    id<MTLRenderCommandEncoder> enc = renderPass("prepass", pass);
    [enc setFrontFacingWinding:MTLWindingClockwise];
    [enc setDepthStencilState:depthStateOpaque];
    [enc setVertexBytes:&cameraUniforms length:sizeof(CameraUniforms) atIndex:1];
    [enc setVertexBytes:&last length:sizeof(CameraUniforms) atIndex:4];
    [enc setVertexBuffer:lastModelBuffers[frameIndex] offset:0 atIndex:5];
    [enc setFragmentBytes:&cameraUniforms length:sizeof(CameraUniforms) atIndex:1];
    [enc setFragmentBytes:&last length:sizeof(CameraUniforms) atIndex:2];
    for (const OpaqueBatch& b : opaqueBatches) {
        if (b.depth != DepthBy::PREPASS) break;   // (they come first)
        [enc setRenderPipelineState:(b.cuts() ? prepassCutPipeline : prepassSolidPipeline)];
        const GPUMesh::Posed* posed = b.mesh->posed.get();   // (not posed this frame: it stands still)
        const uint32_t lastPointsAt = posed && posed->frame == frameCount ? posed->lastAt(b.mesh->vertexFloats) : 0;
        [enc setVertexBytes:&lastPointsAt length:sizeof(lastPointsAt) atIndex:6];
        drawBatch(enc, b);
        stats.prepassDraws++;
    }
    if (!crowd.draws.empty()) {
        [enc setRenderPipelineState:crowd.prepass];
        stats.prepassDraws += drawCrowd(enc, CrowdPass::DEPTH);
    }
    [enc setRenderPipelineState:prepassTerrainPipeline];
    [enc setCullMode:MTLCullModeBack];
    for (const TerrainDrawCall& node : terrainDrawCalls) {
        if (!node.inPrepass) continue;
        drawTerrainNode(enc, node, *meshes.get(node.meshHandle));
        stats.prepassDraws++;
    }
    [enc endEncoding];
}

// THE AMBIENT OCCLUSION, at half size (see aoTexture): how much of the sky each point sees past what stands round it, in
// the prepass's depth and normals. `keepHistory` is off with a headset's two eyes: there is one history, and each eye
// would read the other's.
id<MTLTexture> MetalRenderer::Impl::drawAmbientOcclusion(const SSAOParams& params, bool keepHistory) {
    const MTLSize group = MTLSizeMake(8, 8, 1);
    const MTLSize groups = threadgroupsCovering(MTLSizeMake(aoTexture.width, aoTexture.height, 1), group);
    id<MTLComputeCommandEncoder> enc = computePass("ao");
    [enc setBytes:&cameraUniforms length:sizeof(CameraUniforms) atIndex:0];

    // (the pattern turns every frame, through 64 turns, for the history to average)
    const SSAOUniforms aoP = {params.radius, params.intensity, params.directions, params.steps,
                              static_cast<float>(frameCount % 64u), SSAOParams::FADE_NEAR, SSAOParams::FADE_FAR, 0.0f};
    [enc setComputePipelineState:aoPipeline];
    [enc setTexture:depthTexture atIndex:0];
    [enc setTexture:aoTexture atIndex:1];
    [enc setTexture:viewNormalTexture atIndex:2];
    [enc setBytes:&aoP length:sizeof(aoP) atIndex:1];
    [enc dispatchThreadgroups:groups threadsPerThreadgroup:group];

    if (aoBlurPipeline) {
        [enc setComputePipelineState:aoBlurPipeline];
        const auto blur = [&](id<MTLTexture> from, id<MTLTexture> to, simd_int2 along) {
            [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
            [enc setTexture:from atIndex:0];
            [enc setTexture:to atIndex:1];
            [enc setBytes:&along length:sizeof(along) atIndex:1];
            [enc dispatchThreadgroups:groups threadsPerThreadgroup:group];
        };
        blur(aoTexture, aoBlurTemp, simd_make_int2(1, 0));
        blur(aoBlurTemp, aoTexture, simd_make_int2(0, 1));
    }

    // Blend in last frame's, read where each point was then: it stills the flicker of leaves. Written to aoBlurTemp, so
    // that nothing it reads is what it writes, and kept for the next frame.
    if (!aoTemporalPipeline || !keepHistory) {
        [enc endEncoding];
        return aoTexture;
    }
    AOTemporalUniforms tP = {};
    tP.prevViewProjection = lastCamera.viewProjectionNoJitter;
    tP.alpha = aoHistoryValid && lastCameraValid ? params.temporal : 0.0f;
    [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
    [enc setComputePipelineState:aoTemporalPipeline];
    [enc setTexture:aoTexture atIndex:0];
    [enc setTexture:depthTexture atIndex:1];
    [enc setTexture:aoHistory atIndex:2];
    [enc setTexture:aoBlurTemp atIndex:3];
    [enc setBytes:&tP length:sizeof(tP) atIndex:1];
    [enc dispatchThreadgroups:groups threadsPerThreadgroup:group];
    [enc endEncoding];
    aoHistoryValid = true;

    id<MTLBlitCommandEncoder> keep = blitPass("ao");
    [keep copyFromTexture:aoBlurTemp toTexture:aoHistory];
    [keep endEncoding];
    return aoBlurTemp;
}

void MetalRenderer::drawTerrain(MeshHandle handle, const RenderMaterial& material,
                                float morphStart, float morphEnd) {
    // No terrain pipeline (shader function absent) -> fall back to a plain draw so
    // the node still renders, just without the morph.
    if (!impl->terrainPipeline) {
        drawMesh(handle, Mat4(), material);
        return;
    }
    impl->terrainDrawCalls.push_back({handle, material, morphStart, morphEnd});
    impl->noteGround(material);
}

// Point the camera uniforms at one XR view's matrices. Used by endFrame's
// per-view loop; everything not overwritten here (wind, lens, near/far,
// screenSize) keeps the values setCamera computed earlier this frame.
static void applyXrCameraMatrices(CameraUniforms& u, Vec3& camPosOut,
                                  simd_float4x4 worldFromEye,
                                  simd_float4x4 proj) {
    simd_float4x4 view = simd_inverse(worldFromEye);
    u.view = view;
    u.projection = proj;
    u.viewProjection = simd_mul(proj, view);
    u.viewProjectionNoJitter = u.viewProjection;   // (a headset's eyes are never jittered)
    u.invProjection = simd_inverse(proj);
    u.invViewProjection = simd_mul(worldFromEye, u.invProjection);
    u.cameraPosition =
        simd_make_float3(worldFromEye.columns[3].x, worldFromEye.columns[3].y,
                         worldFromEye.columns[3].z);
    camPosOut = Vec3(worldFromEye.columns[3].x, worldFromEye.columns[3].y,
                     worldFromEye.columns[3].z);
}

void MetalRenderer::endFrame() {
    RT_PROFILE_ZONE_NAMED("Metal endFrame");
    // The guard is on the COLOR TARGET, not the drawable: on visionOS there is
    // no CAMetalDrawable at all — the target comes from the compositor through
    // PresentationSurface.
    if (!impl->currentColorTarget || !impl->currentPassDesc) return;

    if (impl->sceneCapture.running()) impl->captureScene();

    // Declared ahead of the shadow pass: overflow counters accumulate there too.
    RenderStats stats;

    // THE FRAME'S CAMERA: a cut (a teleport, another lens) starts every history afresh; then this frame's nudge, if
    // MetalFX is to build the picture. (A debug view and the wireframe show the scene as it was drawn, stretched.)
    if (impl->lastCameraValid && taaCameraCut(impl->lastFrameState, impl->lastCameraState, 25.0)) resetTemporalHistory();
    // ...and so does a skip of the clock (ADR-0644, 0661): the old hour's light is carried into nothing
    {
        const simd_float3 sun = impl->lightUniforms.skyMoonSun, moon = impl->lightUniforms.skyMoonDir;
        const float was[2][3] = {{impl->sunBefore.x, impl->sunBefore.y, impl->sunBefore.z}, {impl->moonBefore.x, impl->moonBefore.y, impl->moonBefore.z}};
        const float now[2][3] = {{sun.x, sun.y, sun.z}, {moon.x, moon.y, moon.z}};
        impl->clockJumped = impl->lightBeforeValid && lightJumped(was[0], now[0], was[1], now[1], 3.0f);
        impl->sunBefore = sun;
        impl->moonBefore = moon;
        impl->lightBeforeValid = true;
        if (impl->clockJumped) resetTemporalHistory();
    }
    const bool scalerView = debugView == 19 || debugView == 20;   // (what it is given: the motion, the mask)
    const bool scaled = impl->hasScaler() && (debugView == 0 || scalerView) && wireframe == 0;
    double jitterX = 0.0, jitterY = 0.0;   // in render pixels, x right, y down
    if (scaled) upscaleJitterPixels(impl->jitterPhase++, impl->framebufferWidth, impl->displayWidth, jitterX, jitterY);
    else impl->scalerFresh = true;         // (back on later: it starts afresh, not from a stale picture)
    impl->jitterCamera(jitterX, jitterY);

    // Scattering sky (cinematic-sky): refresh the LUTs + sky cube/IBL if the
    // cache key changed. Committed BEFORE the probe bake below, so a bake this
    // frame renders the new sky into the probes (FIFO queue order).
    impl->updateSkyResources();
    impl->writeCloudShadow();

    // Bake reflection probes on first frame when draw calls exist. Not under the physical sky: its noon is some hundred
    // thousand times its night, and these are baked once, so they would soon mirror another hour's light. Surfaces
    // reflect its cubemap there instead, which is drawn every frame.
    if (impl->probesPendingBake && !impl->opaqueDrawCalls.empty() && !impl->physicalOn) {
        Impl::bakeProbes(impl.get(), impl->pendingProbes);
        impl->probesPendingBake = false;
        impl->pendingProbes.clear();
    }

    // Room for every draw of the frame in the instance ring, before anything is encoded from it: a batch that did not
    // fit was drawn one object at a time (a far crowd: thousands of draws). Half as much again, so it grows seldom.
    const size_t frameDraws = impl->opaqueDrawCalls.size() + impl->transparentDrawCalls.size() +
                              impl->overlayDrawCalls.size();
    if (frameDraws > impl->maxInstances)
        setInstanceCapacities(static_cast<uint32_t>(frameDraws + frameDraws / 2), impl->shadowMaxInstances, 0);

    impl->currentCommandBuffer = [impl->commandQueue commandBuffer];
    impl->beginPassTimes();
    impl->poseMeshesNow();
    impl->binLights();
    impl->placeCrowd();

    // Wireframe line colour: the lit fragment returns this flat colour when .w > 0.5.
    // Mode 1 draws all geometry as lines, so enable it for the whole frame; mode 2
    // keeps it off for the fills and toggles it on only for the overlay pass below.
    impl->cameraUniforms.wireColor = simd_make_float4(
        static_cast<float>(wireframeColor.x), static_cast<float>(wireframeColor.y),
        static_cast<float>(wireframeColor.z), wireframe == 1 ? 1.0f : 0.0f);

    // --- What casts: into the shadow map, one depth-array slice per cascade, and into the rain map ---
    const bool casting = impl->shadowEnabled && impl->shadowPipeline;
    // Batch identical-mesh casters into instanced shadow draws. The color
    // pass already instances the forest; the shadow pass used to redraw each
    // instance individually per cascade (the draw-call explosion). Sort once
    // by batch so runs are contiguous — the color pass re-sorts by distance
    // later, so this doesn't disturb it. Shadow casters use a dedicated
    // instance buffer (the color pass's is filled afterward; sharing would
    // alias, since both are read at GPU-execution time, after all CPU writes).
    if (casting || impl->rainRedraw)
        std::stable_sort(impl->opaqueDrawCalls.begin(), impl->opaqueDrawCalls.end(), Impl::DrawCall::byBatch);
    id<MTLBuffer> shadowInstBuffer = impl->shadowInstanceBuffers[impl->frameIndex];
    GPUInstanceData* shadowInstBuf =
        static_cast<GPUInstanceData*>([shadowInstBuffer contents]);
    uint32_t shadowInstOffset = 0;  // accumulates across all cascades

        // A/B gate. Changing caster selection can silently DELETE shadows,
        // and "it looks fine" is not a check without the other image to
        // compare against. RT_OLD_SHADOW_CULL=1 restores the sphere test so
        // both can be captured from one build.
        static const bool oldCull = std::getenv("RT_OLD_SHADOW_CULL") != nullptr;
    // WHAT EACH CASCADE DRAWS (RT_SHADOW_STATS=1, as on Vulkan): one frame in STATS_EVERY, per kind of caster its draws,
    // instances and triangles, those smaller than two of the cascade's texels, and the heaviest meshes
    static const bool shadowStats = std::getenv("RT_SHADOW_STATS") != nullptr;
    constexpr uint32_t STATS_EVERY = 120;
    const bool tallying = shadowStats && casting && impl->frameCount % STATS_EVERY == 0;
    struct CasterTally {
        struct Kind { uint32_t draws = 0, instances = 0; double tris = 0, tinyTris = 0; } kinds[size_t(DrawClass::Count)];
        struct Batch { double tris; uint32_t each, instances; float across; uint8_t kind; bool cut; };
        std::vector<Batch> batches;
    } tally;
    // The solid things and leaf cards into a depth map seen through `cascadeVPm`: cascade `c`, or the rain map (RAIN_MAP)
    constexpr int RAIN_MAP = -1;
    std::vector<IndexRun> casterRuns;   // what of a mesh casts there
    auto drawCasters = [&](id<MTLRenderCommandEncoder> shadowEncoder, const CameraUniforms& cascadeCam,
                           const Mat4& cascadeVPm, int c, const std::vector<Impl::DrawCall>& calls) {
        const bool rainMap = c == RAIN_MAP;
        // Caster cull: the cascade's own ortho box, extended toward the
        // light (see aabbCastsIntoCascade). Was a sphere of twice the
        // cascade radius — ~4x the footprint, three cascades over.

        // One instanced draw per mesh: compact the run's casters that pass
        // the cascade cull into a contiguous instance range, then draw them
        // in a single call. Single-mesh casters (props, hero objects) go
        // through the same path with instanceCount 1 — the instanced shadow
        // shader reads instances[0].model, so no separate non-instanced path
        // is needed. Falls back to nothing only if the instanced pipeline is
        // absent (creation logged a failure at init).
        if (impl->shadowInstancedPipeline) {
            for (size_t bi = 0; bi < calls.size(); ) {
                MeshHandle batchMesh = calls[bi].meshHandle;
                size_t batchStart = bi;
                while (bi < calls.size() &&
                       calls[bi].batchesWith(calls[batchStart]))
                    bi++;

                const GPUMesh* mesh = impl->meshes.get(batchMesh);
                if (!mesh) continue;
                BoundingSphere b = getMeshBounds(batchMesh);

                const Impl::DrawCall& batch = calls[batchStart];
                const uint32_t batchFlags = batch.material.flags;
                const id<MTLTexture>* leafMask = impl->textures.get(batch.material.albedoMap);
                const bool leafCut = (batchFlags & RenderMaterial::FLAG_ALPHA_TEST) && leafMask &&
                                     impl->shadowCutPipeline;
                // The LOD band it casts in; a far form in the widest cascade stands for both, from the camera out.
                simd_float4 band = batch.draw.lodBand;
                if (!rainMap && !RenderMaterial::fadesInInCascade(batchFlags, c, impl->activeCascadeCount))
                    band.x = band.y = 0.0f;

                uint32_t runStart = shadowInstOffset;
                uint32_t runCount = 0;
                for (size_t j = batchStart; j < bi; j++) {
                    if (shadowInstOffset >= impl->shadowMaxInstances) {
                        stats.shadowOverflow++;  // caster DROPPED this frame
                        continue;
                    }
                    // (the rain falls on what stands still: not a body moving through, ground paint or an effect)
                    if (rainMap ? calls[j].movesOrIsPaint() : calls[j].material.noShadow) continue;
                    // Debug gizmos, ground cover and sprites never cast, nor a far tree's camera-turned
                    // card (its shadow-only crossed cards cast for it).
                    const uint32_t flags = calls[j].material.flags;
                    if (flags & (RenderMaterial::FLAG_OVERLAY | RenderMaterial::FLAG_GRASS |
                                 RenderMaterial::FLAG_IMPOSTOR_VIEWS | RenderMaterial::FLAG_ALPHA_FROM_MAP)) continue;
                    // A near tree leaves the widest cascade to its far form (ADR-0584).
                    if (!rainMap && !RenderMaterial::castsInCascade(flags, c, impl->activeCascadeCount)) continue;
                    const Mat4& m = calls[j].transform;
                    // A solid thing casts whole or not at all, by its origin: a hard cut at the middle of each
                    // band edge, so two tiers never both cast (mesh_shadow.vert). Leaf cards are cut per pixel.
                    if (!leafCut) {
                        const Vec3 origin(m.m[0][3], m.m[1][3], m.m[2][3]);
                        const float d = static_cast<float>((origin - impl->currentCameraPos).length());
                        if ((band.y > band.x && d < 0.5f * (band.x + band.y)) ||
                            (band.w > band.z && d >= 0.5f * (band.z + band.w))) continue;
                    }
                    if (oldCull && !rainMap) {
                        const Vec3 cc = impl->cascadeCenter[c];
                        const Real cullR = impl->cascadeRadius[c] * 2.0;
                        Vec3 wc = m.transformPoint(b.center);
                        Real maxScale = std::max(
                            {Vec3(m.m[0][0], m.m[1][0], m.m[2][0]).length(),
                             Vec3(m.m[0][1], m.m[1][1], m.m[2][1]).length(),
                             Vec3(m.m[0][2], m.m[1][2], m.m[2][2]).length()});
                        if ((wc - cc).length() > cullR + b.radius * maxScale)
                            continue;
                    } else {
                        Vec3 wMin, wMax;
                        worldAABB(m, b.boxMin, b.boxMax, wMin, wMax);
                        if (!aabbCastsIntoCascade(cascadeVPm, wMin, wMax))
                            continue;
                        // ...nor what throws its shadow only where no pixel reads this cascade (ADR-0582)
                        if (!rainMap && !sphereInCascade(impl->cascadeFits[c], (wMin + wMax) * 0.5, (wMax - wMin).length() * 0.5))
                            continue;
                    }
                    stats.shadowCasters++;
                    shadowInstBuf[shadowInstOffset].model = toSimdModel(m);
                    shadowInstOffset++;
                    runCount++;
                }
                if (runCount == 0) continue;

                casterRuns.clear();
                uint32_t casterIndices = mesh->indexCount;
                if (Impl::drawnInClusters(*mesh, batch.material, runCount) && bi - batchStart == 1) {
                    const Mat4& m = batch.transform;
                    const Mat4 mapFromMesh = cascadeVPm * m;
                    casterIndices = clusterRuns(mesh->clusters, [&](const MeshCluster& part) {
                        if (!aabbCastsIntoCascade(mapFromMesh, part.boxMin, part.boxMax)) return false;
                        if (rainMap) return true;
                        Vec3 lo, hi;
                        worldAABB(m, part.boxMin, part.boxMax, lo, hi);
                        return sphereInCascade(impl->cascadeFits[c], (lo + hi) * 0.5, (hi - lo).length() * 0.5);
                    }, casterRuns);
                    if (casterIndices == 0) continue;
                } else {
                    casterRuns.push_back({0, mesh->indexCount});
                }

                if (leafCut) {
                    ShadowCutUniforms cu = {};
                    cu.cameraPosition = simd_make_float4(toSimd3(impl->currentCameraPos), 0.0f);
                    cu.lodBand = band;
                    [shadowEncoder setFragmentBytes:&cu length:sizeof(cu) atIndex:0];
                    [shadowEncoder setFragmentTexture:*leafMask atIndex:3];
                    [shadowEncoder setFragmentSamplerState:impl->linearWrapSampler atIndex:2];
                }
                // (a leaf card has no inside: either face shades)
                [shadowEncoder setCullMode:(leafCut || rainMap ? MTLCullModeNone : MTLCullModeBack)];
                [shadowEncoder setRenderPipelineState:(leafCut ? impl->shadowCutPipeline
                                                               : impl->shadowInstancedPipeline)];
                bindVertices(shadowEncoder, *mesh);
                [shadowEncoder setVertexBytes:&cascadeCam
                                       length:sizeof(CameraUniforms) atIndex:1];
                [shadowEncoder setVertexBuffer:shadowInstBuffer
                                        offset:runStart * sizeof(GPUInstanceData)
                                       atIndex:2];
                for (const IndexRun& run : casterRuns)
                    [shadowEncoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                                              indexCount:run.indexCount
                                               indexType:MTLIndexTypeUInt32
                                             indexBuffer:mesh->indexBuffer
                                       indexBufferOffset:run.firstIndex * sizeof(uint32_t)
                                           instanceCount:runCount];
                if (tallying && !rainMap) {
                    const uint8_t kind = batch.drawClass < uint8_t(DrawClass::Count) ? batch.drawClass : 0;
                    const float across = float(2.0 * b.radius);
                    const double tris = double(casterIndices / 3) * runCount;
                    const double texel = 2.0 * impl->cascadeRadius[c] / impl->shadowMapSize;
                    CasterTally::Kind& k = tally.kinds[kind];
                    ++k.draws;
                    k.instances += runCount;
                    k.tris += tris;
                    if (across < 2.0 * texel) k.tinyTris += tris;
                    tally.batches.push_back({tris, uint32_t(casterIndices / 3), runCount, across, kind, leafCut});
                }
            }
        }
    };
    auto logTally = [&](int c) {
        std::string lines;
        char buf[200];
        double all = 0;
        for (size_t k = 0; k < size_t(DrawClass::Count); ++k) {
            const CasterTally::Kind& t = tally.kinds[k];
            if (!t.draws) continue;
            all += t.tris;
            std::snprintf(buf, sizeof buf, "\n    %-12s %5u draws %6u instances %8.1f k tris (%.1f k under two texels)",
                          k ? drawClassName(DrawClass(k)) : "unset", t.draws, t.instances, t.tris / 1000.0, t.tinyTris / 1000.0);
            lines += buf;
        }
        std::sort(tally.batches.begin(), tally.batches.end(),
                  [](const CasterTally::Batch& a, const CasterTally::Batch& b) { return a.tris > b.tris; });
        constexpr size_t HEAVIEST = 14;
        for (size_t i = 0; i < std::min(HEAVIEST, tally.batches.size()); ++i) {
            const CasterTally::Batch& t = tally.batches[i];
            std::snprintf(buf, sizeof buf, "\n      %8.1f k = %u x %u tris, %.0f m across, %s%s", t.tris / 1000.0, t.instances, t.each,
                          t.across, t.kind ? drawClassName(DrawClass(t.kind)) : "unset", t.cut ? ", leaf cards" : "");
            lines += buf;
        }
        std::fprintf(stderr, "[shadow] cascade %d (texel %.1f cm): %.0f k tris%s\n", c,
                     200.0 * impl->cascadeRadius[c] / impl->shadowMapSize, all / 1000.0, lines.c_str());
        tally = CasterTally{};
    };
    auto drawTerrainCasters = [&](id<MTLRenderCommandEncoder> shadowEncoder, const CameraUniforms& cascadeCam,
                                  const Mat4& cascadeVPm, int c) {
        const bool rainMap = c == RAIN_MAP;
        // CDLOD terrain casters (ADR-0036): render the selected nodes into the
        // cascade so ridges shadow their own far slopes (and the map isn't empty
        // in terrain-only scenes). The morphing caster pipeline applies the SAME
        // vertex morph as the receiver (by the real camera distance, passed in
        // cascadeCam.cameraPosition), so caster and surface line up — otherwise
        // lit, sun-facing slopes self-shadow. Nodes are world-space. Same cull.
        if (impl->terrainShadowPipeline) {
            CameraUniforms terrainCascadeCam = cascadeCam;
            terrainCascadeCam.cameraPosition = toSimd3(impl->currentCameraPos);
            [shadowEncoder setCullMode:(rainMap ? MTLCullModeNone : MTLCullModeBack)];
            [shadowEncoder setRenderPipelineState:impl->terrainShadowPipeline];
            for (const auto& tdc : impl->terrainDrawCalls) {
                const GPUMesh* mesh = impl->meshes.get(tdc.meshHandle);
                if (!mesh) continue;
                BoundingSphere b = getMeshBounds(tdc.meshHandle);
                // A COARSE CDLOD NODE'S SPHERE RADIUS IS HUNDREDS TO
                // THOUSANDS OF METRES, so the old `dist > cullR + b.radius`
                // test could never be true for it: the entire visible
                // terrain cut was redrawn into every cascade, one draw per
                // node, every frame. The node's AABB against the cascade
                // box actually discriminates (terrain nodes are world-space
                // already, so there is no transform to apply).
                if (oldCull && !rainMap) {
                    if ((b.center - impl->cascadeCenter[c]).length() > impl->cascadeRadius[c] * 2.0 + b.radius) continue;
                } else if (!aabbCastsIntoCascade(cascadeVPm, b.boxMin, b.boxMax)) {
                    continue;
                }
                stats.shadowTerrainNodes++;

                const TerrainUniforms tu = terrainUniformsOf(tdc.material, tdc.morphStart, tdc.morphEnd);
                bindVertices(shadowEncoder, *mesh);
                [shadowEncoder setVertexBytes:&terrainCascadeCam
                                       length:sizeof(CameraUniforms) atIndex:1];
                [shadowEncoder setVertexBytes:&tu
                                       length:sizeof(TerrainUniforms) atIndex:2];
                [shadowEncoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                                          indexCount:mesh->indexCount
                                           indexType:MTLIndexTypeUInt32
                                         indexBuffer:mesh->indexBuffer
                                   indexBufferOffset:0];
            }
        }
    };

    // The panes the sun may come through, one mesh after another, and a cascade's worth of them into its glass map.
    std::vector<const Impl::DrawCall*> panes;
    if (casting && impl->sunGlassPipeline) {
        for (const std::vector<Impl::DrawCall>* list : {&impl->transparentDrawCalls, &impl->unseenPanes})
            for (const Impl::DrawCall& dc : *list)
                if (!dc.material.noShadow && RenderMaterial::castsGlassShadow(dc.material.opacity, dc.material.flags))
                    panes.push_back(&dc);
        std::stable_sort(panes.begin(), panes.end(),
                         [](const Impl::DrawCall* a, const Impl::DrawCall* b) { return a->meshHandle < b->meshHandle; });
    }
    struct PaneRun { MeshHandle mesh; uint32_t first, count; };
    std::vector<PaneRun> paneRuns;
    auto drawPanes = [&](int c, const CameraUniforms& cascadeCam) {
        paneRuns.clear();
        for (const Impl::DrawCall* dc : panes) {
            if (!impl->meshes.get(dc->meshHandle)) continue;
            const BoundingSphere b = getMeshBounds(dc->meshHandle);
            Vec3 lo, hi;
            worldAABB(dc->transform, b.boxMin, b.boxMax, lo, hi);
            if (!aabbCastsIntoCascade(impl->cascadeVPMat[c], lo, hi) ||
                !sphereInCascade(impl->cascadeFits[c], (lo + hi) * 0.5, (hi - lo).length() * 0.5)) continue;
            if (shadowInstOffset >= impl->shadowMaxInstances) {
                stats.shadowOverflow++;
                continue;
            }
            if (paneRuns.empty() || !(paneRuns.back().mesh == dc->meshHandle))
                paneRuns.push_back({dc->meshHandle, shadowInstOffset, 0});
            shadowInstBuf[shadowInstOffset].model = toSimdModel(dc->transform);
            shadowInstBuf[shadowInstOffset].opacity = dc->material.opacity;
            ++shadowInstOffset;
            ++paneRuns.back().count;
        }
        if (paneRuns.empty() && !impl->sunGlassDrawn[c]) return;
        impl->sunGlassDrawn[c] = !paneRuns.empty();
        id<MTLRenderCommandEncoder> enc = impl->renderPass("sun glass", impl->sunGlassPass(c));
        [enc setDepthClipMode:MTLDepthClipModeClamp];
        [enc setDepthStencilState:impl->shadowDepthState];
        [enc setRenderPipelineState:impl->sunGlassPipeline];
        [enc setVertexBytes:&cascadeCam length:sizeof(CameraUniforms) atIndex:1];
        for (const PaneRun& run : paneRuns) {
            const GPUMesh* mesh = impl->meshes.get(run.mesh);
            bindVertices(enc, *mesh);
            [enc setVertexBuffer:shadowInstBuffer offset:run.first * sizeof(GPUInstanceData) atIndex:2];
            [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:mesh->indexCount indexType:MTLIndexTypeUInt32
                           indexBuffer:mesh->indexBuffer indexBufferOffset:0 instanceCount:run.count];
        }
        [enc endEncoding];
    };

    if (casting) {
        for (int c = 0; c < impl->activeCascadeCount; c++) {
            MTLRenderPassDescriptor* shadowPassDesc = [MTLRenderPassDescriptor renderPassDescriptor];
            shadowPassDesc.depthAttachment.texture = impl->shadowMap;
            shadowPassDesc.depthAttachment.slice = c;
            shadowPassDesc.depthAttachment.loadAction = MTLLoadActionClear;
            shadowPassDesc.depthAttachment.storeAction = MTLStoreActionStore;
            shadowPassDesc.depthAttachment.clearDepth = 1.0;

            static constexpr const char* CASCADE_NAMES[] = {"shadow 0", "shadow 1", "shadow 2", "shadow 3"};
            static_assert(std::size(CASCADE_NAMES) == RT_MAX_CASCADES, "a name for each cascade");
            id<MTLRenderCommandEncoder> shadowEncoder = impl->renderPass(CASCADE_NAMES[c], shadowPassDesc);
            [shadowEncoder setFrontFacingWinding:MTLWindingClockwise];
            [shadowEncoder setCullMode:MTLCullModeBack];
            [shadowEncoder setDepthStencilState:impl->shadowDepthState];
            [shadowEncoder setDepthBias:impl->shadowDepthBias slopeScale:1.5 clamp:0.01];
            // (what stands sunward of the box's near side still casts: a tall tower, far off)
            [shadowEncoder setDepthClipMode:MTLDepthClipModeClamp];

            CameraUniforms cascadeCam = {};
            cascadeCam.viewProjection = impl->cascadeVP[c];

            drawCasters(shadowEncoder, cascadeCam, impl->cascadeVPMat[c], c, impl->opaqueDrawCalls);
            if (tallying) logTally(c);
            if (!impl->crowd.draws.empty()) {
                [shadowEncoder setCullMode:MTLCullModeBack];
                [shadowEncoder setRenderPipelineState:impl->crowd.shadow];
                [shadowEncoder setVertexBytes:&cascadeCam length:sizeof(CameraUniforms) atIndex:1];
                impl->drawCrowd(shadowEncoder, Impl::CrowdPass::SHADOW);
            }

            drawTerrainCasters(shadowEncoder, cascadeCam, impl->cascadeVPMat[c], c);
            [shadowEncoder endEncoding];
            if (impl->sunGlassPipeline) drawPanes(c, cascadeCam);
        }
    }

    // THE RAIN MAP (ADR-0612): what the rain, falling straight down, meets first -- panes and all. Drawn only when it is
    // due (setLights: the camera moved a step, the rain began, or two seconds passed); no pass at all while it is dry.
    if (impl->rainRedraw) {
        impl->rainRedraw = false;
        std::stable_sort(impl->transparentDrawCalls.begin(), impl->transparentDrawCalls.end(), Impl::DrawCall::byBatch);
        MTLRenderPassDescriptor* down = [MTLRenderPassDescriptor renderPassDescriptor];
        down.depthAttachment.texture = impl->rainMap;
        down.depthAttachment.loadAction = MTLLoadActionClear;
        down.depthAttachment.storeAction = MTLStoreActionStore;
        down.depthAttachment.clearDepth = 1.0;
        id<MTLRenderCommandEncoder> enc = impl->renderPass("rain map", down);
        [enc setFrontFacingWinding:MTLWindingClockwise];
        [enc setDepthStencilState:impl->shadowDepthState];
        CameraUniforms sky = {};
        sky.viewProjection = impl->rain.rainVP;
        drawCasters(enc, sky, impl->rainFit.viewProj, RAIN_MAP, impl->opaqueDrawCalls);
        drawCasters(enc, sky, impl->rainFit.viewProj, RAIN_MAP, impl->transparentDrawCalls);
        drawTerrainCasters(enc, sky, impl->rainFit.viewProj, RAIN_MAP);
        [enc endEncoding];
    }
    impl->askRainCover();
    impl->lightTheFarRain();

    // SHADOW-ONLY DRAWS END HERE (FLAG_SHADOW_ONLY): the cascades above were their one use, and every pass below draws
    // what the camera sees.
    impl->opaqueDrawCalls.erase(
        std::remove_if(impl->opaqueDrawCalls.begin(), impl->opaqueDrawCalls.end(),
                       [](const Impl::DrawCall& dc) {
                           return (dc.material.flags & RenderMaterial::FLAG_SHADOW_ONLY) != 0;
                       }),
        impl->opaqueDrawCalls.end());

    // The opaque things, for every pass below. (The depth prepass, ADR-0651; RT_NO_PREPASS=1 the A/B: no prepass, and
    // then no ambient occlusion, which is worked out from it)
    static const bool noPrepass = [] { const char* e = std::getenv("RT_NO_PREPASS"); return e && e[0] == '1'; }();
    const bool depthFirst = depthPrepassEnabled && !noPrepass && impl->litInstancedPipeline;
    const bool prepass = depthFirst && wireframe != 1 && impl->prepassSolidPipeline && impl->prepassCutPipeline &&
                         impl->prepassTerrainPipeline && impl->litTerrainPipeline;
    const uint32_t opaqueInstances = impl->layOutOpaque(prepass, depthFirst && impl->foliageDepthPipeline);

    const bool lampShadows = prepass && impl->lampShadowsDue(scaled || debugView != 0);
    const bool reflections = impl->reflectionsDue(ssrEnabled && rayTracedReflectionsEnabled && debugView == 0 && wireframe == 0);
    const bool probes = impl->probesDue();
    const bool windows = reflections && impl->windowsDue();
    if (lampShadows || reflections || probes) impl->buildRayScene();
    if (!probes || !impl->rayScene.hasTop()) impl->probesHeld = false;
    const bool reflectionsTraced = reflections && impl->rayScene.hasTop();
    impl->cameraUniforms.rays = simd_make_float4(impl->rayNear, impl->rayFade, impl->rayRoughest, reflectionsTraced ? 1.0f : 0.0f);
    const bool windowsTraced = windows && reflectionsTraced;
    impl->cameraUniforms.window = simd_make_float4(windowsTraced ? impl->windowNear : 0.0f, impl->windowFade, 0.0f, 0.0f);

    // --- Per-view render loop -------------------------------------------
    // XR surfaces render the entire view-dependent pipeline (scene color,
    // atmosphere, post, composite) once per eye, each pass reading the
    // camera uniforms pointed at that eye. Desktop and the mono path run
    // exactly one iteration with untouched camera state. View-independent
    // work (probe bake, shadow cascades) stays above this line. The body
    // keeps its original indentation — it predates the loop.
    const int xrViewsToRender = impl->surface->xrViewCount();
    const int renderPassCount = xrViewsToRender > 0 ? xrViewsToRender : 1;
    for (int viewPass = 0; viewPass < renderPassCount; viewPass++) {
    if (xrViewsToRender > 0) {
        simd_float4x4 worldFromEye, xrProj;
        simd_float3 hint = impl->xrBaseHintValid
            ? impl->xrBaseHint
            : simd_make_float3(static_cast<float>(impl->lastCameraState.position.x),
                               static_cast<float>(impl->lastCameraState.position.y),
                               static_cast<float>(impl->lastCameraState.position.z));
        if (impl->surface->xrViewCamera(viewPass, hint, worldFromEye, xrProj)) {
            applyXrCameraMatrices(impl->cameraUniforms, impl->currentCameraPos,
                                  worldFromEye, xrProj);
            impl->steadyProjection = xrProj;
        }
    }

    // The physical sky's pictures, before anything reads them: the dome is the same for both eyes, the air is not
    if (impl->physicalOn) {
        if (viewPass == 0) impl->drawPhysicalSky();
        impl->drawPhysicalAir();
        if (viewPass == 0) {
            impl->streetProbeState = impl->streetProbes.state(impl->device, impl->frameIndex, false);
            impl->captureProbeFaces();
            impl->relightProbes(impl->shadowUniforms);
        }
        if (viewPass == 0 && probes && impl->rayScene.hasTop()) impl->gatherProbes(giSurfaces, debugView);
    }
    if (viewPass == 0)
        impl->streetProbeState = impl->streetProbes.state(impl->device, impl->frameIndex, impl->physicalOn && reflectionProbesEnabled);

    // --- The depth prepass, and the ambient occlusion from it, which the lit pass takes from its indirect light ---
    const bool oneView = xrViewsToRender <= 1;
    id<MTLTexture> sceneOcclusion = impl->defaultWhiteTexture;   // (white: none)
    if (prepass) {
        impl->drawPrepass(oneView && impl->lastCameraValid ? impl->lastCamera : impl->cameraUniforms, stats);
        if (ssaoEnabled && impl->aoPipeline && impl->aoTexture)
            sceneOcclusion = impl->drawAmbientOcclusion(ssaoParams, oneView);
    } else if (scaled) {   // no motion drawn, and the upscaler must be told so: the camera's alone, everywhere
        MTLRenderPassDescriptor* none = [MTLRenderPassDescriptor renderPassDescriptor];
        none.colorAttachments[0].texture = impl->motionTexture;
        none.colorAttachments[0].loadAction = MTLLoadActionClear;
        none.colorAttachments[0].storeAction = MTLStoreActionStore;
        none.colorAttachments[0].clearColor = MTLClearColorMake(RT_NO_MOTION, 0.0, 0.0, 0.0);
        [impl->renderPass("prepass", none) endEncoding];
    }
    if (sceneOcclusion == impl->defaultWhiteTexture) impl->aoHistoryValid = false;
    const bool lampsTraced = lampShadows && impl->rayScene.hasTop();
    if (lampsTraced) impl->traceLampShadows(oneView);
    impl->currentPassDesc.depthAttachment.loadAction = prepass ? MTLLoadActionLoad : MTLLoadActionClear;

    // --- Main color pass ---
    impl->currentEncoder = impl->renderPass("scene", impl->currentPassDesc);

    // Winding convention: scene meshes are authored clockwise-front, so every
    // scene-geometry encoder fronts Clockwise (here and the shadow pass) — with
    // one principled exception: a pass whose projection mirrors an axis flips
    // apparent winding, so the cube-face probe bake fronts CounterClockwise to
    // cull the same mesh faces. Fullscreen triangles are the trap: they wind
    // counter-clockwise in screen space, so any fullscreen draw that shares a
    // culling scene encoder (the skybox, in both passes) must set CullModeNone
    // for the draw. Post passes are safe by construction — each runs on a
    // fresh encoder whose default cull mode is None.
    [impl->currentEncoder setFrontFacingWinding:MTLWindingClockwise];
    [impl->currentEncoder setCullMode:MTLCullModeBack];

    // Bind shadow resources for the entire main pass. activeShadowU outlives
    // the skybox draw below, which clobbers these bindings and needs them
    // restored (texture/sampler 0 and fragment buffer 5 are shared slots).
    impl->shadowUniforms.debugShadow = debugView;  // lit shader branches: 5=shadow factor, 6=albedo
    ShadowUniforms activeShadowU = impl->shadowUniforms;
    if (!impl->shadowEnabled) {       // cascadeCount 0 -> computeShadow returns lit
        activeShadowU = {};
        activeShadowU.pcfRadius = 1.0f;
        activeShadowU.shadowMapSize = impl->shadowMapSize;
        activeShadowU.debugShadow = debugView;
    }
    // What every lit draw reads, bound once an encoder: the scene's, then the windows' (window.metal)
    auto bindLit = [&] {
        [impl->currentEncoder setFragmentTexture:impl->shadowMap atIndex:0];
        [impl->currentEncoder setFragmentSamplerState:impl->shadowSampler atIndex:0];
        [impl->currentEncoder setFragmentBytes:&activeShadowU
                                        length:sizeof(ShadowUniforms) atIndex:5];

        // Bind reflection probe resources for the entire main pass
        ProbeUniforms activeProbeUniforms = impl->probeUniforms;
        if (!reflectionProbesEnabled || impl->physicalOn) {   // (see the bake, above)
            activeProbeUniforms.probeCount = 0;
        }
        [impl->currentEncoder setFragmentBytes:&activeProbeUniforms
                                        length:sizeof(ProbeUniforms) atIndex:6];
        [impl->currentEncoder setFragmentBuffer:impl->probeBuffer offset:0 atIndex:7];
        if (impl->probeCubemapArray) {
            [impl->currentEncoder setFragmentTexture:impl->probeCubemapArray atIndex:1];
        }
        [impl->currentEncoder setFragmentTexture:impl->brdfLUT atIndex:2];
        [impl->currentEncoder setFragmentSamplerState:impl->mipClampSampler atIndex:1];

        // Image-based lighting (ADR-0017 Phase 3): the prefiltered radiance and
        // irradiance cubes drive ambient/specular when an HDR is bound; in
        // procedural mode the shader evaluates the analytic sky instead. The
        // scattering sky (cinematic-sky) contributes its OWN baked IBL cubes, so
        // ground bounce and speculars match the LUT backdrop exactly.
        {
            bool hasIBL = impl->envPrefilteredCube && impl->envIrradianceCube
                          && environmentMapEnabled;
            bool skyIBLActive = !hasIBL && impl->skyActive && impl->skyBaked &&
                                impl->skyPrefilteredCube && impl->skyIrradianceCube;
            id<MTLTexture> pre = hasIBL ? impl->envPrefilteredCube
                              : skyIBLActive ? impl->skyPrefilteredCube
                                             : impl->defaultCubemap;
            id<MTLTexture> irr = hasIBL ? impl->envIrradianceCube
                              : skyIBLActive ? impl->skyIrradianceCube
                                             : impl->defaultCubemap;
            EnvUniforms litEnv = {(hasIBL || skyIBLActive) ? 1 : 0, 0,
                                  Impl::ENV_PREFILTER_MIPS - 1, 0};
            if (impl->physicalOn) {   // (its light on surfaces is in the light uniforms: skySH)
                pre = impl->physicalRoughCube;
                litEnv = {0, 0, static_cast<int32_t>(PhysicalSkySizes::CUBE_ROUGH_MIPS) - 1, 2};
            }
            [impl->currentEncoder setFragmentTexture:(impl->physicalOn ? impl->physicalAirLight : impl->defaultVolume)
                                             atIndex:15];
            [impl->currentEncoder setFragmentTexture:(impl->physicalOn ? impl->physicalAirThrough : impl->defaultVolume)
                                             atIndex:16];
            [impl->currentEncoder setFragmentTexture:(impl->cloudMapTexture ?: impl->defaultWhiteTexture) atIndex:17];
            [impl->currentEncoder setFragmentTexture:sceneOcclusion atIndex:18];
            [impl->currentEncoder setFragmentTexture:(lampsTraced ? impl->lampShadowMask : impl->noLampShadows) atIndex:23];
            [impl->currentEncoder setFragmentBytes:&litEnv length:sizeof(litEnv) atIndex:8];
            [impl->currentEncoder setFragmentTexture:pre atIndex:8];
            [impl->currentEncoder setFragmentTexture:irr atIndex:9];
        }
        impl->bindGroundMaps(impl->currentEncoder);
        impl->bindLampLists(impl->currentEncoder, true);
        impl->bindProbes(impl->currentEncoder, true);
        impl->bindRain(impl->currentEncoder, true);
        impl->bindStreetProbes(impl->currentEncoder);
    };
    bindLit();

    // Draw skybox first (behind everything, no depth write)
    if (impl->skyboxPipeline) {
        // The fullscreen triangle winds counter-clockwise, and this encoder
        // fronts clockwise + culls back faces — which silently culled the
        // whole skybox for months (the probe-bake encoder fronts CCW, so
        // probes kept their sky and hid the loss; the composite's sky
        // recompute painted over it on screen). Cull nothing while the sky
        // draws, then restore.
        [impl->currentEncoder setCullMode:MTLCullModeNone];
        [impl->currentEncoder setRenderPipelineState:impl->skyboxPipeline];
        [impl->currentEncoder setDepthStencilState:impl->skyboxDepthState];
        [impl->currentEncoder setVertexBytes:&impl->cameraUniforms
                                      length:sizeof(CameraUniforms) atIndex:1];
        [impl->currentEncoder setFragmentBuffer:impl->lightBufferCurrent() offset:0 atIndex:4];
        id<MTLTexture> envCube = environmentMapEnabled ? impl->environmentCubemap : nil;
        // Scattering sky (cinematic-sky): the skybox samples the sky-view LUT
        // directly (crisper than the 512 cube, and refreshed every bake). The
        // LUT textures live at 10/11 — above the lit pass's slots, so no
        // post-skybox restore is needed for them.
        bool skyLut = !envCube && impl->skyActive && impl->skyBaked && impl->skyViewLUT;
        id<MTLTexture> skyView = skyLut ? impl->skyViewLUT : impl->defaultWhiteTexture;
        id<MTLTexture> skyTransmittance = skyLut ? impl->skyTransmittanceLUT : impl->defaultWhiteTexture;
        if (impl->physicalOn) {
            skyView = impl->physicalView;
            skyTransmittance = impl->textureOrWhite(impl->physicalTransmittance);
        }
        EnvUniforms envU = {envCube ? 1 : 0, impl->skyCloudsEnabled ? 1 : 0, 0,
                            impl->physicalOn ? 2 : skyLut ? 1 : 0};
        [impl->currentEncoder setFragmentBytes:&envU length:sizeof(envU) atIndex:5];
        [impl->currentEncoder setFragmentTexture:(envCube ? envCube
                                                          : impl->defaultCubemap)
                                         atIndex:0];
        [impl->currentEncoder setFragmentTexture:skyView atIndex:10];
        [impl->currentEncoder setFragmentTexture:skyTransmittance atIndex:11];
        [impl->currentEncoder setFragmentSamplerState:impl->equirectSampler atIndex:0];
        [impl->currentEncoder drawPrimitives:MTLPrimitiveTypeTriangle
                                 vertexStart:0 vertexCount:3];

        // The skybox just rebound texture(0)/sampler(0) to the environment
        // cubemap + a non-comparison sampler, AND fragment buffer(5) to its
        // EnvUniforms — the same slot the lit shaders read ShadowUniforms
        // from. Restore all three, unconditionally: a stale buffer(5) left
        // the lit pass reading env data as shadow params (shadowMapSize 0 →
        // infinite texel size, NaN PCF offsets), which broke shadows entirely.
        [impl->currentEncoder setFragmentTexture:impl->shadowMap atIndex:0];
        [impl->currentEncoder setFragmentSamplerState:impl->shadowSampler atIndex:0];
        [impl->currentEncoder setFragmentBytes:&activeShadowU
                                        length:sizeof(ShadowUniforms) atIndex:5];
        [impl->currentEncoder setCullMode:MTLCullModeBack];
    }

    auto issueSingleDraw = [&](const Impl::DrawCall& dc) {
        const GPUMesh* mesh = impl->meshes.get(dc.meshHandle);
        if (!mesh) return;

        ModelUniforms modelUniforms;
        modelUniforms.model = toSimdModel(dc.transform);
        modelUniforms.normalMatrix = inverseTranspose(modelUniforms.model);

        uint32_t tf = textureFlagsOf(dc.material);
        MaterialUniforms matUniforms;
        matUniforms.albedo = {static_cast<float>(dc.material.albedo.x),
                              static_cast<float>(dc.material.albedo.y),
                              static_cast<float>(dc.material.albedo.z)};
        matUniforms.metallic = dc.material.metallic;
        matUniforms.roughness = dc.material.roughness;
        matUniforms.opacity = dc.material.opacity;
        matUniforms.flags = dc.material.flags;
        matUniforms.textureFlags = tf;
        matUniforms.emission = {static_cast<float>(dc.material.emission.x),
                                static_cast<float>(dc.material.emission.y),
                                static_cast<float>(dc.material.emission.z)};

        impl->bindMaterialTextures(impl->currentEncoder, dc.material);

        bindVertices(impl->currentEncoder, *mesh);
        [impl->currentEncoder setVertexBytes:&impl->cameraUniforms
                                      length:sizeof(CameraUniforms) atIndex:1];
        [impl->currentEncoder setVertexBytes:&modelUniforms
                                      length:sizeof(ModelUniforms) atIndex:2];
        [impl->currentEncoder setFragmentBytes:&impl->cameraUniforms
                                        length:sizeof(CameraUniforms) atIndex:1];
        [impl->currentEncoder setFragmentBytes:&matUniforms
                                        length:sizeof(MaterialUniforms) atIndex:3];
        [impl->currentEncoder setFragmentBytes:&dc.draw length:sizeof(DrawUniforms) atIndex:9];
        [impl->currentEncoder setFragmentBuffer:impl->lightBufferCurrent()
                                        offset:0 atIndex:4];

        [impl->currentEncoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                                         indexCount:mesh->indexCount
                                          indexType:MTLIndexTypeUInt32
                                        indexBuffer:mesh->indexBuffer
                                  indexBufferOffset:0];
        stats.drawCalls++;
        stats.totalInstances++;
        stats.trianglesDrawn += mesh->indexCount / 3;
    };

    // ONE running offset for the whole frame: every pass encodes into the
    // same per-frame instance buffer, and the GPU reads it only when the
    // command buffer executes — a pass that restarted at 0 CLOBBERED the
    // instances of the passes before it (device: the debug wedges rendered
    // as big flickering blocks — those were the overlay pass overwriting
    // the opaque pass's instance transforms). The opaque batches stand first.
    uint32_t instanceOffset = opaqueInstances;
    auto issuePass = [&](std::vector<Impl::DrawCall>& drawCalls,
                         id<MTLRenderPipelineState> singlePipeline,
                         id<MTLRenderPipelineState> instancedPipeline,
                         id<MTLDepthStencilState> depthState) {
        if (drawCalls.empty()) return;

        [impl->currentEncoder setDepthStencilState:depthState];

        // Stable sort by batch to group identical meshes while preserving
        // depth order within each group.
        std::stable_sort(drawCalls.begin(), drawCalls.end(), Impl::DrawCall::byBatch);

        id<MTLBuffer> instanceBuffer = impl->instanceBuffers[impl->frameIndex];
        GPUInstanceData* instanceBuf =
            static_cast<GPUInstanceData*>([instanceBuffer contents]);

        size_t i = 0;
        while (i < drawCalls.size()) {
            size_t batchStart = i;
            MeshHandle batchMesh = drawCalls[i].meshHandle;
            while (i < drawCalls.size() && drawCalls[i].batchesWith(drawCalls[batchStart]))
                i++;
            uint32_t batchSize = static_cast<uint32_t>(i - batchStart);

            const GPUMesh* mesh = impl->meshes.get(batchMesh);
            if (!mesh) continue;

            // Debug-gizmo overlay batches ignore depth so they draw on top of the
            // world; everything else uses the pass's depth state.
            [impl->currentEncoder setDepthStencilState:
                (int(drawCalls[batchStart].material.flags) & RenderMaterial::FLAG_OVERLAY)
                    ? impl->depthStateOverlay : depthState];

            // FLAG_TWO_SIDED batches draw both faces. Cull mode is encoder state,
            // not per-instance, so unlike the shading flags this cannot ride the
            // instance buffer — it is set per BATCH. Safe because batches are
            // grouped by mesh and a mesh carries one material, and cheap: a
            // handful of state changes per frame rather than per triangle.
            [impl->currentEncoder setCullMode:cullModeOf(drawCalls[batchStart].material)];

            if (batchSize == 1 && !(drawCalls[batchStart].material.flags & kInstancedOnlyFlags)) {
                [impl->currentEncoder setRenderPipelineState:singlePipeline];
                issueSingleDraw(drawCalls[batchStart]);
                continue;
            }

            if (instanceOffset + batchSize > impl->maxInstances) {
                stats.instanceOverflow += static_cast<uint32_t>(batchSize);
                [impl->currentEncoder setRenderPipelineState:singlePipeline];
                for (size_t j = batchStart; j < batchStart + batchSize; j++)
                    issueSingleDraw(drawCalls[j]);
                continue;
            }

            for (size_t j = batchStart; j < batchStart + batchSize; j++)
                instanceBuf[instanceOffset + (j - batchStart)] = drawCalls[j].instance();

            [impl->currentEncoder setRenderPipelineState:instancedPipeline];
            bindVertices(impl->currentEncoder, *mesh);
            [impl->currentEncoder setVertexBytes:&impl->cameraUniforms
                                          length:sizeof(CameraUniforms) atIndex:1];
            [impl->currentEncoder setVertexBuffer:instanceBuffer
                                           offset:instanceOffset * sizeof(GPUInstanceData)
                                          atIndex:2];
            [impl->currentEncoder setVertexBytes:&drawCalls[batchStart].draw length:sizeof(DrawUniforms) atIndex:3];
            [impl->currentEncoder setFragmentBytes:&drawCalls[batchStart].draw length:sizeof(DrawUniforms) atIndex:9];
            [impl->currentEncoder setFragmentBytes:&impl->cameraUniforms
                                            length:sizeof(CameraUniforms) atIndex:1];
            // LightUniforms exceeds the 4KB setBytes limit (32 lights + sky) —
            // bind the persistent light buffer, as the single-draw path does.
            [impl->currentEncoder setFragmentBuffer:impl->lightBufferCurrent()
                                             offset:0 atIndex:4];

            impl->bindMaterialTextures(impl->currentEncoder, drawCalls[batchStart].material);

            [impl->currentEncoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                                             indexCount:mesh->indexCount
                                              indexType:MTLIndexTypeUInt32
                                            indexBuffer:mesh->indexBuffer
                                      indexBufferOffset:0
                                          instanceCount:batchSize];
            stats.drawCalls++;
            stats.instancedDrawCalls++;
            stats.totalInstances += batchSize;
            stats.trianglesDrawn += (mesh->indexCount / 3) * batchSize;
            instanceOffset += batchSize;
        }
    };

    // The opaque batches that get their depth in one way, lit (or, `lit` false, their depth alone). The camera and the
    // lights are bound for all of them just before.
    using DepthBy = Impl::DepthBy;
    auto issueOpaque = [&](DepthBy depth, id<MTLRenderPipelineState> pipeline, id<MTLDepthStencilState> depthState,
                           bool lit = true) {
        [impl->currentEncoder setRenderPipelineState:pipeline];
        [impl->currentEncoder setDepthStencilState:depthState];
        for (const Impl::OpaqueBatch& b : impl->opaqueBatches) {
            if (b.depth != depth) continue;
            impl->drawBatch(impl->currentEncoder, b);
            if (!lit) continue;
            stats.drawCalls++;
            stats.instancedDrawCalls++;
            stats.totalInstances += b.count;
            stats.trianglesDrawn += (b.indices / 3) * b.count;
        }
    };

    // CDLOD terrain nodes (ADR-0036), lit: those the prepass drew, or the others. Each node is a world-space mesh (no
    // model matrix); the vertex shader morphs it by camera distance using the per-node band in TerrainUniforms.
    auto issueTerrain = [&](bool prepassed) {
        [impl->currentEncoder setRenderPipelineState:(prepassed ? impl->litTerrainPipeline : impl->terrainPipeline)];
        [impl->currentEncoder setDepthStencilState:(prepassed ? impl->depthStateEqual : impl->depthStateOpaque)];
        [impl->currentEncoder setCullMode:MTLCullModeBack];
        for (const auto& tdc : impl->terrainDrawCalls) {
            const GPUMesh* mesh = impl->meshes.get(tdc.meshHandle);
            if (!mesh || tdc.inPrepass != prepassed) continue;

            MaterialUniforms matU;
            matU.albedo = {static_cast<float>(tdc.material.albedo.x),
                           static_cast<float>(tdc.material.albedo.y),
                           static_cast<float>(tdc.material.albedo.z)};
            matU.metallic = tdc.material.metallic;
            matU.roughness = tdc.material.roughness;
            matU.opacity = tdc.material.opacity;
            matU.flags = tdc.material.flags | RenderMaterial::FLAG_TERRAIN;   // (lit by the ground's maps far off)
            matU.textureFlags = textureFlagsOf(tdc.material);
            matU.emission = {static_cast<float>(tdc.material.emission.x),
                             static_cast<float>(tdc.material.emission.y),
                             static_cast<float>(tdc.material.emission.z)};
            impl->bindMaterialTextures(impl->currentEncoder, tdc.material);
            [impl->currentEncoder setFragmentBytes:&matU length:sizeof(MaterialUniforms) atIndex:3];
            const DrawUniforms du = drawUniformsOf(tdc.material);
            [impl->currentEncoder setFragmentBytes:&du length:sizeof(du) atIndex:9];
            impl->drawTerrainNode(impl->currentEncoder, tdc, *mesh);
            stats.drawCalls++;
            stats.trianglesDrawn += mesh->indexCount / 3;
        }
    };

    stats.entitiesSubmitted = static_cast<uint32_t>(
        impl->opaqueDrawCalls.size() + impl->transparentDrawCalls.size() + impl->waterDrawCalls.size());

    // Wireframe-only (mode 1): draw the geometry passes as lines. The skybox
    // already drew filled above; overlay (mode 2) re-draws lines after the fills.
    [impl->currentEncoder setTriangleFillMode:
        (wireframe == 1 ? MTLTriangleFillModeLines : MTLTriangleFillModeFill)];

    [impl->currentEncoder setVertexBytes:&impl->cameraUniforms length:sizeof(CameraUniforms) atIndex:1];
    [impl->currentEncoder setFragmentBytes:&impl->cameraUniforms length:sizeof(CameraUniforms) atIndex:1];
    [impl->currentEncoder setFragmentBuffer:impl->lightBufferCurrent() offset:0 atIndex:4];
    // What the prepass drew first, each pixel lit once; then what settles its own depth, behind it
    if (prepass) {
        issueOpaque(DepthBy::PREPASS, impl->litInstancedPipeline, impl->depthStateEqual);
        issueTerrain(true);
    }
    if (!impl->crowd.draws.empty()) {
        [impl->currentEncoder setRenderPipelineState:(prepass ? impl->crowd.lit : impl->crowd.alone)];
        [impl->currentEncoder setDepthStencilState:(prepass ? impl->depthStateEqual : impl->depthStateOpaque)];
        stats.drawCalls += impl->drawCrowd(impl->currentEncoder, Impl::CrowdPass::LIT);
    }
    issueOpaque(DepthBy::ITSELF, impl->opaqueInstancedPipeline, impl->depthStateOpaque);
    if (impl->terrainPipeline) issueTerrain(false);
    // The leaves the prepass left out, after all that so they hide behind it: their depth first, then each pixel's
    // nearest leaf lit
    if (depthFirst && impl->foliageDepthPipeline) {
        issueOpaque(DepthBy::CUT_PASS, impl->foliageDepthPipeline, impl->depthStateOpaque, /*lit=*/false);
        issueOpaque(DepthBy::CUT_PASS, impl->litInstancedPipeline, impl->depthStateEqual);
    }
    [impl->currentEncoder setCullMode:MTLCullModeBack];

    // The light probes shown (`overlay probes on`): one draw, six vertices a probe
    if (showProbes && impl->probesHeld && impl->probesShownPipeline) {
        id<MTLRenderCommandEncoder> enc = impl->currentEncoder;
        ProbesShown shown = {};
        shown.pick = simd_make_float4(probesPick[0], probesPick[1], probesPick[2], probesPickSet ? 1.0f : 0.0f);
        shown.radius = 0.1f;
        shown.shaded = probesShaded;
        shown.pickOnly = probesPickOnly && probesPickSet;
        [enc setRenderPipelineState:impl->probesShownPipeline];
        [enc setDepthStencilState:impl->depthStateOpaque];
        [enc setCullMode:MTLCullModeNone];
        [enc setVertexBytes:&impl->cameraUniforms length:sizeof(CameraUniforms) atIndex:1];
        [enc setFragmentBuffer:impl->lightBufferCurrent() offset:0 atIndex:4];
        [enc setVertexBuffer:impl->lightProbes.state() offset:0 atIndex:16];
        [enc setVertexBuffer:impl->lightProbes.slots offset:0 atIndex:17];
        [enc setVertexBytes:&shown length:sizeof(shown) atIndex:18];
        [enc setFragmentBytes:&shown length:sizeof(shown) atIndex:18];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6 instanceCount:impl->lightProbes.inUse()];
        [enc setCullMode:MTLCullModeBack];
    }

    // Water, over the bed drawn above and under any glass. Both sides (a swimmer looks up at it); each body is one
    // mesh, so each is one plain draw. The vertex stage reads the sea's maps too, to lift its waves.
    if (!impl->waterDrawCalls.empty()) {
        [impl->currentEncoder setRenderPipelineState:impl->waterPipeline];
        [impl->currentEncoder setDepthStencilState:impl->depthStateWater];
        [impl->currentEncoder setCullMode:MTLCullModeNone];
        [impl->currentEncoder setBlendColorRed:0.0f green:0.0f blue:0.0f alpha:WATER_REACTIVE];
        for (const auto& dc : impl->waterDrawCalls) {
            [impl->currentEncoder setVertexBytes:&dc.draw length:sizeof(DrawUniforms) atIndex:3];
            [impl->currentEncoder setVertexTexture:impl->textureOrWhite(dc.material.aoMap) atIndex:0];
            [impl->currentEncoder setVertexTexture:impl->textureOrWhite(dc.material.metallicRoughnessMap) atIndex:1];
            [impl->currentEncoder setVertexTexture:impl->textureOrWhite(dc.material.emissiveMap) atIndex:2];
            issueSingleDraw(dc);
        }
        [impl->currentEncoder setCullMode:MTLCullModeBack];
    }

    std::sort(impl->transparentDrawCalls.begin(), impl->transparentDrawCalls.end(),
              [](const Impl::DrawCall& a, const Impl::DrawCall& b) {
                  return a.distanceToCamera > b.distanceToCamera;
              });

    issuePass(impl->transparentDrawCalls, impl->transparentPipeline,
              impl->transparentInstancedPipeline, impl->depthStateTransparent);

    // Debug-gizmo overlays LAST (device: agent widgets weren't drawn over the
    // world): they pass depth without writing it, so they only stay visible if
    // nothing renders after them. Sorted far-to-near like transparents so
    // nested gizmos layer sanely.
    std::sort(impl->overlayDrawCalls.begin(), impl->overlayDrawCalls.end(),
              [](const Impl::DrawCall& a, const Impl::DrawCall& b) {
                  return a.distanceToCamera > b.distanceToCamera;
              });
    issuePass(impl->overlayDrawCalls, impl->opaquePipeline,
              impl->opaqueInstancedPipeline, impl->depthStateOverlay);

    // Wireframe overlay (mode 2): re-draw opaque geometry as lines on top of the
    // shaded image. Non-instanced (issueSingleDraw uses model bytes, not the
    // shared instance buffer, so it can't clobber the fills' instance data), and
    // a LessEqual/no-write depth state so lines sit on their own visible surface.
    if (wireframe == 2) {
        impl->cameraUniforms.wireColor.w = 1.0f;     // overlay lines draw the flat colour
        [impl->currentEncoder setRenderPipelineState:impl->opaquePipeline];
        [impl->currentEncoder setDepthStencilState:impl->depthStateWireOverlay];
        [impl->currentEncoder setTriangleFillMode:MTLTriangleFillModeLines];
        for (auto& dc : impl->opaqueDrawCalls)
            if (!(dc.material.flags & RenderMaterial::FLAG_IMPOSTOR_VIEWS))   // (only the instanced stage can place one)
                issueSingleDraw(dc);
        [impl->currentEncoder setTriangleFillMode:MTLTriangleFillModeFill];
        impl->cameraUniforms.wireColor.w = 0.0f;
    }

    if (stats.instanceOverflow || stats.shadowOverflow) {
        // Loud, not fatal: shadow overflow DROPS geometry. Rate-limited
        // so a sustained overflow doesn't flood the log.
        if (impl->frameCount - impl->lastOverflowWarnFrame >= 120) {
            impl->lastOverflowWarnFrame = impl->frameCount;
            NSLog(@"Instance capacity overflow (raise setInstanceCapacities): "
                  @"general %u spilled to per-draw (cap %u), shadow %u DROPPED (cap %u)",
                  stats.instanceOverflow, impl->maxInstances,
                  stats.shadowOverflow, impl->shadowMaxInstances);
        }
    }
    stats.meshUploadsTotal = impl->meshUploadsTotal;
    stats.textureUploadsTotal = impl->textureUploadsTotal;
    impl->lastStats = stats;

    [impl->currentEncoder endEncoding];

    // --- Planetary atmosphere glow (procedural-planet-plan P3) ---
    // A fullscreen triangle that raymarches the atmosphere shell and ADDITIVELY
    // blends the in-scattered light into the HDR scene, after all geometry and
    // before post — so the limb halo blooms. Camera + sun come from this frame's
    // uniforms; centre/radii/coeffs from setAtmosphere().
    if (impl->atmosphere.enabled && impl->atmospherePipeline && impl->sceneColorTexture) {
        const AtmosphereRenderParams& ap = impl->atmosphere;
        const GPULight& sun = impl->lightUniforms.lights[0];
        AtmosphereUniforms au;
        au.invViewProjection = impl->cameraUniforms.invViewProjection;
        simd_float3 camPos = impl->cameraUniforms.cameraPosition;
        au.cameraPosition = simd_make_float4(camPos.x, camPos.y, camPos.z, 0.0f);
        au.sunDirection = simd_make_float4(sun.direction.x, sun.direction.y, sun.direction.z, 0.0f);
        au.planetCenter = simd_make_float4((float)ap.planetCenter.x, (float)ap.planetCenter.y,
                                           (float)ap.planetCenter.z, 0.0f);
        au.sunColor = simd_make_float4(sun.color.x, sun.color.y, sun.color.z,
                                       ap.sunIntensity * impl->lightUniforms.preExposure);
        au.rayleighCoeff = simd_make_float4((float)ap.rayleighCoeff.x, (float)ap.rayleighCoeff.y,
                                            (float)ap.rayleighCoeff.z, 0.0f);
        au.radii = simd_make_float4(ap.planetRadius, ap.atmosphereRadius,
                                    ap.rayleighScaleHeight, ap.mieScaleHeight);
        au.mie = simd_make_float4(ap.mieCoeff, ap.mieG,
                                  (float)ap.viewSamples, (float)ap.lightSamples);

        MTLRenderPassDescriptor* atmPass = [MTLRenderPassDescriptor renderPassDescriptor];
        atmPass.colorAttachments[0].texture = impl->sceneColorTexture;
        atmPass.colorAttachments[0].loadAction = MTLLoadActionLoad;    // keep the scene
        atmPass.colorAttachments[0].storeAction = MTLStoreActionStore;
        id<MTLRenderCommandEncoder> atmEnc = impl->renderPass("atmosphere", atmPass);
        [atmEnc setRenderPipelineState:impl->atmospherePipeline];
        [atmEnc setFragmentBytes:&au length:sizeof(au) atIndex:0];
        [atmEnc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        [atmEnc endEncoding];
    }

    // --- Volumetric clouds (cinematic-sky) ---
    // Impl::drawClouds: the march, its history and the composite. All of it
    // vanishes when a level doesn't opt in.
    bool cloudsOn = impl->cloudsActive && impl->cloudPipeline && impl->cloudResolvePipeline &&
                    impl->cloudCompositePipeline && impl->sceneColorTexture &&
                    impl->cloudBaseNoise && impl->cloudDetailNoise;
    // Say it ONCE, with the reason. The volumetric slab has five independent
    // preconditions and a silent nil among them is indistinguishable from a
    // level that simply authored no clouds — which is exactly how it went
    // unnoticed that a "cloudy" frame was the legacy 2D overlay all along.
    {
        static bool announced = false;
        if (!announced) {
            announced = true;
            NSLog(@"[clouds] volumetric=%d (active=%d march=%d comp=%d scene=%d "
                   "noise=%d/%d) — 2D FBM overlay %s",
                  cloudsOn ? 1 : 0, impl->cloudsActive ? 1 : 0,
                  impl->cloudPipeline != nil, impl->cloudCompositePipeline != nil,
                  impl->sceneColorTexture != nil, impl->cloudBaseNoise != nil,
                  impl->cloudDetailNoise != nil,
                  impl->skyCloudsEnabled ? "ON" : "off");
        }
    }
    if (cloudsOn) {
        impl->drawClouds(cloudStepsOverride, lightningFlash, xrViewsToRender <= 1);
    }

    // How bright the scene came out, for the exposure to follow (not a debug view's false colours)
    if (impl->physicalOn && debugView == 0 && viewPass == 0) impl->meterLuminance(meterLow, meterHigh, meterCentre);
    // ...and where in it, for the local exposure (ADR-0812)
    static const bool localOff = [] { const char* e = std::getenv("RT_LOCAL_EXPOSURE"); return e && e[0] == '0'; }();
    const bool localOn = !localOff && debugView == 0 && impl->localFillPipeline && impl->localBlurPipeline &&
                         impl->sceneColorTexture && (localExposure.highlights > 0.0f || localExposure.shadows > 0.0f);
    if (localOn) impl->fillLocalGrid(impl->sceneColorTexture);
    // What it hides, for the next frames' culling. (Not in a headset: what one eye cannot see the other may.)
    if (xrViewsToRender <= 0) impl->reduceOcclusion();

    // Lens effects (virtual-camera plan Phase 4). Both passes are skipped
    // entirely — zero GPU cost — when toggled off or visually inert (no
    // aberrations / pinhole aperture). Debug views show raw buffers, so they
    // bypass both as well.
    const LensParams& lens = impl->currentLens;
    bool lensWarpActive = lensEffectsEnabled && lens.hasAberrations()
                       && impl->lensWarpPipeline && impl->postLDRTexture
                       && debugView == 0;
    bool dofActive = dofEnabled && lens.apertureDiameter() > 0.0
                  && lens.sensorHeight > 0.0
                  && impl->dofPipeline && impl->dofTexture
                  && debugView == 0;

    // --- Post-processing compute: what works at the size the scene was drawn (the reflections, then what the upscaler
    // is given), the upscaler, and what works on its picture (bloom, focus) ---
    // (the reflections' debug view shows them whether or not they are on)
    const bool ssrRuns = impl->ssrPipeline && impl->ssrTexture && (ssrEnabled || debugView == 2);
    const MTLSize group = MTLSizeMake(8, 8, 1);
    if (ssrRuns || scaled) {
        // --- SSR ---
        if (ssrRuns) {
            id<MTLComputeCommandEncoder> enc = impl->computePass("ssr");
            MTLSize ssrGrid = MTLSizeMake(impl->ssrTexture.width, impl->ssrTexture.height, 1);

            [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
            [enc setComputePipelineState:impl->ssrPipeline];
            [enc setTexture:impl->sceneColorTexture atIndex:0];
            [enc setTexture:impl->depthTexture atIndex:1];
            [enc setTexture:impl->ssrTexture atIndex:2];
            [enc setTexture:impl->viewNormalTexture atIndex:3];
            [enc setBytes:&impl->cameraUniforms length:sizeof(CameraUniforms) atIndex:0];
            const SSRUniforms ssrP = {ssrParams.maxRayDist, ssrParams.thickness, ssrParams.maxRoughness, 0.0f};
            [enc setBytes:&ssrP length:sizeof(ssrP) atIndex:1];
            [enc dispatchThreadgroups:threadgroupsCovering(ssrGrid, group)
                threadsPerThreadgroup:group];
            [enc endEncoding];
        }
        // ...and, near the camera, by rays
        if (reflectionsTraced)
            impl->traceReflections(impl->cameraUniforms, impl->viewNormalTexture, impl->depthTexture, "ray reflections", "ray reflections added");
        // ...and the room in the viewer's own panes (ADR-0649): the panes drawn once more for the rays to start from
        if (windowsTraced) {
            std::vector<Impl::DrawCall> panes;
            std::copy_if(impl->transparentDrawCalls.begin(), impl->transparentDrawCalls.end(), std::back_inserter(panes), Impl::isPane);
            impl->currentEncoder = impl->windowPass();
            bindLit();
            issuePass(panes, impl->windowPipeline, impl->windowInstancedPipeline, impl->depthStateTransparent);
            [impl->currentEncoder endEncoding];
            CameraUniforms rules = impl->cameraUniforms;
            rules.rays = simd_make_float4(impl->windowNear, impl->windowFade, 1e6f, 2.0f);   // (a pane's roughness fades nothing)
            impl->traceReflections(rules, impl->windowGbuffer, impl->windowDepth, "window reflections", "window reflections added");
        }

        // --- What MetalFX is given (post_upscale.metal) ---
        if (scaled) {
            id<MTLComputeCommandEncoder> enc = impl->computePass("upscale inputs");
            UpscaleInputUniforms up = {};
            // (a point's place on last frame's picture from its place on this one; both with y running down, as the
            //  shared shader text has it, where the matrices' runs up: turned over on the way in and the way out)
            up.reproject = matrix_identity_float4x4;
            if (impl->lastCameraValid) {
                const Mat4 back = taaReprojection(impl->lastViewProjection, impl->steadyViewProjection);
                for (int c = 0; c < 4; ++c)
                    for (int r = 0; r < 4; ++r)
                        up.reproject.columns[c][r] = static_cast<float>((r == 1) != (c == 1) ? -back.m[r][c] : back.m[r][c]);
            }
            up.jitter = {static_cast<float>(2.0 * jitterX / impl->framebufferWidth),
                         static_cast<float>(2.0 * jitterY / impl->framebufferHeight)};
            up.reactivePull = (taaGuards & 1) ? taaGuardPulls()[0] : 0.0f;
            up.skyPull = (taaGuards & 2) ? taaGuardPulls()[1] : 0.0f;
            up.ssrStrength = ssrRuns ? ssrParams.blendStrength : 0.0f;
            up.view = scalerView ? debugView : 0;
            [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
            [enc setComputePipelineState:impl->upscaleInputsPipeline];
            [enc setTexture:impl->sceneColorTexture atIndex:0];
            [enc setTexture:impl->depthTexture atIndex:1];
            [enc setTexture:impl->motionTexture atIndex:2];
            [enc setTexture:impl->ssrTexture atIndex:3];
            [enc setTexture:impl->upscaleColor atIndex:4];
            [enc setTexture:impl->upscaleMotion atIndex:5];
            [enc setTexture:impl->upscaleReactive atIndex:6];
            [enc setBytes:&up length:sizeof(up) atIndex:0];
            const MTLSize renderGrid = MTLSizeMake(impl->framebufferWidth, impl->framebufferHeight, 1);
            [enc dispatchThreadgroups:threadgroupsCovering(renderGrid, group) threadsPerThreadgroup:group];
            [enc endEncoding];
        }
    }

    // The scene as everything after this takes it: MetalFX's, of the window's size, or as it was drawn
    id<MTLTexture> postImage = impl->sceneColorTexture;
    if (scaled && scalerView) {   // (shown as it is, not run through it)
        postImage = impl->upscaleColor;
        impl->scalerFresh = true;
    } else if (scaled) {
        impl->encodeScaler(jitterX, jitterY);
        impl->passWithoutEncoder("metalfx");
        postImage = impl->upscaledTexture;
    }

    const bool bloomRuns = bloomEnabled && impl->bloomBrightPipeline && impl->bloomBlurPipeline && impl->bloomTextures[1];
    if (bloomRuns || dofActive) {
        id<MTLComputeCommandEncoder> enc = impl->computePass("bloom + dof");

        // --- Bloom ---
        if (bloomRuns) {
            const auto run = [&](id<MTLTexture> from, id<MTLTexture> to) {
                [enc setTexture:from atIndex:0];
                [enc setTexture:to atIndex:1];
                [enc dispatchThreadgroups:threadgroupsCovering(MTLSizeMake(to.width, to.height, 1), group) threadsPerThreadgroup:group];
                [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
            };
            const float exposed = impl->lightUniforms.preExposure;   // (the threshold, in the picture's units)
            const BloomUniforms rules = {bloomParams.threshold * exposed, bloomParams.knee * exposed};
            [enc setComputePipelineState:impl->bloomBrightPipeline];
            [enc setBytes:&rules length:sizeof(rules) atIndex:0];
            run(postImage, impl->bloomTextures[0]);
            [enc setComputePipelineState:impl->bloomBlurPipeline];
            const simd_int2 across = {1, 0}, down = {0, 1};
            [enc setBytes:&across length:sizeof(across) atIndex:0];
            run(impl->bloomTextures[0], impl->bloomTextures[1]);
            [enc setBytes:&down length:sizeof(down) atIndex:0];
            run(impl->bloomTextures[1], impl->bloomTextures[0]);
        }

        // --- Depth of field (virtual-camera plan Phase 4) ---
        // CoC-driven gather from the HDR scene; the composite pass then reads
        // dofTexture in place of sceneColorTexture. Runs after SSR/bloom so
        // both keep sampling the sharp scene.
        if (dofActive) {
            [enc memoryBarrierWithScope:MTLBarrierScopeTextures];
            [enc setComputePipelineState:impl->dofPipeline];
            [enc setTexture:postImage atIndex:0];
            [enc setTexture:impl->depthTexture atIndex:1];
            [enc setTexture:impl->dofTexture atIndex:2];
            [enc setBytes:&impl->cameraUniforms length:sizeof(CameraUniforms) atIndex:0];
            DOFUniforms dofP = {
                static_cast<float>(lens.focusDistance),
                static_cast<float>(lens.focalLength / 1000.0),    // mm → meters
                static_cast<float>(lens.apertureDiameter()),
                // Sensor-plane meters → pixels (sensorHeight is mm)
                static_cast<float>(impl->displayHeight * 1000.0 / lens.sensorHeight),
                16.0f,   // max CoC radius in pixels — matches the 24-tap budget
                {}
            };
            [enc setBytes:&dofP length:sizeof(dofP) atIndex:1];
            MTLSize dofGrid = MTLSizeMake(impl->displayWidth, impl->displayHeight, 1);
            [enc dispatchThreadgroups:threadgroupsCovering(dofGrid, group)
                threadsPerThreadgroup:group];
        }

        [enc endEncoding];
    }

    // --- Composite pass: tone map HDR scene to LDR drawable ---
    if (impl->compositePipeline && impl->compositePassDesc) {
        // When the lens warp runs, composite renders into an intermediate of
        // the same BGRA8Unorm format and the warp pass owns the drawable.
        if (lensWarpActive) {
            impl->compositePassDesc.colorAttachments[0].texture = impl->postLDRTexture;
        }
        // XR: this view's content goes where the drawable's texture map says
        // (texture index + array slice + viewport) — never "view v = slice v".
        MTLRenderPassDescriptor* compositeDesc = impl->compositePassDesc;
        bool haveXrTarget = false;
        MTLViewport xrViewport = {};
        NSUInteger xrSlice = 0;
        id<MTLTexture> xrDepthDst = nil;
        if (xrViewsToRender > 0) {
            id<MTLTexture> xrColor = nil, xrDepth = nil;
            if (impl->surface->xrViewTarget(viewPass, xrColor, xrDepth,
                                            xrSlice, xrViewport) && xrColor) {
                compositeDesc = [MTLRenderPassDescriptor renderPassDescriptor];
                compositeDesc.colorAttachments[0].texture = xrColor;
                compositeDesc.colorAttachments[0].slice = xrSlice;
                compositeDesc.colorAttachments[0].loadAction = MTLLoadActionDontCare;
                compositeDesc.colorAttachments[0].storeAction = MTLStoreActionStore;
                haveXrTarget = true;
                xrDepthDst = xrDepth;
#if TARGET_OS_VISION
                static int xrCompBeat = 0;
                if ((xrCompBeat++ % 180) == 0) {
                    NSLog(@"[xr] composite view=%d texSlice=%lu viewport(%.0f,%.0f %'.0fx%.0f)",
                          viewPass, (unsigned long)xrSlice,
                          xrViewport.originX, xrViewport.originY,
                          xrViewport.width, xrViewport.height);
                }
#endif
            }
        }
        id<MTLRenderCommandEncoder> compEncoder = impl->renderPass("composite + ui", compositeDesc);
        if (haveXrTarget) [compEncoder setViewport:xrViewport];
        [compEncoder setRenderPipelineState:impl->compositePipeline];
        [compEncoder setFragmentTexture:(dofActive ? impl->dofTexture : postImage) atIndex:0];
        [compEncoder setFragmentTexture:impl->ssrTexture atIndex:1];
        [compEncoder setFragmentTexture:sceneOcclusion atIndex:2];   // (for its debug view)
        [compEncoder setFragmentTexture:impl->depthTexture atIndex:3];
        [compEncoder setFragmentTexture:impl->viewNormalTexture atIndex:4];
        if (bloomEnabled && impl->bloomTextures[0]) {
            [compEncoder setFragmentTexture:impl->bloomTextures[0] atIndex:5];
        }
        [compEncoder setFragmentBytes:&impl->cameraUniforms
                               length:sizeof(CameraUniforms) atIndex:0];
        CompositeUniforms compositeParams;
        // Who owns the display transfer function this frame. Derived from the
        // ACTUAL target format rather than assumed, because it differs by
        // platform: macOS renders into a linear-storage BGRA8Unorm drawable, so
        // the shader encodes; visionOS is handed a *_sRGB drawable it cannot
        // opt out of, so the hardware does and the shader must not.
        compositeParams.targetEncodesSRGB = impl->surface->targetEncodesSRGB() ? 1 : 0;
        // Ground truth for the pass switches, printed only when one CHANGES.
        // A toggle that appears to "turn itself back on" is either the flag
        // being rewritten by something else (this line names the frame it
        // happened on) or the effect simply not being visible at its current
        // strength — and those two need opposite fixes. Costs nothing while
        // nothing changes.
        {
            static int lastAo = -1, lastSsr = -1, lastBloom = -1, lastProbes = -1;
            const int ao = ssaoEnabled ? 1 : 0, sr = ssrEnabled ? 1 : 0;
            const int bl = bloomEnabled ? 1 : 0, pr = reflectionProbesEnabled ? 1 : 0;
            if (ao != lastAo || sr != lastSsr || bl != lastBloom || pr != lastProbes) {
                NSLog(@"[passes] frame %llu: ssao=%d ssr=%d bloom=%d probes=%d",
                      (unsigned long long)impl->frameCount, ao, sr, bl, pr);
                lastAo = ao; lastSsr = sr; lastBloom = bl; lastProbes = pr;
            }
        }
        compositeParams.ssrEnabled = ssrEnabled && !scaled ? 1 : 0;   // (upscaled: it is in the picture already)
        compositeParams.debugView = debugView;
        compositeParams.ssrBlendStrength = ssrParams.blendStrength;
        compositeParams.bloomEnabled = bloomEnabled ? 1 : 0;
        compositeParams.bloomIntensity = bloomParams.intensity;
        compositeParams.flare = xrViewsToRender > 0 ? 0.0f : bloomParams.flare;   // (eyes in a headset are not a camera)
        const UnderwaterParams& water = impl->underwater;
        compositeParams.underwater = simd_make_float4(water.active ? 1.0f : 0.0f, water.surfaceY,
                                                      std::max(0.5f, water.visibility), impl->cameraUniforms.windTime);
        compositeParams.underwaterColor = toSimd3(water.color);
        // (No composite env cube. The scattering sky reaches the screen through
        // the SKYBOX pass — which samples the sky-view LUT directly — and the
        // composite passes sky pixels through from the scene target. That is the
        // one-sky rule; `envMode` here was the second, redundant sky path and is
        // gone with it.)
        compositeParams.tonemapOp = tonemapOperator;
        compositeParams.localExposure = localOn ? simd_make_float4(localExposure.highlights, localExposure.shadows, localExposure.most, 1.0f)
                                                : simd_make_float4(0.0f, 0.0f, 0.0f, 0.0f);
        [compEncoder setFragmentTexture:impl->localGrid[1] atIndex:6];
        compositeParams.gradeContrast = gradeParams.contrast;
        compositeParams.gradeSaturation = gradeParams.saturation;
        [compEncoder setFragmentBytes:&compositeParams
                               length:sizeof(compositeParams) atIndex:1];
        // Sky pixels pass the scene image through (the skybox pass drew the
        // real environment); lightData is still bound for exposure.
        [compEncoder setFragmentBuffer:impl->lightBufferCurrent() offset:0 atIndex:4];
        [compEncoder setFragmentSamplerState:impl->linearClampSampler atIndex:0];
        [compEncoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];

        // --- Lens-warp pass (virtual-camera plan Phase 4) ---
        // The LAST image-space pass: distortion + chromatic aberration +
        // vignette resampling of the composited image into the drawable. The
        // debug UI draws after it, into whichever encoder owns the drawable,
        // so ImGui/HUD stay undistorted.
        id<MTLRenderCommandEncoder> uiEncoder = compEncoder;
        if (lensWarpActive) {
            [compEncoder endEncoding];

            MTLRenderPassDescriptor* lensPassDesc = [MTLRenderPassDescriptor renderPassDescriptor];
            lensPassDesc.colorAttachments[0].texture = impl->currentColorTarget;
            lensPassDesc.colorAttachments[0].loadAction = MTLLoadActionDontCare;
            lensPassDesc.colorAttachments[0].storeAction = MTLStoreActionStore;

            id<MTLRenderCommandEncoder> lensEncoder = impl->renderPass("lens + ui", lensPassDesc);
            [lensEncoder setRenderPipelineState:impl->lensWarpPipeline];
            [lensEncoder setFragmentTexture:impl->postLDRTexture atIndex:0];
            LensPostUniforms lensP = {
                static_cast<float>(lens.distortionK1),
                static_cast<float>(lens.distortionK2),
                static_cast<float>(lens.chromaticAberration),
                static_cast<float>(lens.vignette),
                impl->displayHeight > 0
                    ? static_cast<float>(impl->displayWidth) / impl->displayHeight
                    : 1.0f,
                {}
            };
            [lensEncoder setFragmentBytes:&lensP length:sizeof(lensP) atIndex:0];
            [lensEncoder setFragmentSamplerState:impl->linearClampSampler atIndex:0];
            [lensEncoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
            uiEncoder = lensEncoder;
        }
        // (one view only, and not in a headset: it is laid out in the window's pixels)
        if (viewPass == 0 && !haveXrTarget) impl->drawUi(uiEncoder);

        // Debug UI (ADR-0011) renders on top of the tone-mapped image. One
        // view only under XR — the HUD is not stereo-correct content.
#ifdef RT_ENABLE_IMGUI
        if (impl->imguiInitialized && viewPass == 0) {
            ImGui::Render();
            // uiHidden (seeded from RT_HIDE_UI at init, runtime-toggled by the
            // control channel's `overlay ui off`): finalize the ImGui frame
            // but composite none of it — a screenshot wants the scene, not
            // the panels. Render() still runs because NewFrame()/Render()
            // pair per frame; only the draw is skipped, so every panel
            // (editor toolbar, debug overlay, city panel) vanishes without
            // each opting in.
            if (!uiHidden)
                ImGui_ImplMetal_RenderDrawData(ImGui::GetDrawData(),
                                               impl->currentCommandBuffer,
                                               uiEncoder);
        }
#endif

        [uiEncoder endEncoding];

        // XR: the compositor reprojects using the drawable's DEPTH, per view.
        // The scene depth buffer holds THIS view's depth (rendered with this
        // view's compositor projection, reverse-Z — bit-compatible). But it
        // can NOT be copied verbatim: sky pixels sit at exactly 0.0 =
        // infinity, and the compositor's tile reprojector turns all-infinity
        // tiles into flickering garbage blocks and drops fully-far regions to
        // black — the sky vanishes while tiles that straddle a silhouette
        // survive (display contract rule 3; the monoscopic bridge's 2 m
        // virtual plane existed for the same reason). So the depth rides a
        // fullscreen depth-only pass that clamps everything beyond a far
        // virtual sky plane (~200 real meters, world-scaled) onto that plane:
        // the sky reprojects as a distant surface, and geometry past 200 m
        // reprojects as if at 200 m — sub-pixel error at that distance.
        if (haveXrTarget && xrDepthDst && impl->depthTexture
            && impl->depthCarryPipeline
            && xrDepthDst.pixelFormat == MTLPixelFormatDepth32Float
            && impl->depthTexture.pixelFormat == MTLPixelFormatDepth32Float
            && xrDepthDst.width == impl->depthTexture.width
            && xrDepthDst.height == impl->depthTexture.height) {
            // Reverse-Z depth of a point 200 real meters ahead, through THIS
            // view's own projection (world-scale converts real meters to the
            // world units the depth buffer was rendered in).
            float dist = 200.0f * std::max(xrWorldScale, 0.01f);
            simd_float4 clip = simd_mul(impl->cameraUniforms.projection,
                                        simd_make_float4(0, 0, -dist, 1));
            float skyFloor = (clip.w > 0.0f) ? clip.z / clip.w : 0.0f;
            if (!(skyFloor > 0.0f && skyFloor < 1.0f)) skyFloor = 0.0f;

            MTLRenderPassDescriptor* dp = [MTLRenderPassDescriptor renderPassDescriptor];
            dp.depthAttachment.texture = xrDepthDst;
            dp.depthAttachment.slice = xrSlice;
            dp.depthAttachment.loadAction = MTLLoadActionDontCare;
            dp.depthAttachment.storeAction = MTLStoreActionStore;
            id<MTLRenderCommandEncoder> denc = impl->renderPass("headset depth", dp);
            [denc setRenderPipelineState:impl->depthCarryPipeline];
            [denc setDepthStencilState:impl->depthCarryDepthState];
            [denc setFragmentTexture:impl->depthTexture atIndex:0];
            [denc setFragmentBytes:&skyFloor length:sizeof(skyFloor) atIndex:0];
            [denc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
            [denc endEncoding];
        }
    }
    }  // --- end per-view render loop ---
    impl->uiQuads.clear();   // shown once: a tool that stops submitting disappears

    impl->lastCamera = impl->cameraUniforms;
    impl->lastViewProjection = impl->steadyViewProjection;
    impl->lastFrameState = impl->lastCameraState;
    impl->lastCameraValid = true;

    // Headless frame capture — copy the composited drawable before present,
    // then write it out once the GPU finishes. Two arms, different timing:
    // RT_FRAME_DUMP waits for frame 90 (probes baked, physics settled);
    // requestFrameDump (the control channel's `shot`) fires on the NEXT frame
    // because its caller already framed the camera and settled the scene.
    id<MTLTexture> dumpStaging = nil;
    std::string dumpToPath;
    if (impl->frameDumpPath && ++impl->frameDumpCounter == 90)
        dumpToPath = impl->frameDumpPath;
    else if (!impl->runtimeDumpPath.empty())
        dumpToPath.swap(impl->runtimeDumpPath);
    const bool dumpThisFrame = !dumpToPath.empty();
    if (dumpThisFrame) {
        id<MTLTexture> drawableTex = impl->currentColorTarget;
        MTLTextureDescriptor* d = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:drawableTex.pixelFormat
                                         width:drawableTex.width
                                        height:drawableTex.height
                                     mipmapped:NO];
        d.storageMode = MTLStorageModeShared;
        dumpStaging = [impl->device newTextureWithDescriptor:d];
        id<MTLBlitCommandEncoder> blit = [impl->currentCommandBuffer blitCommandEncoder];
        [blit copyFromTexture:drawableTex
                  sourceSlice:0 sourceLevel:0
                 sourceOrigin:MTLOriginMake(0, 0, 0)
                   sourceSize:MTLSizeMake(drawableTex.width, drawableTex.height, 1)
                    toTexture:dumpStaging
             destinationSlice:0 destinationLevel:0
            destinationOrigin:MTLOriginMake(0, 0, 0)];
        [blit endEncoding];
    }

    // RT_GPU_TIME=1: log the frame command buffer's average GPU time every 120
    // frames — headless perf verification (e.g. the cloud pass budget) without
    // Tracy or a window capture. Handlers fire in completion order, so the
    // unsynchronized statics are safe in practice.
    static const bool logGpuTime = std::getenv("RT_GPU_TIME") != nullptr;
    if (logGpuTime) {
        [impl->currentCommandBuffer addCompletedHandler:^(id<MTLCommandBuffer> cb) {
            static double acc = 0.0;
            static int n = 0;
            acc += (cb.GPUEndTime - cb.GPUStartTime) * 1000.0;
            if (++n % 120 == 0) {
                NSLog(@"[GPU TIME] avg frame %.2f ms over last 120", acc / 120.0);
                acc = 0.0;
            }
        }];
    }

    impl->endPassTimes();

    // Presentation goes through the surface seam, not presentDrawable directly:
    // visionOS has no CAMetalDrawable, and the compositor needs the depth
    // texture alongside the colour target.
    impl->surface->present(impl->currentCommandBuffer, impl->depthTexture);

    // Real GPU time for this frame (ADR-0077): the driver stamps the command
    // buffer's execution window, so this is the GPU's own cost — independent of
    // how long nextDrawable made the CPU wait. Reads back a frame or two later
    // (that IS when the GPU finishes); the ledger treats it as a rolling value.
    // Capturing a shared_ptr COPY keeps the storage alive if the renderer is
    // torn down with this frame still in flight.
    {
        auto gpuSlot = impl->gpuFrameMs;
        [impl->currentCommandBuffer addCompletedHandler:^(id<MTLCommandBuffer> cb) {
            const CFTimeInterval seconds = cb.GPUEndTime - cb.GPUStartTime;
            if (seconds > 0.0)
                gpuSlot->store(static_cast<float>(seconds * 1000.0),
                               std::memory_order_relaxed);
        }];
    }
    impl->frameCommands[impl->frameIndex] = impl->currentCommandBuffer;
    [impl->currentCommandBuffer commit];
    // Before any waitUntilCompleted below: a compositor-driven surface wants to
    // close its frame as soon as the work is submitted, not after we have
    // finished reading it back for a frame dump.
    impl->surface->frameSubmitted();

    if (dumpThisFrame) {
        [impl->currentCommandBuffer waitUntilCompleted];
        const int w = static_cast<int>(dumpStaging.width);
        const int h = static_cast<int>(dumpStaging.height);
        std::vector<uint8_t> pixels(static_cast<size_t>(w) * h * 4);
        [dumpStaging getBytes:pixels.data()
                  bytesPerRow:static_cast<NSUInteger>(w) * 4
                   fromRegion:MTLRegionMake2D(0, 0, w, h)
                  mipmapLevel:0];
        for (size_t i = 0; i < pixels.size(); i += 4)
            std::swap(pixels[i], pixels[i + 2]);   // BGRA → RGBA
        stbi_write_png(dumpToPath.c_str(), w, h, 4, pixels.data(), w * 4);
        NSLog(@"[FRAME DUMP] wrote %s (%dx%d)", dumpToPath.c_str(), w, h);
        if (impl->frameDumpPath && dumpToPath == impl->frameDumpPath)
            impl->frameDumpPath = nullptr;   // env arm is one-shot, as before
    }
}

bool MetalRenderer::requestFrameDump(const std::string& path) {
    // Fires on the next endFrame (see the dump arm there). Last request wins
    // if two arrive within a frame — the control channel is serial, so in
    // practice this doesn't happen.
    impl->runtimeDumpPath = path;
    return true;
}

void MetalRenderer::initDebugUi(void* /*windowHandle*/) {
#ifdef RT_ENABLE_IMGUI
    // Create the ImGui context and the Metal backend. Runs before
    // Window::initDebugUi, which attaches the GLFW backend to this context.
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;   // don't write imgui.ini
    ImGui::StyleColorsDark();
    ImGui_ImplMetal_Init(impl->device);
    impl->imguiInitialized = true;
#endif
}

void MetalRenderer::shutdownDebugUi() {
#ifdef RT_ENABLE_IMGUI
    if (!impl->imguiInitialized) return;
    ImGui_ImplMetal_Shutdown();
    ImGui::DestroyContext();   // Window::shutdownDebugUi (GLFW) ran first
    impl->imguiInitialized = false;
#endif
}

std::unique_ptr<Renderer> Renderer::create() {
    return std::make_unique<MetalRenderer>();
}

}  // namespace engine

#endif // __APPLE__
