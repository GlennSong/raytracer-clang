#ifndef RAYTRACER_RENDERER_METAL_LIGHT_PROBES_H
#define RAYTRACER_RENDERER_METAL_LIGHT_PROBES_H

// THE LIGHT PROBES' SIDE OF THE CPU (ADR-0627): their two pictures and their slots, where the boxes stand this frame, whose
// turn it is to gather, and what the shaders are told (GiState, shader_types.h). gi_probes.metal says what a probe is,
// gi_update.metal gathers them; metal_renderer.mm runs it (gatherProbes). Follows vulkan_renderer.cpp's recordGi.
//
// Objective-C++, for metal_renderer.mm alone.

#import <Metal/Metal.h>
#include "../gi_dump.h"
#include "../renderer.h"
#include "../room_probe_pool.h"
#include "../../../shaders/metal/shader_types.h"
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <vector>

namespace engine {

class LightProbes {
public:
    RoomProbePool rooms;
    id<MTLTexture> light, reach, lightBefore, reachBefore;
    id<MTLBuffer> slots, slotsBefore;

    // A level's settings; every probe starts again. (Buffers and textures of frames still being drawn live on in them.)
    void set(id<MTLDevice> device, const Renderer::GiSettings& s) {
        device_ = device;
        settings_ = s;
        rooms.clear();
        light = reach = lightBefore = reachBefore = nil;
        slots = slotsBefore = nil;
        now_ = -1;
        if (!s.on) return;
        boxProbes_ = 0;
        for (const auto& n : s.counts) boxProbes_ += n[0] * n[1] * n[2];
        const int probes = boxProbes_ + RoomProbePool::SLOTS;
        perRow_ = std::min(probes, 128);
        rows_ = (probes + perRow_ - 1) / perRow_;
        const auto atlas = [&](MTLPixelFormat format, int tile) {
            MTLTextureDescriptor* t = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                                                                        width:static_cast<NSUInteger>(perRow_ * tile)
                                                                                       height:static_cast<NSUInteger>(rows_ * tile)
                                                                                    mipmapped:NO];
            t.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
            t.storageMode = MTLStorageModePrivate;
            return [device newTextureWithDescriptor:t];
        };
        light = atlas(MTLPixelFormatRGBA16Float, 8);
        lightBefore = atlas(MTLPixelFormatRGBA16Float, 8);
        reach = atlas(MTLPixelFormatRG16Float, 16);
        reachBefore = atlas(MTLPixelFormatRG16Float, 16);
        slots = [device newBufferWithLength:static_cast<NSUInteger>(probes) * sizeof(simd_float4) options:MTLResourceStorageModeShared];
        slotsBefore = [device newBufferWithLength:slots.length options:MTLResourceStorageModePrivate];
        for (id<MTLBuffer> __strong& b : states_) b = [device newBufferWithLength:sizeof(GiState) options:MTLResourceStorageModeShared];
        if (!light || !lightBefore || !reach || !reachBefore || !slots || !slotsBefore || !states_[0] || !states_[1] || !states_[2]) {
            settings_.on = false;
            return;
        }
        simd_float4* slot = static_cast<simd_float4*>(slots.contents);   // (no probe's index, and not gathered)
        for (int i = 0; i < probes; ++i) slot[i] = simd_make_float4(-1.0f, -1.0f, -1.0f, -1.0f);
        cursor_ = roomCursor_ = freshLeft_ = roomFreshLeft_ = 0;
        view_ = 0;
    }
    bool on() const { return settings_.on; }
    int probes() const { return perRow_ * rows_; }
    const Renderer::GiSettings& settings() const { return settings_; }

    bool groundColumns(int box, const Vec3& camera, double& x0, double& z0, double& spacing, int& nx, int& nz) const {
        if (!settings_.on || box < 0 || box >= RT_GI_BOXES) return false;
        spacing = settings_.spacing[box];
        nx = settings_.counts[box][0];
        nz = settings_.counts[box][2];
        x0 = first(box, camera.x, 0) * spacing;
        z0 = first(box, camera.z, 2) * spacing;
        return nx * nz <= RT_GI_GROUND;
    }
    void setGround(int box, double x0, double z0, double spacing, int nx, int nz, const std::vector<float>& heights) {
        if (box < 0 || box >= RT_GI_BOXES || nx * nz > RT_GI_GROUND || static_cast<int>(heights.size()) != nx * nz) return;
        ground_[box] = {simd_make_float4(static_cast<float>(x0), static_cast<float>(z0), static_cast<float>(spacing), static_cast<float>(nx)),
                        heights};
    }

    // THIS FRAME'S TURN. `ring`: a state buffer the GPU is done with. Copies last frame's probes aside, for this one's rays to
    // read, and hands over the dispatches to make: the boxes' share, then the rooms'.
    std::vector<GiRound> begin(id<MTLBlitCommandEncoder> copy, int ring, const Vec3& camera, bool onSurfaces, bool clockJumped, int debugView) {
        const double now = clock();
        rooms.release(now);
        now_ = ring;
        GiState& s = *static_cast<GiState*>(states_[ring].contents);
        const double at[3] = {camera.x, camera.y, camera.z};
        int from = 0;
        for (int c = 0; c < RT_GI_BOXES; ++c) {
            const int* n = settings_.counts[c];
            s.origin[c] = simd_make_float4(static_cast<float>(first(c, at[0], 0)), static_cast<float>(first(c, at[1], 1)),
                                           static_cast<float>(first(c, at[2], 2)), static_cast<float>(settings_.spacing[c]));
            s.counts[c] = simd_make_int4(n[0], n[1], n[2], from);
            from += n[0] * n[1] * n[2];
            s.ground[c] = ground_[c].place;
            std::memcpy(s.groundH + c * RT_GI_GROUND, ground_[c].heights.data(), ground_[c].heights.size() * sizeof(float));
        }
        s.params = simd_make_float4(onSurfaces ? 1.0f : 2.0f, static_cast<float>(settings_.fadeProbes),
                                    static_cast<float>(settings_.normalBias), static_cast<float>(settings_.viewBias));
        s.atlas = simd_make_int4(perRow_, rows_, static_cast<int>(++turn_), boxProbes_);
        const std::vector<RoomProbePool::Grid>& grids = rooms.grids();
        s.rooms = simd_make_int4(boxProbes_, rooms.top(), grids.empty() ? 350 : static_cast<int>(std::lround(grids[0].box.inset * 1000.0f)),
                                 static_cast<int>(grids.size()));
        for (size_t i = 0; i < grids.size(); ++i) {
            const Renderer::RoomProbeGrid& g = grids[i].box;
            GiRoomGrid& to = s.roomGrid[i];
            to.place = simd_make_float4(g.centre[0], g.centre[1], g.u[0], g.u[1]);
            to.span = simd_make_float4(g.halfU - g.inset, g.halfV - g.inset, g.floorY + g.inset, g.ceilY - g.inset);
            to.counts = simd_make_int4(g.count[0], g.count[1], g.count[2], g.first);
            to.ready = grids[i].weight(now);
        }

        for (const RoomProbePool::Write& w : rooms.takeWrites()) {
            const NSUInteger bytes = static_cast<NSUInteger>(w.count) * sizeof(simd_float4);
            id<MTLBuffer> with = [device_ newBufferWithLength:bytes options:MTLResourceStorageModeShared];
            for (int k = 0; k < w.count; ++k) rooms.slot(w, k, static_cast<float*>(with.contents) + k * 4);
            [copy copyFromBuffer:with
                     sourceOffset:0
                         toBuffer:slots
                destinationOffset:static_cast<NSUInteger>(boxProbes_ + w.first) * sizeof(simd_float4)
                             size:bytes];
        }
        [copy copyFromBuffer:slots sourceOffset:0 toBuffer:slotsBefore destinationOffset:0 size:slots.length];
        [copy copyFromTexture:light toTexture:lightBefore];
        [copy copyFromTexture:reach toTexture:reachBefore];

        // Everything afresh after a skip of the clock (ADR-0644), and into and out of a view that changes what is gathered
        const int view = debugView >= 14 && debugView <= 16 ? debugView : 0;
        if (view != view_ || clockJumped) {
            view_ = view;
            freshLeft_ = boxProbes_;
            roomFreshLeft_ = rooms.top();
        }
        std::vector<GiRound> rounds;
        const auto share = [&](int total, int& cursor, int& freshLeft, bool alsoFresh, bool ofRooms) {
            const int count = std::min(settings_.probesPerFrame, total);
            const bool fresh = alsoFresh || freshLeft > 0;
            freshLeft -= std::min(freshLeft, count);
            rounds.push_back({static_cast<uint32_t>(cursor % total), static_cast<uint32_t>(total),
                              fresh ? 0.0f : static_cast<float>(settings_.hysteresis), static_cast<float>(settings_.rayReach), fresh ? 1 : 0,
                              ofRooms ? 1 : 0, view});
            cursor = (cursor + count) % total;
            return fresh;
        };
        const bool fresh = share(boxProbes_, cursor_, freshLeft_, false, false);
        if (rooms.top() > 0) {
            share(rooms.top(), roomCursor_, roomFreshLeft_, fresh, true);
            rooms.gathered(static_cast<int>(countOf(rounds.back())), now);
        }
        return rounds;
    }
    NSUInteger inUse() const { return static_cast<NSUInteger>(boxProbes_ + rooms.top()); }   // slots, the boxes' then the rooms'
    NSUInteger countOf(const GiRound& r) const { return static_cast<NSUInteger>(std::min<uint32_t>(r.total, static_cast<uint32_t>(settings_.probesPerFrame))); }
    id<MTLBuffer> state() const { return now_ < 0 ? nil : states_[now_]; }   // as last begun

    // THE PROBES READ BACK (`gi?`, gi_dump.h), once, after this frame's gathering
    bool dumpWanted = false;
    void dump(id<MTLCommandBuffer> frame, id<MTLBlitCommandEncoder> copy, float exposure, float ambient) {
        dumpWanted = false;
        const GiState& s = *static_cast<const GiState*>(state().contents);
        auto out = std::make_shared<GiProbeDump>();
        out->perRow = perRow_;
        out->rows = rows_;
        out->probes = boxProbes_ + RoomProbePool::SLOTS;
        for (int c = 0; c < RT_GI_BOXES; ++c)
            for (int k = 0; k < 4; ++k) {
                out->origin[c][k] = s.origin[c][k];
                out->counts[c][k] = s.counts[c][k];
            }
        out->roomFirst = s.rooms.x;
        out->roomCount = s.rooms.y;
        out->roomInset = static_cast<float>(s.rooms.z) * 0.001f;
        static_assert(sizeof(GiRoomGrid) == 16 * sizeof(float));
        const float* grids = reinterpret_cast<const float*>(s.roomGrid);
        out->roomGrids.assign(grids, grids + s.rooms.w * 16);
        out->exposure = exposure;
        out->ambient = ambient;
        const size_t row = static_cast<size_t>(perRow_) * 8 * 4 * sizeof(uint16_t), tall = static_cast<size_t>(rows_) * 8;
        id<MTLBuffer> to = [device_ newBufferWithLength:slots.length + row * tall options:MTLResourceStorageModeShared];
        [copy copyFromBuffer:slots sourceOffset:0 toBuffer:to destinationOffset:0 size:slots.length];
        [copy copyFromTexture:light
                         sourceSlice:0
                         sourceLevel:0
                        sourceOrigin:MTLOriginMake(0, 0, 0)
                          sourceSize:MTLSizeMake(light.width, light.height, 1)
                            toBuffer:to
                   destinationOffset:slots.length
              destinationBytesPerRow:row
            destinationBytesPerImage:row * tall];
        const std::shared_ptr<Dumped> kept = dumped_;
        const size_t slotBytes = slots.length, lightBytes = row * tall;
        [frame addCompletedHandler:^(id<MTLCommandBuffer>) {
            const char* p = static_cast<const char*>(to.contents);
            const float* f = reinterpret_cast<const float*>(p);
            const uint16_t* h = reinterpret_cast<const uint16_t*>(p + slotBytes);
            out->probeSlots.assign(f, f + slotBytes / sizeof(float));
            out->irradiance.assign(h, h + lightBytes / sizeof(uint16_t));
            out->valid = true;
            std::lock_guard<std::mutex> hold(kept->lock);
            kept->last = *out;
        }];
    }
    bool dumped(GiProbeDump& out) const {
        std::lock_guard<std::mutex> hold(dumped_->lock);
        if (dumped_->last.valid) out = dumped_->last;
        return dumped_->last.valid;
    }
    static double clock() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

private:
    // a box's first probe along axis k for a camera at `at`, as a grid index
    double first(int box, double at, int k) const { return std::floor(at / settings_.spacing[box]) - settings_.counts[box][k] / 2; }

    struct GroundColumns {
        simd_float4 place = {0, 0, 0, 0};
        std::vector<float> heights;
    };
    struct Dumped {
        std::mutex lock;
        GiProbeDump last;
    };
    id<MTLDevice> device_ = nil;
    Renderer::GiSettings settings_;
    int boxProbes_ = 0, perRow_ = 1, rows_ = 1;
    id<MTLBuffer> states_[3];
    int now_ = -1;
    GroundColumns ground_[RT_GI_BOXES];
    uint32_t turn_ = 0;
    int cursor_ = 0, roomCursor_ = 0, freshLeft_ = 0, roomFreshLeft_ = 0, view_ = 0;
    std::shared_ptr<Dumped> dumped_ = std::make_shared<Dumped>();
};

}  // namespace engine

#endif
