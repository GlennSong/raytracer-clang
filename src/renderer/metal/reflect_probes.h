#ifndef RAYTRACER_RENDERER_METAL_REFLECT_PROBES_H
#define RAYTRACER_RENDERER_METAL_REFLECT_PROBES_H

// THE REFLECTION PROBES' SIDE OF THE CPU (ADR-0372 to 0375, 0380): what each of a probe's six faces saw, the cubemaps lit
// from that, this frame's faces to draw, and whose turn it is to be lit again. The engine's ProbeSystem says where they
// stand and which faces are due. reflect_probes_relight.metal lights them, reflect_probes.metal reads them,
// metal_renderer.mm runs it (captureProbeFaces, relightProbes). Follows vulkan_renderer.cpp's recordProbeCaptures and
// recordProbeRelight; the faces are drawn mirrored to begin with, where Vulkan mirrors them as it stores them.
//
// Objective-C++, for metal_renderer.mm alone.

#import <Metal/Metal.h>
#include "../cube_faces.h"
#include "../probe_grid.h"
#include "../renderer.h"
#include "../../../shaders/metal/shader_types.h"
#include <algorithm>
#include <array>
#include <cstring>
#include <vector>

namespace engine {

template <typename Draw>
class ReflectProbeSet {
public:
    static constexpr NSUInteger SIDE = 64, MIPS = 5;
    static constexpr size_t FACES_A_FRAME = 3, RELIT_A_FRAME = 4;
    static_assert(ProbeGrid::kSize == RT_REFLECT_GRID, "the grid as the shader walks it");

    struct Face {
        int probe = 0, face = 0;
        Vec3 eye;
        std::vector<Draw> draws;
    };
    id<MTLTexture> seen[3], faceDepth;     // paint and metal, normal and roughness, glow and distance: six layers a probe
    id<MTLTexture> light, levels[MIPS];    // a cube a probe, a rougher level each; `levels` the same, to write
    id<MTLTexture> sharpest;               // ...and its first level alone, to blur the others from
    id<MTLBuffer> instances[3];            // the faces' (a frame's each)

    // False: no room for them
    bool make(id<MTLDevice> device) {
        if (light) return true;
        const auto texture = [&](MTLTextureType type, MTLPixelFormat format, NSUInteger layers, NSUInteger mips, MTLTextureUsage usage) {
            MTLTextureDescriptor* t = [[MTLTextureDescriptor alloc] init];
            t.textureType = type;
            t.pixelFormat = format;
            t.width = t.height = SIDE;
            t.arrayLength = layers;
            t.mipmapLevelCount = mips;
            t.usage = usage;
            t.storageMode = MTLStorageModePrivate;
            return [device newTextureWithDescriptor:t];
        };
        constexpr MTLPixelFormat HALF = MTLPixelFormatRGBA16Float;
        for (id<MTLTexture> __strong& t : seen)
            t = texture(MTLTextureType2DArray, HALF, RT_REFLECT_PROBES * 6, 1, MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
        faceDepth = texture(MTLTextureType2D, MTLPixelFormatDepth32Float, 1, 1, MTLTextureUsageRenderTarget);
        light = texture(MTLTextureTypeCubeArray, HALF, RT_REFLECT_PROBES, MIPS,
                        MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite | MTLTextureUsagePixelFormatView);
        const NSRange all = NSMakeRange(0, RT_REFLECT_PROBES * 6);
        for (NSUInteger m = 0; m < MIPS; ++m)
            levels[m] = [light newTextureViewWithPixelFormat:HALF textureType:MTLTextureType2DArray levels:NSMakeRange(m, 1) slices:all];
        sharpest = [light newTextureViewWithPixelFormat:HALF textureType:MTLTextureTypeCubeArray levels:NSMakeRange(0, 1) slices:all];
        if (seen[0] && seen[1] && seen[2] && faceDepth && light && sharpest) return true;
        light = nil;
        return false;
    }

    // The engine's slots. One that has moved is another probe: nothing it saw or was lit by holds.
    void set(const std::vector<ReflectionProbe>& probes) {
        const size_t n = std::min<size_t>(probes.size(), RT_REFLECT_PROBES);
        for (size_t i = 0; i < RT_REFLECT_PROBES; ++i)
            if (i >= n || i >= probes_.size() || (probes_[i].position - probes[i].position).lengthSquared() >= 1e-6) {
                drawn_[i] = 0;
                lit_[i] = false;
            }
        probes_.assign(probes.begin(), probes.begin() + static_cast<std::ptrdiff_t>(n));
        buildProbeGrid(probes_, grid_);
    }

    // The draws from here to endFace are one face's. (Past the frame's room for them they are dropped.)
    void beginFace(uint32_t probe, int face, const Vec3& eye) {
        open_ = true;
        if (used_ >= FACES_A_FRAME || probe >= RT_REFLECT_PROBES) { into_ = nullptr; return; }
        into_ = &faces_[used_++];
        into_->probe = static_cast<int>(probe);
        into_->face = face % 6;
        into_->eye = eye;
        into_->draws.clear();
    }
    void endFace() { open_ = false; into_ = nullptr; }
    bool open() const { return open_; }
    void add(const Draw& d) { if (into_) into_->draws.push_back(d); }

    // This frame's faces, for drawing; then they are done with
    std::vector<Face*> takeFaces() {
        std::vector<Face*> taken;
        for (size_t i = 0; i < used_; ++i) {
            taken.push_back(&faces_[i]);
            drawn_[static_cast<size_t>(faces_[i].probe)] |= static_cast<uint8_t>(1u << faces_[i].face);
        }
        used_ = 0;
        return taken;
    }

    // Whose turn it is to be lit: round those whose six faces have all been seen
    std::vector<int> takeTurns() {
        std::vector<int> turns;
        const size_t n = probes_.size();
        size_t walked = 0;
        for (; walked < n && turns.size() < RELIT_A_FRAME; ++walked) {
            const size_t i = (cursor_ + walked) % n;
            if (drawn_[i] != 0x3F) continue;
            turns.push_back(static_cast<int>(i));
            lit_[i] = true;
        }
        cursor_ = n ? (cursor_ + std::max<size_t>(walked, 1)) % n : 0;
        return turns;
    }
    const ReflectionProbe& probe(int i) const { return probes_[static_cast<size_t>(i)]; }

    // What the shaders are told, in this frame's buffer; `use` false: that there are none
    id<MTLBuffer> state(id<MTLDevice> device, int frame, bool use) {
        id<MTLBuffer> __strong& b = states_[frame];
        if (!b) b = [device newBufferWithLength:sizeof(ReflectProbes) options:MTLResourceStorageModeShared];
        auto& s = *static_cast<ReflectProbes*>(b.contents);
        s.grid = simd_make_float4(use && light ? static_cast<float>(probes_.size()) : 0.0f, grid_.originX, grid_.originZ, grid_.cell);
        if (s.grid.x < 0.5f) return b;
        const auto f4 = [](const Vec3& v, float w) {
            return simd_make_float4(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z), w);
        };
        for (size_t i = 0; i < probes_.size(); ++i)
            s.probes[i] = {f4(probes_[i].position, lit_[i] ? 1.0f : 0.0f), f4(probes_[i].boxMin, 0.0f), f4(probes_[i].boxMax, 0.0f)};
        std::memcpy(s.cells, grid_.cells.data(), sizeof(s.cells));
        return b;
    }

private:
    std::vector<ReflectionProbe> probes_;
    ProbeGrid grid_;
    std::array<uint8_t, RT_REFLECT_PROBES> drawn_{};   // a bit a face, since it was placed
    std::array<bool, RT_REFLECT_PROBES> lit_{};
    size_t cursor_ = 0;
    std::array<Face, FACES_A_FRAME> faces_;
    size_t used_ = 0;
    bool open_ = false;
    Face* into_ = nullptr;
    id<MTLBuffer> states_[3];
};

}  // namespace engine

#endif
