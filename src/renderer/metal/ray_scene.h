#ifndef RAYTRACER_RENDERER_METAL_RAY_SCENE_H
#define RAYTRACER_RENDERER_METAL_RAY_SCENE_H

// THE NEAR SCENE, FOR RAYS (ADR-0376), as shaders/metal's ray kernels trace it: the meshes near the camera, each with an
// acceleration structure of its own (built once, from the mesh's own buffers), under one top level that places them.
// Vulkan's is vulkan/rt_scene.h, and the rules are the same: a hard memory budget, nearest first -- a mesh that does not
// fit is left out of the rays -- with the builds spread over frames and what nothing has used for a while let go.
// What differs: the still half of the scene keeps its place in the list from frame to frame, and the top level is built
// again only when something in it moved, came or went. Command buffers keep what they use alive, so nothing is retired.
//
// Objective-C++, for metal_renderer.mm alone.

#import <Metal/Metal.h>
#include "../renderer.h"
#include "../../../shaders/metal/shader_types.h"
#include <algorithm>
#include <cstring>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace engine {

class RayScene {
public:
    // The ray mask bits an instance answers to (ADR-0648, 0667; rt_hit.glsl's RT_MASK_*)
    static constexpr uint32_t SOLID = 0x01, GLASS = 0x02, CUTOUT = 0x04;
    struct Instance {
        MeshHandle mesh;
        uint32_t mask = SOLID;
        bool frontOnly = false;   // FLAG_FRONT_ONLY: not there from behind, for a ray as for the eye
        float rows[12] = {};      // its transform, 3 x 4, row by row
        RaySurface surface = {};  // what a hit on it is shaded from (its mesh's two addresses are filled in here)
        id<MTLTexture> pictures[3] = {};   // the ones `surface` names, kept while it may be hit
    };
    struct Mesh {
        id<MTLBuffer> vertices, indices;
        uint32_t indexCount = 0;
        uint32_t vertexFloats = 0;   // a vertex's length (common.metal's vertexAt)
        uint64_t shape = 0;          // of a mesh whose points move (ADR-0821): another number, another shape. 0: they do not
    };
    using MeshOf = std::function<bool(MeshHandle, Mesh&)>;
    using Pass = std::function<id<MTLAccelerationStructureCommandEncoder>()>;   // opens one in the frame's commands

    void init(id<MTLDevice> device, size_t budget) {
        device_ = device;
        budget_ = budget;
    }
    bool ready() const { return device_ != nil; }

    // The two halves, each nearest first. Movers come first in the top level.
    void setStill(std::vector<Instance> still) {
        still_ = std::move(still);
        stillPlaced_ = false;
    }
    void setMovers(std::vector<Instance> movers) {
        moversChanged_ = moversChanged_ || !movers.empty() || !movers_.empty();
        movers_ = std::move(movers);
    }
    void forget(MeshHandle mesh) {
        const auto it = slotOf_.find(keyOf(mesh));
        if (it != slotOf_.end()) release(it);
    }

    // This frame's builds into its commands. `ring`: which of the instance buffers the GPU is done with.
    void record(const Pass& pass, int ring, uint64_t frame, const MeshOf& meshOf) {
        stats.built = 0;
        if (!device_) return;
        for (auto it = slotOf_.begin(); it != slotOf_.end();) {
            const auto next = std::next(it);
            if (slots_[it->second].lastUsed + RETIRE_AFTER < frame) release(it);
            it = next;
        }
        std::vector<Build> builds;
        refits_.clear();
        size_t scratch = 0;
        uint64_t triangles = 0;
        const auto place = [&](const Instance& in, std::vector<Row>& rows, std::vector<RaySurface>& surfaces, Pictures& pictures) {   // false: it waits, or does not fit
            const int slot = slotFor(in.mesh, frame, meshOf, builds, scratch, triangles);
            if (slot < 0) return false;
            Row row = {};
            for (int c = 0; c < 4; ++c)
                for (int r = 0; r < 3; ++r) row.transformationMatrix.columns[c].elements[r] = in.rows[r * 4 + c];
            // Every triangle has two sides, but for a front-only pane's: the kernels cull backs, and only those heed it.
            // (a mirrored copy winds the other way)
            const float* m = in.rows;
            const float det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8]);
            row.options = !in.frontOnly ? MTLAccelerationStructureInstanceOptionDisableTriangleCulling
                          : det < 0.0f  ? MTLAccelerationStructureInstanceOptionTriangleFrontFacingWindingCounterClockwise
                                        : MTLAccelerationStructureInstanceOptionNone;
            row.mask = in.mask;
            row.accelerationStructureIndex = static_cast<uint32_t>(slot);
            rows.push_back(row);
            surfaces.push_back(in.surface);
            surfaces.back().vertices = slots_[slot].vertices.gpuAddress;
            surfaces.back().indices = slots_[slot].indices.gpuAddress;
            surfaces.back().vertexFloats = slots_[slot].vertexFloats;
            for (id<MTLTexture> p : in.pictures) pictures.add(p);
            return true;
        };
        moverRows_.clear();
        moverSurfaces_.clear();
        moverPictures_.clear();
        stats.leftOut = 0;
        for (const Instance& in : movers_) stats.leftOut += !place(in, moverRows_, moverSurfaces_, moverPictures_);
        const bool stillAgain = !stillPlaced_;
        if (stillAgain) {
            stillRows_.clear();
            stillSurfaces_.clear();
            stillPictures_.clear();
            stillLeftOut_ = 0;
            for (const Instance& in : still_) stillLeftOut_ += !place(in, stillRows_, stillSurfaces_, stillPictures_);
            stillPlaced_ = stillLeftOut_ == 0 || builds.empty();   // (some wait their turn: again next frame)
        } else {
            for (const Row& row : stillRows_) slots_[row.accelerationStructureIndex].lastUsed = frame;
        }
        stats.leftOut += stillLeftOut_;

        if (!builds.empty() || !refits_.empty()) {
            if (scratch_.length < scratch) scratch_ = [device_ newBufferWithLength:scratch options:MTLResourceStorageModePrivate];
            id<MTLAccelerationStructureCommandEncoder> enc = pass();
            for (const Build& b : builds)
                [enc buildAccelerationStructure:slots_[b.slot].structure descriptor:b.what scratchBuffer:scratch_ scratchBufferOffset:b.scratchAt];
            // (onto itself, by name: with a destination of nil this did nothing, and a mirror kept her first pose)
            for (const Build& b : refits_)
                [enc refitAccelerationStructure:slots_[b.slot].structure descriptor:b.what destination:slots_[b.slot].structure scratchBuffer:scratch_ scratchBufferOffset:b.scratchAt];
            [enc endEncoding];
            stats.built = static_cast<uint32_t>(builds.size());
        }
        stats.refitted = static_cast<uint32_t>(refits_.size());
        stats.structures = static_cast<uint32_t>(slotOf_.size());
        stats.bytes = used_ + scratch_.length + topScratch_.length + top_.size;
        if (builds.empty() && refits_.empty() && !stillAgain && !moversChanged_ && !slotsChanged_) return;   // as it was
        moversChanged_ = slotsChanged_ = false;
        buildTop(pass, ring);
    }

    bool hasTop() const { return top_ != nil && stats.instances > 0; }

    // For a compute pass that traces it, at `index`
    void bind(id<MTLComputeCommandEncoder> enc, NSUInteger index) const {
        [enc setAccelerationStructure:top_ atBufferIndex:index];
        for (const Slot& s : slots_)
            if (s.structure) [enc useResource:s.structure usage:MTLResourceUsageRead];
    }
    // ...and that shades what it hits: the instances' surfaces, at `index`, and the meshes and pictures they name
    void bindSurfaces(id<MTLComputeCommandEncoder> enc, NSUInteger index) const {
        [enc setBuffer:surfaces_[surfacesNow_] offset:0 atIndex:index];
        std::vector<id<MTLResource>> read;
        read.reserve(slots_.size() * 2);
        for (const Slot& s : slots_) {
            if (!s.structure) continue;
            read.push_back(s.vertices);
            read.push_back(s.indices);
        }
        read.insert(read.end(), stillPictures_.each.begin(), stillPictures_.each.end());
        read.insert(read.end(), moverPictures_.each.begin(), moverPictures_.each.end());
        if (!read.empty()) [enc useResources:read.data() count:read.size() usage:MTLResourceUsageRead];
    }

    struct Stats {
        uint32_t instances = 0, leftOut = 0;   // in the top level; near, but over the budget or waiting to be built
        uint32_t structures = 0, built = 0, refitted = 0;   // held; made this frame, and stretched to a new shape
        size_t bytes = 0;
    } stats;
    size_t budget() const { return budget_; }

private:
    using Row = MTLAccelerationStructureUserIDInstanceDescriptor;
    static constexpr uint64_t RETIRE_AFTER = 300;               // frames unused
    static constexpr uint64_t TRIANGLES_A_FRAME = 600000;       // built, at most (one mesh always goes)
    static constexpr int RING = 3;
    struct Slot {
        id<MTLAccelerationStructure> structure;
        uint64_t lastUsed = 0;
        id<MTLBuffer> vertices, indices;
        uint32_t vertexFloats = 0;
        // Of a mesh whose points move: the shape it was last fitted to, and what fits it to the next. A refit keeps which
        // triangles stand together and moves their boxes, for about a tenth of what building it again costs.
        uint64_t shape = 0;
        MTLPrimitiveAccelerationStructureDescriptor* what = nil;
        size_t refitScratch = 0;
    };
    struct Pictures {   // each once
        std::vector<id<MTLTexture>> each;
        std::unordered_set<const void*> known;
        void add(id<MTLTexture> p) {
            if (p && known.insert((__bridge const void*)p).second) each.push_back(p);
        }
        void clear() {
            each.clear();
            known.clear();
        }
    };
    struct Build {
        int slot;
        MTLPrimitiveAccelerationStructureDescriptor* what;
        size_t scratchAt;
    };
    static uint64_t keyOf(MeshHandle m) { return (static_cast<uint64_t>(m.generation) << 32) | m.index; }

    // The mesh's structure, asked for now if it has none yet and the budgets allow; -1: not this frame
    int slotFor(MeshHandle mesh, uint64_t frame, const MeshOf& meshOf, std::vector<Build>& builds, size_t& scratch, uint64_t& triangles) {
        const auto found = slotOf_.find(keyOf(mesh));
        Mesh m;
        if (found != slotOf_.end()) {
            Slot& slot = slots_[found->second];
            slot.lastUsed = frame;
            if (slot.shape != 0 && meshOf(mesh, m) && m.shape != slot.shape) {
                slot.shape = m.shape;
                refits_.push_back({found->second, slot.what, scratch});
                scratch += (slot.refitScratch + 255) & ~static_cast<size_t>(255);
            }
            return found->second;
        }
        if (!meshOf(mesh, m) || m.indexCount < 3) return -1;
        const uint32_t count = m.indexCount / 3;
        if (!builds.empty() && triangles + count > TRIANGLES_A_FRAME) return -1;
        MTLAccelerationStructureTriangleGeometryDescriptor* geometry = [MTLAccelerationStructureTriangleGeometryDescriptor descriptor];
        geometry.vertexBuffer = m.vertices;
        geometry.vertexStride = m.vertexFloats * sizeof(float);   // (the position is the vertex's first three floats)
        geometry.indexBuffer = m.indices;
        geometry.indexType = MTLIndexTypeUInt32;
        geometry.triangleCount = count;
        geometry.opaque = YES;
        MTLPrimitiveAccelerationStructureDescriptor* what = [MTLPrimitiveAccelerationStructureDescriptor descriptor];
        what.geometryDescriptors = @[ geometry ];
        if (m.shape != 0) what.usage = MTLAccelerationStructureUsageRefit;
        const MTLAccelerationStructureSizes sizes = [device_ accelerationStructureSizesWithDescriptor:what];
        if (used_ + sizes.accelerationStructureSize + scratch + sizes.buildScratchBufferSize + top_.size + topScratch_.length > budget_) return -1;
        id<MTLAccelerationStructure> made = [device_ newAccelerationStructureWithSize:sizes.accelerationStructureSize];
        if (!made) return -1;
        int slot = 0;
        while (slot < static_cast<int>(slots_.size()) && slots_[slot].structure) ++slot;
        if (slot == static_cast<int>(slots_.size())) slots_.emplace_back();
        slots_[slot] = {made, frame, m.vertices, m.indices, m.vertexFloats, m.shape, m.shape != 0 ? what : nil, sizes.refitScratchBufferSize};
        slotOf_[keyOf(mesh)] = slot;
        used_ += made.size;
        triangles += count;
        builds.push_back({slot, what, scratch});
        scratch += (sizes.buildScratchBufferSize + 255) & ~static_cast<size_t>(255);
        slotsChanged_ = true;
        return slot;
    }

    void release(std::unordered_map<uint64_t, int>::iterator it) {
        used_ -= slots_[it->second].structure.size;
        slots_[it->second] = {};
        slotOf_.erase(it);
        slotsChanged_ = true;
        stillPlaced_ = false;   // (it may have been one of theirs)
    }

    void buildTop(const Pass& pass, int ring) {
        const size_t count = moverRows_.size() + stillRows_.size();
        stats.instances = static_cast<uint32_t>(count);
        if (count == 0) return;
        id<MTLBuffer> __strong& rows = rows_[ring % RING];
        if (rows.length < count * sizeof(Row))
            rows = [device_ newBufferWithLength:count * 3 / 2 * sizeof(Row) options:MTLResourceStorageModeShared];
        Row* to = static_cast<Row*>(rows.contents);
        std::memcpy(to, moverRows_.data(), moverRows_.size() * sizeof(Row));
        std::memcpy(to + moverRows_.size(), stillRows_.data(), stillRows_.size() * sizeof(Row));
        for (size_t i = 0; i < count; ++i) to[i].userID = static_cast<uint32_t>(i);
        // (read until the top is built again, which may be many frames on: so a ring of their own, a place longer)
        surfacesNow_ = (surfacesNow_ + 1) % (RING + 1);
        id<MTLBuffer> __strong& surfaces = surfaces_[surfacesNow_];
        if (surfaces.length < count * sizeof(RaySurface))
            surfaces = [device_ newBufferWithLength:count * 3 / 2 * sizeof(RaySurface) options:MTLResourceStorageModeShared];
        RaySurface* put = static_cast<RaySurface*>(surfaces.contents);
        std::memcpy(put, moverSurfaces_.data(), moverSurfaces_.size() * sizeof(RaySurface));
        std::memcpy(put + moverSurfaces_.size(), stillSurfaces_.data(), stillSurfaces_.size() * sizeof(RaySurface));

        // (a list has no holes: an empty slot, which no row names, repeats another's)
        id<MTLAccelerationStructure> any = nil;
        for (const Slot& s : slots_) any = any ?: s.structure;
        NSMutableArray<id<MTLAccelerationStructure>>* list = [NSMutableArray arrayWithCapacity:slots_.size()];
        for (const Slot& s : slots_) [list addObject:(s.structure ?: any)];
        MTLInstanceAccelerationStructureDescriptor* what = [MTLInstanceAccelerationStructureDescriptor descriptor];
        what.instancedAccelerationStructures = list;
        what.instanceCount = count;
        what.instanceDescriptorBuffer = rows;
        what.instanceDescriptorType = MTLAccelerationStructureInstanceDescriptorTypeUserID;
        what.instanceDescriptorStride = sizeof(Row);
        const MTLAccelerationStructureSizes sizes = [device_ accelerationStructureSizesWithDescriptor:what];
        if (top_.size < sizes.accelerationStructureSize)
            top_ = [device_ newAccelerationStructureWithSize:sizes.accelerationStructureSize * 3 / 2];
        if (topScratch_.length < sizes.buildScratchBufferSize)
            topScratch_ = [device_ newBufferWithLength:sizes.buildScratchBufferSize * 3 / 2 options:MTLResourceStorageModePrivate];
        id<MTLAccelerationStructureCommandEncoder> enc = pass();
        [enc buildAccelerationStructure:top_ descriptor:what scratchBuffer:topScratch_ scratchBufferOffset:0];
        [enc endEncoding];
    }

    id<MTLDevice> device_ = nil;
    size_t budget_ = 0, used_ = 0;
    std::vector<Instance> still_, movers_;
    std::vector<Row> stillRows_, moverRows_;
    std::vector<RaySurface> stillSurfaces_, moverSurfaces_;   // in step with them
    Pictures stillPictures_, moverPictures_;                  // what those name
    bool stillPlaced_ = false, moversChanged_ = false, slotsChanged_ = false;
    uint32_t stillLeftOut_ = 0;
    std::vector<Build> refits_;                    // this frame's
    std::vector<Slot> slots_;                      // a row names its structure by its place here
    std::unordered_map<uint64_t, int> slotOf_;     // by mesh
    id<MTLBuffer> scratch_, topScratch_, rows_[RING], surfaces_[RING + 1];
    int surfacesNow_ = 0;
    id<MTLAccelerationStructure> top_;
};

}  // namespace engine

#endif
