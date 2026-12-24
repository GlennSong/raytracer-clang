#ifndef RAYTRACER_RENDERER_METAL_SCENE_CAPTURE_H
#define RAYTRACER_RENDERER_METAL_SCENE_CAPTURE_H

// THE SCENE CAPTURE (ADR-0656; the control channel's `scene_glb`): over some frames, every piece drawn inside a box, each
// instance once, then all of them baked into world space with the material they were drawn with. metal_renderer.mm hands
// it the frame's draws. Follows vulkan_renderer.cpp's collectSceneTakes and finishSceneCapture; a mesh here lies in
// memory the CPU can read, so only the sky's cube has to be copied back from the GPU.
//
// Objective-C++, for metal_renderer.mm alone.

#import <Metal/Metal.h>
#include "../renderer.h"
#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace engine {

class SceneCapturer {
public:
    // A vertex as uploadMesh lays it out: position, normal, tangent, uv, colour
    static constexpr size_t VERTEX_FLOATS = 14;
    struct Mesh {
        id<MTLBuffer> vertices, indices;
        uint32_t indexCount = 0;
        BoundingSphere bounds;
    };

    SceneLighting lights;   // as the last frame of it was lit

    bool running() const { return framesLeft_ > 0; }

    bool arm(const Vec3& a, const Vec3& b, int frames, std::function<void(SceneCapture&&)> done) {
        if (!done || running()) return false;
        lo_ = Vec3(std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z));
        hi_ = Vec3(std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z));
        framesLeft_ = std::max(1, frames);
        done_ = std::move(done);
        return true;
    }

    // One instance drawn this frame. `transform`'s bottom row is plain.
    void take(MeshHandle handle, const Mesh& mesh, const Mat4& transform, const RenderMaterial& material, bool terrain) {
        // the sea and grass; and what only casts a shadow (never seen: it would bury what it stands for)
        if (material.flags & (RenderMaterial::FLAG_CAMERA_GRID | RenderMaterial::FLAG_GRASS | RenderMaterial::FLAG_SHADOW_ONLY)) return;
        if (mesh.indexCount == 0 || !reachesIn(mesh.bounds, transform)) return;
        // once: the mesh and the matrix to the centimetre
        std::string seen;
        append(seen, handle);
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 4; ++c) append(seen, static_cast<int32_t>(std::lround(transform.m[r][c] * 100.0)));
        if (!seen_.insert(seen).second) return;

        std::string key;
        append(key, handle);
        for (const Vec3& v : {material.albedo, material.emission})
            for (const double x : {v.x, v.y, v.z}) append(key, static_cast<float>(x));
        for (const float x : {material.metallic, material.roughness, material.opacity}) append(key, x);
        append(key, material.flags);
        const auto [found, isNew] = takeOf_.try_emplace(key, takes_.size());
        if (isNew) takes_.push_back({mesh, material, terrain, {}});
        takes_[found->second].instances.push_back(transform);
    }

    // The frame's draws are all in: after the last frame, hand the box over. `sky` is the physical sky's cube, or nil.
    void frameDone(id<MTLDevice> device, id<MTLCommandQueue> queue, id<MTLTexture> sky, const Vec3& eye) {
        if (--framesLeft_ > 0) return;
        SceneCapture out;
        out.lo = lo_;
        out.hi = hi_;
        out.eye = eye;
        out.lighting = lights;
        for (const Take& t : takes_) out.pieces.push_back(bake(t));
        if (sky) readSky(device, queue, sky, out);
        const std::function<void(SceneCapture&&)> done = std::move(done_);
        done_ = nullptr;
        takes_.clear();
        takeOf_.clear();
        seen_.clear();
        done(std::move(out));
    }

private:
    struct Take {
        Mesh mesh;
        RenderMaterial material;
        bool terrain;
        std::vector<Mat4> instances;
    };
    int framesLeft_ = 0;
    Vec3 lo_, hi_;
    std::function<void(SceneCapture&&)> done_;
    std::vector<Take> takes_;
    std::unordered_map<std::string, size_t> takeOf_;   // the mesh and its material -> takes_ index
    std::unordered_set<std::string> seen_;             // the mesh and an instance's matrix

    template <typename T>
    static void append(std::string& key, const T& value) { key.append(reinterpret_cast<const char*>(&value), sizeof(value)); }

    bool reachesIn(const BoundingSphere& bounds, const Mat4& M) const {
        const Vec3 c = M.transformPoint(bounds.center);
        double scale2 = 0;
        for (int k = 0; k < 3; ++k)
            scale2 = std::max(scale2, M.m[0][k] * M.m[0][k] + M.m[1][k] * M.m[1][k] + M.m[2][k] * M.m[2][k]);
        const double r = bounds.radius * std::sqrt(scale2);
        return c.x + r >= lo_.x && c.x - r <= hi_.x && c.y + r >= lo_.y && c.y - r <= hi_.y && c.z + r >= lo_.z && c.z - r <= hi_.z;
    }

    static SceneCapture::Piece bake(const Take& t) {
        SceneCapture::Piece piece;
        piece.albedo = t.material.albedo;
        piece.emission = t.material.emission;
        piece.metallic = t.material.metallic;
        piece.roughness = t.material.roughness;
        piece.opacity = t.material.opacity;
        piece.surface = static_cast<uint32_t>(t.material.surface());
        piece.flags = t.material.flags;
        piece.textured = t.material.albedoMap.valid();
        piece.terrain = t.terrain;
        piece.instances = static_cast<int>(t.instances.size());

        const float* f = static_cast<const float*>([t.mesh.vertices contents]);
        const uint32_t* idx = static_cast<const uint32_t*>([t.mesh.indices contents]);
        const size_t count = [t.mesh.vertices length] / (VERTEX_FLOATS * sizeof(float));
        RenderMesh& w = piece.mesh;
        w.vertices.reserve(count * t.instances.size());
        w.indices.reserve(static_cast<size_t>(t.mesh.indexCount) * t.instances.size());
        for (const Mat4& M : t.instances) {
            const auto turn = [](const double a[3][3], const Vec3& v) {
                return Vec3(a[0][0] * v.x + a[0][1] * v.y + a[0][2] * v.z, a[1][0] * v.x + a[1][1] * v.y + a[1][2] * v.z,
                            a[2][0] * v.x + a[2][1] * v.y + a[2][2] * v.z);
            };
            double a[3][3], n[3][3];   // the matrix's turn and scale; its cofactors, which carry the normals
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c) a[r][c] = M.m[r][c];
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    n[r][c] = a[(r + 1) % 3][(c + 1) % 3] * a[(r + 2) % 3][(c + 2) % 3] -
                              a[(r + 1) % 3][(c + 2) % 3] * a[(r + 2) % 3][(c + 1) % 3];
            const uint32_t base = static_cast<uint32_t>(w.vertices.size());
            for (size_t i = 0; i < count; ++i) {
                const float* v = f + i * VERTEX_FLOATS;
                Vertex o;
                o.position = M.transformPoint(Vec3(v[0], v[1], v[2]));
                const Vec3 normal(v[3], v[4], v[5]), turned = turn(n, normal);
                o.normal = turned.length() > 1e-12 ? turned / turned.length() : normal;
                o.tangent = turn(a, t.terrain ? Vec3(1, 0, 0) : Vec3(v[6], v[7], v[8]));   // (the terrain's is a morph target)
                o.u = v[9];
                o.v = v[10];
                o.color = Vec3(v[11], v[12], v[13]);
                w.vertices.push_back(o);
            }
            for (uint32_t i = 0; i < t.mesh.indexCount; ++i) w.indices.push_back(base + idx[i]);
        }
        return piece;
    }

    static float fromHalf(uint16_t h) {
        const int exponent = (h >> 10) & 0x1F;
        const int fraction = h & 0x3FF;
        const float v = exponent == 0    ? std::ldexp(static_cast<float>(fraction), -24)
                        : exponent == 31 ? 0.0f
                                         : std::ldexp(static_cast<float>(fraction | 0x400), exponent - 25);
        return (h & 0x8000) ? -v : v;
    }

    static void readSky(id<MTLDevice> device, id<MTLCommandQueue> queue, id<MTLTexture> sky, SceneCapture& out) {
        const size_t side = [sky width], row = side * 8, face = row * side;   // (RGBA16F)
        id<MTLBuffer> host = [device newBufferWithLength:face * 6 options:MTLResourceStorageModeShared];
        id<MTLCommandBuffer> cmd = [queue commandBuffer];
        id<MTLBlitCommandEncoder> blit = [cmd blitCommandEncoder];
        for (NSUInteger k = 0; k < 6; ++k)
            [blit copyFromTexture:sky sourceSlice:k sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0)
                       sourceSize:MTLSizeMake(side, side, 1) toBuffer:host destinationOffset:k * face
           destinationBytesPerRow:row destinationBytesPerImage:face];
        [blit endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];
        const uint16_t* src = static_cast<const uint16_t*>([host contents]);
        out.skyCubeSize = static_cast<int>(side);
        out.skyCube.resize(side * side * 6 * 3);
        for (size_t p = 0; p < side * side * 6; ++p)
            for (size_t c = 0; c < 3; ++c) out.skyCube[p * 3 + c] = fromHalf(src[p * 4 + c]);
    }
};

}  // namespace engine

#endif  // RAYTRACER_RENDERER_METAL_SCENE_CAPTURE_H
