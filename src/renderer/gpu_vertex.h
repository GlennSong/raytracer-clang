#ifndef RAYTRACER_RENDERER_GPU_VERTEX_H
#define RAYTRACER_RENDERER_GPU_VERTEX_H

// A MESH'S VERTICES AS THE GPU HOLDS THEM (ADR-0096), for Vulkan and Metal alike. Vulkan reads them through its pipelines'
// vertex input, Metal's vertex stages and both renderers' ray hits by hand (shaders/metal/common.metal's vertexAt).
#include "../engine/vertex_pack.h"
#include "mesh_clusters.h"
#include "renderer.h"

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>

namespace engine {

// Packed float vertex uploaded to the GPU. The engine Vertex uses Real (double)
// Vec3s; the GPU wants tightly packed floats, so uploadMesh converts.
struct GpuVertex {
    float position[3];
    float normal[3];
    float tangent[3];
    float texcoord[2];
    float color[3];
};

// THE STANDARD VERTEX (ADR-0096): 32 bytes where GpuVertex is 56. Position stays float
// (a metre-scale city at kilometres from its origin needs it); the normal and tangent are
// unit vectors, so two snorm16 octahedral components each hold them to ~0.003 deg; the UV
// stays float (world-planar and station UVs run to thousands); the tint is an 8-bit
// colour in [0, 1]. uploadMesh() picks it per mesh from the data -- a mesh that does not
// fit (a tint above 1, a tangent slot that carries data: terrain's morph target) keeps
// GpuVertex, the FULL layout, and draws through the full twin of the same pipeline.
struct GpuVertexPacked {
    float position[3];
    int16_t normal[2];    // octahedral, snorm16
    int16_t tangent[2];   // octahedral, snorm16
    float texcoord[2];
    uint8_t color[4];     // unorm8; alpha unused
};
static_assert(sizeof(GpuVertexPacked) == 32, "the standard vertex is 32 bytes");

// Which layout a mesh can take. Full when its tangent slot carries data (the mesh says so:
// RenderMesh::tangentIsData) or a tint leaves [0, 1] (8 bits would clamp it). A tangent of
// any other length is a direction -- generators emit raw edge vectors, and the shaders
// normalise -- so packing it as a unit vector loses nothing.
enum class VertexFit { Packed, FullHdrColor, FullTangentData };
inline VertexFit vertexFitFor(const RenderMesh& mesh) {
    if (mesh.tangentIsData) return VertexFit::FullTangentData;
    for (const Vertex& v : mesh.vertices) {
        const Vec3& c = v.color;
        if (c.x < 0 || c.y < 0 || c.z < 0 || c.x > 1.0001 || c.y > 1.0001 || c.z > 1.0001) return VertexFit::FullHdrColor;
    }
    return VertexFit::Packed;
}

// The mesh's vertices in the layout it fits, as bytes (ADR-0096). Reads only the mesh, so it
// runs on any thread: prepareMesh calls it from a residency worker, uploadMesh in place.
// RT_VERTEX_FULL=1 keeps every mesh full, for A/B comparisons.
inline VertexFit packVertices(const RenderMesh& mesh, std::vector<uint8_t>& out) {
    static const bool forceFull = std::getenv("RT_VERTEX_FULL") != nullptr;
    const VertexFit fit = forceFull ? VertexFit::FullHdrColor : vertexFitFor(mesh);
    const std::size_t n = mesh.vertices.size();
    if (fit == VertexFit::Packed) {
        out.resize(n * sizeof(GpuVertexPacked));
        auto* gv = reinterpret_cast<GpuVertexPacked*>(out.data());
        for (std::size_t i = 0; i < n; ++i) {
            const Vertex& v = mesh.vertices[i];
            GpuVertexPacked& g = gv[i];
            g.position[0] = static_cast<float>(v.position.x);
            g.position[1] = static_cast<float>(v.position.y);
            g.position[2] = static_cast<float>(v.position.z);
            octEncode(v.normal.x, v.normal.y, v.normal.z, g.normal);
            octEncode(v.tangent.x, v.tangent.y, v.tangent.z, g.tangent);
            g.texcoord[0] = v.u;
            g.texcoord[1] = v.v;
            g.color[0] = unorm8(v.color.x);
            g.color[1] = unorm8(v.color.y);
            g.color[2] = unorm8(v.color.z);
            g.color[3] = 255;
        }
    } else {
        out.resize(n * sizeof(GpuVertex));
        auto* gv = reinterpret_cast<GpuVertex*>(out.data());
        for (std::size_t i = 0; i < n; ++i) {
            const Vertex& v = mesh.vertices[i];
            GpuVertex& g = gv[i];
            g.position[0] = static_cast<float>(v.position.x);
            g.position[1] = static_cast<float>(v.position.y);
            g.position[2] = static_cast<float>(v.position.z);
            g.normal[0] = static_cast<float>(v.normal.x);
            g.normal[1] = static_cast<float>(v.normal.y);
            g.normal[2] = static_cast<float>(v.normal.z);
            g.tangent[0] = static_cast<float>(v.tangent.x);
            g.tangent[1] = static_cast<float>(v.tangent.y);
            g.tangent[2] = static_cast<float>(v.tangent.z);
            g.texcoord[0] = v.u;
            g.texcoord[1] = v.v;
            g.color[0] = static_cast<float>(v.color.x);
            g.color[1] = static_cast<float>(v.color.y);
            g.color[2] = static_cast<float>(v.color.z);
        }
    }
    return fit;
}

// A vertex back as the engine holds it, for what reads a mesh back (the scene capture)
inline Vertex unpackVertex(const uint8_t* bytes, std::size_t i, bool packed) {
    Vertex v;
    if (packed) {
        GpuVertexPacked p;
        std::memcpy(&p, bytes + i * sizeof(p), sizeof(p));
        v.position = Vec3(p.position[0], p.position[1], p.position[2]);
        double x, y, z;
        octDecode(p.normal, x, y, z);
        v.normal = Vec3(x, y, z);
        octDecode(p.tangent, x, y, z);
        v.tangent = Vec3(x, y, z);
        v.u = p.texcoord[0];
        v.v = p.texcoord[1];
        v.color = Vec3(p.color[0] / 255.0, p.color[1] / 255.0, p.color[2] / 255.0);
    } else {
        GpuVertex f;
        std::memcpy(&f, bytes + i * sizeof(f), sizeof(f));
        v.position = Vec3(f.position[0], f.position[1], f.position[2]);
        v.normal = Vec3(f.normal[0], f.normal[1], f.normal[2]);
        v.tangent = Vec3(f.tangent[0], f.tangent[1], f.tangent[2]);
        v.u = f.texcoord[0];
        v.v = f.texcoord[1];
        v.color = Vec3(f.color[0], f.color[1], f.color[2]);
    }
    return v;
}

// Renderer::prepareMesh, for both: no device calls, so it runs on any thread
inline PreparedMesh prepareVertices(RenderMesh&& mesh) {
    PreparedMesh p;
    p.bounds = computeBoundingSphere(mesh.vertices.data(), mesh.vertices.size());
    p.vertexCount = mesh.vertices.size();
    p.indexCount = mesh.indices.size();
    if (!mesh.vertices.empty() && !mesh.indices.empty()) p.layout = static_cast<uint32_t>(packVertices(mesh, p.vertexBytes));
    p.clusters = clusterMesh(mesh.vertices, mesh.indices);
    p.indices = std::move(mesh.indices);
    return p;
}

}  // namespace engine

#endif
