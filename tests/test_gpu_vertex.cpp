// THE VERTEX THE GPU IS GIVEN (ADR-0096, 0806): Vulkan and Metal upload the same bytes (renderer/gpu_vertex.h). What is
// packed comes back as it went in, and a mesh the small vertex cannot hold keeps the full one.
#include "test_framework.h"

#include "../src/renderer/gpu_vertex.h"

#include <cmath>

using namespace engine;

namespace {
RenderMesh fan() {
    RenderMesh m;
    for (int i = 0; i < 200; ++i) {
        const double a = 0.7 * i, up = std::cos(0.031 * i);   // directions all over the sphere
        const double flat = std::sqrt(1 - up * up);
        const Vec3 n(Real(flat * std::cos(a)), Real(up), Real(flat * std::sin(a)));
        Vertex v(Vec3(Real(1000 + 0.01 * i), Real(-3.5), Real(7 * i)), n, Vec3(-n.z, n.x, n.y), 12.25f * i, -0.5f * i);
        v.color = Vec3(Real(i / 200.0), Real(0.085), Real(1));
        m.vertices.push_back(v);
        m.indices.push_back(static_cast<uint32_t>(i));
    }
    return m;
}
double worstOff(const RenderMesh& m, const PreparedMesh& p, bool packed) {
    constexpr double kDirection = 1e-4;   // (0.003 degrees is 5e-5)
    double worst = 0;
    for (std::size_t i = 0; i < m.vertices.size(); ++i) {
        const Vertex &a = m.vertices[i], b = unpackVertex(p.vertexBytes.data(), i, packed);
        CHECK((a.normal - b.normal).length() < kDirection);
        CHECK((a.tangent - b.tangent).length() < kDirection);
        CHECK(a.u == b.u && a.v == b.v);
        CHECK((a.position - b.position).length() < kDirection);
        worst = std::max({worst, double(std::fabs(a.color.x - b.color.x)), double(std::fabs(a.color.y - b.color.y)), double(std::fabs(a.color.z - b.color.z))});
    }
    return worst;
}
}  // namespace

TEST_CASE(gpu_vertex_the_standard_vertex_holds_a_mesh_in_32_bytes) {
    const RenderMesh m = fan();
    RenderMesh given = m;
    const PreparedMesh p = prepareVertices(std::move(given));
    CHECK(static_cast<VertexFit>(p.layout) == VertexFit::Packed);
    CHECK(p.vertexBytes.size() == m.vertices.size() * 32);
    CHECK(p.indices == m.indices);
    CHECK(worstOff(m, p, true) <= 0.5 / 255 + 1.0 / 65536);
}

TEST_CASE(gpu_vertex_a_mesh_it_cannot_hold_keeps_the_full_one) {
    RenderMesh bright = fan();
    bright.vertices[17].color = Vec3(4, 2, 1);
    RenderMesh data = fan();
    data.tangentIsData = true;
    for (const auto& [mesh, fit] : {std::pair<const RenderMesh&, VertexFit>{bright, VertexFit::FullHdrColor}, {data, VertexFit::FullTangentData}}) {
        RenderMesh given = mesh;
        const PreparedMesh p = prepareVertices(std::move(given));
        CHECK(static_cast<VertexFit>(p.layout) == fit);
        CHECK(p.vertexBytes.size() == mesh.vertices.size() * 56);
        CHECK(worstOff(mesh, p, false) < 1.0 / 65536);
    }
}
