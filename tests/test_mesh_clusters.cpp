// A big mesh in compact pieces (renderer/mesh_clusters.h, ADR-0807): the same triangles, each in one group, and a view or a
// shadow map that leaves a group out leaves out nothing it could have drawn.
#include "test_framework.h"
#include "../src/renderer/mesh_clusters.h"

#include <algorithm>
#include <array>
#include <vector>

using namespace engine;

namespace {
// A square sheet of `side` x `side` quads, a metre each, rolling gently
void sheet(int side, std::vector<Vertex>& vertices, std::vector<uint32_t>& indices) {
    const uint32_t row = static_cast<uint32_t>(side + 1);
    for (int z = 0; z <= side; ++z)
        for (int x = 0; x <= side; ++x) {
            Vertex v;
            v.position = Vec3(x, (x * 7 + z * 3) % 5, z);
            vertices.push_back(v);
        }
    for (uint32_t z = 0; z < static_cast<uint32_t>(side); ++z)
        for (uint32_t x = 0; x < static_cast<uint32_t>(side); ++x) {
            const uint32_t a = z * row + x;
            for (const uint32_t i : {a, a + 1, a + row, a + 1, a + row + 1, a + row}) indices.push_back(i);
        }
}
std::vector<std::array<uint32_t, 3>> trianglesOf(const std::vector<uint32_t>& indices) {
    std::vector<std::array<uint32_t, 3>> out;
    for (std::size_t i = 0; i + 2 < indices.size(); i += 3) out.push_back({indices[i], indices[i + 1], indices[i + 2]});
    std::sort(out.begin(), out.end());
    return out;
}
}  // namespace

TEST_CASE(a_big_mesh_in_groups_is_the_same_mesh) {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    sheet(80, vertices, indices);
    const std::vector<std::array<uint32_t, 3>> before = trianglesOf(indices);
    const std::vector<MeshCluster> groups = clusterMesh(vertices, indices);
    CHECK(groups.size() >= before.size() / kClusterTris);
    CHECK(trianglesOf(indices) == before);   // (every triangle, once, wound as it was)
    uint32_t next = 0;
    double widest = 0;
    for (const MeshCluster& g : groups) {
        CHECK(g.firstIndex == next);
        CHECK(g.indexCount > 0 && g.indexCount <= 3 * kClusterTris);
        next += g.indexCount;
        widest = std::max(widest, std::max(g.boxMax.x - g.boxMin.x, g.boxMax.z - g.boxMin.z));
        int outside = 0;
        for (uint32_t i = g.firstIndex; i < g.firstIndex + g.indexCount; ++i) {
            const Vec3& p = vertices[indices[i]].position;
            outside += p.x < g.boxMin.x || p.x > g.boxMax.x || p.y < g.boxMin.y || p.y > g.boxMax.y || p.z < g.boxMin.z || p.z > g.boxMax.z;
        }
        CHECK(outside == 0);
    }
    CHECK(next == indices.size());
    CHECK(widest < 45.0);   // (compact: the sheet is 80 m)

    std::vector<Vertex> few;
    std::vector<uint32_t> fewIndices;
    sheet(10, few, fewIndices);
    const std::vector<uint32_t> asTheyWere = fewIndices;
    CHECK(clusterMesh(few, fewIndices).empty());
    CHECK(fewIndices == asTheyWere);
}

TEST_CASE(a_view_leaves_out_no_group_it_could_see) {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    sheet(80, vertices, indices);
    const std::vector<MeshCluster> groups = clusterMesh(vertices, indices);
    int leftOut = 0, wrong = 0;
    for (int turn = 0; turn < 24; ++turn) {
        const double a = turn * PI / 12.0;
        const Vec3 eye(40.0 + 3.0 * turn, 6.0, 40.0);
        const Mat4 clip = Mat4::perspective(degreesToRadians(60.0), 1.6, 0.1, 5000.0) *
                          Mat4::lookAt(eye, eye + Vec3(std::cos(a), -0.2, std::sin(a)), Vec3(0, 1, 0));
        std::vector<IndexRun> runs;
        uint32_t kept = 0;
        const uint32_t drawn = clusterRuns(groups, [&](const MeshCluster& g) { return boxMayShow(clip, g.boxMin, g.boxMax); }, runs);
        for (const IndexRun& r : runs) kept += r.indexCount;
        CHECK(kept == drawn);
        for (std::size_t k = 1; k < runs.size(); ++k) CHECK(runs[k].firstIndex > runs[k - 1].firstIndex + runs[k - 1].indexCount);
        for (const MeshCluster& g : groups) {
            if (boxMayShow(clip, g.boxMin, g.boxMax)) continue;
            ++leftOut;
            for (uint32_t i = g.firstIndex; i < g.firstIndex + g.indexCount; ++i) {   // (none of its corners is in the picture)
                const Vec3& p = vertices[indices[i]].position;
                const auto row = [&](int r) { return clip.m[r][0] * p.x + clip.m[r][1] * p.y + clip.m[r][2] * p.z + clip.m[r][3]; };
                wrong += row(3) > 0 && std::abs(row(0)) <= row(3) && std::abs(row(1)) <= row(3);
            }
        }
    }
    CHECK(leftOut > 24);
    CHECK(wrong == 0);
}
