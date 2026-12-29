#ifndef RAYTRACER_RENDERER_MESH_CLUSTERS_H
#define RAYTRACER_RENDERER_MESH_CLUSTERS_H

// A BIG MESH IN COMPACT PIECES (ADR-0807): its triangles put in order of where they stand and cut into groups, each with its
// own box, so a pass draws only the groups it can see. A city's buildings come as a few meshes hundreds of metres across;
// whole, each was drawn into every shadow cascade and every view that touched any corner of it.
#include "renderer.h"

#include <algorithm>
#include <cstdint>
#include <vector>

namespace engine {

// A mesh of fewer triangles than this stays whole, and no group has more than a group's worth: small enough to lie on one
// side of a cascade's edge, large enough that a frame tests a few thousand boxes and not a hundred thousand.
constexpr std::size_t kClusterMeshTris = 4096, kClusterTris = 1024;

// Orders `indices` (triangles) by place and returns the groups, in the order they stand in it; none for a small mesh. Inside a
// group the triangles keep the order they came in, which is the order their vertices are shared in.
inline std::vector<MeshCluster> clusterMesh(const std::vector<Vertex>& vertices, std::vector<uint32_t>& indices) {
    std::vector<MeshCluster> out;
    const std::size_t tris = indices.size() / 3;
    if (tris < kClusterMeshTris || indices.size() % 3 != 0) return out;
    for (const uint32_t i : indices) if (i >= vertices.size()) return out;
    struct Tri { float at[3]; uint32_t id; };
    std::vector<Tri> order(tris);
    for (std::size_t t = 0; t < tris; ++t) {
        const Vec3 c = (vertices[indices[3 * t]].position + vertices[indices[3 * t + 1]].position +
                        vertices[indices[3 * t + 2]].position) * (1.0 / 3.0);
        order[t] = {{static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z)}, static_cast<uint32_t>(t)};
    }
    std::vector<uint32_t> sorted;
    sorted.reserve(indices.size());
    std::vector<std::pair<std::size_t, std::size_t>> open{{0, tris}};   // (a stack: the nearer half comes off first)
    while (!open.empty()) {
        const auto [from, to] = open.back();
        open.pop_back();
        if (to - from > kClusterTris) {   // halve it across its longest side
            float lo[3], hi[3];
            for (int k = 0; k < 3; ++k) lo[k] = hi[k] = order[from].at[k];
            for (std::size_t i = from; i < to; ++i)
                for (int k = 0; k < 3; ++k) {
                    lo[k] = std::min(lo[k], order[i].at[k]);
                    hi[k] = std::max(hi[k], order[i].at[k]);
                }
            int longest = 0;
            for (int k = 1; k < 3; ++k) if (hi[k] - lo[k] > hi[longest] - lo[longest]) longest = k;
            const std::size_t middle = from + (to - from) / 2;
            std::nth_element(order.begin() + from, order.begin() + middle, order.begin() + to, [longest](const Tri& a, const Tri& b) {
                return a.at[longest] != b.at[longest] ? a.at[longest] < b.at[longest] : a.id < b.id;
            });
            open.push_back({middle, to});
            open.push_back({from, middle});
            continue;
        }
        std::sort(order.begin() + from, order.begin() + to, [](const Tri& a, const Tri& b) { return a.id < b.id; });
        MeshCluster c;
        c.firstIndex = static_cast<uint32_t>(sorted.size());
        c.indexCount = static_cast<uint32_t>((to - from) * 3);
        c.boxMin = c.boxMax = vertices[indices[3 * order[from].id]].position;
        for (std::size_t i = from; i < to; ++i)
            for (int k = 0; k < 3; ++k) {
                const uint32_t v = indices[3 * order[i].id + k];
                const Vec3& p = vertices[v].position;
                c.boxMin = Vec3(std::min(c.boxMin.x, p.x), std::min(c.boxMin.y, p.y), std::min(c.boxMin.z, p.z));
                c.boxMax = Vec3(std::max(c.boxMax.x, p.x), std::max(c.boxMax.y, p.y), std::max(c.boxMax.z, p.z));
                sorted.push_back(v);
            }
        out.push_back(c);
    }
    indices.swap(sorted);
    return out;
}

// A stretch of a mesh's indices to draw
struct IndexRun {
    uint32_t firstIndex, indexCount;
};

// The groups `seen` keeps, neighbours joined into one run, onto the end of `runs`. Returns the indices in them.
template <typename Seen>
uint32_t clusterRuns(const std::vector<MeshCluster>& clusters, Seen&& seen, std::vector<IndexRun>& runs) {
    uint32_t kept = 0;
    bool joins = false;
    for (const MeshCluster& c : clusters) {
        if (!seen(c)) {
            joins = false;
            continue;
        }
        if (joins) runs.back().indexCount += c.indexCount;
        else runs.push_back({c.firstIndex, c.indexCount});
        joins = true;
        kept += c.indexCount;
    }
    return kept;
}

// Whether a box, through `clipFromBox`, may show in a view: false only when it lies wholly past one side of it or behind the eye
inline bool boxMayShow(const Mat4& clipFromBox, const Vec3& lo, const Vec3& hi) {
    int left = 0, right = 0, below = 0, above = 0, behind = 0;
    constexpr int CORNERS = 8;
    for (int i = 0; i < CORNERS; ++i) {
        const double p[3] = {(i & 1) ? hi.x : lo.x, (i & 2) ? hi.y : lo.y, (i & 4) ? hi.z : lo.z};
        const auto row = [&](int r) {
            return clipFromBox.m[r][0] * p[0] + clipFromBox.m[r][1] * p[1] + clipFromBox.m[r][2] * p[2] + clipFromBox.m[r][3];
        };
        const double x = row(0), y = row(1), w = row(3);
        left += x < -w;
        right += x > w;
        below += y < -w;
        above += y > w;
        behind += w <= 0.0;
    }
    return left < CORNERS && right < CORNERS && below < CORNERS && above < CORNERS && behind < CORNERS;
}

}  // namespace engine

#endif
