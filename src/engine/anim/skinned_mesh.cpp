#include "skinned_mesh.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

int heaviest(const VertexWeights& w) {
    int best = 0;
    for (int k = 1; k < 4; ++k)
        if (w.weights[k] > w.weights[best]) best = k;
    return w.joints[best];
}

RenderMesh skinMesh(const SkinnedMesh& mesh,
                    const std::vector<Mat4>& skinningMatrices) {
    RenderMesh out = mesh.bind;
    const std::size_t count =
        std::min(out.vertices.size(), mesh.influences.size());
    for (std::size_t i = 0; i < count; i++) {
        const VertexWeights& vw = mesh.influences[i];
        const Vertex& bind = mesh.bind.vertices[i];
        Vec3 position, normal, tangent;
        Real totalWeight = 0;
        for (int k = 0; k < 4; k++) {
            if (vw.weights[k] <= 0.0f) continue;
            if (vw.joints[k] >= skinningMatrices.size()) continue;
            const Mat4& m = skinningMatrices[vw.joints[k]];
            Real w = vw.weights[k];
            totalWeight += w;
            position += m.transformPoint(bind.position) * w;
            normal += m.transformDirection(bind.normal) * w;
            tangent += m.transformDirection(bind.tangent) * w;
        }
        if (totalWeight <= 1e-6) continue;   // unweighted: stays at bind
        position = position * (1.0 / totalWeight);
        Vertex& v = out.vertices[i];
        v.position = position;
        if (normal.lengthSquared() > 1e-12) v.normal = normalize(normal);
        if (tangent.lengthSquared() > 1e-12) v.tangent = normalize(tangent);
    }
    return out;
}

std::vector<SkinPoint> restSkin(const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes, const std::vector<char>& without) {
    const std::vector<Mat4> skin = skinningMatrices(skeleton, skeleton.bindWorld());
    const auto kept = [&](const VertexWeights& w) {
        for (int k = 0; k < 4; ++k)
            if (w.weights[k] > 0 && marked(without, static_cast<int>(w.joints[k]))) return false;
        return true;
    };
    std::vector<SkinPoint> out;
    for (const SkinnedMesh& mesh : meshes) {
        const RenderMesh stood = skinMesh(mesh, skin);
        for (std::size_t v = 0; v < stood.vertices.size(); ++v)
            if (kept(mesh.influences[v])) out.push_back({stood.vertices[v].position, heaviest(mesh.influences[v])});
    }
    return out;
}

RenderMesh packSkinInfluences(const SkinnedMesh& mesh) {
    RenderMesh out = mesh.bind;
    for (std::size_t i = 0; i < out.vertices.size(); ++i) {
        VertexWeights vw = i < mesh.influences.size() ? mesh.influences[i] : VertexWeights{};
        int order[4] = {0, 1, 2, 3};
        std::sort(order, order + 4, [&](int a, int b) { return vw.weights[a] > vw.weights[b]; });
        float total = 0;
        for (int k = 0; k < 4; ++k)
            if (vw.weights[k] > 0 && vw.joints[k] < kPackedSkinJoints) total += vw.weights[k];
        uint32_t joints = 0, weights = 0, used = 0;
        for (int k = 0; k < 4; ++k) {
            const int s = order[k];
            const bool ok = total > 0 && vw.weights[s] > 0 && vw.joints[s] < kPackedSkinJoints;
            joints |= (ok ? vw.joints[s] : 0u) << (5 * k);
            if (k == 3) break;   // (the fourth weight is the rest)
            uint32_t q = ok ? static_cast<uint32_t>(std::lround(vw.weights[s] / total * 255.0f)) : 0u;
            if (total <= 0 && k == 0) q = 255;   // (no weight: joint 0 alone)
            q = std::min(q, 255u - used);
            used += q;
            weights |= q << (8 * k);
        }
        out.vertices[i].u = static_cast<float>(joints);
        out.vertices[i].v = static_cast<float>(weights);
    }
    return out;
}

void appendSkinRows(const std::vector<Mat4>& skinningMatrices, const Mat4& framing, uint32_t jointStride,
                    std::vector<float>& out) {
    for (uint32_t j = 0; j < jointStride; ++j) {
        const Mat4 m = j < skinningMatrices.size() ? framing * skinningMatrices[j] : framing;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 4; ++c) out.push_back(static_cast<float>(m.m[r][c]));
    }
}

}  // namespace anim
}  // namespace engine
