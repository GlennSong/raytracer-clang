#ifndef RAYTRACER_RENDERER_POSED_MESH_H
#define RAYTRACER_RENDERER_POSED_MESH_H

// A MESH THAT FOLLOWS BONES (ADR-0821), the parts of it every backend shares: a point's bones and weights as the GPU
// reads them, the posing sum itself (what the GPU's result is checked against), and the bounds of a pose.
//
// A pose comes as `rows`: 12 floats a joint, the three rows of the matrix that takes a point from where it rests to where
// that joint has it (anim::appendSkinRows).
#include "renderer.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace engine {

struct PosedInfluence {   // 16 bytes, as shaders/metal/posed.metal reads it
    uint16_t joints[4] = {0, 0, 0, 0};
    uint16_t weights[4] = {65535, 0, 0, 0};   // 65535 is all of it; the four always come to that
};

// (a point with no weight at all follows joint 0)
inline PosedInfluence packInfluence(const VertexWeights& from) {
    float total = 0;
    int heaviest = 0;
    for (int k = 0; k < 4; ++k) {
        total += std::max(from.weights[k], 0.0f);
        if (from.weights[k] > from.weights[heaviest]) heaviest = k;
    }
    PosedInfluence out;
    if (total <= 0) return out;
    int left = 65535;
    for (int k = 0; k < 4; ++k) {
        out.joints[k] = from.joints[k];
        out.weights[k] = static_cast<uint16_t>(std::max(from.weights[k], 0.0f) / total * 65535.0f);
        left -= out.weights[k];
    }
    out.weights[heaviest] = static_cast<uint16_t>(out.weights[heaviest] + left);   // (what rounding down left over)
    return out;
}

// Where a joint takes a point
inline Vec3 jointPoint(const float* rows, uint32_t joint, const Vec3& p) {
    const float* r = rows + joint * 12;
    return Vec3(r[0] * p.x + r[1] * p.y + r[2] * p.z + r[3], r[4] * p.x + r[5] * p.y + r[6] * p.z + r[7],
                r[8] * p.x + r[9] * p.y + r[10] * p.z + r[11]);
}
inline Vec3 posedPoint(const float* rows, const PosedInfluence& on, const Vec3& p) {
    Vec3 out;
    for (int k = 0; k < 4; ++k)
        if (on.weights[k]) out += jointPoint(rows, on.joints[k], p) * (on.weights[k] / Real(65535));
    return out;
}

// HOW FAR A JOINT'S POINTS REACH: the box, at rest, round every point that hangs from it at all. A posed point lies
// between where its joints would each take it, so the boxes moved by their joints hold every pose there is.
struct JointReach {
    uint32_t joint = 0;
    Vec3 lo, hi;
};
inline std::vector<JointReach> jointReaches(const std::vector<Vertex>& vertices, const std::vector<PosedInfluence>& influences) {
    std::vector<JointReach> reaches;
    std::vector<int> at;   // by joint: its place in `reaches`, or -1
    const std::size_t count = std::min(vertices.size(), influences.size());
    for (std::size_t i = 0; i < count; ++i) {
        const Vec3& p = vertices[i].position;
        for (int k = 0; k < 4; ++k) {
            if (influences[i].weights[k] == 0) continue;
            const uint32_t joint = influences[i].joints[k];
            if (joint >= at.size()) at.resize(joint + 1, -1);
            if (at[joint] < 0) {
                at[joint] = static_cast<int>(reaches.size());
                reaches.push_back({joint, p, p});
            }
            JointReach& r = reaches[at[joint]];
            r.lo = Vec3(std::min(r.lo.x, p.x), std::min(r.lo.y, p.y), std::min(r.lo.z, p.z));
            r.hi = Vec3(std::max(r.hi.x, p.x), std::max(r.hi.y, p.y), std::max(r.hi.z, p.z));
        }
    }
    return reaches;
}
inline BoundingSphere posedBounds(const std::vector<JointReach>& reaches, const float* rows) {
    BoundingSphere out;
    bool first = true;
    for (const JointReach& r : reaches)
        for (int corner = 0; corner < 8; ++corner) {
            const Vec3 p = jointPoint(rows, r.joint, Vec3(corner & 1 ? r.hi.x : r.lo.x, corner & 2 ? r.hi.y : r.lo.y,
                                                          corner & 4 ? r.hi.z : r.lo.z));
            if (first) out.boxMin = out.boxMax = p;
            first = false;
            out.boxMin = Vec3(std::min(out.boxMin.x, p.x), std::min(out.boxMin.y, p.y), std::min(out.boxMin.z, p.z));
            out.boxMax = Vec3(std::max(out.boxMax.x, p.x), std::max(out.boxMax.y, p.y), std::max(out.boxMax.z, p.z));
        }
    out.center = (out.boxMin + out.boxMax) * 0.5;
    out.radius = (out.boxMax - out.boxMin).length() * 0.5;
    return out;
}

}  // namespace engine

#endif
