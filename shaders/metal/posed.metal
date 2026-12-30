// A MESH THAT FOLLOWS BONES (ADR-0821): once a frame, before anything is drawn, its points are moved to this frame's pose and
// written where every other pass finds a mesh's vertices. So nothing after this knows about bones.
//
// The buffer written holds the vertices and, after them, where each point was last frame (the prepass's motion).

struct PosedInfluence {   // src/renderer/posed_mesh.h
    ushort4 joints;
    ushort4 weights;      // of 65535
};

kernel void posePoints(
    const device float* rest [[buffer(0)]],
    const device PosedInfluence* influences [[buffer(1)]],
    const device float4* rows [[buffer(2)]],       // three a joint
    device float* posed [[buffer(3)]],
    constant PoseUniforms& pose [[buffer(4)]],
    uint i [[thread_position_in_grid]]
) {
    const PosedInfluence on = influences[i];
    const float4 weights = float4(on.weights) / 65535.0;
    float4 x = 0.0, y = 0.0, z = 0.0;
    for (uint k = 0u; k < 4u; ++k) {
        const uint at = uint(on.joints[k]) * 3u;
        x += rows[at] * weights[k];
        y += rows[at + 1u] * weights[k];
        z += rows[at + 2u] * weights[k];
    }
    const Vertex v = movedVertex(vertexAt(rest, pose.vertexFloats, i), transpose(float4x4(x, y, z, float4(0.0, 0.0, 0.0, 1.0))));
    const float3 was = positionAt(posed, pose.vertexFloats, i);
    *reinterpret_cast<device packed_float3*>(posed + pose.lastAt + i * 3u) = pose.fresh != 0u ? float3(v.position) : was;
    putVertex(posed, pose.vertexFloats, i, v);
}
