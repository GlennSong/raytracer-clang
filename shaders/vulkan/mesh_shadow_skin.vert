#version 450
// THE SKINNED CASTER (ADR-0691): a near crowd body in the shadow cascades, posed as mesh.vert poses it -- its bind
// pose skinned by its row's joint palette (crowd.comp's, in the crowd's rows: binding 5 of the crowd's set), then
// placed by its row. mesh_shadow.vert's twin otherwise (no LOD band: the crowd has none).

layout(location = 0) in vec3 inPosition;
layout(location = 1) in mat4 inModel;     // per instance: the crowd's row
layout(location = 5) in vec2 inTexcoord;  // the vertex's joints and weights (packSkinInfluences)

layout(push_constant) uniform Push {
    mat4 lightViewProj;
    mat4 model;   // [3].x the crowd's rows (uint bits), [3].y the first skinned row (uint bits)
} pc;

layout(std430, set = 0, binding = 5) readonly buffer CrowdRows { mat4 crowdRows[]; };

const uint kCrowdJoints = 24u;   // Renderer::kCrowdJoints
mat4 skinOf(uint at, vec2 packedSkin) {   // (mesh.vert's: change one, change both)
    const uint jw = uint(packedSkin.x + 0.5), ww = uint(packedSkin.y + 0.5);
    const float w0 = float(ww & 255u) / 255.0, w1 = float((ww >> 8u) & 255u) / 255.0, w2 = float((ww >> 16u) & 255u) / 255.0;
    const float w3 = max(1.0 - w0 - w1 - w2, 0.0);
    return crowdRows[at + (jw & 31u)] * w0 + crowdRows[at + ((jw >> 5u) & 31u)] * w1 +
           crowdRows[at + ((jw >> 10u) & 31u)] * w2 + crowdRows[at + ((jw >> 15u) & 31u)] * w3;
}

void main() {
    mat4 M = inModel;
    M[0][3] = 0.0; M[1][3] = 0.0; M[2][3] = 0.0;   // (the bottom row is data: how wet)
    const uint runRows = floatBitsToUint(pc.model[3].x), skinStart = floatBitsToUint(pc.model[3].y);
    const uint palette = 2u * runRows + (uint(gl_InstanceIndex) - skinStart) * kCrowdJoints;
    const vec3 p = (skinOf(palette, inTexcoord) * vec4(inPosition, 1.0)).xyz;
    gl_Position = pc.lightViewProj * M * vec4(p, 1.0);
}
