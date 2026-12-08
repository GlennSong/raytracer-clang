#version 450
// THE SUN THROUGH GLASS (ADR-0658): a transparent pane (opacity < 1) is not in the sun's depth cascades; it is drawn into
// the glass map instead, cascade for cascade, with the depth test keeping the pane nearest the sun. Each texel holds
// that pane's depth and what of the sun it lets through: the pane's transmittance (pc.model[3].xyz: 1 - 0.4 x opacity,
// the scene pass's glass rule, ADR-0648) less what its face reflects at the sun's angle (Schlick, a glass face's 4 %
// head-on, rising toward grazing). mesh.frag's glassSunShadow reads it: a point farther from the sun than the pane
// takes the sun times this. The vertex stage is mesh_shadow_alpha.vert's (the world position rides location 1).
layout(push_constant) uniform Push {
    mat4 lightViewProj;
    mat4 model;
} pc;
layout(location = 0) in vec2 inTexcoord;
layout(location = 1) in vec3 inWorldPos;
layout(location = 0) out uvec2 outGlass;   // x: the pane's light depth (a float's bits), y: its transmittance (unorm 4x8)

void main() {
    // the sun's direction: the light's ortho depth axis (the third row of its view-projection), the face's normal from
    // the position's derivatives -- the cosine between them, sided either way
    const vec3 L = normalize(vec3(pc.lightViewProj[0][2], pc.lightViewProj[1][2], pc.lightViewProj[2][2]));
    vec3 n = cross(dFdx(inWorldPos), dFdy(inWorldPos));
    const float len = length(n);
    const float c = len > 1e-12 ? abs(dot(n / len, L)) : 1.0;
    const float F = 0.04 + 0.96 * pow(1.0 - clamp(c, 0.0, 1.0), 5.0);
    const vec3 t = clamp(pc.model[3].xyz * (1.0 - F), 0.0, 1.0);
    outGlass = uvec2(floatBitsToUint(gl_FragCoord.z), packUnorm4x8(vec4(t, 1.0)));
}
