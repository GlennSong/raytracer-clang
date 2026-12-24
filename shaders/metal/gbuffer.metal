// WHAT THE LIT PASS WRITES BESIDE THE COLOUR (RGBA8; ADR-0376): rg the world normal, folded onto an octahedron; b the
// roughness in its low 7 bits and in its top one whether the surface is a room's; a how much of what a surface mirrors
// the rays are to put back (ray_reflect.metal), 0 where they have nothing to do. The prepass writes the same picture
// before it, in a form of its own (prepassEncode, below), which the ambient occlusion and the lamps' shadows read.
// Follows shaders/vulkan/gbuffer.glsl at f5dec60e.

float2 octahedral(float3 n) {
    n /= max(abs(n.x) + abs(n.y) + abs(n.z), 1e-6);
    const float2 folded = (1.0 - abs(n.yx)) * select(float2(-1.0), float2(1.0), n.xy >= 0.0);
    return (n.z < 0.0 ? folded : n.xy) * 0.5 + 0.5;
}
float4 gbufEncode(float3 n, float roughness, float specular, bool indoor) {
    const float r7 = floor(saturate(roughness) * 127.0 + 0.5);
    return float4(octahedral(normalize(n)), (r7 + (indoor ? 128.0 : 0.0)) / 255.0, saturate(specular));
}
// (a debug view's flat colours: nothing to reflect)
float4 gbufNothing() { return gbufEncode(float3(0.0, 1.0, 0.0), 1.0, 0.0, false); }

float3 gbufNormal(float4 t) {
    const float2 e = t.rg * 2.0 - 1.0;
    float3 n = float3(e, 1.0 - abs(e.x) - abs(e.y));
    if (n.z < 0.0) n.xy = (1.0 - abs(n.yx)) * select(float2(-1.0), float2(1.0), n.xy >= 0.0);
    return normalize(n);
}
float gbufRoughness(float4 t) { return fmod(floor(t.b * 255.0 + 0.5), 128.0) / 127.0; }
bool gbufIndoor(float4 t) { return t.b * 255.0 + 0.5 >= 128.0; }
float gbufSpecular(float4 t) { return t.a; }

// THE PREPASS'S MEANING OF THE SAME PICTURE (ADR-0651): rg the surface's own world normal, folded the same way and turned
// to the viewer; b 1 where its material has a baked occlusion map (its own crevices are dark already); a a tag of the
// thing it belongs to (where that stands, hashed), by which the occlusion tells a thing's own crevice from another's
// contact.
float4 prepassEncode(float3 n, bool bakedOcclusion, float3 objectOrigin) {
    const uint3 b = uint3(int3(floor(objectOrigin * 8.0)));
    return float4(octahedral(normalize(n)), bakedOcclusion ? 1.0 : 0.0, float(hashCell(b.x, b.y, b.z) & 255u) / 255.0);
}
bool prepassBaked(float4 t) { return t.b > 0.5; }
float prepassObject(float4 t) { return t.a; }

// What a reflection probe's face keeps of a surface (reflect_probes_relight.metal): what it is, not how it is lit
struct ProbeTexel {
    float4 paint [[color(0)]];    // a the metalness
    float4 facing [[color(1)]];   // the normal * 0.5 + 0.5; a the roughness
    float4 glow [[color(2)]];     // a how far it is from the probe (m), below zero for a room's surface
};

// The share of a pixel's reflection the rays answer for (CameraUniforms::rays): the lit pass takes out what they put back
float rayShare(constant CameraUniforms& camera, float distance, float roughness) {
    return (1.0 - smoothstep(camera.rays.x - camera.rays.y, camera.rays.x, distance)) *
           (1.0 - smoothstep(0.0, camera.rays.z, roughness));
}
