// WHAT THE LIT PASS WRITES BESIDE THE COLOUR (RGBA16, GBUFFER_FORMAT in metal_renderer.mm; ADR-0376): rg the world normal,
// folded onto an octahedron; b and a two bytes each. b's high byte is the roughness in its low 7 bits and in its top one
// whether the surface is a room's. a's high byte is how much the surface mirrors, for the reflections by rays and on the
// screen (ray_reflect.metal, post_ssr.metal), 0 for neither. The low bytes are the reflection's colour, its red's and its
// blue's share of the three: gold mirrors in gold. The prepass writes the same picture before it, in a form of its own
// (prepassEncode, below), which the ambient occlusion and the lamps' shadows read.
// Follows shaders/vulkan/gbuffer.glsl at f5dec60e, whose 8 bits a channel have no room for the colour.

float2 octahedral(float3 n) {
    n /= max(abs(n.x) + abs(n.y) + abs(n.z), 1e-6);
    const float2 folded = (1.0 - abs(n.yx)) * select(float2(-1.0), float2(1.0), n.xy >= 0.0);
    return (n.z < 0.0 ? folded : n.xy) * 0.5 + 0.5;
}
float2 gbufBytes(float v) {   // a channel's two bytes, high and low
    const float whole = floor(v * 65535.0 + 0.5), high = floor(whole / 256.0);
    return float2(high, whole - 256.0 * high);
}
// `mirrors`: how much of the light from the mirrored direction the surface gives back, red, green and blue
float4 gbufEncode(float3 n, float roughness, float3 mirrors, bool indoor) {
    const float3 m = saturate(mirrors);
    const float all = m.r + m.g + m.b;
    const float2 share = all > 0.0 ? m.rb / all : float2(1.0 / 3.0);   // (a third is 85 of 255: white stays white)
    const float2 high = floor(float2(saturate(roughness) * 127.0, dot(m, float3(0.2126, 0.7152, 0.0722)) * 255.0) + 0.5) +
                        float2(indoor ? 128.0 : 0.0, 0.0);
    return float4(octahedral(normalize(n)), (high * 256.0 + floor(share * 255.0 + 0.5)) / 65535.0);
}
// (nothing to reflect: a debug view's flat colours, a surface too rough)
float4 gbufNothing(float3 n = float3(0.0, 1.0, 0.0)) { return gbufEncode(n, 1.0, float3(0.0), false); }

float3 gbufNormal(float4 t) {
    const float2 e = t.rg * 2.0 - 1.0;
    float3 n = float3(e, 1.0 - abs(e.x) - abs(e.y));
    if (n.z < 0.0) n.xy = (1.0 - abs(n.yx)) * select(float2(-1.0), float2(1.0), n.xy >= 0.0);
    return normalize(n);
}
float gbufRoughness(float4 t) { return fmod(gbufBytes(t.b).x, 128.0) / 127.0; }
bool gbufIndoor(float4 t) { return gbufBytes(t.b).x >= 128.0; }
float4 gbufAsRoom(float4 t) { return gbufIndoor(t) ? t : t + float4(0.0, 0.0, 128.0 * 256.0 / 65535.0, 0.0); }
float gbufSpecular(float4 t) { return gbufBytes(t.a).x / 255.0; }   // how bright it mirrors...
float3 gbufTint(float4 t) {                                          // ...and in what colour, of brightness 1
    const float r = gbufBytes(t.b).y / 255.0, b = gbufBytes(t.a).y / 255.0;
    const float3 c = float3(r, max(1.0 - r - b, 0.0), b);
    return c / max(dot(c, float3(0.2126, 0.7152, 0.0722)), 1e-3);
}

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

// The share of a pixel's reflection the rays answer for (CameraUniforms::rays): the lit pass takes out what they put back.
// All of it, but for the last of the roughnesses that have rays at all: those are traced either way, and polished gold
// (0.24) that keeps a tenth of its rays shows the sky where the floor should be.
constant float RAYS_FADE_FROM = 0.75;   // (of the roughest that has them)
float rayShare(constant CameraUniforms& camera, float distance, float roughness) {
    return (1.0 - smoothstep(camera.rays.x - camera.rays.y, camera.rays.x, distance)) *
           (1.0 - smoothstep(RAYS_FADE_FROM * camera.rays.z, camera.rays.z, roughness));
}
