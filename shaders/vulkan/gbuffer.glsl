// THE SCENE PASS'S SECOND TARGET (RGBA8; ADR-0376): rg the world normal, octahedral; b the roughness (what SSR and the
// reflection rays gate on) in its low 7 bits and in its top bit whether the surface is a room's (ADR-0646: the rays
// near the camera then take the storey's probe, not the street's); a the specular weight -- what the surface multiplies its environment reflection by (the
// split-sum F0 * scale + bias, its luminance, times the ambient shadow), so the rays replace exactly the reflection
// the probes gave. One encoding, every writer and reader (mesh.frag, mesh_wire.frag, ssao, ssr, the composite, the
// rays).
#include "hash.glsl"

vec2 gbufOct(vec3 n) {
    n /= max(abs(n.x) + abs(n.y) + abs(n.z), 1e-6);
    vec2 e = n.xy;
    if (n.z < 0.0) e = (1.0 - abs(n.yx)) * vec2(n.x >= 0.0 ? 1.0 : -1.0, n.y >= 0.0 ? 1.0 : -1.0);
    return e * 0.5 + 0.5;
}
vec4 gbufEncode(vec3 n, float roughness, float specWeight, bool indoor) {
    const float r7 = floor(clamp(roughness, 0.0, 1.0) * 127.0 + 0.5);
    return vec4(gbufOct(normalize(n)), (r7 + (indoor ? 128.0 : 0.0)) / 255.0, clamp(specWeight, 0.0, 1.0));
}
vec4 gbufEncode(vec3 n, float roughness, float specWeight) { return gbufEncode(n, roughness, specWeight, false); }
vec3 gbufNormal(vec4 t) {
    vec2 e = t.rg * 2.0 - 1.0;
    vec3 n = vec3(e, 1.0 - abs(e.x) - abs(e.y));
    if (n.z < 0.0) n.xy = (1.0 - abs(n.yx)) * vec2(n.x >= 0.0 ? 1.0 : -1.0, n.y >= 0.0 ? 1.0 : -1.0);
    return normalize(n);
}
float gbufRoughness(vec4 t) { return mod(floor(t.b * 255.0 + 0.5), 128.0) / 127.0; }
bool gbufIndoor(vec4 t) { return t.b * 255.0 + 0.5 >= 128.0; }
float gbufSpecular(vec4 t) { return t.a; }
// THE PREPASS'S MEANING OF THE SAME TARGET (ADR-0651): before the scene pass the depth prepass (mesh.frag with
// DEPTH_PREPASS) writes what the ambient occlusion (gtao.frag) reads and nothing else -- rg the surface's own world
// normal (not normal-mapped), octahedral, turned to the viewer; b 1 where its material carries a baked occlusion map
// (its own crevices are already dark); a an 8-bit tag of the object it belongs to (its instance's origin, hashed), so
// the occlusion can tell a crevice of the object itself from another object's contact. The scene pass then draws
// over every one of those pixels with the encoding above.
vec4 prepassEncode(vec3 n, bool bakedOcclusion, vec3 objectOrigin) {
    const uvec3 b = uvec3(ivec3(floor(objectOrigin * 8.0)));
    const uint h = hashCell(b.x, b.y, b.z);
    return vec4(gbufOct(normalize(n)), bakedOcclusion ? 1.0 : 0.0, float(h & 255u) / 255.0);
}
bool prepassBaked(vec4 t) { return t.b > 0.5; }
float prepassObject(vec4 t) { return t.a; }
// (read the packed channel at its nearest texel: a filtered read mixes the indoor bit into the roughness at an edge)
vec4 gbufFetch(sampler2D t, vec2 uv) {
    const ivec2 sz = textureSize(t, 0);
    return texelFetch(t, clamp(ivec2(uv * vec2(sz)), ivec2(0), sz - 1), 0);
}
