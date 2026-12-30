// Shared vertex layouts, varyings, and small BRDF helpers used across the
// shader modules. The loader concatenates the modules in dependency order:
// shader_types.h, common, environment, shadows, lighting, post (ADR-0017).

struct Vertex {
    packed_float3 position;
    packed_float3 normal;
    packed_float3 tangent;
    packed_float2 texcoord;
    packed_float3 color;      // per-vertex tint (matches engine Vertex::color)
};
// ...and the standard one (ADR-0096, src/renderer/gpu_vertex.h): 32 bytes for its 56, the normal and tangent octahedral,
// the tint in 8 bits. A mesh is in one or the other, and says which by its vertices' length in floats. The position is
// the first three floats of both, and all that a shadow or a ray's triangle needs.
struct PackedVertex {
    packed_float3 position;
    short2 normal;
    short2 tangent;
    packed_float2 texcoord;
    uchar4 color;
};
constant uint PACKED_VERTEX_FLOATS = sizeof(PackedVertex) / sizeof(float);

// Octahedral pair -> unit vector (the inverse of vertex_pack.h's octEncode)
float3 octDecode(short2 pair) {
    const float2 e = max(float2(pair) / 32767.0, -1.0);
    float3 n = float3(e, 1.0 - abs(e.x) - abs(e.y));
    const float t = max(-n.z, 0.0);
    n.x += n.x >= 0.0 ? -t : t;
    n.y += n.y >= 0.0 ? -t : t;
    return normalize(n);
}

float3 positionAt(const device float* vertices, uint floats, uint i) {
    return float3(*reinterpret_cast<const device packed_float3*>(vertices + i * floats));
}
float2 texcoordAt(const device float* vertices, uint floats, uint i) {
    const device float* v = vertices + i * floats;
    return floats == PACKED_VERTEX_FLOATS ? float2(reinterpret_cast<const device PackedVertex*>(v)->texcoord)
                                          : float2(reinterpret_cast<const device Vertex*>(v)->texcoord);
}
Vertex vertexAt(const device float* vertices, uint floats, uint i) {
    const device float* at = vertices + i * floats;
    if (floats != PACKED_VERTEX_FLOATS) return *reinterpret_cast<const device Vertex*>(at);
    const PackedVertex p = *reinterpret_cast<const device PackedVertex*>(at);
    Vertex v;
    v.position = p.position;
    v.normal = octDecode(p.normal);
    v.tangent = octDecode(p.tangent);
    v.texcoord = p.texcoord;
    v.color = float3(p.color.rgb) / 255.0;
    return v;
}
// ...and put back (vertex_pack.h's octEncode)
short2 octEncode(float3 n) {
    float2 e = n.xy / max(abs(n.x) + abs(n.y) + abs(n.z), 1e-30);
    if (n.z < 0.0) e = (1.0 - abs(e.yx)) * select(float2(-1.0), float2(1.0), e >= 0.0);
    return short2(round(clamp(e, -1.0, 1.0) * 32767.0));
}
void putVertex(device float* vertices, uint floats, uint i, Vertex v) {
    device float* at = vertices + i * floats;
    if (floats != PACKED_VERTEX_FLOATS) {
        *reinterpret_cast<device Vertex*>(at) = v;
        return;
    }
    PackedVertex p;
    p.position = v.position;
    p.normal = octEncode(v.normal);
    p.tangent = octEncode(v.tangent);
    p.texcoord = v.texcoord;
    p.color = uchar4(uchar3(round(saturate(float3(v.color)) * 255.0)), 255);
    *reinterpret_cast<device PackedVertex*>(at) = p;
}

// A vertex moved by its bones, whose matrices are blended into one already: a crowd's person (crowd.metal) and a character
// seen close (posed.metal) alike
Vertex movedVertex(Vertex v, float4x4 bones) {
    v.position = (bones * float4(float3(v.position), 1.0)).xyz;
    v.normal = normalize((bones * float4(float3(v.normal), 0.0)).xyz);
    v.tangent = normalize((bones * float4(float3(v.tangent), 0.0)).xyz);
    return v;
}

// (invariant, here and in the two below: the depth prepass and the lit pass work the same position out in two pipelines,
// and the lit one tests EQUAL)
struct VertexOut {
    float4 position [[position, invariant]];
    float3 worldPosition;
    float3 worldNormal;
    float3 worldTangent;
    float2 texcoord;
    float3 vertexColor;
    float3 origin [[flat]];     // where its model stands: what each copy's own look is hashed from
};

// VertexOut + per-instance material values carried through interpolation
// (constant within an instance) for the instanced path.
struct FragmentData {
    float4 position [[position, invariant]];
    float3 worldPosition;
    float3 worldNormal;
    float3 worldTangent;        // FLAG_UV_BLEND: a second UV and its weight, as the mesh carries them
    float2 texcoord;
    float3 vertexColor;
    float3 origin [[flat]];     // as VertexOut's
    float3 albedo;
    float metallic;
    float roughness;
    float opacity;
    uint flags [[flat]];
    float3 emission;
    uint textureFlags [[flat]];
    float2 groundXZ [[flat]];   // FLAG_GRASS: the normal of the ground it grows on, x and z
    float wet [[flat]];         // how wet a person is, 0..1 (ADR-0616)
    // FLAG_IMPOSTOR_VIEWS: the same at every corner, for impostorCard() -- origin the tree's centre, worldTangent its
    // window's half width and half height and its yaw, texcoord its block in the atlas, groundXZ one view's size there
};

// THE DEPTH PREPASS's varyings: what decides the cuts, the surface's normal, and how far the point has come.
struct PrepassData {
    float4 position [[position, invariant]];
    float3 worldPosition;
    float3 moved;               // where this point stood last frame, less where it stands: exactly 0 for a still one
    float3 worldNormal;
    float3 worldTangent;
    float2 texcoord;
    float3 origin [[flat]];
    float2 groundXZ [[flat]];
    uint flags [[flat]];
    uint textureFlags [[flat]];
};

// It writes the normals the ambient occlusion reads, and the motion the temporal passes do.
struct PrepassOut {
    float4 surface [[color(0)]];   // (gbuffer.metal prepassEncode)
    float2 motion [[color(1)]];   // on the screen, uv this frame less last frame's (y down); RT_NO_MOTION: nothing drawn
};

// Lit passes write HDR colour, and what the reflections read of the surface (gbuffer.metal).
struct GBufferOut {
    float4 color [[color(0)]];
    float4 gbuffer [[color(1)]];
};

float fresnelSchlick(float cosTheta, float f0) {
    return f0 + (1.0 - f0) * pow(saturate(1.0 - cosTheta), 5.0);
}

float3 fresnelSchlickVec(float cosTheta, float3 f0) {
    return f0 + (1.0 - f0) * pow(saturate(1.0 - cosTheta), 5.0);
}

// Checkerboard pattern based on world position
float3 applyCheckerboard(float3 albedo, float3 worldPos) {
    int cx = int(floor(worldPos.x));
    int cz = int(floor(worldPos.z));
    bool dark = ((cx + cz) & 1) != 0;
    return dark ? albedo * 0.3 : albedo;
}

// --- The engine's hash and value noise -------------------------------------
// Bit for bit hash.h (lowbias32, hashCell, unit24) and procgen/noise.h (valueNoise2), as shaders/vulkan/hash.glsl is:
// the gusts the grass bows to are the ones the CPU flies a glider through. Keep the three alike.
uint lowbias32(uint h) {
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    h ^= h >> 16;
    return h;
}
uint hashCell(uint a, uint b, uint seed) {
    return lowbias32(a * 0x9E3779B1u ^ b * 0x85EBCA77u ^ seed * 0xC2B2AE3Du);
}
float unit24(uint h) { return float(h & 0xFFFFFFu) / 16777216.0; }
float valueNoise2(float2 p, uint seed) {
    const float2 f = floor(p);
    const int2 c = int2(f);
    float2 t = p - f;
    t = t * t * (3.0 - 2.0 * t);
    const float a = unit24(hashCell(uint(c.x), uint(c.y), seed));
    const float b = unit24(hashCell(uint(c.x + 1), uint(c.y), seed));
    const float d = unit24(hashCell(uint(c.x), uint(c.y + 1), seed));
    const float e = unit24(hashCell(uint(c.x + 1), uint(c.y + 1), seed));
    return mix(mix(a, b, t.x), mix(d, e, t.x), t.y);
}
// engine/wind.h windGustFactor: 1 - gust/2 .. 1 + gust, patches ~120 m across carried downwind
float windGustFactor(float2 xz, float2 drift, float gust) {
    const float s = 1.0 / 120.0;
    const float2 q = xz - drift;
    const float n = 0.65 * valueNoise2(q * s, 0x57u) +
                    0.35 * valueNoise2(float2(q.x * s * 2.7 + 5.3, q.y * s * 2.7 - 1.9), 0x57u);
    return 1.0 + gust * (1.5 * n - 0.5);
}

// --- Surface primitives (kept byte-for-byte with scene.cpp) -----------------
// The noise the procedural surface library is built from. The library ITSELF is
// Vulkan's shaders/vulkan/surfaces.glsl (brick to road paint) and
// surface_{road,water,terrain}.metal, dispatched by surfaces.metal — all of
// which are concatenated after this file and depend on this noise.

// Lattice hash. The classic fract(sin(x)*43758) collapses once |x| outgrows
// float phase precision (~1e5) — routine here, where world-planar coords feed
// octaves like worldPos*37 before the *12.9898 — turning road grain and brick
// shading into BLOCKS on device. Hash the raw float BITS instead (xxhash-style
// avalanche): exact at any magnitude, and bit-identical across CPU / Metal /
// Vulkan (IEEE-754), so every backend now agrees per-brick. Pattern layouts
// reshuffle once relative to the old sin hash; statistics are unchanged.
float hash21(float a, float b) {
    uint h = as_type<uint>(a) * 0x85EBCA6Bu ^ as_type<uint>(b) * 0xC2B2AE35u;
    h = (h ^ (h >> 13)) * 0x27D4EB2Du;
    h ^= h >> 15;
    return float(h >> 8) * (1.0 / 16777216.0);
}
float vnoise2(float x, float y) {
    float xi = floor(x), yi = floor(y), xf = x - xi, yf = y - yi;
    float a = hash21(xi, yi), b = hash21(xi + 1.0, yi);
    float c = hash21(xi, yi + 1.0), d = hash21(xi + 1.0, yi + 1.0);
    float ux = xf * xf * (3.0 - 2.0 * xf), uy = yf * yf * (3.0 - 2.0 * yf);
    return a * (1.0 - ux) * (1.0 - uy) + b * ux * (1.0 - uy) +
           c * (1.0 - ux) * uy + d * ux * uy;
}
float fbm2(float x, float y) {
    float v = 0.0, amp = 0.5, f = 1.0;
    for (int i = 0; i < 4; ++i) { v += amp * vnoise2(x * f, y * f); f *= 2.0; amp *= 0.5; }
    return v;
}

