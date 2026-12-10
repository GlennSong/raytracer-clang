// THE GLOBALS (ADR-0372): set 0 as the scene's shaders see it -- the lights, the frame's (or a probe face's) view,
// the sky, the clustered lights and the frame's textures. Shared by mesh.frag and probe_relight.comp; one block, so
// the C++ GlobalsUBO has one mirror to keep in step.

const float PI = 3.14159265359;

#include "globals_block.glsl"
#include "sky_physical.glsl"
// THE UPSCALE'S DETAIL BIAS (ADR-0666): what a pixel's footprint is scaled by before procedural detail fades by it --
// 2^(the textures' LOD bias) upscaling, so asphalt grain and the ground's relief keep as at the window's size; 1 native.
// The procedural surfaces' derivative macros (surfaces.glsl, terrain_albedo.glsl) take it as DETAIL_FOOTPRINT.
float detailFootprint() { return g.taaJitter.w > 0.0 ? g.taaJitter.w : 1.0; }
#define DETAIL_FOOTPRINT detailFootprint()
// the clustered lights (light_clusters.h): every point and spot, each froxel's offset (low 24 bits) | count (high 8),
// and the froxels' index lists
layout(std430, set = 0, binding = 8) readonly buffer ClusterLightBuf { Light clusterLights[]; };
layout(std430, set = 0, binding = 9) readonly buffer ClusterCellBuf { uint clusterCells[]; };
layout(std430, set = 0, binding = 10) readonly buffer ClusterIndexBuf { uint clusterIndices[]; };

// The froxel a world point falls in (ADR-0361), found by projecting it with the frame's camera -- so any pass can ask,
// not only the scene pass's pixel: a probe's texel being relit (ADR-0373) or a reflection ray's hit (ADR-0376) that the
// camera also sees. Its list starts at `off` in clusterIndices and holds `n` lights. False when the lights are not
// clustered or the point is off the camera's view (behind it or past the frustum's sides): the caller then shades with
// the frame's 32, the sun first. (The scene pass gets its own pixel's tile: the projection is the one that drew it.)
bool clusterCellAt(vec3 worldPos, out uint off, out uint n) {
    off = 0u;
    n = 0u;
    if (g.clusterGrid.w == 0) return false;
    vec4 clip = g.viewProjection * vec4(worldPos, 1.0);
    if (clip.w <= 1e-4) return false;
    vec2 uv = clip.xy / clip.w * 0.5 + 0.5;   // (Vulkan's y down: uv.y is gl_FragCoord.y / height)
    if (any(lessThan(uv, vec2(-0.001))) || any(greaterThan(uv, vec2(1.001)))) return false;
    float depth = -(g.view * vec4(worldPos, 1.0)).z;
    int tx = clamp(int(uv.x * float(g.clusterGrid.x)), 0, g.clusterGrid.x - 1);
    int ty = clamp(g.clusterGrid.y - 1 - int(uv.y * float(g.clusterGrid.y)), 0, g.clusterGrid.y - 1);
    int sl = depth <= g.clusterDepth.x ? 0
           : clamp(int(log(depth / g.clusterDepth.x) * g.clusterDepth.y * float(g.clusterGrid.z)), 0, g.clusterGrid.z - 1);
    uint oc = clusterCells[(sl * g.clusterGrid.y + ty) * g.clusterGrid.x + tx];
    off = oc & 0xFFFFFFu;
    n = oc >> 24;
    return true;
}

// THE LIGHTS ROUND THE CAMERA IN WORLD BOXES (ADR-0640): the same lights binned (cluster_bin.comp's world mode) into a grid
// of boxes round the camera -- every lamp in a box whatever way the camera faces -- written after the froxels' cells
// with an 8-word header (its low corner, a box's side, the boxes along each axis, 1: written). For the points a ray's hit
// or a light probe reaches, which the camera may not see. False past the grid, or when it is not binned (the lights
// binned on the CPU, RT_GPU_CLUSTERS=0): the caller then asks the froxels, then takes the frame's 32.
bool worldLightCellAt(vec3 worldPos, out uint off, out uint n) {
    off = 0u;
    n = 0u;
    if (g.clusterGrid.w == 0) return false;
    const uint h = uint(g.clusterGrid.x * g.clusterGrid.y * g.clusterGrid.z);
    if (clusterCells[h + 7u] != 1u) return false;
    const vec3 lo = vec3(uintBitsToFloat(clusterCells[h]), uintBitsToFloat(clusterCells[h + 1u]), uintBitsToFloat(clusterCells[h + 2u]));
    const float side = uintBitsToFloat(clusterCells[h + 3u]);
    const ivec3 dims = ivec3(clusterCells[h + 4u], clusterCells[h + 5u], clusterCells[h + 6u]);
    const ivec3 c = ivec3(floor((worldPos - lo) / side));
    if (side <= 0.0 || any(lessThan(c, ivec3(0))) || any(greaterThanEqual(c, dims))) return false;
    const uint oc = clusterCells[h + 8u + uint((c.z * dims.y + c.y) * dims.x + c.x)];
    off = oc & 0xFFFFFFu;
    n = oc >> 24;
    return true;
}

layout(set = 0, binding = 1) uniform sampler2DArrayShadow shadowMap;
layout(set = 0, binding = 2) uniform sampler2D envEquirect;   // HDR env (counts.z==1)
layout(set = 0, binding = 3) uniform sampler2D brdfLut;       // split-sum BRDF LUT
layout(set = 0, binding = 4) uniform sampler2D terrainHorizonMap;   // mountain shadows
layout(set = 0, binding = 5) uniform sampler2D terrainNormalMap;    // the ground's slope per texel (ADR-0205)
layout(set = 0, binding = 6) uniform sampler2D terrainCoverMap;     // its cover weights per texel (ADR-0208)
layout(set = 0, binding = 7) uniform sampler2D terrainMacroMap;     // its convexity, wetness, rock tone, hardness (ADR-0208, -0209)
layout(set = 0, binding = 18) uniform sampler2D cloudShadowMap;     // the clouds' weather map (ADR-0386, -0387)
layout(set = 0, binding = 19) uniform sampler2D sceneOcclusionMap;  // the ambient occlusion (gtao.frag, ADR-0651): r, g its depth
layout(set = 0, binding = 23) uniform usampler2DArray glassShadowMap;  // the sun through glass, a layer a cascade (ADR-0658)

// THE REFLECTION PROBES (ADR-0373): their count (x), then each one's position (w 1: relit), box min, box max; and their
// relit cubes, a cube array with GGX mips (roughness 0 .. 1 over 5)
// the probes (ADR-0373/0374): x count, yz the plan grid's min corner, w its cell (m); x its size in cells, yzw the
// reflection rays' near, fade and roughest surface when they are on this frame (ADR-0376; w 0: off); each probe's
// position (w 1: relit), box min, box max; the grid's cells, each the two probes to try, (first + 1) | (second + 1) << 8
layout(std430, set = 0, binding = 16) readonly buffer ProbeBuf { vec4 probeCount; vec4 probeGridSize; vec4 probeData[192]; uint probeCells[]; };
layout(set = 0, binding = 17) uniform samplerCubeArray probeRadiance;

// The reflection toward R from P out of the probe whose box holds P -- the box's parallax corrected (the ray's exit
// from the box, seen from the probe) -- faded in from the box's walls; `fallback` (the sky's) where none does.
vec3 probeReflection(vec3 P, vec3 R, float roughness, vec3 fallback, bool indoor) {
    // the plan grid's cell (ADR-0374) names two street probes and an indoor one (ADR-0380): a street surface tries the
    // street's, an indoor one only the storey's -- the first relit one whose box holds P
    int k = int(probeGridSize.x);
    if (probeCount.x < 0.5 || k <= 0) return fallback;
    ivec2 gc = ivec2(floor((P.xz - probeCount.yz) / probeCount.w));
    if (any(lessThan(gc, ivec2(0))) || any(greaterThanEqual(gc, ivec2(k)))) return fallback;
    uint pair = probeCells[gc.y * k + gc.x];
    int best = -1;
    for (int j = indoor ? 2 : 0; j < (indoor ? 3 : 2) && best < 0; ++j) {
        int i = int((pair >> (8 * j)) & 0xFFu) - 1;
        if (i < 0) break;
        if (probeData[i * 3].w < 0.5) continue;
        vec3 lo = probeData[i * 3 + 1].xyz, hi = probeData[i * 3 + 2].xyz;
        if (all(greaterThanEqual(P, lo)) && all(lessThanEqual(P, hi))) best = i;
    }
    if (best < 0) return fallback;
    vec4 pos = probeData[best * 3];
    vec3 lo = probeData[best * 3 + 1].xyz, hi = probeData[best * 3 + 2].xyz;
    vec3 r = normalize(R);
    vec3 t1 = (hi - P) / r, t2 = (lo - P) / r;
    vec3 tf = max(t1, t2);
    float t = min(min(tf.x, tf.y), tf.z);
    vec3 d = P + r * t - pos.xyz;
    vec3 c = textureLod(probeRadiance, vec4(d, float(best)), roughness * 4.0).rgb;
    vec3 edge = min(P - lo, hi - P);
    float w = clamp(min(min(edge.x, edge.z), edge.y + 100.0) / 4.0, 0.0, 1.0);   // (4 m from a wall; not the floor)
    return mix(fallback, c, w);
}
