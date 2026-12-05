// THE GLOBALS (ADR-0372): set 0 as the scene's shaders see it -- the lights, the frame's (or a probe face's) view,
// the sky, the clustered lights and the frame's textures. Shared by mesh.frag and probe_relight.comp; one block, so
// the C++ GlobalsUBO has one mirror to keep in step.

const float PI = 3.14159265359;

struct Light {
    vec4 positionIntensity;   // xyz position (point/spot), w intensity
    vec4 directionInner;      // xyz direction (dir/spot), w innerCosAngle
    vec4 colorOuter;          // rgb color, w outerCosAngle
    vec4 typeRange;           // x type (0 point,1 directional,2 spot), y range
};

layout(set = 0, binding = 0) uniform Globals {
    mat4  viewProjection;
    mat4  view;
    mat4  invViewProjection;
    mat4  cascadeVP[4];
    vec4  cameraPosition;
    vec4  ambient;            // rgb = ambient tint * multiplier (IBL strength), w = facade glass reflectance scale
    vec4  cascadeSplit;       // far view-space depth of cascades 0..3
    ivec4 counts;             // x lightCount, y cascadeCount, z envMode, w debugView
    vec4  shadowParams;       // x normalBias, y pcfRadius, z mapSize, w strength
    vec4  skySunDir;          // xyz dir, w disc intensity
    vec4  skySunColor;
    vec4  skyZenith;
    vec4  skyHorizon;
    vec4  skyGround;
    vec4  skyCloud;
    Light lights[32];
    vec4  fog;                // rgb fog color, w density (0 = off)
    vec4  shadowTint;         // rgb artistic shadow tint, w ambientStrength
    vec4  wind1;              // xyz wind dir, w time (used by mesh.vert)
    vec4  wind2;              // xy gust patches' offset (m), z amplitude, w speed
    vec4  skyMoonDir;         // (sky.frag's members, declared to reach the tail)
    vec4  skyMoonSun;
    vec4  skyMoonLook;        // the moon's look (ADR-0642): x its radius, y its aureole's width (rad), z the aureole, w the
                              //   most of the screen's white its disc reaches
    vec4  skyCelX;
    vec4  skyCelY;
    vec4  skyCelZ;
    vec4  skyStars;
    vec4  skyCity;
    vec4  terrainHorizon;     // xy world origin, z 1/extent, w enabled
    vec4  terrainHorizon2;    // x encodeLo, y encodeHi - encodeLo, z 1: no impostor self-shadow (RT_IMPOSTOR_SELF_SHADOW=0),
                              // w 1: grass bent to the sky, not its ground (RT_GRASS_GROUND=0)
    vec4  viewerBoxA;         // the viewer's enclosure (SceneLighting::viewerBox*): xyz centre, w half along u (0: none)
    vec4  viewerBoxB;         // xy its axis u (x, z), z half across it, w half up
    vec4  glassMode;          // x 1: glass as a filter (0: the old glass, RT_GLASS=old; 2: none, RT_GLASS=none),
                              // y the ceiling over the viewer (0: none)
    vec4  terrainNormal;      // the terrain normal map (binding 5, ADR-0205): xy world origin, z 1/extent, w enabled
    vec4  terrainNormal2;     // x the camera distance it blends in from, y 1/(the blend's length),
                              // z 1: no surface relief (RT_TERRAIN_DETAIL=0, ADR-0207)
    vec4  terrainSurface;     // the cover + macro maps (bindings 6, 7, ADR-0208): xy world origin, z 1/extent, w enabled
    vec4  terrainSurface2;    // x the camera distance the cover map blends in from, y 1/(the blend's length)
    ivec4 clusterGrid;        // CLUSTERED LIGHTS (default; RT_CLUSTERED=0 off): x tilesX, y tilesY, z slices, w 1: on (bindings 8-10)
    vec4  clusterDepth;       // x the slices' near depth, y 1/log(far/near), z framebuffer width, w height
    vec4  skyPhysical;        // THE PHYSICAL SKY (ADR-0367; envMode 2): x ground radius, y camera height, z the active
    vec4  skyPhysical2;       //   light's top illuminance, w cos(sun radius); x disc visibility, y the other light's,
    vec4  skyPhysical3;       //   z top radius; x 1: the active light is the sun, y the celestial scale, z the glows'
                              //   emission into units (ADR-0369)
    vec4  skyPhysical4;       // the air for the aerial perspective: rgb Rayleigh /m, w its scale height;
    vec4  skyPhysical5;       //   x Mie extinction /m, y its scale height, z the air's density scale (RT_AERIAL, 1)
    vec4  skySH[9];           // the sky's light on surfaces: E / pi, order-2 spherical harmonics (ADR-0371)
    vec4  cloudShadow;        // THE CLOUDS' SHADOW (ADR-0387; the weather map, binding 18): xy its corner in the air, z
    vec4  cloudShadow2;       //   1/extent, w how much of the sun a cloud's heart takes (0: off); x, y the drift, z the
                              //   height the sun's line is read at (the deck's middle)
    vec4  cloudTypeBase;      // each cloud type's base and middle (m; middle <= base: not in this weather): the
    vec4  cloudTypeMid;       //   sun's line crosses each type at its own height (cloudShadow)
    vec4  aerialRange;        // x how far the aerial volume reaches (m: aerial_volume.comp's last slice)
    vec4  shadowBand;         // x the share of a cascade's depth range, at its far end, blended into the next
                              //   (cascade_fit.h kCascadeBlendBand, ADR-0582: its casters are culled by the same value)
    mat4  rainVP;             // THE RAIN MAP (ADR-0612): the shadow array's last layer, drawn from straight above round
    vec4  rainMap;            //   the camera; x 1: kept (it rains there), y mm an hour, z the depth bias, w the layer
    vec4  wet;                // SURFACES WET (ADR-0613/0614): x the ground's wetness at the camera (0: none), y the soaked
                              //   darkening, z the wetness the pores are full at, w the film's start
    vec4  wetLook;            //   x the film's roughness, y a wall's share of the film, z the porous smoothing, w grass
    vec4  wetClass;           //   porosity with no surface id: x metal, y glass, z paint, w foliage
    vec4  porosity[6];        //   porosity by surface id (RenderMaterial::Surface), 4 a vec4
    vec4  film[6];            //   the film's share by surface id (soil soaks it up)
    vec4  wetFilm;            //   ...x grass's, y foliage's; z a porous film's roughness, w the share of relief it keeps
    vec4  puddles;            // PUDDLES (ADR-0615): x the wetness they start at, y the most cover, z 1 / the dips' size,
                              //   w the gutter's share of a carriageway's half-width
    vec4  puddles2;           //   x the floor's darkening, y rain rings a second per m^2 per mm/h, z a ring's radius,
                              //   w the water's reflectance head-on
    vec4  puddle[6];          //   which surfaces hold them (by surface id), their share of the cover
    vec4  puddles3;           //   x the shore's width (in the dips' noise), y the wet rim's darkening
    vec4  people;             // PEOPLE WET (ADR-0616): x their clothes' porosity, y the film's roughness on them
    vec4  rainDrops;          // THE FALLING RAIN (ADR-0633, RainSystem from wetness.lua): x how far it has fallen (m,
                              //   the frame's clock), y the far streaks' length, z their brightness, w the share streaked
    vec4  rainWind;           //   xy the drops' slope (the wind's carry over their fall: m across per m down, world x, z),
                              //   z the slant at most, w the far streaks' end height above the ground (a distance share)
    vec4  rainParts;          //   which parts are drawn (the RT_RAIN_* switches): x the splash marks, y the far veil;
                              //   z the puddles' fill at the camera (ADR-0634: later and slower than the film)
} g;
#include "sky_physical.glsl"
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
