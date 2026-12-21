// Vulkan backend (ADR-0057, docs/vulkan-renderer-plan.md). Targets Linux and
// Windows. All Vulkan state is confined to this file (Impl); the rest of the
// engine sees only the Renderer seam. Surface creation and the required instance
// extensions come through the Window seam so no GLFW symbol appears here.
//
// Phase 0: instance/device/swapchain bring-up + a cleared frame.
// Phase 1: vertex/index buffer upload, a global UBO + per-frame descriptor set,
//          a forward graphics pipeline (SPIR-V loaded from RT_VULKAN_SHADER_DIR),
//          and lit single-mesh draws with push-constant model+material.
// Later phases add the full forward pass, shadows, IBL, and the post stack.

#include "vulkan_renderer.h"

#include "../window.h"
#include "../../log.h"
#include "../../slot_map.h"
#include "../../engine/vertex_pack.h"
#include "../../engine/sky/sky_atmosphere.h"   // evalIrradianceSH: the sky's light straight down into the water
#include "../light_clusters.h"   // buildClusters (clustered lights, RT_CLUSTERED)
#include "../light_jump.h"       // lightJumped (a skip of the clock: the probes afresh, ADR-0644)
#include "../temporal_aa.h"      // the jitter, the reprojection, a camera cut (ADR-0661)
#include "../probe_grid.h"       // buildProbeGrid (ADR-0374)
#include "../cascade_fit.h"      // computeCascadeFits, sphereInCascade (ADR-0580)
#include "rt_measure.h"           // RT_RT_MEASURE: what ray tracing would cost (phase 3c)
#include "rt_scene.h"             // the near scene for rays (ADR-0376)

#include <vulkan/vulkan.h>
// GPU memory: AMD's Vulkan Memory Allocator (third_party/VulkanMemoryAllocator, compiled
// once in vma_impl.cpp). Meshes and textures are suballocated from its blocks, not given
// a vkAllocateMemory each (ADR-0094).
#define VMA_STATIC_VULKAN_FUNCTIONS 1
#define VMA_DYNAMIC_VULKAN_FUNCTIONS 0
#include "vk_mem_alloc.h"

#ifdef RT_ENABLE_IMGUI
#include "imgui.h"
#include "backends/imgui_impl_vulkan.h"
#endif

#include <algorithm>
#include <iterator>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>

// PNG output for frame capture (declarations only; the stb implementation is
// compiled once with the importer's vendored copy — same as the Metal backend).
#include "../../../third_party/tinygltf/stb_image_write.h"

// Tileable Perlin-Worley 3D noise bake for the volumetric clouds — the SAME
// CPU header the Metal backend uses (pure C++, disk-cached in cache/clouds/),
// so both backends march identical noise fields.
#include "../cloud_noise.h"
#include <map>
#include <vector>
#ifdef RT_HAVE_FSR2
#include "ffx_fsr2.h"      // FSR 2 (ADR-0664): the pinned submodule's core and Vulkan backend (rt_fsr2)
#include "ffx_fsr2_vk.h"
#endif
#ifdef RT_HAVE_DLSS
#include "renderer/vulkan/dlss/dlss_ngx.h"   // DLSS (ADR-0665): only with the fetched SDK (tools/fetch_dlss.sh)
#endif

#ifndef RT_VULKAN_SHADER_DIR
#define RT_VULKAN_SHADER_DIR "shaders/vulkan"
#endif

namespace engine {

namespace {

constexpr int MAX_FRAMES_IN_FLIGHT = 2;
constexpr int RT_MAX_CASCADES = 4;
constexpr VkFormat kDepthFormat = VK_FORMAT_D32_SFLOAT;
constexpr VkFormat kHdrFormat = VK_FORMAT_R16G16B16A16_SFLOAT;
constexpr VkFormat kAoFormat = VK_FORMAT_R16G16_SFLOAT;   // the ambient occlusion: r visibility, g its view depth (m)
// ...faded out with distance (ADR-0128): contact shadow means nothing past a few hundred metres. The depth prepass
// draws out to the far end (kPrepassReach).
constexpr float kAoFadeNear = 120.0f, kAoFadeFar = 350.0f;

#if defined(NDEBUG)
constexpr bool kEnableValidation = false;
#else
constexpr bool kEnableValidation = true;
#endif

const char* kValidationLayer = "VK_LAYER_KHRONOS_validation";

// Packed float vertex uploaded to the GPU. The engine Vertex uses Real (double)
// Vec3s; the GPU wants tightly packed floats, so uploadMesh converts.
struct GpuVertex {
    float position[3];
    float normal[3];
    float tangent[3];
    float texcoord[2];
    float color[3];
};

// THE STANDARD VERTEX (ADR-0096): 32 bytes where GpuVertex is 56. Position stays float
// (a metre-scale city at kilometres from its origin needs it); the normal and tangent are
// unit vectors, so two snorm16 octahedral components each hold them to ~0.003 deg; the UV
// stays float (world-planar and station UVs run to thousands); the tint is an 8-bit
// colour in [0, 1]. uploadMesh() picks it per mesh from the data -- a mesh that does not
// fit (a tint above 1, a tangent slot that carries data: terrain's morph target) keeps
// GpuVertex, the FULL layout, and draws through the full twin of the same pipeline.
struct GpuVertexPacked {
    float position[3];
    int16_t normal[2];    // octahedral, snorm16
    int16_t tangent[2];   // octahedral, snorm16
    float texcoord[2];
    uint8_t color[4];     // unorm8; alpha unused
};
static_assert(sizeof(GpuVertexPacked) == 32, "the standard vertex is 32 bytes");

// THE LIGHTS' WORLD GRID (ADR-0640): boxes of kWorldLightSide m round the camera -- kWorldLightX x kWorldLightY x
// kWorldLightX of them, +-64 m across and +-24 m up -- binned after the froxels by cluster_bin.comp, behind an 8-word
// header (globals.glsl worldLightCellAt), for the points the rays and the light probes reach
constexpr int kWorldLightX = 16, kWorldLightY = 6;
constexpr float kWorldLightSide = 8.0f;
constexpr uint32_t kWorldLightHeader = 8, kWorldLightCells = kWorldLightX * kWorldLightY * kWorldLightX;

// WHAT A RAY'S HIT TAKES OF THE SCENE PASS'S LOOK (ADR-0640; rt_hit.glsl's rtHitLook): 1 its procedural surface's colour,
// 2 the wet's darkening, 4 the lights round the camera by the world grid. All on; the A/B switches turn one off.
static uint32_t rtHitLookBits() {
    static const uint32_t bits = [] {
        const auto off = [](const char* name) { const char* e = std::getenv(name); return e && e[0] == '0'; };
        return (off("RT_GI_HIT_SURFACES") ? 0u : 1u) | (off("RT_GI_HIT_WET") ? 0u : 2u) | (off("RT_GI_HIT_WORLD_LIGHTS") ? 0u : 4u);
    }();
    return bits;
}

// Unit vector -> octahedral snorm16 pair: engine::octEncode (engine/vertex_pack.h), shared with the bundle's
// compact meshes so a bake stores exactly what is uploaded (ADR-0224).
using engine::octEncode;

// Which layout a mesh can take. Full when its tangent slot carries data (the mesh says so:
// RenderMesh::tangentIsData) or a tint leaves [0, 1] (8 bits would clamp it). A tangent of
// any other length is a direction -- generators emit raw edge vectors, and mesh.vert
// normalises -- so packing it as a unit vector loses nothing.
enum class VertexFit { Packed, FullHdrColor, FullTangentData };
VertexFit vertexFitFor(const RenderMesh& mesh) {
    if (mesh.tangentIsData) return VertexFit::FullTangentData;
    for (const Vertex& v : mesh.vertices) {
        const Vec3& c = v.color;
        if (c.x < 0 || c.y < 0 || c.z < 0 || c.x > 1.0001 || c.y > 1.0001 || c.z > 1.0001) return VertexFit::FullHdrColor;
    }
    return VertexFit::Packed;
}

// One light, packed into 4 vec4 (std140). Mirrors the Light struct in the
// shaders. Maps the engine's GPULight fields: positionIntensity = (pos, intensity),
// directionInner = (dir, innerCos), colorOuter = (color, outerCos),
// typeRange = (type, range, _, _). type: 0 point, 1 directional, 2 spot.
// shadow = (the radius its shadow rays aim over, _, _, _): 0 casts none (ADR-0667).
struct GpuLight {
    float positionIntensity[4];
    float directionInner[4];
    float colorOuter[4];
    float typeRange[4];
    float shadow[4];
};
static_assert(sizeof(GpuLight) == 80, "globals_block.glsl's Light: five vec4");

// std140-compatible global uniforms (set 0, binding 0). Mirrors the Globals
// block in shaders/vulkan/{mesh,sky}.*. Offsets: viewProjection 0, view 64,
// invViewProjection 128, cascadeVP 192, cameraPosition 448, ambient 464,
// cascadeSplit 480, counts 496, shadowParams 512, sky* 528..608, lights 624.
struct GlobalsUBO {
    float    viewProjection[16];
    float    view[16];
    float    invViewProjection[16];  // inverse of the flipped VP (skybox ray, IBL)
    float    cascadeVP[4][16];       // per-cascade light view-projection (CSM)
    float    cameraPosition[4];
    float    ambient[4];             // rgb = ambient tint * multiplier (IBL strength)
    float    cascadeSplit[4];        // far view-space depth of cascades 0..3
    int32_t  counts[4];              // x lightCount, y cascadeCount, z envMode, w debugView
    float    shadowParams[4];        // x normalBias, y pcfRadius, z mapSize, w strength
    // Procedural sky (ADR-0016), mirrored from SceneLighting::sky.
    float    skySunDir[4];           // xyz toward sun, w sun disc intensity
    float    skySunColor[4];         // rgb
    float    skyZenith[4];
    float    skyHorizon[4];
    float    skyGround[4];
    float    skyCloud[4];            // x coverage, y density, z scale, w time
    GpuLight lights[32];
    // Appended after the lights array so every earlier offset is unchanged (and
    // shaders that don't read these can omit them).
    float    fog[4];                 // aerial-perspective fog (ADR-0016); w 0 = off
    float    shadowTint[4];          // rgb artistic shadow tint, w ambientStrength
    float    wind1[4];               // xyz wind direction, w wind time (seconds)
    float    wind2[4];               // xy the gust patches' offset (m), z sway amplitude (FLAG_WIND), w speed
    // The moon (the month): xyz toward the moon, w disc radiance scale (0 =
    // below the horizon); xyz the TRUE sun direction the disc is lit from
    // (skySunDir carries the active light — the moon itself at night), w
    // lit fraction. Read by sky.frag only.
    float    skyMoonDir[4];
    float    skyMoonSun[4];
    float    skyMoonLook[4];     // the moon's look (ADR-0642): x radius, y aureole width (rad), z aureole, w peak of white
    // The stars: the celestial frame in local space (xyz each), and
    // skyStars = (visibility, milky-way strength, 0, 0). sky.frag only.
    float    skyCelX[4];
    float    skyCelY[4];
    float    skyCelZ[4];
    float    skyStars[4];
    float    skyCity[4];             // x,y unit XZ toward the city, z light pollution
    // Terrain horizon map (set 0 binding 4): xy world origin, z 1/extent,
    // w enabled; then x encodeLo, y (encodeHi - encodeLo). mesh.frag only.
    float    terrainHorizon[4];
    float    terrainHorizon2[4];
    // The viewer's enclosure (SceneLighting::viewerBox*): A xyz centre, w half along u (0 = none); B xy the axis u
    // (x, z), z half across it, w half up. glassMode: x 1 = glass as a filter, 0 = the old glass (RT_GLASS=old),
    // 2 = no glass (RT_GLASS=none, the reference for an A/B); y the ceiling over the viewer (0: none).
    float    viewerBoxA[4];
    float    viewerBoxB[4];
    float    glassMode[4];
    // Terrain normal map (set 0 binding 5, ADR-0205): xy world origin, z 1/extent, w enabled; and x the camera distance
    // it starts blending in at, y 1/(the blend's length), z 1: no surface relief (RT_TERRAIN_DETAIL=0, ADR-0207)
    float    terrainNormal[4];
    float    terrainNormal2[4];
    // Terrain cover + macro maps (set 0 bindings 6, 7; ADR-0208): xy world origin, z 1/extent, w enabled; and x the
    // camera distance the cover map blends in from, y 1/(the blend's length)
    float    terrainSurface[4];
    float    terrainSurface2[4];
    // CLUSTERED LIGHTS (on by default, RT_CLUSTERED=0 off; renderer-realism phase 1): x tilesX, y tilesY, z slices, w 1: on (bindings 8-10);
    // and x the slices' near depth, y 1/log(far/near), z the framebuffer's width, w its height
    int32_t  clusterGrid[4];
    float    clusterDepth[4];
    // THE PHYSICAL SKY (ADR-0367; envMode counts.z = 2): x the ground radius, y the camera's height above it, z the
    // active light's illuminance above the air (units), w cos(the sun's angular radius); and x the disc's visibility,
    // y the other light's illuminance above the air, z the top of the atmosphere's radius; and x 1 when the active light
    // is the sun (its disc is drawn; the moon draws as itself), y the scale the stars, the moon's disc and the city's
    // glow take into units
    float    skyPhysical[4];
    float    skyPhysical2[4];
    float    skyPhysical3[4];
    // ...the air at sea level for the aerial perspective (ADR-0369): rgb Rayleigh scattering /m, w its scale height; and
    // x Mie extinction /m, y its scale height, z the level's aerial density
    float    skyPhysical4[4];
    float    skyPhysical5[4];
    // THE SKY'S LIGHT ON SURFACES (ADR-0371): its E / pi as nine spherical-harmonic coefficients (rgb each; mesh.frag)
    float    skySH[9][4];
    float    cloudShadow[4];     // THE CLOUDS' SHADOW (ADR-0387, binding 18): xy the map's corner in the air, z 1/extent, w strength
    float    cloudShadow2[4];    // xy the drift, z the height the sun's line is read at
    // ...and where each of the four cloud types stands, base and middle (m; middle <= base: not in this weather), for
    // the line to cross each type at its own height (lighting_common.glsl cloudShadow)
    float    cloudTypeBase[4];
    float    cloudTypeMid[4];
    float    aerialRange[4];     // x the aerial volume's far end (kAerialFar), for mesh.frag's lookup
    float    shadowBand[4];      // x the cascades' blend band (cascade_fit.h kCascadeBlendBand: the one value, ADR-0582)
    // THE RAIN MAP (ADR-0612, #377 step 2): its view-projection (the shadow array's last layer, drawn from straight
    // above round the camera), and x 1: kept (it rains at the camera), y the rain's mm an hour there, z the depth bias a
    // point must clear to be the first thing the rain meets, w the layer
    float    rainVP[16];
    float    rainMap[4];
    // SURFACES WET (ADR-0613/0614): x the ground's wetness at the camera (0: no wet shading), y the soaked darkening,
    // z the wetness the pores are full at, w the film's start; then the film's roughness, a wall's share of it, the
    // porous smoothing, grass's porosity; metal's, glass's, paint's, foliage's; and the porosity by surface id
    float    wet[4];
    float    wetLook[4];
    float    wetClass[4];
    float    porosity[24];
    float    film[24];           // ...the film's share by surface id
    float    wetFilm[4];         // ...x grass's, y foliage's; z a porous film's roughness, w the relief it keeps
    float    puddles[4];         // PUDDLES (ADR-0615): x start, y cover, z 1 / dip size, w the gutter's share
    float    puddles2[4];        //   x the floor's darkening, y rings a second per m^2 per mm/h, z a ring's radius
    float    puddle[24];         //   which surfaces hold them, by id
    float    puddles3[4];        //   x the shore's width, y the wet rim's darkening
    float    people[4];          // PEOPLE WET (ADR-0616): x their clothes' porosity, y the film's roughness on them
    float    rainDrops[4];       // THE FALLING RAIN (ADR-0633): fallen m, the far streaks' length, brightness, density
    float    rainWind[4];        //   the drops' slope (x z), the slant at most, the streaks' end height share
    float    rainParts[4];       //   which parts are drawn: x the splash marks, y the far veil
    float    aoApply[4];         // THE AMBIENT OCCLUSION (ADR-0651): x 1 on, yz the framebuffer's size (px)
    // TEMPORAL ANTI-ALIASING (ADR-0661): viewProjection carries the frame's jitter, these do not (all y-flipped):
    // this frame's, last frame's, this frame's un-jittered clip -> last frame's clip, and xy the jitter in device
    // units, z 1: the resolve runs this frame
    float    viewProjectionNoJitter[16];
    float    prevViewProjection[16];
    float    taaReproject[16];
    float    taaJitter[4];
    // THE MOTION (ADR-0662): x the first previous-pose row in the instance buffer, y the crowd's previous rows' offset
    // (both uint bits), z the sea's wave clock's step since last frame (s), w the first skinned crowd row (ADR-0691);
    // prevWind1/2: last frame's wind1/wind2
    uint32_t motionRows[4];
    float    prevWind1[4];
    float    prevWind2[4];
    // LAMP SHADOWS (ADR-0667): x 1 when lamp_shadow.comp wrote this frame's mask
    float    lampShadow[4];
    // THE RAIN'S NEAR LIGHT (ADR-0668): x 1 when rain_light.comp wrote this frame's picture; the sheets' radii (m)
    float    rainLit[4];
    float    rainRings[4];
};

// Volumetric-cloud uniforms (mirrors shader_types.h CloudUniforms; every
// member is vec4-aligned so the plain-float layout IS the std140 layout).
struct CloudUniformsGPU {
    float invViewProjection[16];
    float cameraPosition[4];
    float sunDirection[4];
    float sunColor[4];        // rgb, w intensity
    float skyAmbient[4];      // rgb ambient, w time
    float planetCenter[4];
    float layer[4];           // x bottom, y top, z planetRadius, w domainMode
    float params[4];          // x coverage, y densityScale, z noiseScale, w wind
    float march[4];           // x viewSteps, y lightSteps, z phaseG, w farDistance
    float detail[4];          // x detailStrength, y 1: the old coherent march offset (the A/B), z 1: reproject by cloud depth, w unused
    float prevViewProjection[16];   // last frame's (the history's reprojection, clouds_resolve.frag)
    float frame[4];                 // x dither offset in [0,1), y history weight (0: reset)
    // THE CLOUD TYPES (ADR-0336): each type's height profile, and its density, erosion and anvil; the live type range
    float typeProfile[4][4];
    float typeParams[4][4];         // x density, y erosion, z anvil, w unused
    float typeRange[4];             // x lo, y hi along the type axis (0 stratus .. 1 cumulonimbus), zw unused
    float wind[4];                  // xy the clouds' drift so far (x, z m: ADR-0337), zw unused
    // THE WEATHER MAP (ADR-0386): each type's heights, the map's square in the air, the shape noise's scale
    float typeHeights[4][4];        // x base, y top (m; top <= base: the deck's span)
    float mapRect[4];               // x originX, y originZ, z 1 / extent, w 1: the map places the clouds
    float shape[4];                 // x the shape noise's frequency against noiseScale, yz the cirrus's sweep
    float flash[4];                 // a lightning flash in the cloud (ADR-0635): xyz where, w its light, pre-exposed
};

// Per-draw push constants for the forward pass (120 <= 128 B).
// THE MOTION TARGET'S "NOTHING DRAWN HERE" (ADR-0662): far past any real motion (a whole screen is 1 in uv); taa.frag
// takes a pixel holding it to have moved with the camera alone
constexpr float kMotionNone = 30000.0f;
// ...and the debug view that shows it (`view 19`): taa.frag draws it in place of the resolve
constexpr int kMotionView = 19;
constexpr int kTaaMaskView = 20;   // the resolve's guards: reactive, open sky, disocclusion (ADR-0663)

struct MeshPush {
    // The model matrix moved to the instance buffer (ADR-0097); these 64 bytes carry the
    // MATERIAL FEATURES (ADR-0098): [0] triplanarScale, variation, topAmount, topThreshold;
    // [1] topColor rgb, topNoiseScale; [2] normalStrength, -, -, -; [3] reserved.
    float    features[16];
    float    albedoMetallic[4];  // rgb albedo, a metallic
    float    emissionRough[4];   // rgb emission, a roughness
    uint32_t surfaceFlags[4];    // x surfaceId, y rawFlags, z textureFlags
    float    morphStart;         // CDLOD terrain morph band (terrain.vert only)
    float    morphEnd;
};

// Per-draw push constants for the shadow (depth-only) pass: the cascade's light
// view-projection and the model matrix (128 B = the guaranteed push limit).
struct ShadowPush {
    float lightViewProj[16];
    float model[16];
};

// Composite (tonemap) push constants.
struct CompositePush {
    float    exposure;
    int32_t  tonemapOp;      // 0 = ACES, 1 = AgX
    float    gradeContrast;
    float    gradeSaturation;
    int32_t  bloomEnabled;
    float    bloomIntensity;
    float    taaSharpen;     // the temporal resolve's sharpen (ADR-0661): 0 none (no resolve this frame)
    int32_t  unused0;        // (the AO multiply's other, gone: mesh.frag occludes the indirect light, ADR-0651)
    int32_t  ssrEnabled;
    int32_t  lensEnabled;
    float    lensK1;          // Brown radial distortion
    float    lensK2;
    float    lensCA;          // lateral chromatic aberration
    float    lensVignette;
    float    lensAspect;      // width / height
    int32_t  debugView;      // 0 normal; 1 AO/2 SSR/4 normals composite-side,
                             // 3/5/6/7/8 raw HDR (mesh.frag writes them)
    int32_t  dofEnabled;     // 1 → read the DOF-blurred scene instead of HDR
    int32_t  pad0[3];        // GLSL starts the vec4 below on a 16-byte boundary (offset 80)
    // UNDER THE WATER (#58, SceneLighting::underwater): x active, y surface y, z visibility (m), w time (s)
    float    underwater[4];
    float    underwaterColor[4];   // rgb water colour
};
static_assert(sizeof(CompositePush) <= 128, "composite push constants must fit the guaranteed 128 bytes");
static_assert(offsetof(CompositePush, underwater) == 80, "composite.frag's vec4 underwater sits at offset 80");

// Bloom pass push constants. dir is the blur direction in texels (0 for the
// bright pass); threshold/knee used by the bright pass only.
struct BloomPush {
    float texelX, texelY;
    float dirX, dirY;
    float threshold;
    float knee;
    float brightPass;        // 1.0 = bright-pass (threshold), 0.0 = blur
    float _pad;
};

// The ambient occlusion's push constants (gtao.frag, ADR-0651).
struct GtaoPush {
    float invProjection[16];   // clip (y down) -> view
    float params[4];           // x radius (m), y intensity, z AO texels per metre at 1 m, w slices
    float params2[4];          // x steps per side, y z the far fade (m), w 1: on
    float params3[4];          // x this frame's turn of the sample pattern (0..63); yzw unused
};
static_assert(sizeof(GtaoPush) <= 128, "gtao push constants must fit the guaranteed 128 bytes");

// ...and its blur's (gtao_blur.frag): one texel along the blur's axis, in uv.
struct AoBlurPush {
    float stepX;
    float stepY;
};

// SSR push constants.
struct SsrPush {
    float maxRayDist;
    float thickness;
    float maxRoughness;
    float blendStrength;
};

// Depth-of-field push constants (thin-lens CoC + gather params). Mirrors Metal's
// DOFUniforms; texel is 1/resolution for the gather offsets.
struct DofPush {
    float focusDistance;   // world units
    float focalLength;     // meters
    float aperture;        // diameter, meters
    float cocScale;        // sensor meters → pixels
    float maxCocPixels;
    float texelX;
    float texelY;
    float _pad;
};

struct GpuMesh {
    VkBuffer vertexBuffer = VK_NULL_HANDLE;
    VmaAllocation vertexAlloc = nullptr;
    VkBuffer indexBuffer = VK_NULL_HANDLE;
    VmaAllocation indexAlloc = nullptr;
    uint32_t indexCount = 0;
    BoundingSphere bounds;
    VkDeviceSize allocated = 0;   // device bytes the driver reserved (memoryReport)
    VkDeviceSize data = 0;        // ...of which vertex + index data
    bool packed = false;          // GpuVertexPacked (32 B) or GpuVertex (56 B): picks the pipeline twin
    uint8_t fit = 0;              // VertexFit, for the counts
    VkDeviceSize vertexData = 0;  // vertex bytes alone
    size_t vertexCount = 0;
};

struct GpuTexture {
    VkImage image = VK_NULL_HANDLE;
    VmaAllocation alloc = nullptr;
    VkImageView view = VK_NULL_HANDLE;
    VkDeviceSize allocated = 0;
};

// Material texture slots, in the order the fragment shader samples them and the
// textureFlags bits are assigned (matching the Metal backend): 0 albedo,
// 1 metallic-roughness, 2 normal, 3 AO, 4 emissive.
struct DrawItem {
    MeshHandle mesh;
    MeshPush push;
    std::array<TextureHandle, 5> textures;   // albedo, MR, normal, AO, emissive
    float opacity = 1.0f;                     // < 1 → transparent pass (back-to-front)
    float sortPos[3] = {0, 0, 0};             // where it stands, for the transparent sort
    bool  terrain = false;                    // → terrainPipeline (CDLOD morph in vert)
    // INSTANCED (ADR-0097): the model matrices are rows [firstInstance, +instanceCount) of the
    // frame's instance buffer, read by the vertex shader at instance rate. drawMesh is a
    // one-instance draw; drawMeshInstanced is one draw for the whole visible set.
    uint32_t firstInstance = 0, instanceCount = 1;
    // WHERE IT IS: a world bounding sphere round every instance (radius < 0: unknown, always drawn). The shadow
    // cascades cull against it -- each cascade used to draw the whole frame's queue (the island: 9.7 ms of GPU,
    // three times the recording)
    float worldCenter[3] = {0, 0, 0};
    float worldRadius = -1.0f;
    // a GPU crowd kind: its instances are crowd.comp's (crowdInst) and its count an indirect command (crowdCmds)
    bool crowd = false;
    uint32_t crowdCmd = 0;
    bool crowdShadow = false;   // ...and its kind casts a shadow (the near walkers', ADR-0528)
    bool crowdSkinned = false;  // ...and is posed by joint palettes (ADR-0691)
    uint8_t drawClass = 0;      // Renderer::drawClassHint as it was drawn: the shadow statistics' grouping only
};

// The sphere round a mesh's bounds under a transform (its largest axis scale), into an item's world bounds.
static void sphereOf(const BoundingSphere& b, const Mat4& t, Vec3& c, Real& r) {
    c = instanceCentre(t, b.center);   // affine: the bottom row is data (rt_math.h)
    r = b.radius * instanceScale(t);
}

bool hasValidationLayer() {
    uint32_t count = 0;
    vkEnumerateInstanceLayerProperties(&count, nullptr);
    std::vector<VkLayerProperties> layers(count);
    vkEnumerateInstanceLayerProperties(&count, layers.data());
    for (const VkLayerProperties& l : layers)
        if (std::strcmp(l.layerName, kValidationLayer) == 0) return true;
    return false;
}

VKAPI_ATTR VkBool32 VKAPI_CALL debugCallback(
    VkDebugUtilsMessageSeverityFlagBitsEXT severity,
    VkDebugUtilsMessageTypeFlagsEXT, const VkDebugUtilsMessengerCallbackDataEXT* data, void*) {
    if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT)
        LOG_ERROR("[vulkan] %s", data->pMessage);
    else if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT)
        LOG_WARN("[vulkan] %s", data->pMessage);
    return VK_FALSE;
}

// Minimal IEEE-754 float→half (RGBA16F env upload). Ignores subnormals/rounding
// — fine for an environment map.
uint16_t floatToHalf(float f) {
    uint32_t x;
    std::memcpy(&x, &f, 4);
    uint32_t sign = (x >> 16) & 0x8000u;
    int32_t exp = static_cast<int32_t>((x >> 23) & 0xff) - 127 + 15;
    uint32_t mant = x & 0x7fffffu;
    if (exp <= 0) return static_cast<uint16_t>(sign);
    if (exp >= 31) return static_cast<uint16_t>(sign | 0x7c00u);
    return static_cast<uint16_t>(sign | (static_cast<uint32_t>(exp) << 10) | (mant >> 13));
}

std::vector<char> readFile(const std::string& path) {
    std::ifstream f(path, std::ios::ate | std::ios::binary);
    if (!f) return {};
    size_t size = static_cast<size_t>(f.tellg());
    std::vector<char> buf(size);
    f.seekg(0);
    f.read(buf.data(), static_cast<std::streamsize>(size));
    return buf;
}

// Pack a row-major engine Mat4 (M*v convention) into a column-major float[16] for
// GLSL, matching the Metal backend's toSimd transpose. flipY negates clip-space
// row 1, applying the Vulkan Y-flip once at upload so the shaders stay clean.
void packMat4(const Mat4& m, float* out, bool flipY) {
    for (int col = 0; col < 4; ++col)
        for (int row = 0; row < 4; ++row)
            out[col * 4 + row] = static_cast<float>(m.m[row][col]);
    if (flipY)
        for (int col = 0; col < 4; ++col) out[col * 4 + 1] = -out[col * 4 + 1];
}

}  // namespace

struct VulkanRenderer::Impl {
    Window* window = nullptr;
    int width = 0;
    int height = 0;

    VkInstance instance = VK_NULL_HANDLE;
    VkDebugUtilsMessengerEXT debugMessenger = VK_NULL_HANDLE;
    VkSurfaceKHR surface = VK_NULL_HANDLE;

    VkPhysicalDevice physicalDevice = VK_NULL_HANDLE;
    VkPhysicalDeviceMemoryProperties memProps{};
    bool depthClamp = false;   // the device clamps depth (shadow pancaking: createShadowPipeline)
    // RAY QUERIES (renderer-realism phase 3c, ADR-0376): the device has acceleration structures and ray queries on, and
    // mesh buffers carry device addresses so a bottom-level build can read them. Vulkan 1.2 and the extensions needed;
    // RT_RT_REFLECT=0 leaves it all off.
    bool rayQuery = false;
    RtScene rt;                                  // the near acceleration structures (rt_scene.h)
    std::vector<RtScene::Instance> rtInstances;  // what the engine last handed over, mesh buffers resolved
    // ...and each one's row for the rays' hit shading (rt_reflect.comp RtInst: 64 bytes), by its custom index
    struct RtInstGpu {
        float albedoRough[4];
        float emissionMetal[4];
        VkDeviceAddress vertices, indices;
        uint32_t strideWords, packed, flags, pad;   // (pad: the material's opacity, a float's bits -- ADR-0648)
    };
    static_assert(sizeof(RtInstGpu) == 64, "rt_reflect.comp's RtInst");
    std::vector<RtInstGpu> rtRows;
    // THE STATIC HALF, RESOLVED (ADR-0623): kept from one static pick to the next -- its instances, rows and distances in
    // step -- and merged with the movers into rtInstances / rtRows each frame
    std::vector<RtScene::Instance> rtStatic, rtMovers;
    std::vector<RtInstGpu> rtStaticRows, rtMoverRows;
    std::vector<Real> rtStaticDist, rtMoverDist;
    uint64_t rtStaticRevision = ~0ull;
    // (one instance's buffers, transform and hit-shading row; false: its mesh is gone or empty)
    bool resolveRay(const Renderer::RayInstance& r, RtScene::Instance& in, RtInstGpu& row);
    // the hit-shading rows uploaded for this frame's slot (by the first pass that wants them: the probes or the rays)
    uint64_t rtRowsUploadedFrame = ~0ull;
    bool uploadRtRows(int f);
    // THE LIGHT PROBES (ADR-0627; shaders/vulkan/gi_common.glsl): their two atlases (irradiance, distance), their state
    // (the header gi_common's GiState reads -- the boxes, written each frame -- and a row a storage slot), the update
    // pass (gi_update.comp) and its set; set 0 bindings 20-22 for every shader that lights a surface. Off: a one-probe
    // stand-in the shaders never read (giParams.x 0).
    Renderer::GiSettings giSet;
    VkImage giIrrImage = VK_NULL_HANDLE, giDistImage = VK_NULL_HANDLE;
    VkDeviceMemory giIrrMemory = VK_NULL_HANDLE, giDistMemory = VK_NULL_HANDLE;
    VkImageView giIrrView = VK_NULL_HANDLE, giDistView = VK_NULL_HANDLE;
    VkBuffer giStateBuf = VK_NULL_HANDLE;
    VkDeviceMemory giStateMem = VK_NULL_HANDLE;
    // LAST FRAME'S PROBES (ADR-0646): the atlases and slots as the update found them, what its rays' bounce reads -- not
    // the ones its own dispatch is writing (a tile half-written by a neighbouring group)
    VkImage giPrevIrrImage = VK_NULL_HANDLE, giPrevDistImage = VK_NULL_HANDLE;
    VkDeviceMemory giPrevIrrMemory = VK_NULL_HANDLE, giPrevDistMemory = VK_NULL_HANDLE;
    VkImageView giPrevIrrView = VK_NULL_HANDLE, giPrevDistView = VK_NULL_HANDLE;
    VkBuffer giPrevSlotBuf = VK_NULL_HANDLE;
    VkDeviceMemory giPrevSlotMem = VK_NULL_HANDLE;
    // THE PROBES READ BACK (`gi?`): a host buffer the slot table and the irradiance atlas are copied into once on request,
    // read when that frame's fence has passed
    bool giDumpWanted = false;
    int giDumpSlot = -1;                       // (the frame slot whose commands hold the copy; -1 none pending)
    VkBuffer giDumpBuf = VK_NULL_HANDLE;
    VkDeviceMemory giDumpMem = VK_NULL_HANDLE;
    VkDeviceSize giDumpBytes = 0;
    GiProbeDump giDumpLast;
    void readGiDump();
    int giProbes = 0, giPerRow = 1, giRows = 1;   // (every slot: the boxes' and the room probes' pool)
    int giCameraProbes = 0;                       // the boxes' probes: slots [0, giCameraProbes)
    // THE ROOM PROBES (room-probes plan step 2): a pool of kRoomPool slots after the boxes', filled with the positions
    // Renderer::setRoomProbes hands over (the rooms of the camera's storey and the ones above and below), gathered by
    // the same update in a second dispatch; a new grid's points are marked unfilled so its first gather takes no old
    // light. STEP 5, NO POP: a grid in the next set too keeps its slots and its light (the storeys kept as the camera
    // climbs); a new one's light comes in over its ramp once a full turn of the dispatches has gathered it, and a dropped
    // one's goes over the same before its slots are let go
    static constexpr int kRoomPool = 8192;
    std::vector<Vec3> giRoomPos;                       // (by slot in the pool)
    std::vector<uint8_t> giRoomPlaced;                 // (a grid point that is no probe: never gathered, never read)
    static constexpr int kRoomGridMax = 128;
    struct RoomHeld {
        Renderer::RoomProbeGrid grid;   // (grid.first: its first slot in the pool)
        int points = 0;
        int gatherLeft = 0;             // probes the room dispatches pass before every one of its probes has been gathered
        double readyAt = -1.0;          // when they had (giClock), -1 not yet
        double leftAt = -1.0;           // when it was let go, -1 held
        float weightLeft = 0.0f;        // its weight then
        float weight(double now) const;
    };
    std::vector<RoomHeld> giRoomHeld;
    struct RoomWrite { int first = 0, n = 0; bool probes = true; };   // (false: let go -- every slot written as no probe)
    std::vector<RoomWrite> giRoomWrite;                // pool ranges to write at the next update
    int giRoomTop = 0;                                 // the pool's used span: the room dispatches cycle [0, giRoomTop)
    uint64_t giRoomKey = 0;
    uint32_t giRoomCursor = 0, giRoomFreshLeft = 0;
    static double giClock();
    void placeRoomGrids(const std::vector<Vec3>& positions, const std::vector<uint8_t>& placed,
                        const std::vector<Renderer::RoomProbeGrid>& grids);
    bool giFresh = true;            // (new resources: cleared, and their state marked unfilled, at the next frame)
    bool giSurfacesFrame = true;    // (Renderer::giSurfaces, as this frame began)
    bool rayHitLookFrame = true;    // (Renderer::rayHitLook, as this frame began: ADR-0640)
    bool showProbesFrame = false;   // (Renderer::showProbes and its look, as this frame began: probes.vert's push)
    float probesPushFrame[8] = {};
    float meterLowFrame = 0.35f, meterHighFrame = 0.95f, meterCentreFrame = 0.0f;   // (the eye's meter: ADR-0643)
    uint32_t giCursor = 0, giFrameNo = 0;
    // (the debug views that change what the probes gather, 14-16, ADR-0628: on entering or leaving one -- or moving
    // between them -- every probe is gathered afresh once, reading none of the probes' old light, so no debug colour
    // stays in the light after it)
    int giDebugGather = 0;
    uint32_t giFreshLeft = 0;
    // A SKIP OF THE CLOCK this frame (ADR-0644): the sun or the moon moved over 3 degrees since the last frame, seen once
    // a frame in endFrame. Every light probe gathers afresh, and the temporal history is forgotten (ADR-0661).
    bool clockJumpedFrame = false;
    bool lightPrevValid = false;
    float lightPrevSun[3] = {0, 0, 0}, lightPrevMoon[3] = {0, 0, 0};
    VkDescriptorSetLayout giSetLayout = VK_NULL_HANDLE;
    VkPipelineLayout giLayout = VK_NULL_HANDLE;
    VkPipeline giPipe = VK_NULL_HANDLE;
    VkDescriptorPool giPool = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> giSets{};
    bool giPipeFailed = false;
    struct GiHeader {   // gi_common.glsl's GiState before its ground and slots (std430: vec4s and ivec4s)
        float origin[2][4];
        int32_t counts[2][4];
        float params[4];
        int32_t atlas[4];
        float ground[2][4];   // each box's ground columns: x, z of the first, the spacing, how many along x (0: none)
        int32_t rooms[4];     // the room probes: their first slot, how many, the pool's size, how many grids (giRooms)
        float roomGrids[128][16];   // each grid: centre x z, u x z | halfU halfV floorY ceilY | counts u up across, first |
                                    // its ready weight, 0, 0, 0
    };
    static constexpr int kGiGroundMax = 64 * 64;   // a box's ground heights (gi_common.glsl giGroundH)
    float giGroundInfo[2][4] = {};                  // (as last handed over: setGiGround)
    std::vector<float> giGroundH[2];
    bool giGroundDirty[2] = {false, false};
    // the terrain's layer textures (grass, dirt, sand, rock: the TerrainLayers material's slots), as last drawn, for the
    // probes' rays that land on the ground (terrain_albedo.glsl)
    std::array<TextureHandle, 4> giTerrainTex{};
    // the box's first probe's grid index along axis k for a camera at `cam` (the one rule: the header, the ground's columns)
    double giBoxFirst(int box, double cam, int k) const {
        return std::floor(cam / giSet.spacing[box]) - giSet.counts[box][k] / 2;
    }
    bool createGiResources();
    void destroyGiResources();
    void writeGlobalGi(int frame);
    bool ensureGiPipeline();
    void recordGi(VkCommandBuffer cmd);
    // RT_GPU_TIMES: the near scene's build and the probes' update, timed apart (ADR-0627: the top level is built for
    // the probes now even when the reflection rays are off)
    std::array<VkQueryPool, MAX_FRAMES_IN_FLIGHT> giTimePool{};
    std::array<bool, MAX_FRAMES_IN_FLIGHT> giTimeWritten{};
    double giSceneMs = 0, giUpdateMs = 0;
    int giTimeFrames = 0;
    bool raysFrame = false;   // the rays run this frame (raysThisFrame, asked once at the globals' upload)
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> rtRowBuf{};
    std::array<VmaAllocation, MAX_FRAMES_IN_FLIGHT> rtRowAlloc{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> rtRowMapped{};
    std::array<VkDeviceSize, MAX_FRAMES_IN_FLIGHT> rtRowCap{};
    VkDescriptorSetLayout rtSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool rtPool = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> rtSets{};
    VkPipelineLayout rtLayout = VK_NULL_HANDLE;
    VkPipeline rtPipe = VK_NULL_HANDLE;
    VkPipeline rtDenoisePipe = VK_NULL_HANDLE, rtApplyPipe = VK_NULL_HANDLE;
    bool rtPipeFailed = false;
    // the rays' half-resolution results (rt_reflect -> rtRaw -> rt_denoise -> rtOut -> rt_apply), made with the SSR
    // target; GENERAL from their first use
    VkImage rtRawImage = VK_NULL_HANDLE, rtOutImage = VK_NULL_HANDLE;
    VkDeviceMemory rtRawMemory = VK_NULL_HANDLE, rtOutMemory = VK_NULL_HANDLE;
    VkImageView rtRawView = VK_NULL_HANDLE, rtOutView = VK_NULL_HANDLE;
    bool rtImagesGeneral = false;
    float rtRules[4] = {150.0f, 25.0f, 0.3f, 1.0f};   // near, fade, max roughness, (the SSR blend strength, per frame)
    // THE ROOM IN THE WINDOW GLASS (ADR-0649): the glass pre-pass's targets at full resolution -- a near pane's G-buffer
    // (gbuffer.glsl) and its depth (R32F), drawn over the scene's depth -- and the rays' second set of results at half;
    // the second dispatch's sets. glassRules: the reach and its fade (lights.lua raytrace.glass_near, glass_fade)
    VkImage glassGbufImage = VK_NULL_HANDLE, glassDepthImage = VK_NULL_HANDLE;
    VkDeviceMemory glassGbufMemory = VK_NULL_HANDLE, glassDepthMemory = VK_NULL_HANDLE;
    VkImageView glassGbufView = VK_NULL_HANDLE, glassDepthView = VK_NULL_HANDLE;
    VkImage rtGlassRawImage = VK_NULL_HANDLE, rtGlassOutImage = VK_NULL_HANDLE;
    VkDeviceMemory rtGlassRawMemory = VK_NULL_HANDLE, rtGlassOutMemory = VK_NULL_HANDLE;
    VkImageView rtGlassRawView = VK_NULL_HANDLE, rtGlassOutView = VK_NULL_HANDLE;
    VkRenderPass glassRenderPass = VK_NULL_HANDLE;
    VkFramebuffer glassFramebuffer = VK_NULL_HANDLE;
    VkPipeline glassPipeline = VK_NULL_HANDLE, glassPipelinePacked = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> rtGlassSets{};
    float glassRules[2] = {30.0f, 5.0f};
    bool glassRaysFrame = false;   // the window glass's rays run this frame (decided with raysFrame)
    bool ensureGlassRenderPass();
    bool nearGlass(const DrawItem& item) const;
    // THE LAMPS' SHADOWS (ADR-0667): lamp_shadow.comp between the prepass and the scene pass, over the rays' set layout
    // and pipeline layout (its own set a frame in flight: the prepass's depth and normal, the near scene, the hit rows,
    // the mask), into the mask (RG32UI, half the render size each way, GENERAL from its first frame) that set 0
    // binding 26 holds for mesh.frag. lampShadowFrame: it runs this frame (decided at the globals' upload,
    // g.lampShadow.x); lampShadowCount, lampShadowShare: lights.lua raytrace.lamps, lamp_share; RT_LAMP_SHADOWS=0 turns
    // it off (the A/B)
    VkImage lampMaskImage = VK_NULL_HANDLE;
    VkDeviceMemory lampMaskMemory = VK_NULL_HANDLE;
    VkImageView lampMaskView = VK_NULL_HANDLE;
    bool lampMaskGeneral = false;
    VkPipeline lampPipe = VK_NULL_HANDLE;
    bool lampPipeFailed = false;
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> lampSets{};
    int lampShadowCount = 4;
    float lampShadowShare = 0.1f;   // lights.lua raytrace.lamp_share
    bool lampShadowFrame = false;
    bool lampShadowsWanted() const;
    bool ensureLampShadowPipeline();
    void recordLampShadows(VkCommandBuffer cmd);
    // THE RAIN SHEETS' NEAR LIGHT (ADR-0668): rain_light.comp before the scene pass while it rains, over set 0 and a set
    // of its own (the picture, one a frame in flight), into the picture (RGBA16F, an eighth of the render size each way,
    // the four rings side by side, GENERAL from its first frame) that set 0 binding 27 holds for mesh.frag's sheets.
    // rainLightFrame: it runs this frame (decided at the globals' upload, g.rainLit.x); RT_RAIN_LIGHT_PASS=0 turns it
    // off, so the sheets work their light a pixel (the A/B)
    VkImage rainLightImage = VK_NULL_HANDLE;
    VkDeviceMemory rainLightMemory = VK_NULL_HANDLE;
    VkImageView rainLightView = VK_NULL_HANDLE;
    bool rainLightGeneral = false;
    VkDescriptorSetLayout rainLightSetLayout = VK_NULL_HANDLE;
    VkPipelineLayout rainLightLayout = VK_NULL_HANDLE;
    VkPipeline rainLightPipe = VK_NULL_HANDLE;
    VkDescriptorPool rainLightPool = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> rainLightSets{};
    bool rainLightFailed = false;
    bool rainLightFrame = false;
    bool ensureRainLightPipeline();
    void recordRainLight(VkCommandBuffer cmd);
    float rtShare = 0.0f;
    uint64_t rtLogged = 0;
    uint32_t graphicsFamily = 0;
    uint32_t presentFamily = 0;
    VkDevice device = VK_NULL_HANDLE;
    VkQueue graphicsQueue = VK_NULL_HANDLE;
    VkQueue presentQueue = VK_NULL_HANDLE;

    VkSwapchainKHR swapchain = VK_NULL_HANDLE;
    VkFormat swapchainFormat = VK_FORMAT_UNDEFINED;
    VkExtent2D swapchainExtent{0, 0};
    // THE SCENE'S SIZE (ADR-0664): the display's times the upscaler's ratio. Everything up to the temporal resolve or the
    // upscaler (depth, prepass, scene, AO, SSR, rays, clouds, TAA) is drawn at it; the exposure meter, bloom, DOF, the
    // composite, the gizmos and the UI at the display's (swapchainExtent). Equal at native.
    VkExtent2D renderExtent{0, 0};
    int upscaleMode = 0;   // as applied: 0 native (the engine's TAA), 1-3 FSR 2 quality/balanced/performance, 4-6 DLSS's, 7 DLAA
    std::vector<VkImage> swapchainImages;
    std::vector<VkImageView> swapchainImageViews;
    std::vector<VkFramebuffer> framebuffers;

    VkImage depthImage = VK_NULL_HANDLE;
    VkDeviceMemory depthMemory = VK_NULL_HANDLE;
    VkImageView depthView = VK_NULL_HANDLE;

    // Headless frame capture (the Renderer::requestFrameDump seam; the Metal
    // backend holds the reference semantics). Two arms, different timing:
    // RT_FRAME_DUMP waits for frame 90 (probes baked, physics settled);
    // requestFrameDump (the control channel's `shot`) fires on the next frame.
    // The armed frame's command buffer copies the composited swapchain image
    // into the host-visible capture buffer; drawFrame then fences and writes
    // the PNG (a one-shot stall, matching Metal's waitUntilCompleted).
    const char* frameDumpPath = std::getenv("RT_FRAME_DUMP");
    int frameDumpCounter = 0;
    std::string runtimeDumpPath;    // armed by requestFrameDump, fires next frame
    std::string dumpInFlightPath;   // armed for the frame being recorded
    // A `.pfm` path captures the HDR scene target instead (before bloom, SSR's mix and the tone map), in engine units
    // (the pre-exposure divided out), with a `.json` beside it: the camera and the exposures the frame used. For
    // measuring the light against a reference renderer (ADR-0654).
    bool dumpHdr = false;
    float dumpPreExposure = 1.0f, dumpTanHalfY = 0.577f, dumpAspect = 1.78f, dumpExposure = 1.0f;
    Vec3 dumpEye, dumpForward;
    // THE SCENE CAPTURE (requestSceneCapture, ADR-0656): while `sceneFramesLeft` > 0 each frame's draws reaching into the
    // box are collected once (by mesh and where the instance stands); after the last, read back and handed over
    struct SceneTake {
        MeshHandle mesh;
        MeshPush push;
        bool textured = false, terrain = false;
        std::vector<std::array<float, 16>> instances;
    };
    int sceneFramesLeft = 0;
    Vec3 sceneLo, sceneHi;
    std::function<void(SceneCapture&&)> sceneDone;
    std::vector<SceneTake> sceneTakes;
    std::unordered_map<std::string, std::size_t> sceneTakeOf;   // the mesh and its push bytes -> sceneTakes index
    std::unordered_set<std::string> sceneSeen;                  // the mesh and an instance's matrix, to the centimetre
    SceneLighting sceneLights;
    void collectSceneTakes();
    void finishSceneCapture();
    bool captureSupported = false;  // swapchain built with TRANSFER_SRC
    VkBuffer captureBuffer = VK_NULL_HANDLE;
    VkDeviceMemory captureMemory = VK_NULL_HANDLE;
    VkDeviceSize captureCapacity = 0;

    // Volumetric clouds (port of the Metal cinematic-sky wiring): a half-res
    // march into an RGBA16F overlay (rgb = in-scattered light, a =
    // transmittance) + a full-res bilateral composite onto the HDR scene with
    // One + SrcAlpha blending, BEFORE the post chain so SSR/bloom/DOF see the
    // clouded scene. The 3D Perlin-Worley noise set is the shared CPU bake.
    VkRenderPass cloudRenderPass = VK_NULL_HANDLE;           // half-res, one target: the history's resolve
    VkRenderPass cloudMarchRenderPass = VK_NULL_HANDLE;      // half-res march: the clouds + each pixel's cloud depth
    VkImage cloudDepthImage = VK_NULL_HANDLE;                // R32F: the distance to the ray's cloud (-1: none)
    VkDeviceMemory cloudDepthMemory = VK_NULL_HANDLE;
    VkImageView cloudDepthView = VK_NULL_HANDLE;
    GpuTexture cloudWeatherTex;
    // THE WEATHER MAP (ADR-0386, setCloudMap): its view (null: the baked static one), its square in the air, and the
    // frames whose march set still binds the old one (rewritten as each frame comes round, after its fence)
    VkImageView cloudMapView = VK_NULL_HANDLE;
    float cloudMapRect[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    bool cloudMapStale[MAX_FRAMES_IN_FLIGHT] = {};
    bool cloudShadowStale[MAX_FRAMES_IN_FLIGHT] = {};   // ...and the globals' binding 18 (ADR-0387)
    VkImageView cloudWeatherViewNow() const { return cloudMapView ? cloudMapView : cloudWeatherTex.view; }
    // (the 2D weather map baked with the noise: cloudnoise::bakeWeather, ADR-0336 -- the static one, without a live map)
    VkRenderPass cloudCompositeRenderPass = VK_NULL_HANDLE;  // HDR load+blend
    VkFramebuffer cloudFramebuffer = VK_NULL_HANDLE;
    VkFramebuffer cloudCompositeFramebuffer = VK_NULL_HANDLE;
    VkImage cloudImage = VK_NULL_HANDLE;
    VkDeviceMemory cloudMemory = VK_NULL_HANDLE;
    VkImageView cloudView = VK_NULL_HANDLE;
    VkExtent2D cloudExtent{0, 0};
    VkImage cloudBaseImage = VK_NULL_HANDLE;                 // 128^3 RGBA8
    VkDeviceMemory cloudBaseMemory = VK_NULL_HANDLE;
    VkImageView cloudBaseView = VK_NULL_HANDLE;
    VkImage cloudDetailImage = VK_NULL_HANDLE;               // 32^3 RGBA8
    VkDeviceMemory cloudDetailMemory = VK_NULL_HANDLE;
    VkImageView cloudDetailView = VK_NULL_HANDLE;
    VkDescriptorSetLayout cloudMarchSetLayout = VK_NULL_HANDLE;
    VkDescriptorSetLayout cloudCompositeSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool cloudPool = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> cloudMarchSets{};
    VkDescriptorSet cloudCompositeSet = VK_NULL_HANDLE;
    VkPipelineLayout cloudMarchPipelineLayout = VK_NULL_HANDLE;
    VkPipeline cloudMarchPipeline = VK_NULL_HANDLE;
    VkPipelineLayout cloudCompositePipelineLayout = VK_NULL_HANDLE;
    VkPipeline cloudCompositePipeline = VK_NULL_HANDLE;
    // THE HISTORY (#187): two half-res resolves, ping-ponged -- this frame's march blended with the last resolve
    // reprojected (clouds_resolve.frag, the march's own pass and set layout); the composite reads this frame's
    std::array<VkImage, 2> cloudHistImage{};
    std::array<VkDeviceMemory, 2> cloudHistMemory{};
    std::array<VkImageView, 2> cloudHistView{};
    std::array<VkFramebuffer, 2> cloudHistFramebuffer{};
    std::array<std::array<VkDescriptorSet, 2>, MAX_FRAMES_IN_FLIGHT> cloudResolveSets{};   // [frame][writes into]
    std::array<VkDescriptorSet, 2> cloudCompositeSets{};                                   // [reads]
    VkPipeline cloudResolvePipeline = VK_NULL_HANDLE;
    int cloudHistCur = 0;           // the history written this frame
    bool cloudHistValid = false;    // false: the next frame starts it afresh (new targets, a jump)
    bool cloudHistFresh = true;     // the targets are new: their layout is still undefined
    Mat4 cloudPrevFlipVP;   // last frame's world -> clip (y flipped), in double: the history's camera-relative reprojection
    float cloudPrevCam[3] = {0, 0, 0};
    uint64_t cloudFrames = 0;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> cloudUboBuffers{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> cloudUboMemory{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> cloudUboMapped{};
    VolumetricCloudParams cloudParams;   // level opt-in, copied in setLights
    bool cloudsActive = false;
    bool cloudsAnnounced = false;
    int cloudStepsFrame = 0;   // endFrame mirror of Renderer::cloudStepsOverride

    // TEMPORAL ANTI-ALIASING (ADR-0661): the resolve (taa.frag) blends this frame's HDR image -- drawn with the camera
    // shifted by a sub-pixel jitter -- into the history, last frame's resolved image read where each pixel's point was
    // then and clipped to what the new frame shows round the pixel; the result is copied back over the HDR image, so the
    // exposure, bloom, DOF and the composite read it as they read the scene. Two history images: a frame writes one and
    // reads the other.
    VkRenderPass taaRenderPass = VK_NULL_HANDLE;
    // ...and THE OVERLAYS AFTER IT: the scene pass's targets loaded again (a render pass compatible with the scene's, so
    // the overlay pipeline draws in it over sceneFramebuffer), for the debug gizmos, which must not be blended into the
    // history (they would trail) nor jittered (mesh.vert draws them with viewProjectionNoJitter)
    VkRenderPass overlayRenderPass = VK_NULL_HANDLE;
    VkDescriptorSetLayout taaSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool taaPool = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, 2> taaSets{};   // [h]: the set that reads history h
    VkPipelineLayout taaPipelineLayout = VK_NULL_HANDLE;
    VkPipeline taaPipeline = VK_NULL_HANDLE;
    std::array<VkImage, 2> taaHistImage{};
    std::array<VkDeviceMemory, 2> taaHistMemory{};
    std::array<VkImageView, 2> taaHistView{};
    std::array<VkFramebuffer, 2> taaHistFramebuffer{};
    int taaHistCur = 0;             // the history this frame writes (it reads the other)
    bool taaHistValid = false;      // false: the next resolve starts afresh from its own frame
    bool taaHistFresh = true;       // new images, never written: put in the sampled layout before the first read
    bool taaFrame = false;          // the resolve runs this frame (setCamera jittered the camera for it)
    bool taaSsrFrame = false;       // ...and mixed the screen-space reflection in (the composite then does not)
    uint64_t taaPhase = 0;          // frames drawn: the jitter's place in its sequence
    // THE UPSCALER (ADR-0664): FSR 2 from render size to display size, in place of the resolve, when upscaleMode > 0.
    // postImage is what the post passes read: the HDR image at native, postOwnImage (display size) when upscaling.
    VkImage postImage = VK_NULL_HANDLE;
    VkImageView postView = VK_NULL_HANDLE;
    VkImage postOwnImage = VK_NULL_HANDLE;
    VkDeviceMemory postOwnMemory = VK_NULL_HANDLE;
    VkImageView postOwnView = VK_NULL_HANDLE;
    VkImage fsrMotionImage = VK_NULL_HANDLE, fsrReactiveImage = VK_NULL_HANDLE, fsrDepthImage = VK_NULL_HANDLE;
    VkDeviceMemory fsrMotionMemory = VK_NULL_HANDLE, fsrReactiveMemory = VK_NULL_HANDLE, fsrDepthMemory = VK_NULL_HANDLE;
    VkImageView fsrMotionView = VK_NULL_HANDLE, fsrReactiveView = VK_NULL_HANDLE, fsrDepthView = VK_NULL_HANDLE;
    // the colour the upscaler takes: the frame with its reflections mixed in (ADR-0666), at render size
    VkImage fsrColorImage = VK_NULL_HANDLE;
    VkDeviceMemory fsrColorMemory = VK_NULL_HANDLE;
    VkImageView fsrColorView = VK_NULL_HANDLE;
    bool upscaleSsrFrame = false;   // the inputs pass mixed the SSR in this frame (the composite then does not)
    bool fsrImagesFresh = true;     // (new images: their first barrier comes from UNDEFINED)
    bool postOwnFresh = true;       // (the same for the display-size post image)
    VkPipeline fsrInputsPipe = VK_NULL_HANDLE;
    VkPipelineLayout fsrInputsLayout = VK_NULL_HANDLE;
    VkDescriptorSetLayout fsrInputsSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool fsrInputsPool = VK_NULL_HANDLE;
    VkDescriptorSet fsrInputsSet = VK_NULL_HANDLE;
    VkRenderPass postOverlayRenderPass = VK_NULL_HANDLE;   // the gizmos over the upscaled frame: one colour target
    VkFramebuffer postOverlayFramebuffer = VK_NULL_HANDLE;
    VkPipeline overlayPostPipeline = VK_NULL_HANDLE, overlayPostPipelinePacked = VK_NULL_HANDLE;
    VkSampler materialSampler = VK_NULL_HANDLE;   // the screen's textures, with the LOD bias the render size wants
    float detailBias = 0.0f;                      // ...that bias (upscaleLodBias, ADR-0666)
    float upscaleLodBias() const;
#ifdef RT_HAVE_FSR2
    FfxFsr2Context fsrContext{};
    std::vector<uint8_t> fsrScratch;
#endif
    bool fsrLive = false;           // the FSR 2 context exists (upscaleMode > 0 and it was made)
    bool storageWithoutFormat = false;   // the device reads/writes format-less storage images (FSR 2 needs it)
    bool fsrFrame = false;          // FSR 2 upscales this frame: setCamera jitters for it, the resolve stands down
    bool fsrReset = true;           // the next dispatch starts its history afresh
    uint64_t fsrPhase = 0;          // its jitter's place in its sequence (longer than the resolve's: more pixels to fill)
    float fsrJitterPx[2] = {0.0f, 0.0f};
    double fsrLastTime = 0.0;
    // DLSS (ADR-0665): NVIDIA's upscaler through NGX, in FSR 2's place for upscaleMode 4-7
#ifdef RT_HAVE_DLSS
    rt::dlss::Upscaler dlss;
    std::vector<std::string> dlssInstanceExts, dlssDeviceExts;   // (enabled at creation: the names must outlive it)
#endif
    bool dlssLive = false;          // the DLSS feature exists for the current sizes
    bool dlssBroken = false;        // NGX failed once: the DLSS presets fall back (FSR 2, or native for DLAA), logged once
    bool fsrBroken = false;         // FSR 2 could not start here: its presets (and DLSS's fallbacks to it) run native
    bool dlssFrame = false;         // DLSS upscales this frame
    bool dlssReset = true;
    uint64_t dlssPhase = 0;
    // the preset as it can run here: a DLSS one without DLSS falls back to FSR 2 at its size (DLAA to native), an FSR
    // one without FSR 2 to native (ADR-0665)
    int runnableUpscaleMode(int requested) const {
        int m = std::clamp(requested, 0, 7);
        if (m >= 4) {
#ifdef RT_HAVE_DLSS
            if (!dlssBroken) return m;
#endif
            m = m == 7 ? 0 : m - 3;
        }
#ifndef RT_HAVE_FSR2
        m = 0;
#endif
        if (fsrBroken && m >= 1 && m <= 3) m = 0;   // (not a low-res frame stretched to the window)
        return m;
    }
    bool createUpscaler();
    void destroyUpscaler();
    void recordUpscale(VkCommandBuffer cmd);
    Mat4 taaCurViewProj, taaPrevViewProj;   // un-jittered, y-flipped: this frame's (setCamera), last frame's
    bool taaHavePrev = false;
    CameraState taaCamera, taaPrevCamera;   // this frame's camera and last frame's, for the cut check
    bool taaHaveCamera = false;
    float taaPrevPreExposure = 1.0f;        // last frame's pre-exposure: the history is rescaled by this frame's over it
    bool createTaaResources();              // (init and every resize)
    void destroyTaaTargets();               // (the size-dependent half)
    bool taaMaskView = false;   // debug view 20 this frame (ADR-0663)
    int taaGuards = 7;          // Renderer::taaGuards, as set for the frame
    void recordTaa(VkCommandBuffer cmd);

    // Offscreen HDR scene target (Phase 5): geometry + sky render here in linear
    // HDR; the composite pass tonemaps it into the swapchain. Single target,
    // matching the existing single shared depth buffer (frames-in-flight aliasing
    // of scene targets is pre-existing debt — see plan).
    VkImage hdrImage = VK_NULL_HANDLE;
    VkDeviceMemory hdrMemory = VK_NULL_HANDLE;
    VkImageView hdrView = VK_NULL_HANDLE;
    VkFramebuffer sceneFramebuffer = VK_NULL_HANDLE;   // HDR + depth (scene pass)

    VkRenderPass compositeRenderPass = VK_NULL_HANDLE;
    VkSampler compositeSampler = VK_NULL_HANDLE;
    VkDescriptorSetLayout compositeSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool compositePool = VK_NULL_HANDLE;
    VkDescriptorSet compositeSet = VK_NULL_HANDLE;
    VkPipelineLayout compositePipelineLayout = VK_NULL_HANDLE;
    VkPipeline compositePipeline = VK_NULL_HANDLE;
    UnderwaterParams underwater;   // this frame's (setLights), for the composite
    // THE GAME UI LAYER (Renderer::submitUi): textured quads drawn into the
    // composite pass after the tonemap. One transient descriptor per TEXTURE a
    // frame uses (a line of text is many quads on one glyph atlas), from a
    // per-frame pool reset with the frame; one push-constant draw per quad.
    VkDescriptorSetLayout uiSetLayout = VK_NULL_HANDLE;
    VkPipelineLayout uiPipelineLayout = VK_NULL_HANDLE;
    VkPipeline uiPipeline = VK_NULL_HANDLE;
    VkSampler uiSampler = VK_NULL_HANDLE;
    std::array<VkDescriptorPool, MAX_FRAMES_IN_FLIGHT> uiPools{};
    std::vector<Renderer::UiQuad> uiQuads;
    static constexpr uint32_t kUiQuadsPerFrame = 16384;
    static constexpr uint32_t kUiTexturesPerFrame = 256;
    float sceneExposure = 1.0f;
    int   tonemapOp = 0;          // mirrored from Renderer::tonemapOperator each frame
    float gradeContrast = 1.0f;
    float gradeSaturation = 1.0f;

    // Bloom (Phase 5b): bright-pass → separable Gaussian (H,V) at half res, added
    // back in composite. Two half-res RGBA16F targets ping-pong. (Metal uses a
    // 5-mip pyramid; a single blurred level is the simpler first cut.)
    VkImage bloomImage[2] = {VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkDeviceMemory bloomMemory[2] = {VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkImageView bloomView[2] = {VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkFramebuffer bloomFramebuffer[2] = {VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkExtent2D bloomExtent{0, 0};
    VkRenderPass bloomRenderPass = VK_NULL_HANDLE;
    VkSampler bloomSampler = VK_NULL_HANDLE;        // linear clamp
    VkDescriptorSetLayout bloomSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool bloomPool = VK_NULL_HANDLE;
    VkDescriptorSet bloomSetBright = VK_NULL_HANDLE;   // samples HDR
    VkDescriptorSet bloomSetH = VK_NULL_HANDLE;        // samples bloomView[0]
    VkDescriptorSet bloomSetV = VK_NULL_HANDLE;        // samples bloomView[1]
    VkPipelineLayout bloomPipelineLayout = VK_NULL_HANDLE;
    VkPipeline bloomPipeline = VK_NULL_HANDLE;   // one shader; bright vs blur via push
    bool  bloomEnabledFrame = true;
    float bloomThreshold = 1.0f;
    float bloomKnee = 0.5f;
    float bloomIntensity = 0.3f;

    // The normal target: the scene pass's second colour attachment (gbuffer.glsl); before it, the depth prepass's
    // (prepassEncode).
    VkImage normalImage = VK_NULL_HANDLE;
    VkDeviceMemory normalMemory = VK_NULL_HANDLE;
    VkImageView normalView = VK_NULL_HANDLE;     // RGBA8 (gbuffer.glsl)
    // THE MOTION TARGET (ADR-0662): the depth prepass's second colour target -- for each pixel it drew, how far its
    // surface point moved on the screen since last frame (this frame's uv minus last frame's; the camera's motion and the
    // thing's own). Cleared to kMotionNone where nothing was drawn (the sky, past the prepass's reach, grass): the
    // temporal resolve works those out from the camera's motion alone.
    VkImage motionImage = VK_NULL_HANDLE;
    VkDeviceMemory motionMemory = VK_NULL_HANDLE;
    VkImageView motionView = VK_NULL_HANDLE;     // RG16F
    // THE PREVIOUS POSES (ADR-0662): a moving draw's last-frame model matrices (drawMeshMoving / drawMeshInstancedMoving),
    // appended after the frame's instance rows in the same buffer; mesh.vert finds them through morphStart/morphEnd
    std::vector<float> prevInstanceData;
    uint32_t pushPrevInstance(const Mat4& m);     // appends one, returns its index among the previous poses
    VkBuffer motionDummy = VK_NULL_HANDLE;        // what set 0's bindings 24/25 hold before there is anything
    VmaAllocation motionDummyAlloc = VK_NULL_HANDLE;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> motionRowsBound{};   // what binding 24 holds, per frame set
    VkBuffer crowdRowsBound = VK_NULL_HANDLE;                        // ...and binding 25 (the crowd's rows)
    uint32_t crowdRunRows = 0;                    // the crowd's rows this frame; its previous poses follow them
    float crowdPrevNow = 0, crowdPrevFrac = 0;    // last frame's crowd clock and posed-walker tick fraction
    bool crowdPrevValid = false, crowdPosedNew = false;
    float seaClockNow = 0, seaClockLast = 0;      // the sea's wave clock this frame (its draws') and last frame
    bool seaClockSeen = false, seaClockHad = false;
    float prevWind[8] = {};                       // last frame's wind1, wind2 (the sway at last frame's clock)
    bool prevWindValid = false;
    void bindMotionRows();                        // set 0's bindings 24/25 to this frame's buffers
    VkSampler gbufferSampler = VK_NULL_HANDLE;   // nearest clamp (depth + normal)
    // THE AMBIENT OCCLUSION (GTAO, ADR-0651): between the depth prepass and the scene pass, gtao.frag reads the
    // prepass's depth + normals into aoImage at half resolution (r visibility, g the view depth it was found at),
    // gtao_blur.frag blurs it across into aoBlurImage and back down into aoImage, and the scene pass's mesh.frag reads
    // aoImage (set 0 binding 19) for its indirect light.
    VkImage aoImage = VK_NULL_HANDLE;
    VkDeviceMemory aoMemory = VK_NULL_HANDLE;
    VkImageView aoView = VK_NULL_HANDLE;         // half-res RG16F: the raw occlusion, then the blurred one
    VkFramebuffer aoFramebuffer = VK_NULL_HANDLE;
    VkImage aoBlurImage = VK_NULL_HANDLE;        // the blur's first (horizontal) half
    VkDeviceMemory aoBlurMemory = VK_NULL_HANDLE;
    VkImageView aoBlurView = VK_NULL_HANDLE;
    VkFramebuffer aoBlurFramebuffer = VK_NULL_HANDLE;
    VkExtent2D aoExtent{0, 0};
    VkRenderPass aoRenderPass = VK_NULL_HANDLE;
    VkDescriptorSetLayout gbufferSetLayout = VK_NULL_HANDLE;  // set 1: depth + normal
    VkDescriptorSetLayout aoBlurSetLayout = VK_NULL_HANDLE;   // single sampler (the occlusion being blurred)
    VkDescriptorPool aoPool = VK_NULL_HANDLE;
    VkDescriptorSet gbufferSet = VK_NULL_HANDLE;
    VkDescriptorSet aoBlurSetH = VK_NULL_HANDLE;   // samples aoView
    VkDescriptorSet aoBlurSetV = VK_NULL_HANDLE;   // samples aoBlurView
    VkPipelineLayout gtaoPipelineLayout = VK_NULL_HANDLE;
    VkPipeline gtaoPipeline = VK_NULL_HANDLE;
    VkPipelineLayout aoBlurPipelineLayout = VK_NULL_HANDLE;
    VkPipeline aoBlurPipeline = VK_NULL_HANDLE;
    float aoInvProjection[16] = {};   // this frame's clip -> view (setCamera), for gtao.frag
    float aoFocal = 1.0f;             // ...and its projection's y scale (1 / tan(fov / 2))
    // OCCLUSION DEPTH (engine/occlusion.h): the scene depth reduced to 16 px tiles by a compute pass,
    // copied to a host buffer per frame in flight, snapshotted when that frame's fence has passed.
    static constexpr int kOccTile = 16;
    static constexpr int kOccMaxTexels = 320 * 320;   // 5120 x 5120 px of framebuffer
    VkDescriptorSetLayout occSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool occPool = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> occSets{};
    VkPipelineLayout occPipelineLayout = VK_NULL_HANDLE;
    VkPipeline occPipeline = VK_NULL_HANDLE;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> occBuffers{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> occMemory{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> occMapped{};
    std::array<OcclusionDepth, MAX_FRAMES_IN_FLIGHT> occPending{};   // what each slot's buffer will hold
    OcclusionDepth occSnapshot;                                       // the newest finished one
    bool occFailed = false;
    Mat4 frameViewProj;             // this frame's world -> clip, y flipped (setCamera)
    Vec3 frameEye{0, 0, 0}, frameForward{0, 0, -1};
    bool ensureOcclusion();
    void recordOcclusion(VkCommandBuffer cmd);
    bool  ssaoEnabledFrame = true;
    float ssaoRadius = 1.5f;
    float ssaoIntensity = 0.8f;
    int   ssaoSlices = 4;   // Renderer::ssaoParams.directions
    int   ssaoSteps = 5;    // ...and .steps

    // SSR (Phase 5b): world-space ray march of the reflection ray against the
    // depth buffer, sampling the HDR scene at the hit. Half-res; composite adds
    // it by confidence. Reuses the normal G-buffer (roughness packed in .a).
    VkImage ssrImage = VK_NULL_HANDLE;
    VkDeviceMemory ssrMemory = VK_NULL_HANDLE;
    VkImageView ssrView = VK_NULL_HANDLE;          // half-res RGBA16F (rgb + confidence)
    VkFramebuffer ssrFramebuffer = VK_NULL_HANDLE;
    VkExtent2D ssrExtent{0, 0};
    VkRenderPass ssrRenderPass = VK_NULL_HANDLE;
    VkDescriptorSetLayout ssrSetLayout = VK_NULL_HANDLE;   // set 1: depth, normal, hdr
    VkDescriptorPool ssrPool = VK_NULL_HANDLE;
    VkDescriptorSet ssrSet = VK_NULL_HANDLE;
    VkPipelineLayout ssrPipelineLayout = VK_NULL_HANDLE;
    VkPipeline ssrPipeline = VK_NULL_HANDLE;
    bool  ssrEnabledFrame = true;
    bool  rtReflectFrame = true;   // (rayTracedReflectionsEnabled this frame)
    float ssrMaxRayDist = 20.0f;
    float ssrThickness = 0.3f;
    float ssrMaxRoughness = 0.6f;
    float ssrBlendStrength = 0.5f;

    // Depth of field (Phase 5b): a single fullscreen scatter-as-gather on the HDR
    // scene, before composite (composite reads dofView at binding 6 when enabled).
    // Full-res; reads the globals UBO (set 0) for view-depth reconstruction and
    // hdr+depth (set 1). Off by default (Renderer::dofEnabled + a real aperture).
    VkImage dofImage = VK_NULL_HANDLE;
    VkDeviceMemory dofMemory = VK_NULL_HANDLE;
    VkImageView dofView = VK_NULL_HANDLE;          // full-res RGBA16F (blurred scene)
    VkFramebuffer dofFramebuffer = VK_NULL_HANDLE;
    VkExtent2D dofExtent{0, 0};
    VkRenderPass dofRenderPass = VK_NULL_HANDLE;
    VkDescriptorSetLayout dofSetLayout = VK_NULL_HANDLE;   // set 1: hdr, depth
    VkDescriptorPool dofPool = VK_NULL_HANDLE;
    VkDescriptorSet dofSet = VK_NULL_HANDLE;
    VkPipelineLayout dofPipelineLayout = VK_NULL_HANDLE;
    VkPipeline dofPipeline = VK_NULL_HANDLE;
    bool  dofEnabledFrame = false;
    float dofFocusDistance = 10.0f;
    float dofFocalLength = 0.05f;   // meters
    float dofAperture = 0.0f;       // meters (0 = pinhole → pass skipped)
    float dofSensorHeight = 24.0f;  // mm

    // Lens effects (Phase 5b): distortion + chromatic aberration + vignette,
    // folded into the composite. From the active camera's LensParams.
    bool  lensEnabledFrame = true;
    float lensK1 = 0.0f, lensK2 = 0.0f, lensCA = 0.0f, lensVignette = 0.0f, lensAspect = 1.0f;
    int   debugViewFrame = 0;   // mirrored from Renderer::debugView
    int   wireframeFrame = 0;   // mirrored from Renderer::wireframe (0 off,1 only,2 overlay)
    float wireColor[3] = {0.1f, 1.0f, 0.5f};
    std::chrono::steady_clock::time_point windStart = std::chrono::steady_clock::now();

    // HDR environment (Phase 4b): an equirectangular RGBA16F map (with mips for
    // roughness-LOD specular) sampled for the skybox + IBL when bound. Bound at
    // set 0 binding 2; a 1x1 default stands in when none is set. The full
    // GGX-prefiltered-cubemap split-sum + reflection probes are a later refinement.
    VkSampler envSampler = VK_NULL_HANDLE;   // linear, wrap-u/clamp-v, mipped
    VkImageView envView = VK_NULL_HANDLE;     // current equirect (or default)
    bool envBound = false;
    // Terrain horizon map (set 0 binding 4; sampled with the clamp/linear
    // BRDF LUT sampler). Default texture when none is bound; the UBO's
    // enabled flag gates the lookup, so the default's content never matters.
    VkImageView horizonView = VK_NULL_HANDLE;
    void updateGlobalHorizonDescriptor();
    // Terrain normal map (set 0 binding 5, ADR-0205; the mipped material sampler, repeat -- the shader keeps to the
    // map's square). Default texture when none is bound, gated by the UBO's flag.
    VkImageView terrainNormalView = VK_NULL_HANDLE;
    void updateGlobalTerrainNormalDescriptor();
    // binding 18, the clouds' map for their shadow (ADR-0387): one frame's set, after its fence
    void writeGlobalCloudShadow(int frame);
    // ...and the cover and macro maps (bindings 6, 7; ADR-0208), the same way
    VkImageView terrainCoverView = VK_NULL_HANDLE, terrainMacroView = VK_NULL_HANDLE;

    // Split-sum BRDF integration LUT (set 0 binding 3), baked once at init.
    VkImage brdfLutImage = VK_NULL_HANDLE;
    VkDeviceMemory brdfLutMemory = VK_NULL_HANDLE;
    VkImageView brdfLutView = VK_NULL_HANDLE;
    VkSampler brdfLutSampler = VK_NULL_HANDLE;

    // Dear ImGui (ADR-0011); only used when RT_ENABLE_IMGUI is defined.
    VkDescriptorPool imguiPool = VK_NULL_HANDLE;
    bool imguiInitialized = false;

    VkRenderPass renderPass = VK_NULL_HANDLE;   // scene pass (HDR color + depth)
    VkCommandPool commandPool = VK_NULL_HANDLE;
    std::array<VkCommandBuffer, MAX_FRAMES_IN_FLIGHT> commandBuffers{};

    std::array<VkSemaphore, MAX_FRAMES_IN_FLIGHT> imageAvailable{};
    std::array<VkFence, MAX_FRAMES_IN_FLIGHT> inFlightFences{};
    // GPU PASS TIMES (RT_GPU_TIMES=1; Glenn: "get a breakdown"): a timestamp after each stage of the frame, one
    // query pool per frame slot, read when that slot's fence has passed (no stall). Logged every 120 frames.
    // start, shadows, probe captures + the rays' scene, depth prepass + ambient occlusion, the lamps' shadow rays
    // (ADR-0667), scene, clouds, ssr + rays, the temporal resolve (ADR-0661), bloom, occlusion + dof, composite + ui
    static constexpr int kGpuMarks = 12;
    // ...and the shadow stage split (the second log line): one mark as the shadow pass itself begins (what runs before
    // it -- the light bins, the sky, the air, the sky cube, the crowd -- was counted as "shadows"), one after each cascade
    static constexpr int kShadowMarks = 1 + RT_MAX_CASCADES, kAllMarks = kGpuMarks + kShadowMarks;
    std::array<VkQueryPool, MAX_FRAMES_IN_FLIGHT> gpuTimePool{};
    std::array<bool, MAX_FRAMES_IN_FLIGHT> gpuTimeWritten{};
    double gpuTickNs = 0, gpuAccumMs[kGpuMarks] = {}, gpuShadowMs[kShadowMarks] = {};
    int gpuFrames = 0;
    double cpuWaitMs = 0, cpuRecordMs = 0, cpuQueueMs = 0;   // endFrame's CPU: fence wait, recording, submit + present
    // ENDFRAME'S CPU, PART BY PART (RT_DUMP_STATS=1): each mark closes the part since the one before; logged every 120
    // frames as "[cpu] endFrame"
    enum CpuPart { CP_FENCE, CP_READBACK, CP_UPLOADS, CP_SHADOW_LISTS, CP_INSTANCES_ACQUIRE, CP_PREP, CP_IMAGE_WAIT, CP_RECORD,
                   CP_SUBMIT, CP_OTHER, CP_COUNT };
    double cpuPartMs[CP_COUNT] = {};
    std::chrono::steady_clock::time_point cpuPartT;
    void cpuPart(CpuPart k) {
        const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
        cpuPartMs[k] += std::chrono::duration<double, std::milli>(now - cpuPartT).count();
        cpuPartT = now;
    }
    void gpuMark(VkCommandBuffer cmd, int k) {
        if (gpuTimePool[currentFrame]) vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, gpuTimePool[currentFrame], static_cast<uint32_t>(k));
    }
    std::vector<VkSemaphore> renderFinished;     // one per swapchain image
    std::vector<VkFence> imagesInFlight;
    uint32_t currentFrame = 0;

    // Phase 1 pipeline + descriptors.
    VkDescriptorSetLayout descriptorSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool descriptorPool = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> descriptorSets{};
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> globalsBuffers{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> globalsMemory{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> globalsMapped{};
    // THE GLOBALS' SLOTS (ADR-0372): binding 0 is a dynamic uniform -- slot 0 the frame's view, slots 1.. the reflection
    // probe faces captured this frame (each its own view-projection and eye), at globalsStride apart
    static constexpr uint32_t kGlobalsSlots = 3;
    VkDeviceSize globalsStride = 0;
    // CLUSTERED LIGHTS: per frame in flight, the lights (GpuLight each), the froxels' offset|count, and the index lists
    // (host-visible, written each frame from `clusterLights`); bindings 8, 9, 10
    static constexpr uint32_t kClusterMaxLights = 4096, kClusterMaxIndices = 1u << 20;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> clusterBuf[3]{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> clusterMem[3]{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> clusterMapped[3]{};
    bool clustered = false;
    std::vector<GpuLight> clusterLights;   // every point and spot this frame (the sun stays lights[0])
    ClusterGrid clusterGrid;
    ClusterLists clusterLists;
    Mat4 camView;
    float camTanHalfY = 0.577f, camAspect = 1.78f;
    int clusterLogEvery = 0;
    // BINNED ON THE GPU (ADR-0364; RT_GPU_CLUSTERS=0 bins on the CPU as before): cluster_bin.comp writes bindings 9 and
    // 10 into these device-local buffers (64 slots a froxel) from the lights in clusterBuf[0], before the scene pass.
    // RT_CLUSTER_CHECK=1: every 120 frames the GPU's lists are read back and compared with buildClusters' on the same
    // lights (logged).
    bool gpuBin = false;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> binBuf[2]{};          // cells, indices
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> binMem[2]{};
    VkDescriptorSetLayout binSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool binPool = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> binSets{};
    VkPipelineLayout binLayout = VK_NULL_HANDLE;
    VkPipeline binPipe = VK_NULL_HANDLE;
    uint32_t binLightCount = 0;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> checkBuf[2]{};        // the read-back (host-visible)
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> checkMem[2]{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> checkMapped[2]{};
    std::array<bool, MAX_FRAMES_IN_FLIGHT> checkPending{};
    std::array<ClusterLists, MAX_FRAMES_IN_FLIGHT> checkCpu{};
    bool checkThisFrame = false;
    bool createBinPipeline();
    // THE PHYSICAL SKY (ADR-0367): the CPU's two tables (setSkyTables), the sky view rebuilt each frame from them by
    // sky_view.comp (192 x 108, kept in GENERAL layout: written by the compute, sampled by sky.frag and mesh.frag at
    // set 0 binding 11; the transmittance at 12)
    TextureHandle skyTransTex, skyMsTex;
    VkImage skyViewImage = VK_NULL_HANDLE;
    VkDeviceMemory skyViewMemory = VK_NULL_HANDLE;
    VkImageView skyViewView = VK_NULL_HANDLE;
    bool skyViewGeneral = false;
    VkDescriptorSetLayout skySetLayout = VK_NULL_HANDLE;
    VkDescriptorPool skyPool = VK_NULL_HANDLE;
    VkDescriptorSet skySet = VK_NULL_HANDLE;
    VkPipelineLayout skyLayout = VK_NULL_HANDLE;
    VkPipeline skyPipe = VK_NULL_HANDLE;
    PhysicalSkyFrame skyFrame;
    bool skyPhysicalOn = false;
    bool pendingSkyDescriptors = false;
    // AUTO EXPOSURE's measurement (ADR-0368): lum_histogram.comp over the scene after the clouds, the bins read back when
    // the frame's fence has passed
    static constexpr float kLumLog2Min = -14.0f, kLumLog2Range = 22.0f;   // pre-exposed: 2^-14 .. 2^8
    VkDescriptorSetLayout lumSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool lumPool = VK_NULL_HANDLE;
    VkDescriptorSet lumSet = VK_NULL_HANDLE;
    VkPipelineLayout lumLayout = VK_NULL_HANDLE;
    VkPipeline lumPipe = VK_NULL_HANDLE;
    bool lumFailed = false;
    VkImageView lumBoundHdr = VK_NULL_HANDLE;   // the HDR view the set points at (it changes with the swapchain)
    VkBuffer lumBuf = VK_NULL_HANDLE;
    VkDeviceMemory lumMem = VK_NULL_HANDLE;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> lumRead{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> lumReadMem{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> lumReadMapped{};
    std::array<float, MAX_FRAMES_IN_FLIGHT> lumPre{};   // the pre-exposure that frame was drawn with (0: no reading)
    float lumLog2 = 0.0f;
    float lumHighLog2 = 0.0f;   // the 97th percentile (ADR-0378)
    bool lumValid = false;
    bool ensureLumPipeline();
    void recordLumHistogram(VkCommandBuffer cmd);
    void readLumHistogram();   // rewrite 11/12 once no frame is recording (the sky view's first frame)
    bool ensureSkyView();
    void updateSkyDescriptors();
    void recordSkyView(VkCommandBuffer cmd);
    // THE AERIAL PERSPECTIVE VOLUME (ADR-0370): aerial_volume.comp's in-scatter and transmittance, 32^3 each, made at init
    // (set 0 bindings 13, 14 always have a 3D view), filled each frame the physical sky is on
    static constexpr uint32_t kAerialSize = 32;
    static constexpr float kAerialFar = 120000.0f;   // m
    VkImage aerialImage[2]{};
    VkDeviceMemory aerialMemory[2]{};
    VkImageView aerialView[2]{};
    bool aerialGeneral = false;
    VkDescriptorSetLayout aerialSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool aerialPool = VK_NULL_HANDLE;
    VkDescriptorSet aerialSet = VK_NULL_HANDLE;
    VkPipelineLayout aerialLayout = VK_NULL_HANDLE;
    VkPipeline aerialPipe = VK_NULL_HANDLE;
    bool createAerialImages();
    // THE SKY CUBEMAP (ADR-0371): sky_cube.comp draws the dome into skyCubeSrc's mip 0, blits box its mips, and
    // sky_prefilter.comp GGX-filters skyCubeOut's 6 mips from it (roughness 0 .. 1); skyCubeOut is set 0 binding 15
    static constexpr uint32_t kCubeSize = 128, kCubeSrcMips = 8, kCubeOutMips = 6;
    VkImage cubeSrcImage = VK_NULL_HANDLE, cubeOutImage = VK_NULL_HANDLE;
    VkDeviceMemory cubeSrcMemory = VK_NULL_HANDLE, cubeOutMemory = VK_NULL_HANDLE;
    VkImageView cubeSrcView = VK_NULL_HANDLE, cubeSrcMip0 = VK_NULL_HANDLE, cubeOutView = VK_NULL_HANDLE;
    VkImageView cubeOutMip[kCubeOutMips]{};
    bool cubeGeneral = false;
    VkDescriptorSetLayout cubeSetLayout = VK_NULL_HANDLE, prefSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool cubePool = VK_NULL_HANDLE;
    VkDescriptorSet cubeSet = VK_NULL_HANDLE;
    VkDescriptorSet prefSets[kCubeOutMips]{};
    VkPipelineLayout cubeLayout = VK_NULL_HANDLE, prefLayout = VK_NULL_HANDLE;
    VkPipeline cubePipe = VK_NULL_HANDLE, prefPipe = VK_NULL_HANDLE;
    bool cubeFailed = false;
    bool createSkyCubeImages();
    bool ensureSkyCubePipelines();
    void recordSkyCube(VkCommandBuffer cmd);
    bool ensureAerialPipeline();
    void recordAerial(VkCommandBuffer cmd);
    // PRE-EXPOSURE (ADR-0366): the exposure the scene passes draw with (1 with RT_PREEXPOSE=0)
    static bool preExposureOn() {
        static const bool on = [] { const char* e = std::getenv("RT_PREEXPOSE"); return !(e && std::string(e) == "0"); }();
        return on;
    }
    float preExposure() const { return preExposureOn() ? sceneExposure : 1.0f; }
    void recordClusterBin(VkCommandBuffer cmd);
    void compareClusterCheck();
    VkPipelineLayout pipelineLayout = VK_NULL_HANDLE;
    VkPipeline meshPipeline = VK_NULL_HANDLE;          // two-sided (FLAG_TWO_SIDED batches)
    VkPipeline meshPipelineCulled = VK_NULL_HANDLE;    // back-face culled (the default)
    VkPipeline wirePipeline = VK_NULL_HANDLE;          // VK_POLYGON_MODE_LINE debug view
    VkPipeline transparentPipeline = VK_NULL_HANDLE;   // alpha blend, no depth write
    float flashFrame[4] = {0, 0, 0, 0};   // this frame's lightning flash for the cloud pass (Renderer::lightningFlash)
    // WATER (Surface::Water / River): alpha blended like the transparent variant, but it WRITES
    // depth and the normal G-buffer -- the surface is what SSR must reflect from (mountains in a
    // still lake), and nothing needs to show through water except its own bed, drawn already.
    VkPipeline waterPipeline = VK_NULL_HANDLE;
    VkPipeline waterPipelinePacked = VK_NULL_HANDLE;
    VkPipeline overlayPipeline = VK_NULL_HANDLE;       // FLAG_OVERLAY: no depth test/write, on top
    VkPipeline terrainPipeline = VK_NULL_HANDLE;       // CDLOD morph (terrain.vert)
    // ...and each one's twin for the 32-byte standard vertex (ADR-0096): the same state and
    // shaders, the packed vertex input, mesh.vert's kPackedVertex on. Terrain has none: its
    // tangent slot is a morph target, which always keeps the full layout.
    VkPipeline meshPipelinePacked = VK_NULL_HANDLE;
    VkPipeline meshPipelineCulledPacked = VK_NULL_HANDLE;
    VkPipeline wirePipelinePacked = VK_NULL_HANDLE;
    VkPipeline transparentPipelinePacked = VK_NULL_HANDLE;
    VkPipeline overlayPipelinePacked = VK_NULL_HANDLE;
    // THE DEPTH PREPASS (ADR-0651): before the scene pass, every opaque thing within the ambient occlusion's reach is
    // drawn once through the scene pass's own vertex stage (wind, waves, crowds: mesh.vert) and mesh.frag's cuts
    // (DEPTH_PREPASS), writing depth and what the occlusion reads (gbuffer.glsl prepassEncode) into the normal
    // target. The scene pass then loads that depth and draws those same items depth-EQUAL with no depth write (each
    // pixel shaded once); everything else (far, transparent, water, overlay) draws as it always did. Culled and
    // two-sided, each with its standard-vertex twin, and the terrain's.
    VkRenderPass prepassRenderPass = VK_NULL_HANDLE;
    VkFramebuffer prepassFramebuffer = VK_NULL_HANDLE;
    VkPipeline prepassCulled = VK_NULL_HANDLE, prepassCulledPacked = VK_NULL_HANDLE;
    VkPipeline prepassTwoSided = VK_NULL_HANDLE, prepassTwoSidedPacked = VK_NULL_HANDLE;
    VkPipeline prepassTerrain = VK_NULL_HANDLE;
    VkPipeline meshEqCulled = VK_NULL_HANDLE, meshEqCulledPacked = VK_NULL_HANDLE;     // the scene pass over it
    VkPipeline meshEqTwoSided = VK_NULL_HANDLE, meshEqTwoSidedPacked = VK_NULL_HANDLE;
    VkPipeline terrainEq = VK_NULL_HANDLE;
    bool prepassReady = false;  // its pipelines were made
    bool prepassFrame = true;   // Renderer::depthPrepassEnabled, and not RT_NO_PREPASS=1 (the A/B)
    // how far the prepass draws (m): the occlusion has faded out past it
    static constexpr float kPrepassReach = kAoFadeFar;
    // THE MATERIAL SETS OF THIS FRAME'S QUEUE, by item (drawQueue's index): made once, by whichever pass draws an item
    // first (the prepass or the scene pass), and bound again by the other
    std::vector<VkDescriptorSet> frameMaterialSets;
    // what uploadMesh chose, live, for memoryReport: meshes and vertex bytes per VertexFit,
    // and what the standard vertex saved against the full one
    long meshesByFit[3] = {0, 0, 0};
    VkDeviceSize vertexBytesByFit[3] = {0, 0, 0}, vertexBytesSaved = 0;

    // Procedural-sky skybox (fullscreen triangle, no vertex buffer).
    VkPipelineLayout skyPipelineLayout = VK_NULL_HANDLE;
    VkPipeline skyPipeline = VK_NULL_HANDLE;
    VkPipelineLayout probesPipelineLayout = VK_NULL_HANDLE;   // the light probes shown (probes.vert/.frag)
    VkPipeline probesPipeline = VK_NULL_HANDLE;

    // Material textures (set 1): a per-frame transient descriptor pool reset each
    // frame, so each draw gets a fresh set with no cross-frame lifetime issues.
    VkDescriptorSetLayout materialSetLayout = VK_NULL_HANDLE;
    // Material-set pools are a GROW-ON-DEMAND chain per frame in flight: a
    // metro-scale view can exceed any fixed per-frame set count, and the old
    // single pool silently SKIPPED every draw past its cap — buildings and
    // terrain nodes vanished with the camera angle as the visible set shifted.
    // On exhaustion another pool (same size) is appended; the whole chain is
    // reset each frame, so memory is bounded by the peak frame ever seen.
    std::array<std::vector<VkDescriptorPool>, MAX_FRAMES_IN_FLIGHT> materialPools{};
    size_t materialPoolActive = 0;   // index into the current frame's chain
    // Sets taken from the active link. The chain moves on BEFORE a link is full: allocating from a full pool is an
    // error code the driver may return on Vulkan 1.1+, but invalid usage on 1.0 (the ray-tracing fallback, RT_VK_1_0).
    uint32_t materialPoolUsed = 0;
    static constexpr uint32_t kMaterialSetsPerPool = 2048;   // sets per chain link
    VkSampler textureSampler = VK_NULL_HANDLE;
    GpuTexture defaultTexture;   // 1x1 white, stands in for absent maps
    bool materialPoolExhaustedWarned = false;

    // Cascaded shadow maps (sun). One depth array image with a layer per cascade;
    // per-layer views for rendering, one array view + a compare sampler for the
    // PCF lookup in the lit pass.
    static constexpr int SHADOW_MAP_SIZE = 2048;
    VkImage shadowImage = VK_NULL_HANDLE;
    VkDeviceMemory shadowMemory = VK_NULL_HANDLE;
    VkImageView shadowArrayView = VK_NULL_HANDLE;
    // (one layer more than the cascades: the rain map's, RAIN_LAYER, ADR-0612)
    static constexpr int RAIN_LAYER = RT_MAX_CASCADES;
    static constexpr int SHADOW_LAYERS = RT_MAX_CASCADES + 1;
    std::array<VkImageView, SHADOW_LAYERS> shadowLayerViews{};
    std::array<VkFramebuffer, SHADOW_LAYERS> shadowFramebuffers{};
    VkRenderPass shadowRenderPass = VK_NULL_HANDLE;
    VkPipelineLayout shadowPipelineLayout = VK_NULL_HANDLE;
    VkPipeline shadowPipeline = VK_NULL_HANDLE;
    VkPipeline shadowPipelinePacked = VK_NULL_HANDLE;   // same shader, the 32-byte stride
    // THE ALPHA-CUT CASTER (ADR-0129): FLAG_ALPHA_TEST draws (leaf cards) cut their shadow by the
    // albedo alpha -- a layout with the material set, a texcoord, a fragment stage
    VkPipelineLayout shadowAlphaLayout = VK_NULL_HANDLE;
    VkPipeline shadowAlphaPipeline = VK_NULL_HANDLE, shadowAlphaPipelinePacked = VK_NULL_HANDLE;
    // THE SKINNED CASTER (ADR-0691): the near crowd's bodies posed in the shadow too -- the crowd's set (its rows and
    // joint palettes), the texcoord (the vertex's joints and weights)
    VkPipelineLayout shadowSkinLayout = VK_NULL_HANDLE;
    VkPipeline shadowSkinPipeline = VK_NULL_HANDLE, shadowSkinPipelinePacked = VK_NULL_HANDLE;
    VkSampler shadowSampler = VK_NULL_HANDLE;
    int activeCascadeCount = 0;
    CascadeFit cascadeFits[RT_MAX_CASCADES];   // this frame's (setLights; cascade_fit.h, ADR-0580)
    // THE CASCADES' DRAW LISTS (ADR-0580): what each cascade draws -- a queue item and the instance rows it draws, the
    // item's own when all of them are in the cascade, else the members that are, copied to rows of their own (an
    // instanced draw's sphere spans every member: the island's parked cars, one sphere round the island, went whole
    // into every cascade). Built before the instance upload (buildShadowDraws).
    struct ShadowDraw { uint32_t item = 0, firstInstance = 0, instanceCount = 0; };
    std::array<std::vector<ShadowDraw>, RT_MAX_CASCADES> shadowDraws;
    std::vector<uint32_t> shadowKeep;            // (scratch: one batch's surviving rows)
    std::vector<std::array<float, 4>> shadowSpheres;   // (scratch: one batch's member spheres, centre + radius)
    double shadowListMs = 0;                     // buildShadowDraws' CPU, summed for the RT_GPU_TIMES line
    void buildShadowDraws();
    // THE SUN THROUGH GLASS (ADR-0658): a see-through pane (RenderMaterial::castsGlassShadow) leaves the depth cascades
    // for the glass map -- a layer a cascade, each texel the light depth of the pane nearest the sun and what of the sun
    // it lets through (mesh_shadow_glass.frag, an R32G32 uint pair), read by mesh.frag's glassSunShadow. Half the depth
    // map's resolution: a pane's edge sits under its opaque frame. The nearest-pane test has a depth image of its own,
    // one layer, cleared by each cascade's pass. And a facade's FRONT-ONLY pane casts from its back only, as the rays take
    // it (ADR-0648): its sun-facing panes are culled, so the sun comes in through them and its far panes still cast.
    static constexpr int SUN_GLASS_MAP_SIZE = 1024;
    VkImage sunGlassImage = VK_NULL_HANDLE, sunGlassDepthImage = VK_NULL_HANDLE;
    VkDeviceMemory sunGlassMemory = VK_NULL_HANDLE, sunGlassDepthMemory = VK_NULL_HANDLE;
    VkImageView sunGlassArrayView = VK_NULL_HANDLE, sunGlassDepthView = VK_NULL_HANDLE;
    std::array<VkImageView, RT_MAX_CASCADES> sunGlassLayerViews{};
    std::array<VkFramebuffer, RT_MAX_CASCADES> sunGlassFramebuffers{};
    VkRenderPass sunGlassRenderPass = VK_NULL_HANDLE;
    VkPipelineLayout sunGlassPipelineLayout = VK_NULL_HANDLE;
    VkPipeline sunGlassPipeline = VK_NULL_HANDLE, sunGlassPipelinePacked = VK_NULL_HANDLE;
    VkPipeline shadowFrontOnlyPipeline = VK_NULL_HANDLE, shadowFrontOnlyPipelinePacked = VK_NULL_HANDLE;
    VkSampler sunGlassSampler = VK_NULL_HANDLE;
    std::array<std::vector<ShadowDraw>, RT_MAX_CASCADES> sunGlassDraws;
    bool createGlassShadowResources();
    void recordGlassList(VkCommandBuffer cmd, const std::vector<ShadowDraw>& list, const float* viewProj);
    // THE RAIN MAP (ADR-0612, #377 step 2): the shadow machinery pointed straight down -- a square round the camera
    // (cascade_fit.h computeRainFit), its centre snapped to a grid, in the shadow array's last layer. Kept while it rains
    // at the camera; drawn again only when the camera has moved a grid step (or the rain has just begun); never drawn,
    // and never read, while it is dry. What it covers: what stands still -- the ground, buildings, roofs, awnings,
    // shelters, trees and furniture -- not the cars or the people moving through.
    static constexpr double kRainRadius = kRainMapRadius, kRainStep = kRainMapStep, kRainAbove = kRainMapAbove,
                            kRainBelow = kRainMapBelow;   // (cascade_fit.h: the one box, the splashes' sky too)
    CascadeFit rainFit;
    Vec3 rainCentre;
    bool rainOn = false, rainRedraw = false, rainCleared = false;
    std::chrono::steady_clock::time_point rainDrawnAt{};   // (when it was last drawn: again every 2 s, streaming)
    std::vector<ShadowDraw> rainDraws;
    uint64_t rainDrawnFrames = 0, rainKeptFrames = 0;   // (counts: frames it was drawn, frames it was kept)
    void recordShadowList(VkCommandBuffer cmd, const std::vector<ShadowDraw>& list, const float* viewProj, int cascade, bool stats);
    float shadowDepthBiasConst = 1.25f;
    float shadowDepthBiasSlope = 1.75f;

    // Camera state captured in setCamera, needed by setLights for the cascade fit.
    Mat4 camViewProj;       // un-flipped (forward-Z) view-projection
    Vec3 camPos;
    float camNear = 0.1f;
    float camFar = 1000.0f;

    bool framebufferResized = false;
    // v-sync (FIFO) on unless a benchmark turns it off: setPresentSync, or RT_VSYNC=0 at start
    bool presentSync = [] { const char* e = std::getenv("RT_VSYNC"); return !(e && e[0] == '0'); }();
    bool initialized = false;

    SlotMap<GpuMesh, MeshTag> meshes;
    SlotMap<GpuTexture, TextureTag> textures;
    RenderStats stats;

    GlobalsUBO cpuGlobals{};
    std::vector<DrawItem> drawQueue;
    // REFLECTION PROBES' CAPTURE (ADR-0372): a frame's probe faces, each its draws (routed here by queueDraw between
    // beginProbeFace and endProbeFace), its view and its globals slot (1 + its index); drawn into the 64^2 G-buffer
    // targets and blitted (mirrored: the cube convention) into the probes' G-buffer arrays, layer probe * 6 + face
    static constexpr uint32_t kProbeFace = 64, kMaxProbes = 64;
    struct ProbeCaptureSlot { uint32_t probe = 0; int face = 0; Vec3 eye; std::vector<DrawItem> items; float vp[16]{}, view[16]{}; };
    std::array<ProbeCaptureSlot, kGlobalsSlots - 1> captures;
    uint32_t captureCount = 0;
    int captureActive = -1;   // -1 the frame's queue, >= 0 a capture slot, -2 dropped (no slot left)
    VkImage probeTargetImage[3]{};
    VkDeviceMemory probeTargetMemory[3]{};
    VkImageView probeTargetView[3]{};
    VkImage probeDepthImage = VK_NULL_HANDLE;
    VkDeviceMemory probeDepthMemory = VK_NULL_HANDLE;
    VkImageView probeDepthView = VK_NULL_HANDLE;
    VkRenderPass probeRenderPass = VK_NULL_HANDLE;
    VkFramebuffer probeFramebuffer = VK_NULL_HANDLE;
    VkImage probeGbufImage[3]{};
    VkDeviceMemory probeGbufMemory[3]{};
    VkImageView probeGbufView[3]{};   // 2D arrays, kMaxProbes * 6 layers
    bool probeGbufGeneral = false;
    VkPipeline probeCulled = VK_NULL_HANDLE, probeCulledPacked = VK_NULL_HANDLE;
    VkPipeline probeTwoSided = VK_NULL_HANDLE, probeTwoSidedPacked = VK_NULL_HANDLE;
    VkPipeline probeTerrain = VK_NULL_HANDLE;
    // RELIT (ADR-0373): the probes' radiance cubes (a cube array, kProbeMips GGX mips) -- relit a few a frame by
    // probe_relight.comp, blurred by probe_prefilter.comp -- and the probes as set (setReflectionProbes): their boxes in a
    // per-frame buffer (set 0 binding 16) beside the cube array (17), for mesh.frag
    static constexpr uint32_t kProbeMips = 5;
    VkImage probeRadImage = VK_NULL_HANDLE;
    VkDeviceMemory probeRadMemory = VK_NULL_HANDLE;
    VkImageView probeRadCubeView = VK_NULL_HANDLE;   // sampled, all mips
    VkImageView probeRadMipView[kProbeMips]{};       // storage, 2D array, one mip each
    bool probeRadGeneral = false;
    std::vector<ReflectionProbe> probes;
    std::array<uint8_t, kMaxProbes> probeFaces{};    // the faces captured since it was placed (bit per face)
    std::array<uint8_t, kMaxProbes> probeLit{};      // relit at least once
    ProbeGrid probeGrid;                              // which probe a pixel reads (ADR-0374)
    uint32_t relightCursor = 0;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> probeBuf{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> probeBufMem{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> probeBufMapped{};
    VkDescriptorSetLayout relightSetLayout = VK_NULL_HANDLE, pfSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool relightPool = VK_NULL_HANDLE;
    VkDescriptorSet relightSet = VK_NULL_HANDLE;
    VkDescriptorSet pfSets[kProbeMips]{};
    VkPipelineLayout relightLayout = VK_NULL_HANDLE, pfLayout = VK_NULL_HANDLE;
    VkPipeline relightPipe = VK_NULL_HANDLE, pfPipe = VK_NULL_HANDLE;
    bool relightFailed = false;
    bool ensureRelightPipelines();
    void recordProbeRelight(VkCommandBuffer cmd);
    void recordRayScene(VkCommandBuffer cmd);
    bool ensureRtReflectPipeline();
    bool raysThisFrame();
    void recordRtReflect(VkCommandBuffer cmd);
    void queueDraw(const DrawItem& item) {
        if (captureActive >= 0) captures[static_cast<std::size_t>(captureActive)].items.push_back(item);
        else if (captureActive == -1) drawQueue.push_back(item);
    }
    DrawItem* lastQueued() {   // the item queueDraw just took (nullptr: dropped)
        if (captureActive >= 0) {
            std::vector<DrawItem>& v = captures[static_cast<std::size_t>(captureActive)].items;
            return v.empty() ? nullptr : &v.back();
        }
        if (captureActive == -1) return drawQueue.empty() ? nullptr : &drawQueue.back();
        return nullptr;
    }
    bool initialGeneral = false;   // the storage images moved to GENERAL (the first command buffer)
    bool createProbeTargets();
    void recordProbeCaptures(VkCommandBuffer cmd);
    void dumpProbe(uint32_t probe, const std::string& path);

    // ---- bring-up ----
    bool createInstance();
    void setupDebugMessenger();
    bool createSurface();
    bool pickPhysicalDevice();
    bool createLogicalDevice();
    bool createSwapchain();
    bool createImageViews();
    bool createDepthResources();
    bool ensureCaptureBuffer(VkDeviceSize size);
    bool createMaterialPool(VkDescriptorPool* out);
    bool createHdrResources();
    bool createRenderPass();
    bool createCompositeRenderPass();
    bool createSceneFramebuffer();
    bool createFramebuffers();           // composite framebuffers (per swapchain image)
    bool createCompositeResources();     // sampler, descriptor, pipeline
    bool createUiResources();            // the game UI layer (after composite)
    void recordUi(VkCommandBuffer cmd);
    void updateCompositeDescriptor();
    bool createBloomResources();
    void updateBloomDescriptors();
    void recordBloom(VkCommandBuffer cmd);
    bool createAoResources();
    void updateAoDescriptors();
    void recordAo(VkCommandBuffer cmd);
    bool createSsrResources();
    void updateSsrDescriptors();
    void recordSsr(VkCommandBuffer cmd);
    bool createDofResources();
    bool createCloudResources();
    bool makeFullscreenPipeline(const char* fragName, VkPipelineLayout layout, VkRenderPass pass,
                                const VkPipelineColorBlendAttachmentState& ba, VkPipeline* out, uint32_t targets = 1);
    bool createImage3DRGBA8(uint32_t n, const uint8_t* rgba, VkImage& image,
                            VkDeviceMemory& memory, VkImageView& view);
    void updateDofDescriptors();
    void recordDof(VkCommandBuffer cmd);
    bool createColorTarget(uint32_t w, uint32_t h, VkFormat fmt, VkImageUsageFlags usage,
                           VkImage& image, VkDeviceMemory& memory, VkImageView& view);
    void updateGlobalEnvDescriptor();   // write env equirect into set 0 binding 2
    bool createBrdfLut();               // bake the split-sum LUT (set 0 binding 3)
    bool createCommandPool();
    bool createCommandBuffers();
    bool createSyncObjects();
    bool createDescriptorSetLayout();
    bool createGlobalsBuffers();
    bool createDescriptorPool();
    bool createDescriptorSets();
    bool createMaterialResources();
    bool createShadowResources();
    bool createShadowPipeline();
    bool createPipeline();
    bool createSkyPipeline();
    bool createProbesPipeline();
    void recordShadowPass(VkCommandBuffer cmd);

    bool recreateSwapchain();
    void cleanupSwapchain();
    void recordCommandBuffer(VkCommandBuffer cmd, uint32_t imageIndex);
    // a transient material set (set 1 layout) for `item`'s textures, from this frame's pool chain;
    // VK_NULL_HANDLE only on a true out-of-memory
    VkDescriptorSet allocMaterialSet(const DrawItem& item);
    void drawFrame();

    // ---- helpers ----
    struct QueueFamilies {
        std::optional<uint32_t> graphics;
        std::optional<uint32_t> present;
        bool complete() const { return graphics.has_value() && present.has_value(); }
    };
    QueueFamilies findQueueFamilies(VkPhysicalDevice dev) const;
    bool deviceSupportsSwapchain(VkPhysicalDevice dev) const;
    uint32_t findMemoryType(uint32_t typeBits, VkMemoryPropertyFlags props) const;
    bool createBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                      VkMemoryPropertyFlags props, VkBuffer& buffer, VkDeviceMemory& memory);
    VkShaderModule loadShaderModule(const std::string& path);
    void destroyMesh(GpuMesh& m);
    // One mesh's buffers from bytes already in its GPU layout (uploadMesh, uploadPrepared).
    MeshHandle uploadMeshBytes(const BoundingSphere& bounds, const std::vector<uint8_t>& vertexBytes,
                               const uint32_t* indices, std::size_t indexCount, VertexFit fit, std::size_t vertexCount);
    // GPU MEMORY, counted (Renderer::memoryReport): live mesh and texture allocations
    // and the bytes VMA gave them.
    long meshAllocs = 0, texAllocs = 0;
    // The frame's model matrices (16 floats each, DrawItem::firstInstance), filled by the draw
    // calls and copied into this frame slot's host-visible instance buffer before recording.
    std::vector<float> instanceData;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> instanceBuffers{};
    std::array<VmaAllocation, MAX_FRAMES_IN_FLIGHT> instanceAllocs{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> instanceMapped{};
    std::array<VkDeviceSize, MAX_FRAMES_IN_FLIGHT> instanceCapacity{};
    uint32_t pushInstance(const Mat4& m);         // appends one model matrix, returns its row
    bool uploadInstances();                       // this frame's rows -> instanceBuffers[currentFrame]
    void destroyInstanceBuffers();

    // ---- THE GPU CROWD (crowd.comp) ----
    struct CrowdBuf {
        VkBuffer buf = VK_NULL_HANDLE;
        VmaAllocation alloc = nullptr;
        void* mapped = nullptr;
        VkDeviceSize cap = 0;
    };
    CrowdBuf crowdLinks, crowdRoutes, crowdAgents, crowdKindBuf, crowdCmds, crowdInst;
    CrowdBuf crowdPosed;                                          // the posed walkers (ADR-0528)
    // THE CLIPS THE NEAR CROWD IS POSED BY (ADR-0691): their frames (binding 7) and their table behind a header the
    // frame writes (binding 8: the first skinned row, the step records' clock, the clip count), copied in by the
    // frame's own commands like the kind table
    CrowdBuf crowdClipFrames, crowdClipTable;
    std::vector<float> crowdClipFramesHost;
    std::vector<uint32_t> crowdClipTableHost;
    bool crowdClipsDirty = false;
    uint32_t crowdSkinStart = 0, crowdSkinRows = 0;   // the skinned kinds' runs come last: their first row, how many
    float crowdStepFrac = 0, crowdStepPrevFrac = 0;   // the step records' slide, this frame and last
    // THE KIND TABLE AND THE POSED RECORDS, KEPT HERE AND COPIED IN BY THE FRAME'S OWN COMMANDS (recordCrowd). They were
    // written into their mapped buffers the moment the city sent them -- while the frame before could still be on the GPU
    // reading them: that frame's crowd pass met this tick's runs and records with last tick's draw commands, people landed
    // in another kind's run or past their own, and were not drawn that frame (shadow and all). Glenn, 2026-12-11: "blinking
    // in and out ... the shadow for the person blink as well". One copy per frame, in the command stream, in order.
    std::vector<float> crowdKindTable;
    std::vector<Renderer::CrowdPosed> crowdPosedHost;
    uint32_t crowdPosedCount = 0;
    float crowdPosedFrac = 0;
    std::vector<uint32_t> crowdFarCount, crowdPosedKindCount;    // each kind's records: far, posed
    std::array<CrowdBuf, MAX_FRAMES_IN_FLIGHT> crowdReadback;   // this slot's indirect commands, copied back
    std::array<uint32_t, MAX_FRAMES_IN_FLIGHT> crowdReadKinds{};
    uint32_t crowdDrawnLast = 0;                                 // instances the compute emitted (a frame or two ago)
    std::vector<Renderer::CrowdKind> crowdKinds;
    std::vector<uint32_t> crowdKindCount, crowdKindBase;
    uint32_t crowdAgentCount = 0, crowdLive = 0;
    float crowdNow = 0;
    VkDescriptorSetLayout crowdSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool crowdPool = VK_NULL_HANDLE;
    VkDescriptorSet crowdSet = VK_NULL_HANDLE;
    VkPipelineLayout crowdPipeLayout = VK_NULL_HANDLE;
    VkPipeline crowdPipe = VK_NULL_HANDLE;
    bool crowdFailed = false, crowdSetDirty = true;
    // EACH KIND'S RUN: as many rows as it has live records, far and posed (an upper bound on what survives the cull);
    // written to the kinds buffer, the instance buffer grown to hold them all
    void layoutCrowdRuns();
    // grow (doubling) a crowd buffer; host: mapped for the CPU to write. True if it was (re)made -- its contents gone,
    // the descriptor set to rewrite. A buffer an in-flight frame may read is retired after a device idle (rare: growth).
    bool crowdGrow(CrowdBuf& b, VkDeviceSize need, VkBufferUsageFlags usage, bool host) {
        if (b.buf && b.cap >= need) return false;
        if (b.buf) { vkDeviceWaitIdle(device); vmaDestroyBuffer(allocator, b.buf, b.alloc); b = CrowdBuf{}; }
        VkDeviceSize cap = 64 * 1024;
        while (cap < need) cap *= 2;
        VkBufferCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        info.size = cap;
        info.usage = usage;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        VmaAllocationCreateInfo ai{};
        ai.usage = VMA_MEMORY_USAGE_AUTO;
        if (host) ai.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT | VMA_ALLOCATION_CREATE_MAPPED_BIT;
        VmaAllocationInfo got{};
        if (vmaCreateBuffer(allocator, &info, &ai, &b.buf, &b.alloc, &got) != VK_SUCCESS) {
            LOG_ERROR("[vulkan] crowd buffer (%.1f MB) allocation failed", cap / 1048576.0);
            b = CrowdBuf{};
            crowdFailed = true;
            return true;
        }
        b.mapped = host ? got.pMappedData : nullptr;
        b.cap = cap;
        crowdSetDirty = true;
        crowdRowsBound = VK_NULL_HANDLE;   // (a new buffer may reuse the old handle's value: rebind, ADR-0662)
        return true;
    }
    void crowdWrite(CrowdBuf& b, VkDeviceSize off, const void* src, VkDeviceSize bytes) {
        if (!b.mapped || bytes == 0) return;
        std::memcpy(static_cast<char*>(b.mapped) + off, src, bytes);
        vmaFlushAllocation(allocator, b.alloc, off, bytes);
    }
    bool ensureCrowdSetLayout();
    bool ensureCrowdPipeline();
    void recordCrowd(VkCommandBuffer cmd);
    void destroyCrowd();

    // ---- WHO IS UNDER COVER (rain_cover.comp, ADR-0616): the rain map asked at the people's heads ----
    // Each frame slot: the points asked (host-visible, written before recording) and the answers (host-visible, read
    // when the slot's fence has passed), with the points they were asked at; made the first time anything is asked.
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> rcQueryBuf{}, rcAnswerBuf{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> rcQueryMem{}, rcAnswerMem{};
    std::array<void*, MAX_FRAMES_IN_FLIGHT> rcQueryMapped{}, rcAnswerMapped{};
    std::array<std::vector<Renderer::RainQuery>, MAX_FRAMES_IN_FLIGHT> rcSent;   // what this slot asked, last time
    std::array<VkDescriptorSet, MAX_FRAMES_IN_FLIGHT> rcSets{};
    VkDescriptorSetLayout rcSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool rcPool = VK_NULL_HANDLE;
    VkPipelineLayout rcLayout = VK_NULL_HANDLE;
    VkPipeline rcPipe = VK_NULL_HANDLE;
    bool rcTried = false, rcOk = false;
    std::vector<Renderer::RainQuery> rcPending;    // queryRainCover's, for the next frame
    std::vector<Renderer::RainAnswer> rcReady;     // read back, for rainCoverAnswers
    bool ensureRainCover();
    void readRainCover();                          // this slot's answers, its fence passed
    void recordRainCover(VkCommandBuffer cmd);     // after the shadow pass: the map is drawn
    void destroyRainCover();
    VkDeviceSize meshBytes = 0, meshDataBytes = 0, texBytes = 0;

    // ---- memory + uploads (ADR-0094) --------------------------------------------
    // ONE ALLOCATOR. Meshes and textures are suballocated from VMA's large blocks: a
    // vkAllocateMemory per vertex and index buffer (25,394 on metro_planned) failed
    // near 9.85 GB of a 10 GB card and cost a kernel call each. Render targets, UBOs
    // and readback buffers keep their own allocations (a few dozen, resized with the
    // window). With VK_EXT_memory_budget the heap budgets are the driver's own.
    VmaAllocator allocator = nullptr;
    bool memoryBudgetExt = false, haveProps2 = false;
    // THE API VERSION (renderer-realism phase 3c step 2): 1.2 where the loader and the GPU have it -- the ray-tracing
    // extensions need it (VK_KHR_acceleration_structure: 1.1, buffer device addresses: core in 1.2) -- else 1.0, as
    // the backend was written. The instance asks for it, the device's own is the lower of the two, and VMA is told.
    uint32_t apiVersion = VK_API_VERSION_1_0;
    bool createAllocator();
    bool createGpuBuffer(VkDeviceSize size, VkBufferUsageFlags usage, VkBuffer& buffer, VmaAllocation& alloc);
    bool createGpuImage(const VkImageCreateInfo& info, VkImage& image, VmaAllocation& alloc);

    // THE UPLOAD QUEUE. Data headed for device-local memory is copied into one
    // persistent, mapped staging RING and its copy recorded into one command buffer;
    // the batch is submitted together (flushUploads) at the start of a frame, when the
    // ring fills, and before shutdown -- not a staging buffer, a submit and a
    // vkQueueWaitIdle per mesh. A payload larger than the ring gets a one-off staging
    // buffer, freed at the flush. Everything the batch touches is ready for any use
    // once it returns (a full barrier closes it and the flush waits on its fence), so
    // an upload is usable by the next frame whatever records it.
    struct Uploads {
        VkBuffer ring = VK_NULL_HANDLE;
        VmaAllocation ringAlloc = nullptr;
        uint8_t* ringMapped = nullptr;
        VkDeviceSize ringSize = 0, head = 0;
        VkCommandPool pool = VK_NULL_HANDLE;
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        VkFence fence = VK_NULL_HANDLE;
        bool recording = false;
        std::vector<std::pair<VkBuffer, VmaAllocation>> oneOff;   // oversized payloads' staging
        long flushes = 0, copies = 0;
        VkDeviceSize bytes = 0;
    } up;
    bool createUploads();
    void destroyUploads();
    // Stage `size` bytes: returns the buffer and offset to copy FROM. Call before
    // uploadCmd() -- staging may flush the batch, which ends the command buffer.
    bool stage(const void* data, VkDeviceSize size, VkBuffer& src, VkDeviceSize& offset);
    VkCommandBuffer uploadCmd();
    void uploadToBuffer(const void* data, VkDeviceSize size, VkBuffer dst);
    void flushUploads();

    // DEFERRED DESTRUCTION. A removed mesh or texture may still be referenced by the
    // frames in flight; it is destroyed once they have completed, instead of stalling
    // the whole device (vkDeviceWaitIdle) on every removal -- each evicted terrain tile
    // did that.
    uint64_t frameCounter = 0;
    struct RetiredMesh { GpuMesh m; uint64_t frame; };
    struct RetiredTexture { GpuTexture t; uint64_t frame; };
    std::vector<RetiredMesh> retiredMeshes;
    std::vector<RetiredTexture> retiredTextures;
    void collectRetired(bool all);

    bool createImageRGBA8(const uint8_t* rgba, uint32_t w, uint32_t h, GpuTexture& out,
                          VkFormat format = VK_FORMAT_R8G8B8A8_UNORM, uint32_t bytesPerPixel = 4);
    void transitionImageLayout(VkCommandBuffer cmd, VkImage image,
                               VkImageLayout from, VkImageLayout to);
    void destroyTexture(GpuTexture& t);
    VkImageView textureViewOr(TextureHandle h) const;   // view, or default white
};

// ---------------------------------------------------------------------------

bool VulkanRenderer::Impl::createInstance() {
    if (!window) {
        LOG_ERROR("[vulkan] no window provided (setWindow not called)");
        return false;
    }

    VkApplicationInfo app{};
    app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    app.pApplicationName = "raytracer-viewer";
    app.applicationVersion = VK_MAKE_VERSION(0, 1, 0);
    app.pEngineName = "raytracer-engine";
    app.engineVersion = VK_MAKE_VERSION(0, 1, 0);
    {
        PFN_vkEnumerateInstanceVersion version = reinterpret_cast<PFN_vkEnumerateInstanceVersion>(
            vkGetInstanceProcAddr(nullptr, "vkEnumerateInstanceVersion"));
        uint32_t loader = VK_API_VERSION_1_0;
        if (version) version(&loader);
        apiVersion = loader >= VK_API_VERSION_1_2 && !std::getenv("RT_VK_1_0") ? VK_API_VERSION_1_2 : VK_API_VERSION_1_0;
    }
    app.apiVersion = apiVersion;

    std::vector<std::string> reqStr = window->requiredVulkanInstanceExtensions();
    if (reqStr.empty()) {
        LOG_ERROR("[vulkan] window reported no required instance extensions");
        return false;
    }
    std::vector<const char*> extensions;
    extensions.reserve(reqStr.size() + 1);
    for (const std::string& e : reqStr) extensions.push_back(e.c_str());

    const bool validate = kEnableValidation && hasValidationLayer();
    if (validate) extensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
    // Memory budgets (VK_EXT_memory_budget) need this on Vulkan 1.0; optional.
    {
        uint32_t n = 0;
        vkEnumerateInstanceExtensionProperties(nullptr, &n, nullptr);
        std::vector<VkExtensionProperties> have(n);
        vkEnumerateInstanceExtensionProperties(nullptr, &n, have.data());
        for (const VkExtensionProperties& e : have)
            if (std::strcmp(e.extensionName, VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME) == 0) {
                extensions.push_back(VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME);
                haveProps2 = true;
            }
    }
    if (kEnableValidation && !validate)
        LOG_WARN("[vulkan] validation layer requested but unavailable; continuing without it");
#ifdef RT_HAVE_DLSS
    {   // NGX's instance extensions (ADR-0665), those the loader has; DLSS stays off later if any is missing
        uint32_t n = 0;
        vkEnumerateInstanceExtensionProperties(nullptr, &n, nullptr);
        std::vector<VkExtensionProperties> have(n);
        vkEnumerateInstanceExtensionProperties(nullptr, &n, have.data());
        dlssInstanceExts = rt::dlss::requiredInstanceExtensions();
        for (const std::string& want : dlssInstanceExts) {
            const bool there = std::any_of(have.begin(), have.end(), [&](const VkExtensionProperties& e) { return want == e.extensionName; });
            const bool already = std::any_of(extensions.begin(), extensions.end(), [&](const char* e) { return want == e; });
            if (there && !already) extensions.push_back(want.c_str());
        }
    }
#endif

    VkInstanceCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    info.pApplicationInfo = &app;
    info.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
    info.ppEnabledExtensionNames = extensions.data();
    if (validate) {
        info.enabledLayerCount = 1;
        info.ppEnabledLayerNames = &kValidationLayer;
    }

    if (vkCreateInstance(&info, nullptr, &instance) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreateInstance failed");
        return false;
    }
    if (validate) setupDebugMessenger();
    return true;
}

void VulkanRenderer::Impl::setupDebugMessenger() {
    auto create = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
        vkGetInstanceProcAddr(instance, "vkCreateDebugUtilsMessengerEXT"));
    if (!create) return;
    VkDebugUtilsMessengerCreateInfoEXT info{};
    info.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
    info.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                           VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
    info.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                       VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                       VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
    info.pfnUserCallback = debugCallback;
    create(instance, &info, nullptr, &debugMessenger);
}

bool VulkanRenderer::Impl::createSurface() {
    uint64_t handle = 0;
    if (!window->createVulkanSurface(reinterpret_cast<void*>(instance), &handle)) {
        LOG_ERROR("[vulkan] Window::createVulkanSurface failed");
        return false;
    }
    surface = reinterpret_cast<VkSurfaceKHR>(handle);
    return true;
}

VulkanRenderer::Impl::QueueFamilies
VulkanRenderer::Impl::findQueueFamilies(VkPhysicalDevice dev) const {
    QueueFamilies fam;
    uint32_t count = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(dev, &count, nullptr);
    std::vector<VkQueueFamilyProperties> props(count);
    vkGetPhysicalDeviceQueueFamilyProperties(dev, &count, props.data());
    for (uint32_t i = 0; i < count; ++i) {
        if (props[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) fam.graphics = i;
        VkBool32 present = VK_FALSE;
        vkGetPhysicalDeviceSurfaceSupportKHR(dev, i, surface, &present);
        if (present) fam.present = i;
        if (fam.complete()) break;
    }
    return fam;
}

bool VulkanRenderer::Impl::deviceSupportsSwapchain(VkPhysicalDevice dev) const {
    uint32_t count = 0;
    vkEnumerateDeviceExtensionProperties(dev, nullptr, &count, nullptr);
    std::vector<VkExtensionProperties> exts(count);
    vkEnumerateDeviceExtensionProperties(dev, nullptr, &count, exts.data());
    bool hasSwapchain = false;
    for (const VkExtensionProperties& e : exts)
        if (std::strcmp(e.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0) hasSwapchain = true;
    if (!hasSwapchain) return false;
    uint32_t formats = 0, modes = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(dev, surface, &formats, nullptr);
    vkGetPhysicalDeviceSurfacePresentModesKHR(dev, surface, &modes, nullptr);
    return formats > 0 && modes > 0;
}

bool VulkanRenderer::Impl::pickPhysicalDevice() {
    uint32_t count = 0;
    vkEnumeratePhysicalDevices(instance, &count, nullptr);
    if (count == 0) {
        LOG_ERROR("[vulkan] no GPUs with Vulkan support");
        return false;
    }
    std::vector<VkPhysicalDevice> devices(count);
    vkEnumeratePhysicalDevices(instance, &count, devices.data());

    VkPhysicalDevice fallback = VK_NULL_HANDLE;
    QueueFamilies fallbackFam;
    for (VkPhysicalDevice dev : devices) {
        QueueFamilies fam = findQueueFamilies(dev);
        if (!fam.complete() || !deviceSupportsSwapchain(dev)) continue;
        VkPhysicalDeviceProperties props;
        vkGetPhysicalDeviceProperties(dev, &props);
        if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
            physicalDevice = dev;
            graphicsFamily = *fam.graphics;
            presentFamily = *fam.present;
            break;
        }
        if (fallback == VK_NULL_HANDLE) { fallback = dev; fallbackFam = fam; }
    }
    if (physicalDevice == VK_NULL_HANDLE && fallback != VK_NULL_HANDLE) {
        physicalDevice = fallback;
        graphicsFamily = *fallbackFam.graphics;
        presentFamily = *fallbackFam.present;
    }
    if (physicalDevice == VK_NULL_HANDLE) {
        LOG_ERROR("[vulkan] no suitable GPU (needs graphics + present + swapchain)");
        return false;
    }
    {   // the device's own version caps what we use
        VkPhysicalDeviceProperties props;
        vkGetPhysicalDeviceProperties(physicalDevice, &props);
        if (props.apiVersion < apiVersion) apiVersion = VK_API_VERSION_1_0;
        LOG_INFO << "[vulkan] API " << VK_API_VERSION_MAJOR(apiVersion) << "." << VK_API_VERSION_MINOR(apiVersion)
                 << " (the device has " << VK_API_VERSION_MAJOR(props.apiVersion) << "." << VK_API_VERSION_MINOR(props.apiVersion)
                 << "." << VK_API_VERSION_PATCH(props.apiVersion) << ")";
    }
    vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memProps);
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(physicalDevice, &props);
    LOG_INFO("[vulkan] using GPU: %s", props.deviceName);
    return true;
}

bool VulkanRenderer::Impl::createLogicalDevice() {
    std::set<uint32_t> uniqueFamilies{graphicsFamily, presentFamily};
    std::vector<VkDeviceQueueCreateInfo> queueInfos;
    float priority = 1.0f;
    for (uint32_t family : uniqueFamilies) {
        VkDeviceQueueCreateInfo q{};
        q.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
        q.queueFamilyIndex = family;
        q.queueCount = 1;
        q.pQueuePriorities = &priority;
        queueInfos.push_back(q);
    }
    std::vector<const char*> deviceExts{VK_KHR_SWAPCHAIN_EXTENSION_NAME};
    // The driver's own heap budgets for the allocator (and so for `mem?` and, later,
    // the residency budget), when it offers them.
    if (haveProps2) {
        uint32_t n = 0;
        vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &n, nullptr);
        std::vector<VkExtensionProperties> have(n);
        vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &n, have.data());
        for (const VkExtensionProperties& e : have)
            if (std::strcmp(e.extensionName, VK_EXT_MEMORY_BUDGET_EXTENSION_NAME) == 0) {
                deviceExts.push_back(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME);
                memoryBudgetExt = true;
            }
    }
#ifdef RT_HAVE_DLSS
    {   // NGX's device extensions (ADR-0665), on an NVIDIA GPU only and where the driver has them
        VkPhysicalDeviceProperties props{};
        vkGetPhysicalDeviceProperties(physicalDevice, &props);
        if (props.vendorID == 0x10DEu) {
            uint32_t n = 0;
            vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &n, nullptr);
            std::vector<VkExtensionProperties> have(n);
            vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &n, have.data());
            dlssDeviceExts = rt::dlss::requiredDeviceExtensions();
            for (const std::string& want : dlssDeviceExts) {
                const bool there = std::any_of(have.begin(), have.end(), [&](const VkExtensionProperties& e) { return want == e.extensionName; });
                const bool already = std::any_of(deviceExts.begin(), deviceExts.end(), [&](const char* e) { return want == e; });
                if (there && !already) deviceExts.push_back(want.c_str());
                if (!there) LOG_INFO("[vulkan] DLSS wants %s, which the driver lacks", want.c_str());
            }
        }
    }
#endif
    VkPhysicalDeviceFeatures features{};
    // The MRT scene pass masks the normal attachment on the sky pipeline (writes
    // color, not normals), so its per-attachment blend state differs from the HDR
    // attachment — which requires independentBlend (VUID-...-pAttachments-00605).
    // Widely supported; verified needed by the first Phase 5b device run.
    features.independentBlend = VK_TRUE;
    // VK_POLYGON_MODE_LINE for the wireframe debug view (Renderer::wireframe).
    // Core-but-optional; effectively universal on desktop GPUs.
    features.fillModeNonSolid = VK_TRUE;
    // STORAGE IMAGES WITH NO FORMAT IN THE SHADER (ADR-0664): FSR 2's passes read and write theirs so; core-but-optional,
    // asked for where the device has them (the upscaler stays off without them: createUpscaler)
    {
        VkPhysicalDeviceFeatures have{};
        vkGetPhysicalDeviceFeatures(physicalDevice, &have);
        features.shaderStorageImageReadWithoutFormat = have.shaderStorageImageReadWithoutFormat;
        features.shaderStorageImageWriteWithoutFormat = have.shaderStorageImageWriteWithoutFormat;
        storageWithoutFormat = have.shaderStorageImageReadWithoutFormat && have.shaderStorageImageWriteWithoutFormat;
    }
    // DEPTH CLAMP for the shadow pass (shadow pancaking): a cascade's light eye stands only its radius + 50 m up the
    // sun, so a tower's upper floors lay BEHIND the near cascades' near plane, were clipped, and their shadow on the
    // street faded out as you walked toward it (Glenn: "As I get close to them the shadows fade away"). Clamped,
    // they rasterise at depth 0 -- still in front of every receiver. Core-but-optional; universal on desktop GPUs.
    {
        VkPhysicalDeviceFeatures have{};
        vkGetPhysicalDeviceFeatures(physicalDevice, &have);
        if (have.depthClamp) { features.depthClamp = VK_TRUE; depthClamp = true; }
        if (have.imageCubeArray) features.imageCubeArray = VK_TRUE;   // (the reflection probes' cube array: ADR-0373)
    }
    // RAY QUERIES (ADR-0376): their extensions and features, when the device has every one
    VkPhysicalDeviceFeatures2 features2{};
    features2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
    VkPhysicalDeviceVulkan12Features v12{};
    v12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
    VkPhysicalDeviceAccelerationStructureFeaturesKHR asFeat{};
    asFeat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR;
    VkPhysicalDeviceRayQueryFeaturesKHR rqFeat{};
    rqFeat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR;
    const char* rtExts[] = {VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME, VK_KHR_RAY_QUERY_EXTENSION_NAME,
                            VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME, VK_KHR_SPIRV_1_4_EXTENSION_NAME};
    const char* rtOff = std::getenv("RT_RT_REFLECT");
    if (apiVersion >= VK_API_VERSION_1_2 && !(rtOff && std::strcmp(rtOff, "0") == 0)) {
        uint32_t n = 0;
        vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &n, nullptr);
        std::vector<VkExtensionProperties> have(n);
        vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &n, have.data());
        bool all = true;
        for (const char* e : rtExts) {
            bool found = false;
            for (const VkExtensionProperties& h : have) found = found || std::strcmp(h.extensionName, e) == 0;
            all = all && found;
        }
        if (all) {
            // the device's own answer for each feature
            VkPhysicalDeviceRayQueryFeaturesKHR rqHave{};
            rqHave.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR;
            VkPhysicalDeviceAccelerationStructureFeaturesKHR asHave{};
            asHave.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR;
            asHave.pNext = &rqHave;
            VkPhysicalDeviceVulkan12Features v12Have{};
            v12Have.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
            v12Have.pNext = &asHave;
            VkPhysicalDeviceFeatures2 query{};
            query.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
            query.pNext = &v12Have;
            vkGetPhysicalDeviceFeatures2(physicalDevice, &query);
            all = v12Have.bufferDeviceAddress && asHave.accelerationStructure && rqHave.rayQuery;
        }
        if (all) {
            for (const char* e : rtExts) deviceExts.push_back(e);
            v12.bufferDeviceAddress = VK_TRUE;
            asFeat.accelerationStructure = VK_TRUE;
            rqFeat.rayQuery = VK_TRUE;
            v12.pNext = &asFeat;
            asFeat.pNext = &rqFeat;
            rayQuery = true;
        }
        LOG_INFO << "[rt] ray queries " << (rayQuery ? "on (acceleration structures, buffer addresses)" : "unavailable on this GPU");
    }
    VkDeviceCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    info.queueCreateInfoCount = static_cast<uint32_t>(queueInfos.size());
    info.pQueueCreateInfos = queueInfos.data();
    {   // (each once: NGX's list and the ray tracing's may share names, ADR-0665)
        std::vector<const char*> unique;
        for (const char* e : deviceExts) {
            // (NGX lists the EXT buffer-address extension; with Vulkan 1.2's own feature on, the spec forbids both)
            if (v12.bufferDeviceAddress && std::strcmp(e, "VK_EXT_buffer_device_address") == 0) continue;
            if (std::none_of(unique.begin(), unique.end(), [&](const char* u) { return std::strcmp(u, e) == 0; }))
                unique.push_back(e);
        }
        deviceExts = unique;
    }
    info.enabledExtensionCount = static_cast<uint32_t>(deviceExts.size());
    info.ppEnabledExtensionNames = deviceExts.data();
    if (rayQuery) {
        // features ride the chain, not pEnabledFeatures (one or the other)
        features2.features = features;
        features2.pNext = &v12;
        info.pNext = &features2;
    } else {
        info.pEnabledFeatures = &features;
    }
    if (vkCreateDevice(physicalDevice, &info, nullptr, &device) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreateDevice failed");
        return false;
    }
    vkGetDeviceQueue(device, graphicsFamily, 0, &graphicsQueue);
    vkGetDeviceQueue(device, presentFamily, 0, &presentQueue);
    return true;
}

bool VulkanRenderer::Impl::createSwapchain() {
    VkSurfaceCapabilitiesKHR caps;
    vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physicalDevice, surface, &caps);

    uint32_t formatCount = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice, surface, &formatCount, nullptr);
    std::vector<VkSurfaceFormatKHR> formats(formatCount);
    vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice, surface, &formatCount, formats.data());
    // Prefer a UNORM swapchain: the composite tonemap (ACES/AgX) folds the sRGB
    // encode into its output, so the presented image is already encoded — an sRGB
    // swapchain would gamma it twice. (Pre-Phase-5 wrote linear to an sRGB
    // swapchain; that path is gone now that everything goes through composite.)
    VkSurfaceFormatKHR chosen = formats[0];
    for (const VkSurfaceFormatKHR& f : formats)
        if (f.format == VK_FORMAT_B8G8R8A8_UNORM &&
            f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) { chosen = f; break; }

    // FIFO (v-sync) unless presentation sync is off (setPresentSync(false), RT_VSYNC=0): then
    // MAILBOX, or IMMEDIATE, whichever the surface offers -- a benchmark needs the frame's own
    // time, not the next multiple of the refresh interval.
    VkPresentModeKHR present = VK_PRESENT_MODE_FIFO_KHR;  // always available, v-sync
    if (!presentSync) {
        uint32_t nModes = 0;
        vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice, surface, &nModes, nullptr);
        std::vector<VkPresentModeKHR> modes(nModes);
        vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice, surface, &nModes, modes.data());
        for (VkPresentModeKHR want : {VK_PRESENT_MODE_MAILBOX_KHR, VK_PRESENT_MODE_IMMEDIATE_KHR})
            if (std::find(modes.begin(), modes.end(), want) != modes.end()) { present = want; break; }
        if (present == VK_PRESENT_MODE_FIFO_KHR) LOG_WARN("[vulkan] no unsynced present mode; staying on FIFO");
    }

    VkExtent2D extent;
    if (caps.currentExtent.width != std::numeric_limits<uint32_t>::max()) {
        extent = caps.currentExtent;
    } else {
        extent.width = std::clamp(static_cast<uint32_t>(width),
                                  caps.minImageExtent.width, caps.maxImageExtent.width);
        extent.height = std::clamp(static_cast<uint32_t>(height),
                                   caps.minImageExtent.height, caps.maxImageExtent.height);
    }

    uint32_t imageCount = caps.minImageCount + 1;
    if (caps.maxImageCount > 0 && imageCount > caps.maxImageCount) imageCount = caps.maxImageCount;

    VkSwapchainCreateInfoKHR info{};
    info.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
    info.surface = surface;
    info.minImageCount = imageCount;
    info.imageFormat = chosen.format;
    info.imageColorSpace = chosen.colorSpace;
    info.imageExtent = extent;
    info.imageArrayLayers = 1;
    // COLOR_ATTACHMENT to render; TRANSFER_SRC (where the surface offers it —
    // effectively everywhere) so frame capture can copy the composited image.
    info.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    captureSupported = (caps.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT) != 0;
    if (captureSupported) info.imageUsage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    uint32_t families[2] = {graphicsFamily, presentFamily};
    if (graphicsFamily != presentFamily) {
        info.imageSharingMode = VK_SHARING_MODE_CONCURRENT;
        info.queueFamilyIndexCount = 2;
        info.pQueueFamilyIndices = families;
    } else {
        info.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    }
    info.preTransform = caps.currentTransform;
    info.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    info.presentMode = present;
    info.clipped = VK_TRUE;
    info.oldSwapchain = VK_NULL_HANDLE;

    if (vkCreateSwapchainKHR(device, &info, nullptr, &swapchain) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreateSwapchainKHR failed");
        return false;
    }
    vkGetSwapchainImagesKHR(device, swapchain, &imageCount, nullptr);
    swapchainImages.resize(imageCount);
    vkGetSwapchainImagesKHR(device, swapchain, &imageCount, swapchainImages.data());
    swapchainFormat = chosen.format;
    swapchainExtent = extent;
    // (ADR-0664: FSR 2's ratios -- quality 1.5, balanced 1.7, performance 2 -- the plan's 67 / 58 / 50 %; ADR-0665:
    //  DLSS's quality, balanced and performance at the same shares, DLAA at the window's size)
    static const float kRenderShare[8] = {1.0f, 1.0f / 1.5f, 1.0f / 1.7f, 0.5f, 1.0f / 1.5f, 1.0f / 1.7f, 0.5f, 1.0f};
    const float share = kRenderShare[std::clamp(upscaleMode, 0, 7)];
    renderExtent = {std::max(1u, static_cast<uint32_t>(std::lround(static_cast<double>(extent.width) * share))),
                    std::max(1u, static_cast<uint32_t>(std::lround(static_cast<double>(extent.height) * share)))};
    return true;
}

bool VulkanRenderer::Impl::createImageViews() {
    swapchainImageViews.resize(swapchainImages.size());
    for (size_t i = 0; i < swapchainImages.size(); ++i) {
        VkImageViewCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        info.image = swapchainImages[i];
        info.viewType = VK_IMAGE_VIEW_TYPE_2D;
        info.format = swapchainFormat;
        info.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        info.subresourceRange.levelCount = 1;
        info.subresourceRange.layerCount = 1;
        if (vkCreateImageView(device, &info, nullptr, &swapchainImageViews[i]) != VK_SUCCESS) {
            LOG_ERROR("[vulkan] vkCreateImageView failed");
            return false;
        }
    }
    return true;
}

// One link of a frame's material-descriptor-pool chain (see materialPools).
bool VulkanRenderer::Impl::createMaterialPool(VkDescriptorPool* out) {
    VkDescriptorPoolSize size{};
    size.type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    size.descriptorCount = kMaterialSetsPerPool * 5;
    VkDescriptorPoolCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    info.poolSizeCount = 1;
    info.pPoolSizes = &size;
    info.maxSets = kMaterialSetsPerPool;
    if (vkCreateDescriptorPool(device, &info, nullptr, out) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] material descriptor pool creation failed");
        return false;
    }
    return true;
}

// Tileable 3D RGBA8 texture upload (the cloud noise set): staging copy +
// layout transitions, single mip — linear REPEAT filtering does the octave
// smoothing (textureSampler), exactly like the Metal make3D.
bool VulkanRenderer::Impl::createImage3DRGBA8(uint32_t n, const uint8_t* rgba,
                                              VkImage& image, VkDeviceMemory& memory,
                                              VkImageView& view) {
    VkDeviceSize size = VkDeviceSize(n) * n * n * 4;
    VkBuffer staging = VK_NULL_HANDLE;
    VkDeviceMemory stagingMem = VK_NULL_HANDLE;
    if (!createBuffer(size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                      staging, stagingMem))
        return false;
    void* mapped = nullptr;
    vkMapMemory(device, stagingMem, 0, size, 0, &mapped);
    std::memcpy(mapped, rgba, static_cast<size_t>(size));
    vkUnmapMemory(device, stagingMem);

    VkImageCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ci.imageType = VK_IMAGE_TYPE_3D;
    ci.extent = {n, n, n};
    ci.mipLevels = 1;
    ci.arrayLayers = 1;
    ci.format = VK_FORMAT_R8G8B8A8_UNORM;
    ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    ci.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    ci.samples = VK_SAMPLE_COUNT_1_BIT;
    ci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    bool ok = vkCreateImage(device, &ci, nullptr, &image) == VK_SUCCESS;
    if (ok) {
        VkMemoryRequirements req;
        vkGetImageMemoryRequirements(device, image, &req);
        VkMemoryAllocateInfo alloc{};
        alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        alloc.allocationSize = req.size;
        alloc.memoryTypeIndex = findMemoryType(req.memoryTypeBits,
                                               VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        ok = vkAllocateMemory(device, &alloc, nullptr, &memory) == VK_SUCCESS;
        if (ok) vkBindImageMemory(device, image, memory, 0);
    }
    if (ok) {
        VkCommandBufferAllocateInfo cba{};
        cba.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        cba.commandPool = commandPool;
        cba.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        cba.commandBufferCount = 1;
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        vkAllocateCommandBuffers(device, &cba, &cmd);
        VkCommandBufferBeginInfo begin{};
        begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vkBeginCommandBuffer(cmd, &begin);
        transitionImageLayout(cmd, image, VK_IMAGE_LAYOUT_UNDEFINED,
                              VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
        VkBufferImageCopy region{};
        region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        region.imageExtent = {n, n, n};
        vkCmdCopyBufferToImage(cmd, staging, image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
        transitionImageLayout(cmd, image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                              VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        vkEndCommandBuffer(cmd);
        VkSubmitInfo submit{};
        submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &cmd;
        vkQueueSubmit(graphicsQueue, 1, &submit, VK_NULL_HANDLE);
        vkQueueWaitIdle(graphicsQueue);
        vkFreeCommandBuffers(device, commandPool, 1, &cmd);

        VkImageViewCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image = image;
        vi.viewType = VK_IMAGE_VIEW_TYPE_3D;
        vi.format = VK_FORMAT_R8G8B8A8_UNORM;
        vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        ok = vkCreateImageView(device, &vi, nullptr, &view) == VK_SUCCESS;
    }
    vkDestroyBuffer(device, staging, nullptr);
    vkFreeMemory(device, stagingMem, nullptr);
    if (!ok) LOG_ERROR("[vulkan] 3D noise texture creation failed");
    return ok;
}

// A FULL-SCREEN PASS's pipeline: composite.vert's one triangle and `fragName`, no depth, no culling, the viewport and
// scissor set when drawn; `ba` for each of its `targets` colour targets (at most two). The clouds' passes and the
// temporal resolve (ADR-0661) are made by it.
bool VulkanRenderer::Impl::makeFullscreenPipeline(const char* fragName, VkPipelineLayout layout, VkRenderPass pass,
                                                  const VkPipelineColorBlendAttachmentState& ba, VkPipeline* out,
                                                  uint32_t targets) {
    VkShaderModule vert =
        loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/composite.vert.spv");
    VkShaderModule frag =
        loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/" + fragName);
    if (!vert || !frag) return false;
    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vert;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = frag;
    stages[1].pName = "main";
    VkPipelineVertexInputStateCreateInfo vi{};
    vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    VkPipelineInputAssemblyStateCreateInfo ia{};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo vp{};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{};
    raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
    raster.lineWidth = 1.0f;
    VkPipelineMultisampleStateCreateInfo msaa{};
    msaa.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    msaa.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo dss{};
    dss.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    VkPipelineColorBlendStateCreateInfo blend{};
    blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    const std::array<VkPipelineColorBlendAttachmentState, 2> bas{ba, ba};   // (the march writes two targets)
    blend.attachmentCount = targets;
    blend.pAttachments = bas.data();
    std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT,
                                      VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{};
    dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
    dynamic.pDynamicStates = dyn.data();
    VkGraphicsPipelineCreateInfo gp{};
    gp.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    gp.stageCount = 2;
    gp.pStages = stages;
    gp.pVertexInputState = &vi;
    gp.pInputAssemblyState = &ia;
    gp.pViewportState = &vp;
    gp.pRasterizationState = &raster;
    gp.pMultisampleState = &msaa;
    gp.pDepthStencilState = &dss;
    gp.pColorBlendState = &blend;
    gp.pDynamicState = &dynamic;
    gp.layout = layout;
    gp.renderPass = pass;
    gp.subpass = 0;
    VkResult r = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &gp, nullptr, out);
    vkDestroyShaderModule(device, vert, nullptr);
    vkDestroyShaderModule(device, frag, nullptr);
    return r == VK_SUCCESS;
}

// Volumetric-cloud resources. Once-only: render passes, layouts, pipelines,
// the noise set, the per-frame uniform ring. Every call (init + resize): the
// half-res target, both framebuffers, and the descriptor writes (depth/HDR
// views are recreated with the swapchain).
bool VulkanRenderer::Impl::createCloudResources() {
    if (cloudRenderPass == VK_NULL_HANDLE) {
        // March pass: one RGBA16F attachment, fullscreen overwrite, sampled after.
        VkAttachmentDescription color{};
        color.format = kHdrFormat;
        color.samples = VK_SAMPLE_COUNT_1_BIT;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        color.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};
        subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount = 1;
        subpass.pColorAttachments = &ref;
        std::array<VkSubpassDependency, 2> deps{};
        deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
        deps[0].dstSubpass = 0;
        deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].srcSubpass = 0;
        deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        VkRenderPassCreateInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        rp.attachmentCount = 1;
        rp.pAttachments = &color;
        rp.subpassCount = 1;
        rp.pSubpasses = &subpass;
        rp.dependencyCount = static_cast<uint32_t>(deps.size());
        rp.pDependencies = deps.data();
        if (vkCreateRenderPass(device, &rp, nullptr, &cloudRenderPass) != VK_SUCCESS)
            return false;
        // ...and the MARCH's: the same, plus each pixel's CLOUD DEPTH (R32F) for the history's reprojection (ADR-0334)
        std::array<VkAttachmentDescription, 2> mAtt{color, color};
        mAtt[1].format = VK_FORMAT_R32_SFLOAT;
        std::array<VkAttachmentReference, 2> mRef{VkAttachmentReference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL},
                                                  VkAttachmentReference{1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}};
        VkSubpassDescription msub = subpass;
        msub.colorAttachmentCount = 2;
        msub.pColorAttachments = mRef.data();
        VkRenderPassCreateInfo mrpi = rp;
        mrpi.attachmentCount = 2;
        mrpi.pAttachments = mAtt.data();
        mrpi.pSubpasses = &msub;
        if (vkCreateRenderPass(device, &mrpi, nullptr, &cloudMarchRenderPass) != VK_SUCCESS)
            return false;

        // Composite pass: LOAD the HDR scene and blend the overlay onto it
        // (the pipeline's One + SrcAlpha state does the math), leaving it
        // SHADER_READ for the post chain.
        VkAttachmentDescription hdr{};
        hdr.format = kHdrFormat;
        hdr.samples = VK_SAMPLE_COUNT_1_BIT;
        hdr.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        hdr.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        hdr.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        hdr.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        hdr.initialLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        hdr.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkAttachmentReference href{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription hsub{};
        hsub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        hsub.colorAttachmentCount = 1;
        hsub.pColorAttachments = &href;
        std::array<VkSubpassDependency, 2> hdeps{};
        hdeps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
        hdeps[0].dstSubpass = 0;
        hdeps[0].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                                VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        hdeps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        hdeps[0].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        hdeps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT |
                                 VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        hdeps[1].srcSubpass = 0;
        hdeps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        hdeps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        hdeps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        hdeps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        hdeps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        VkRenderPassCreateInfo hrp{};
        hrp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        hrp.attachmentCount = 1;
        hrp.pAttachments = &hdr;
        hrp.subpassCount = 1;
        hrp.pSubpasses = &hsub;
        hrp.dependencyCount = static_cast<uint32_t>(hdeps.size());
        hrp.pDependencies = hdeps.data();
        if (vkCreateRenderPass(device, &hrp, nullptr, &cloudCompositeRenderPass) != VK_SUCCESS)
            return false;

        // Set layouts: march = UBO + depth + base + detail (+ the resolve's cloud depth) + the weather map; composite =
        // cloud + depth.
        std::array<VkDescriptorSetLayoutBinding, 6> mb{};
        mb[0].binding = 0;
        mb[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
        mb[0].descriptorCount = 1;
        mb[0].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        for (uint32_t i = 1; i < 6; ++i) {
            mb[i].binding = i;
            mb[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            mb[i].descriptorCount = 1;
            mb[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        VkDescriptorSetLayoutCreateInfo ml{};
        ml.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        ml.bindingCount = static_cast<uint32_t>(mb.size());
        ml.pBindings = mb.data();
        if (vkCreateDescriptorSetLayout(device, &ml, nullptr, &cloudMarchSetLayout) != VK_SUCCESS)
            return false;
        std::array<VkDescriptorSetLayoutBinding, 2> cb{};
        for (uint32_t i = 0; i < 2; ++i) {
            cb[i].binding = i;
            cb[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            cb[i].descriptorCount = 1;
            cb[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        VkDescriptorSetLayoutCreateInfo cl{};
        cl.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        cl.bindingCount = static_cast<uint32_t>(cb.size());
        cl.pBindings = cb.data();
        if (vkCreateDescriptorSetLayout(device, &cl, nullptr, &cloudCompositeSetLayout) != VK_SUCCESS)
            return false;

        // (the march's sets, the resolve's -- one per frame and history -- and the composite's two)
        std::array<VkDescriptorPoolSize, 2> sizes{
            VkDescriptorPoolSize{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                 5 * MAX_FRAMES_IN_FLIGHT + 5 * 2 * MAX_FRAMES_IN_FLIGHT + 2 * 3},
            VkDescriptorPoolSize{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, MAX_FRAMES_IN_FLIGHT + 2 * MAX_FRAMES_IN_FLIGHT}};
        VkDescriptorPoolCreateInfo pp{};
        pp.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        pp.poolSizeCount = static_cast<uint32_t>(sizes.size());
        pp.pPoolSizes = sizes.data();
        pp.maxSets = MAX_FRAMES_IN_FLIGHT + 2 * MAX_FRAMES_IN_FLIGHT + 3;
        if (vkCreateDescriptorPool(device, &pp, nullptr, &cloudPool) != VK_SUCCESS) return false;
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
            VkDescriptorSetAllocateInfo a{};
            a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            a.descriptorPool = cloudPool;
            a.descriptorSetCount = 1;
            a.pSetLayouts = &cloudMarchSetLayout;
            if (vkAllocateDescriptorSets(device, &a, &cloudMarchSets[i]) != VK_SUCCESS)
                return false;
        }
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = cloudPool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &cloudCompositeSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &cloudCompositeSet) != VK_SUCCESS) return false;
        for (int h = 0; h < 2; ++h)
            if (vkAllocateDescriptorSets(device, &a, &cloudCompositeSets[h]) != VK_SUCCESS) return false;
        a.pSetLayouts = &cloudMarchSetLayout;   // the resolve: uniforms + current + history + depth
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i)
            for (int h = 0; h < 2; ++h)
                if (vkAllocateDescriptorSets(device, &a, &cloudResolveSets[i][h]) != VK_SUCCESS) return false;

        // Per-frame uniform ring (the mapped-write pattern of globalsBuffers).
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
            if (!createBuffer(sizeof(CloudUniformsGPU), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                              VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                  VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                              cloudUboBuffers[i], cloudUboMemory[i]))
                return false;
            vkMapMemory(device, cloudUboMemory[i], 0, sizeof(CloudUniformsGPU), 0,
                        &cloudUboMapped[i]);
        }

        // The shared noise bake (deterministic, disk-cached in cache/clouds/).
        cloudnoise::NoiseSet nz = cloudnoise::generateOrLoad();
        if (!createImage3DRGBA8(static_cast<uint32_t>(nz.baseSize), nz.base.data(),
                                cloudBaseImage, cloudBaseMemory, cloudBaseView) ||
            !createImage3DRGBA8(static_cast<uint32_t>(nz.detailSize), nz.detail.data(),
                                cloudDetailImage, cloudDetailMemory, cloudDetailView) ||
            !createImageRGBA8(nz.weather.data(), static_cast<uint32_t>(nz.weatherSize),
                              static_cast<uint32_t>(nz.weatherSize), cloudWeatherTex))
            return false;

        // March pipeline: fullscreen triangle, no blend, half-res target.
        VkPipelineLayoutCreateInfo mpl{};
        mpl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        mpl.setLayoutCount = 1;
        mpl.pSetLayouts = &cloudMarchSetLayout;
        if (vkCreatePipelineLayout(device, &mpl, nullptr, &cloudMarchPipelineLayout) != VK_SUCCESS)
            return false;
        VkPipelineColorBlendAttachmentState marchBA{};
        marchBA.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                 VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        if (!makeFullscreenPipeline("clouds.frag.spv", cloudMarchPipelineLayout, cloudMarchRenderPass,
                            marchBA, &cloudMarchPipeline, 2)) {
            LOG_ERROR("[vulkan] cloud march pipeline creation failed");
            return false;
        }
        if (!makeFullscreenPipeline("clouds_resolve.frag.spv", cloudMarchPipelineLayout, cloudRenderPass,
                            marchBA, &cloudResolvePipeline)) {
            LOG_ERROR("[vulkan] cloud resolve pipeline creation failed");
            return false;
        }

        VkPushConstantRange cpr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, 2 * sizeof(float)};
        VkPipelineLayoutCreateInfo cpl{};
        cpl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        cpl.setLayoutCount = 1;
        cpl.pSetLayouts = &cloudCompositeSetLayout;
        cpl.pushConstantRangeCount = 1;
        cpl.pPushConstantRanges = &cpr;
        if (vkCreatePipelineLayout(device, &cpl, nullptr, &cloudCompositePipelineLayout) !=
            VK_SUCCESS)
            return false;
        // dest * transmittance + scattered (premultiplied overlay); alpha masked.
        VkPipelineColorBlendAttachmentState compBA{};
        compBA.blendEnable = VK_TRUE;
        compBA.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
        compBA.dstColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
        compBA.colorBlendOp = VK_BLEND_OP_ADD;
        compBA.srcAlphaBlendFactor = VK_BLEND_FACTOR_ZERO;
        compBA.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
        compBA.alphaBlendOp = VK_BLEND_OP_ADD;
        compBA.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                VK_COLOR_COMPONENT_B_BIT;
        if (!makeFullscreenPipeline("clouds_composite.frag.spv", cloudCompositePipelineLayout,
                            cloudCompositeRenderPass, compBA, &cloudCompositePipeline)) {
            LOG_ERROR("[vulkan] cloud composite pipeline creation failed");
            return false;
        }
    }

    // Size-dependent: the half-res march target + both framebuffers.
    cloudExtent = {std::max(1u, renderExtent.width / 2),
                   std::max(1u, renderExtent.height / 2)};
    if (!createColorTarget(cloudExtent.width, cloudExtent.height, kHdrFormat,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           cloudImage, cloudMemory, cloudView))
        return false;
    if (!createColorTarget(cloudExtent.width, cloudExtent.height, VK_FORMAT_R32_SFLOAT,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           cloudDepthImage, cloudDepthMemory, cloudDepthView))
        return false;
    VkFramebufferCreateInfo fb{};
    fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fb.renderPass = cloudMarchRenderPass;
    const std::array<VkImageView, 2> marchViews{cloudView, cloudDepthView};
    fb.attachmentCount = 2;
    fb.pAttachments = marchViews.data();
    fb.width = cloudExtent.width;
    fb.height = cloudExtent.height;
    fb.layers = 1;
    if (vkCreateFramebuffer(device, &fb, nullptr, &cloudFramebuffer) != VK_SUCCESS) return false;
    fb.renderPass = cloudRenderPass;   // (the history's: one target)
    fb.attachmentCount = 1;
    for (int h = 0; h < 2; ++h) {
        if (!createColorTarget(cloudExtent.width, cloudExtent.height, kHdrFormat,
                               VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                               cloudHistImage[h], cloudHistMemory[h], cloudHistView[h]))
            return false;
        fb.pAttachments = &cloudHistView[h];
        if (vkCreateFramebuffer(device, &fb, nullptr, &cloudHistFramebuffer[h]) != VK_SUCCESS) return false;
    }
    cloudHistValid = false;
    cloudHistFresh = true;
    fb.renderPass = cloudCompositeRenderPass;
    fb.pAttachments = &hdrView;
    fb.width = renderExtent.width;
    fb.height = renderExtent.height;
    if (vkCreateFramebuffer(device, &fb, nullptr, &cloudCompositeFramebuffer) != VK_SUCCESS)
        return false;

    // Descriptor writes (depth + HDR views were just recreated). Noise uses the
    // mip-aware REPEAT sampler; depth + the overlay use the CLAMP composite one.
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        VkDescriptorBufferInfo ubo{cloudUboBuffers[i], 0, sizeof(CloudUniformsGPU)};
        std::array<VkDescriptorImageInfo, 5> imgs{};   // (was 4, with imgs[4] written past its end)
        imgs[0] = {compositeSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
        imgs[1] = {textureSampler, cloudBaseView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        imgs[2] = {textureSampler, cloudDetailView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        imgs[3] = {textureSampler, cloudBaseView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};   // (binding 4: the resolve's; unread here)
        imgs[4] = {textureSampler, cloudWeatherViewNow(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};   // the weather map
        cloudMapStale[i] = false;
        std::array<VkWriteDescriptorSet, 6> writes{};
        writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[0].dstSet = cloudMarchSets[i];
        writes[0].dstBinding = 0;
        writes[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
        writes[0].descriptorCount = 1;
        writes[0].pBufferInfo = &ubo;
        for (uint32_t k = 0; k < 5; ++k) {
            writes[k + 1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[k + 1].dstSet = cloudMarchSets[i];
            writes[k + 1].dstBinding = k + 1;
            writes[k + 1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            writes[k + 1].descriptorCount = 1;
            writes[k + 1].pImageInfo = &imgs[k];
        }
        vkUpdateDescriptorSets(device, static_cast<uint32_t>(writes.size()), writes.data(),
                               0, nullptr);
    }
    std::array<VkDescriptorImageInfo, 2> cimgs{};
    cimgs[0] = {compositeSampler, cloudView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    cimgs[1] = {compositeSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
    std::array<VkWriteDescriptorSet, 2> cw{};
    for (uint32_t k = 0; k < 2; ++k) {
        cw[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        cw[k].dstSet = cloudCompositeSet;
        cw[k].dstBinding = k;
        cw[k].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        cw[k].descriptorCount = 1;
        cw[k].pImageInfo = &cimgs[k];
    }
    vkUpdateDescriptorSets(device, static_cast<uint32_t>(cw.size()), cw.data(), 0, nullptr);
    // the history's sets: each resolve reads the march and the OTHER history, and the composite the one just written
    for (int h = 0; h < 2; ++h) {
        std::array<VkDescriptorImageInfo, 2> hc{};
        hc[0] = {compositeSampler, cloudHistView[h], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        hc[1] = {compositeSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
        for (uint32_t k = 0; k < 2; ++k) { cw[k].dstSet = cloudCompositeSets[h]; cw[k].pImageInfo = &hc[k]; }
        vkUpdateDescriptorSets(device, static_cast<uint32_t>(cw.size()), cw.data(), 0, nullptr);
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
            VkDescriptorBufferInfo ubo{cloudUboBuffers[i], 0, sizeof(CloudUniformsGPU)};
            std::array<VkDescriptorImageInfo, 5> ri{};   // (was 4: ri[4] below wrote past it -- a stack overwrite)
            ri[0] = {compositeSampler, cloudView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            ri[1] = {compositeSampler, cloudHistView[1 - h], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            ri[2] = {compositeSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
            ri[3] = {compositeSampler, cloudDepthView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};   // each pixel's cloud depth
            ri[4] = {textureSampler, cloudWeatherTex.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};   // (unread by the resolve)
            std::array<VkWriteDescriptorSet, 6> rw{};
            for (uint32_t k = 0; k < 6; ++k) {
                rw[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                rw[k].dstSet = cloudResolveSets[i][h];
                rw[k].dstBinding = k;
                rw[k].descriptorCount = 1;
                rw[k].descriptorType = k == 0 ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
                if (k == 0) rw[k].pBufferInfo = &ubo;
                else rw[k].pImageInfo = &ri[k - 1];
            }
            vkUpdateDescriptorSets(device, static_cast<uint32_t>(rw.size()), rw.data(), 0, nullptr);
        }
    }
    return true;
}

// Host-visible readback buffer for frame capture, grown on demand. Torn down
// with the swapchain so a resize re-sizes it naturally on the next capture.
bool VulkanRenderer::Impl::ensureCaptureBuffer(VkDeviceSize size) {
    if (captureBuffer != VK_NULL_HANDLE && captureCapacity >= size) return true;
    if (captureBuffer) vkDestroyBuffer(device, captureBuffer, nullptr);
    if (captureMemory) vkFreeMemory(device, captureMemory, nullptr);
    captureBuffer = VK_NULL_HANDLE;
    captureMemory = VK_NULL_HANDLE;
    captureCapacity = 0;

    VkBufferCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    info.size = size;
    info.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(device, &info, nullptr, &captureBuffer) != VK_SUCCESS) {
        captureBuffer = VK_NULL_HANDLE;
        return false;
    }
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(device, captureBuffer, &req);
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = findMemoryType(
        req.memoryTypeBits,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    if (vkAllocateMemory(device, &alloc, nullptr, &captureMemory) != VK_SUCCESS) {
        vkDestroyBuffer(device, captureBuffer, nullptr);
        captureBuffer = VK_NULL_HANDLE;
        captureMemory = VK_NULL_HANDLE;
        return false;
    }
    vkBindBufferMemory(device, captureBuffer, captureMemory, 0);
    captureCapacity = size;
    return true;
}

bool VulkanRenderer::Impl::createDepthResources() {
    VkImageCreateInfo image{};
    image.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    image.imageType = VK_IMAGE_TYPE_2D;
    image.extent = {renderExtent.width, renderExtent.height, 1};
    image.mipLevels = 1;
    image.arrayLayers = 1;
    image.format = kDepthFormat;
    image.tiling = VK_IMAGE_TILING_OPTIMAL;
    image.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    image.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    image.samples = VK_SAMPLE_COUNT_1_BIT;
    image.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateImage(device, &image, nullptr, &depthImage) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] depth vkCreateImage failed");
        return false;
    }
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(device, depthImage, &req);
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (vkAllocateMemory(device, &alloc, nullptr, &depthMemory) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] depth vkAllocateMemory failed");
        return false;
    }
    vkBindImageMemory(device, depthImage, depthMemory, 0);

    VkImageViewCreateInfo view{};
    view.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    view.image = depthImage;
    view.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view.format = kDepthFormat;
    view.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
    view.subresourceRange.levelCount = 1;
    view.subresourceRange.layerCount = 1;
    if (vkCreateImageView(device, &view, nullptr, &depthView) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] depth vkCreateImageView failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createHdrResources() {
    VkImageCreateInfo image{};
    image.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    image.imageType = VK_IMAGE_TYPE_2D;
    image.extent = {renderExtent.width, renderExtent.height, 1};
    image.mipLevels = 1;
    image.arrayLayers = 1;
    image.format = kHdrFormat;
    image.tiling = VK_IMAGE_TILING_OPTIMAL;
    image.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    image.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                  VK_IMAGE_USAGE_TRANSFER_SRC_BIT |                // (`shot x.pfm` copies it out)
                  VK_IMAGE_USAGE_TRANSFER_DST_BIT |                // (the temporal resolve copies over it, ADR-0661)
                  (rayQuery ? VK_IMAGE_USAGE_STORAGE_BIT : 0);   // (the reflection rays add into it: rt_apply.comp, ADR-0376)
    image.samples = VK_SAMPLE_COUNT_1_BIT;
    image.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateImage(device, &image, nullptr, &hdrImage) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] HDR vkCreateImage failed");
        return false;
    }
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(device, hdrImage, &req);
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (vkAllocateMemory(device, &alloc, nullptr, &hdrMemory) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] HDR vkAllocateMemory failed");
        return false;
    }
    vkBindImageMemory(device, hdrImage, hdrMemory, 0);

    VkImageViewCreateInfo view{};
    view.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    view.image = hdrImage;
    view.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view.format = kHdrFormat;
    view.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    view.subresourceRange.levelCount = 1;
    view.subresourceRange.layerCount = 1;
    if (vkCreateImageView(device, &view, nullptr, &hdrView) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] HDR vkCreateImageView failed");
        return false;
    }
    // World-normal G-buffer (scene-pass color attachment 1), RGBA8.
    if (!createColorTarget(renderExtent.width, renderExtent.height,
                           VK_FORMAT_R8G8B8A8_UNORM,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           normalImage, normalMemory, normalView)) {
        LOG_ERROR("[vulkan] normal G-buffer creation failed");
        return false;
    }
    if (!createColorTarget(renderExtent.width, renderExtent.height, VK_FORMAT_R16G16_SFLOAT,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, motionImage, motionMemory,
                           motionView)) {
        LOG_ERROR("[vulkan] motion target creation failed");
        return false;
    }
    // THE POST IMAGE (ADR-0664): what the meter, bloom, DOF and the composite read -- the HDR image itself at native;
    // upscaling, FSR 2's display-size output, with its render-size inputs (createUpscaler fills them each frame)
    postImage = hdrImage;
    postView = hdrView;
    if (upscaleMode > 0) {
        const VkImageUsageFlags storage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        if (!createColorTarget(swapchainExtent.width, swapchainExtent.height, kHdrFormat,
                               storage | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                                   VK_IMAGE_USAGE_TRANSFER_DST_BIT, postOwnImage,
                               postOwnMemory, postOwnView) ||
            !createColorTarget(renderExtent.width, renderExtent.height, VK_FORMAT_R16G16_SFLOAT, storage, fsrMotionImage,
                               fsrMotionMemory, fsrMotionView) ||
            !createColorTarget(renderExtent.width, renderExtent.height, VK_FORMAT_R8_UNORM, storage, fsrReactiveImage,
                               fsrReactiveMemory, fsrReactiveView) ||
            !createColorTarget(renderExtent.width, renderExtent.height, VK_FORMAT_R32_SFLOAT, storage, fsrDepthImage,
                               fsrDepthMemory, fsrDepthView) ||
            !createColorTarget(renderExtent.width, renderExtent.height, kHdrFormat, storage, fsrColorImage, fsrColorMemory,
                               fsrColorView)) {
            LOG_ERROR("[vulkan] the upscaler's targets failed");
            return false;
        }
        postImage = postOwnImage;
        postView = postOwnView;
        fsrImagesFresh = true;
        postOwnFresh = true;
        if (postOverlayRenderPass) {
            VkFramebufferCreateInfo fb{};
            fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
            fb.renderPass = postOverlayRenderPass;
            fb.attachmentCount = 1;
            fb.pAttachments = &postOwnView;
            fb.width = swapchainExtent.width;
            fb.height = swapchainExtent.height;
            fb.layers = 1;
            if (vkCreateFramebuffer(device, &fb, nullptr, &postOverlayFramebuffer) != VK_SUCCESS) postOverlayFramebuffer = VK_NULL_HANDLE;
        }
    }
    return true;
}

bool VulkanRenderer::Impl::createRenderPass() {
    // Two color attachments: 0 = HDR scene, 1 = world-normal G-buffer. Both are
    // sampled afterward (composite reads HDR; SSAO reads normals + depth), so
    // their final layout is SHADER_READ_ONLY and depth's is DEPTH_READ_ONLY.
    VkAttachmentDescription color{};
    color.format = kHdrFormat;
    color.samples = VK_SAMPLE_COUNT_1_BIT;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    color.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

    // The normal target and the depth come from the depth prepass (ADR-0651), which cleared them and drew the near
    // opaque scene: loaded, in the layouts the prepass left them in (the occlusion sampled them in between).
    VkAttachmentDescription normal = color;
    normal.format = VK_FORMAT_R8G8B8A8_UNORM;
    normal.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    normal.initialLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

    VkAttachmentDescription depth{};
    depth.format = kDepthFormat;
    depth.samples = VK_SAMPLE_COUNT_1_BIT;
    depth.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    depth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;   // the post passes sample it
    depth.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    depth.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depth.initialLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
    depth.finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;

    std::array<VkAttachmentReference, 2> colorRefs{
        VkAttachmentReference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL},
        VkAttachmentReference{1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}};
    VkAttachmentReference depthRef{2, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};

    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = static_cast<uint32_t>(colorRefs.size());
    subpass.pColorAttachments = colorRefs.data();
    subpass.pDepthStencilAttachment = &depthRef;

    std::array<VkSubpassDependency, 2> deps{};
    // Incoming edge: with two frames in flight the HDR/normal/depth targets are
    // SHARED across frames, so frame N+1's loadOp clears must wait until frame
    // N's post passes (SSAO/SSR/composite — FRAGMENT_SHADER) have finished
    // sampling them, and until N's own attachment writes (COLOR_ATTACHMENT +
    // EARLY/LATE fragment tests) retire. The post-target passes (bloom/AO/SSR/
    // DOF) already carry this FRAGMENT_SHADER edge; the scene pass predates the
    // idiom and raced — geometry vanished view-dependently as N+1's clear
    // clobbered depth mid-read. Since the depth prepass (ADR-0651) the normal
    // target and the depth are LOADED: the prepass's writes must be visible and
    // the occlusion's reads of them (FRAGMENT_SHADER) done before this pass
    // writes over them; the HDR target is still cleared (WAR).
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                           VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT |
                           VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT |
                           VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                           VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT |
                           VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    deps[0].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                            VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                            VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                            VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    // Scene color + depth writes must be visible to the SSAO/composite reads.
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                           VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                            VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;

    std::array<VkAttachmentDescription, 3> attachments{color, normal, depth};
    VkRenderPassCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    info.attachmentCount = static_cast<uint32_t>(attachments.size());
    info.pAttachments = attachments.data();
    info.subpassCount = 1;
    info.pSubpasses = &subpass;
    info.dependencyCount = static_cast<uint32_t>(deps.size());
    info.pDependencies = deps.data();

    if (vkCreateRenderPass(device, &info, nullptr, &renderPass) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreateRenderPass failed");
        return false;
    }

    // THE OVERLAYS AFTER THE TEMPORAL RESOLVE (ADR-0661): the same three targets in the same formats (so the scene
    // pass's pipelines and framebuffer serve), all loaded and left where the resolve and the post passes expect them;
    // the depth only attached (the overlays neither test nor write it)
    {
        std::array<VkAttachmentDescription, 3> oa{color, normal, depth};
        oa[0].loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        oa[0].initialLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        oa[1].initialLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkAttachmentReference oDepthRef{2, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
        VkSubpassDescription osub = subpass;
        osub.pDepthStencilAttachment = &oDepthRef;
        std::array<VkSubpassDependency, 2> od{};
        // in: the resolve's copy into the HDR image, and every read of the targets so far, are done
        od[0].srcSubpass = VK_SUBPASS_EXTERNAL;
        od[0].dstSubpass = 0;
        od[0].srcStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
        od[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        od[0].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        od[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        // out: what it drew is visible to the post passes
        od[1].srcSubpass = 0;
        od[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        od[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        od[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
        od[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        od[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        VkRenderPassCreateInfo oi = info;
        oi.pAttachments = oa.data();
        oi.pSubpasses = &osub;
        oi.pDependencies = od.data();
        if (vkCreateRenderPass(device, &oi, nullptr, &overlayRenderPass) != VK_SUCCESS) {
            LOG_ERROR("[vulkan] the overlays' render pass creation failed");
            return false;
        }
    }
    // ...and over the upscaled frame (ADR-0664): the display-size post image alone, no depth (the gizmos test none)
    {
        VkAttachmentDescription pa{};
        pa.format = kHdrFormat;
        pa.samples = VK_SAMPLE_COUNT_1_BIT;
        pa.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        pa.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        pa.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        pa.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        pa.initialLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        pa.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkAttachmentReference pref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription psub{};
        psub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        psub.colorAttachmentCount = 1;
        psub.pColorAttachments = &pref;
        std::array<VkSubpassDependency, 2> pd{};
        pd[0].srcSubpass = VK_SUBPASS_EXTERNAL;
        pd[0].dstSubpass = 0;
        pd[0].srcStageMask = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        pd[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        pd[0].srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        pd[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        pd[1].srcSubpass = 0;
        pd[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        pd[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        pd[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
        pd[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        pd[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        VkRenderPassCreateInfo pi{};
        pi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        pi.attachmentCount = 1;
        pi.pAttachments = &pa;
        pi.subpassCount = 1;
        pi.pSubpasses = &psub;
        pi.dependencyCount = static_cast<uint32_t>(pd.size());
        pi.pDependencies = pd.data();
        if (vkCreateRenderPass(device, &pi, nullptr, &postOverlayRenderPass) != VK_SUCCESS)
            postOverlayRenderPass = VK_NULL_HANDLE;   // (the gizmos then draw before the upscaler)
    }

    // THE DEPTH PREPASS's (ADR-0651): the normal target (what the occlusion reads, gbuffer.glsl prepassEncode) and
    // the depth, both cleared, both left for sampling. Room for more colour targets after the first (a motion-vector
    // target for a temporal filter: the prepass already runs the full vertex path).
    VkAttachmentDescription pNormal = normal;
    pNormal.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    pNormal.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    pNormal.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    VkAttachmentDescription pDepth = depth;
    pDepth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    pDepth.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    // ...and the motion target (ADR-0662), cleared to "nothing drawn here", left for the temporal resolve
    VkAttachmentDescription pMotion = pNormal;
    pMotion.format = VK_FORMAT_R16G16_SFLOAT;
    std::array<VkAttachmentDescription, 3> pAttachments{pNormal, pMotion, pDepth};
    const std::array<VkAttachmentReference, 2> pColorRefs{VkAttachmentReference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL},
                                                          VkAttachmentReference{1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}};
    VkAttachmentReference pDepthRef{2, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription pSub{};
    pSub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    pSub.colorAttachmentCount = static_cast<uint32_t>(pColorRefs.size());
    pSub.pColorAttachments = pColorRefs.data();
    pSub.pDepthStencilAttachment = &pDepthRef;
    std::array<VkSubpassDependency, 2> pDeps{};
    // in: the last frame's readers of the depth and the normal target -- post passes (fragment) and the occlusion
    // reduce / reflection rays (compute) -- are done before the clear (WAR)
    pDeps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    pDeps[0].dstSubpass = 0;
    pDeps[0].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT |
                            VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT |
                            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    pDeps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    pDeps[0].srcAccessMask = 0;
    pDeps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    // out: its writes visible to the occlusion's reads
    pDeps[1].srcSubpass = 0;
    pDeps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    pDeps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    pDeps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    pDeps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    pDeps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    VkRenderPassCreateInfo pInfo{};
    pInfo.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    pInfo.attachmentCount = static_cast<uint32_t>(pAttachments.size());
    pInfo.pAttachments = pAttachments.data();
    pInfo.subpassCount = 1;
    pInfo.pSubpasses = &pSub;
    pInfo.dependencyCount = static_cast<uint32_t>(pDeps.size());
    pInfo.pDependencies = pDeps.data();
    if (vkCreateRenderPass(device, &pInfo, nullptr, &prepassRenderPass) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] depth prepass render pass creation failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createCompositeRenderPass() {
    VkAttachmentDescription color{};
    color.format = swapchainFormat;
    color.samples = VK_SAMPLE_COUNT_1_BIT;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;   // composite writes every pixel
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    color.finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
    VkAttachmentReference colorRef{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &colorRef;
    VkSubpassDependency dep{};
    dep.srcSubpass = VK_SUBPASS_EXTERNAL;
    dep.dstSubpass = 0;
    dep.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dep.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dep.srcAccessMask = 0;
    dep.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    VkRenderPassCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    info.attachmentCount = 1;
    info.pAttachments = &color;
    info.subpassCount = 1;
    info.pSubpasses = &subpass;
    info.dependencyCount = 1;
    info.pDependencies = &dep;
    if (vkCreateRenderPass(device, &info, nullptr, &compositeRenderPass) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] composite render pass creation failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createSceneFramebuffer() {
    std::array<VkImageView, 3> attachments{hdrView, normalView, depthView};
    VkFramebufferCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    info.renderPass = renderPass;
    info.attachmentCount = static_cast<uint32_t>(attachments.size());
    info.pAttachments = attachments.data();
    info.width = renderExtent.width;
    info.height = renderExtent.height;
    info.layers = 1;
    if (vkCreateFramebuffer(device, &info, nullptr, &sceneFramebuffer) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] scene framebuffer creation failed");
        return false;
    }
    const std::array<VkImageView, 3> prepassViews{normalView, motionView, depthView};   // (the depth prepass's, ADR-0651/0662)
    info.renderPass = prepassRenderPass;
    info.attachmentCount = static_cast<uint32_t>(prepassViews.size());
    info.pAttachments = prepassViews.data();
    if (vkCreateFramebuffer(device, &info, nullptr, &prepassFramebuffer) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] depth prepass framebuffer creation failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createFramebuffers() {
    // Composite framebuffers — one per swapchain image (color only).
    framebuffers.resize(swapchainImageViews.size());
    for (size_t i = 0; i < swapchainImageViews.size(); ++i) {
        VkFramebufferCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        info.renderPass = compositeRenderPass;
        info.attachmentCount = 1;
        info.pAttachments = &swapchainImageViews[i];
        info.width = swapchainExtent.width;
        info.height = swapchainExtent.height;
        info.layers = 1;
        if (vkCreateFramebuffer(device, &info, nullptr, &framebuffers[i]) != VK_SUCCESS) {
            LOG_ERROR("[vulkan] vkCreateFramebuffer failed");
            return false;
        }
    }
    return true;
}

bool VulkanRenderer::Impl::createCommandPool() {
    VkCommandPoolCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    info.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    info.queueFamilyIndex = graphicsFamily;
    if (vkCreateCommandPool(device, &info, nullptr, &commandPool) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreateCommandPool failed");
        return false;
    }
    return true;
}

void VulkanRenderer::Impl::updateCompositeDescriptor() {
    VkDescriptorImageInfo imgs[7]{};
    // 0 HDR, 1 bloom, 2 AO, 3 SSR, 4 depth, 5 normals, 6 DOF (when dofEnabled).
    VkImageView views[7] = {postView, bloomView[0], aoView, ssrView, depthView,
                            normalView, dofView};
    for (uint32_t i = 0; i < 7; ++i) {
        imgs[i].sampler = compositeSampler;
        imgs[i].imageView = views[i];
        // Binding 4 is the depth attachment, which lives in DEPTH_READ_ONLY.
        imgs[i].imageLayout = (i == 4) ? VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL
                                       : VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    }
    std::array<VkWriteDescriptorSet, 7> writes{};
    for (uint32_t i = 0; i < 7; ++i) {
        writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[i].dstSet = compositeSet;
        writes[i].dstBinding = i;
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[i].descriptorCount = 1;
        writes[i].pImageInfo = &imgs[i];
    }
    vkUpdateDescriptorSets(device, 7, writes.data(), 0, nullptr);
}

bool VulkanRenderer::Impl::createColorTarget(uint32_t w, uint32_t h, VkFormat fmt,
                                             VkImageUsageFlags usage, VkImage& image,
                                             VkDeviceMemory& memory, VkImageView& view) {
    VkImageCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ci.imageType = VK_IMAGE_TYPE_2D;
    ci.extent = {w, h, 1};
    ci.mipLevels = 1;
    ci.arrayLayers = 1;
    ci.format = fmt;
    ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    ci.usage = usage;
    ci.samples = VK_SAMPLE_COUNT_1_BIT;
    ci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateImage(device, &ci, nullptr, &image) != VK_SUCCESS) return false;
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(device, image, &req);
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (vkAllocateMemory(device, &alloc, nullptr, &memory) != VK_SUCCESS) return false;
    vkBindImageMemory(device, image, memory, 0);
    VkImageViewCreateInfo vi{};
    vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vi.image = image;
    vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vi.format = fmt;
    vi.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    vi.subresourceRange.levelCount = 1;
    vi.subresourceRange.layerCount = 1;
    return vkCreateImageView(device, &vi, nullptr, &view) == VK_SUCCESS;
}

void VulkanRenderer::Impl::updateBloomDescriptors() {
    VkDescriptorSet sets[3] = {bloomSetBright, bloomSetH, bloomSetV};
    VkImageView views[3] = {postView, bloomView[0], bloomView[1]};
    for (int i = 0; i < 3; ++i) {
        VkDescriptorImageInfo img{};
        img.sampler = bloomSampler;
        img.imageView = views[i];
        img.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkWriteDescriptorSet write{};
        write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        write.dstSet = sets[i];
        write.dstBinding = 0;
        write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        write.descriptorCount = 1;
        write.pImageInfo = &img;
        vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    }
}

bool VulkanRenderer::Impl::createBloomResources() {
    bloomExtent = {std::max(1u, swapchainExtent.width / 2),
                   std::max(1u, swapchainExtent.height / 2)};
    for (int i = 0; i < 2; ++i)
        if (!createColorTarget(bloomExtent.width, bloomExtent.height, kHdrFormat,
                               VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                               bloomImage[i], bloomMemory[i], bloomView[i]))
            return false;

    // Render pass shared by all three bloom passes (each overwrites its target).
    if (bloomRenderPass == VK_NULL_HANDLE) {
        VkAttachmentDescription color{};
        color.format = kHdrFormat;
        color.samples = VK_SAMPLE_COUNT_1_BIT;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        color.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};
        subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount = 1;
        subpass.pColorAttachments = &ref;
        std::array<VkSubpassDependency, 2> deps{};
        deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
        deps[0].dstSubpass = 0;
        deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].srcSubpass = 0;
        deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        VkRenderPassCreateInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        rp.attachmentCount = 1;
        rp.pAttachments = &color;
        rp.subpassCount = 1;
        rp.pSubpasses = &subpass;
        rp.dependencyCount = static_cast<uint32_t>(deps.size());
        rp.pDependencies = deps.data();
        if (vkCreateRenderPass(device, &rp, nullptr, &bloomRenderPass) != VK_SUCCESS) return false;
    }

    for (int i = 0; i < 2; ++i) {
        VkFramebufferCreateInfo fb{};
        fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        fb.renderPass = bloomRenderPass;
        fb.attachmentCount = 1;
        fb.pAttachments = &bloomView[i];
        fb.width = bloomExtent.width;
        fb.height = bloomExtent.height;
        fb.layers = 1;
        if (vkCreateFramebuffer(device, &fb, nullptr, &bloomFramebuffer[i]) != VK_SUCCESS)
            return false;
    }

    if (bloomSampler == VK_NULL_HANDLE) {
        VkSamplerCreateInfo s{};
        s.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        s.magFilter = VK_FILTER_LINEAR;
        s.minFilter = VK_FILTER_LINEAR;
        s.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        s.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        s.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        s.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        if (vkCreateSampler(device, &s, nullptr, &bloomSampler) != VK_SUCCESS) return false;
    }

    if (bloomSetLayout == VK_NULL_HANDLE) {
        VkDescriptorSetLayoutBinding b{};
        b.binding = 0;
        b.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        b.descriptorCount = 1;
        b.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        VkDescriptorSetLayoutCreateInfo l{};
        l.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        l.bindingCount = 1;
        l.pBindings = &b;
        if (vkCreateDescriptorSetLayout(device, &l, nullptr, &bloomSetLayout) != VK_SUCCESS)
            return false;

        VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 3};
        VkDescriptorPoolCreateInfo p{};
        p.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        p.poolSizeCount = 1;
        p.pPoolSizes = &size;
        p.maxSets = 3;
        if (vkCreateDescriptorPool(device, &p, nullptr, &bloomPool) != VK_SUCCESS) return false;
        std::array<VkDescriptorSetLayout, 3> layouts{bloomSetLayout, bloomSetLayout, bloomSetLayout};
        VkDescriptorSet sets[3];
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = bloomPool;
        a.descriptorSetCount = 3;
        a.pSetLayouts = layouts.data();
        if (vkAllocateDescriptorSets(device, &a, sets) != VK_SUCCESS) return false;
        bloomSetBright = sets[0];
        bloomSetH = sets[1];
        bloomSetV = sets[2];
    }
    updateBloomDescriptors();

    if (bloomPipeline == VK_NULL_HANDLE) {
        VkPushConstantRange pr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(BloomPush)};
        VkPipelineLayoutCreateInfo pl{};
        pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl.setLayoutCount = 1;
        pl.pSetLayouts = &bloomSetLayout;
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &pr;
        if (vkCreatePipelineLayout(device, &pl, nullptr, &bloomPipelineLayout) != VK_SUCCESS)
            return false;

        VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/composite.vert.spv");
        VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/bloom.frag.spv");
        if (!vert || !frag) return false;
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = vert;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = frag;
        stages[1].pName = "main";
        VkPipelineVertexInputStateCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo vp{};
        vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        vp.viewportCount = 1;
        vp.scissorCount = 1;
        VkPipelineRasterizationStateCreateInfo raster{};
        raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        raster.polygonMode = VK_POLYGON_MODE_FILL;
        raster.cullMode = VK_CULL_MODE_NONE;
        raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
        raster.lineWidth = 1.0f;
        VkPipelineMultisampleStateCreateInfo ms{};
        ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        VkPipelineDepthStencilStateCreateInfo ds{};
        ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        VkPipelineColorBlendAttachmentState ba{};
        ba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                            VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        VkPipelineColorBlendStateCreateInfo blend{};
        blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        blend.attachmentCount = 1;
        blend.pAttachments = &ba;
        std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dynamic{};
        dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
        dynamic.pDynamicStates = dyn.data();
        VkGraphicsPipelineCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        info.stageCount = 2;
        info.pStages = stages;
        info.pVertexInputState = &vi;
        info.pInputAssemblyState = &ia;
        info.pViewportState = &vp;
        info.pRasterizationState = &raster;
        info.pMultisampleState = &ms;
        info.pDepthStencilState = &ds;
        info.pColorBlendState = &blend;
        info.pDynamicState = &dynamic;
        info.layout = bloomPipelineLayout;
        info.renderPass = bloomRenderPass;
        info.subpass = 0;
        VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr,
                                                    &bloomPipeline);
        vkDestroyShaderModule(device, vert, nullptr);
        vkDestroyShaderModule(device, frag, nullptr);
        if (result != VK_SUCCESS) {
            LOG_ERROR("[vulkan] bloom pipeline creation failed");
            return false;
        }
    }
    return true;
}

void VulkanRenderer::Impl::recordBloom(VkCommandBuffer cmd) {
    VkViewport vp{0, 0, float(bloomExtent.width), float(bloomExtent.height), 0.0f, 1.0f};
    VkRect2D sc{{0, 0}, bloomExtent};
    float tx = 1.0f / float(bloomExtent.width);
    float ty = 1.0f / float(bloomExtent.height);

    auto pass = [&](VkFramebuffer fb, VkDescriptorSet src, BloomPush push) {
        VkRenderPassBeginInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        rp.renderPass = bloomRenderPass;
        rp.framebuffer = fb;
        rp.renderArea.extent = bloomExtent;
        vkCmdBeginRenderPass(cmd, &rp, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, bloomPipeline);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, bloomPipelineLayout, 0, 1,
                                &src, 0, nullptr);
        vkCmdPushConstants(cmd, bloomPipelineLayout, VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                           sizeof(BloomPush), &push);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        vkCmdEndRenderPass(cmd);
    };

    // Bright-pass: HDR → bloomImage[0].
    BloomPush bright{tx, ty, 0.0f, 0.0f, bloomThreshold * preExposure(), bloomKnee * preExposure(), 1.0f, 0.0f};   // (in pre-exposed units)
    pass(bloomFramebuffer[0], bloomSetBright, bright);
    // Blur H: bloomImage[0] → bloomImage[1].
    BloomPush bh{tx, ty, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    pass(bloomFramebuffer[1], bloomSetH, bh);
    // Blur V: bloomImage[1] → bloomImage[0] (final, sampled by composite).
    BloomPush bv{tx, ty, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    pass(bloomFramebuffer[0], bloomSetV, bv);
}

void VulkanRenderer::Impl::updateAoDescriptors() {
    // (recreated with the swapchain: the depth, the normal target and the occlusion's own targets)
    const VkDescriptorImageInfo depthInfo{gbufferSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
    const VkDescriptorImageInfo normalInfo{gbufferSampler, normalView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    const VkDescriptorImageInfo aoInfo{gbufferSampler, aoView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    const VkDescriptorImageInfo aoBlurInfo{gbufferSampler, aoBlurView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    std::vector<VkWriteDescriptorSet> writes;
    auto write = [&](VkDescriptorSet set, uint32_t binding, const VkDescriptorImageInfo* info) {
        VkWriteDescriptorSet w{};
        w.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w.dstSet = set;
        w.dstBinding = binding;
        w.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        w.descriptorCount = 1;
        w.pImageInfo = info;
        writes.push_back(w);
    };
    write(gbufferSet, 0, &depthInfo);
    write(gbufferSet, 1, &normalInfo);
    write(aoBlurSetH, 0, &aoInfo);
    write(aoBlurSetV, 0, &aoBlurInfo);
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) write(descriptorSets[i], 19, &aoInfo);   // what mesh.frag reads
    vkUpdateDescriptorSets(device, static_cast<uint32_t>(writes.size()), writes.data(), 0, nullptr);
}

bool VulkanRenderer::Impl::createAoResources() {
    aoExtent = {std::max(1u, renderExtent.width / 2),
                std::max(1u, renderExtent.height / 2)};
    if (!createColorTarget(aoExtent.width, aoExtent.height, kAoFormat,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           aoImage, aoMemory, aoView))
        return false;
    if (!createColorTarget(aoExtent.width, aoExtent.height, kAoFormat,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           aoBlurImage, aoBlurMemory, aoBlurView))
        return false;

    if (aoRenderPass == VK_NULL_HANDLE) {
        VkAttachmentDescription color{};
        color.format = kAoFormat;
        color.samples = VK_SAMPLE_COUNT_1_BIT;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        color.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};
        subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount = 1;
        subpass.pColorAttachments = &ref;
        std::array<VkSubpassDependency, 2> deps{};
        deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
        deps[0].dstSubpass = 0;
        deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].srcSubpass = 0;
        deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        VkRenderPassCreateInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        rp.attachmentCount = 1;
        rp.pAttachments = &color;
        rp.subpassCount = 1;
        rp.pSubpasses = &subpass;
        rp.dependencyCount = static_cast<uint32_t>(deps.size());
        rp.pDependencies = deps.data();
        if (vkCreateRenderPass(device, &rp, nullptr, &aoRenderPass) != VK_SUCCESS) return false;
    }

    VkFramebufferCreateInfo fb{};
    fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fb.renderPass = aoRenderPass;
    fb.attachmentCount = 1;
    fb.pAttachments = &aoView;
    fb.width = aoExtent.width;
    fb.height = aoExtent.height;
    fb.layers = 1;
    if (vkCreateFramebuffer(device, &fb, nullptr, &aoFramebuffer) != VK_SUCCESS) return false;
    fb.pAttachments = &aoBlurView;
    if (vkCreateFramebuffer(device, &fb, nullptr, &aoBlurFramebuffer) != VK_SUCCESS) return false;

    if (gbufferSampler == VK_NULL_HANDLE) {
        VkSamplerCreateInfo s{};
        s.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        s.magFilter = VK_FILTER_NEAREST;
        s.minFilter = VK_FILTER_NEAREST;
        s.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        s.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        s.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        s.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        if (vkCreateSampler(device, &s, nullptr, &gbufferSampler) != VK_SUCCESS) return false;
    }

    if (gbufferSetLayout == VK_NULL_HANDLE) {
        std::array<VkDescriptorSetLayoutBinding, 2> b{};   // depth, normal
        for (uint32_t i = 0; i < 2; ++i) {
            b[i].binding = i;
            b[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            b[i].descriptorCount = 1;
            b[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        VkDescriptorSetLayoutCreateInfo l{};
        l.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        l.bindingCount = static_cast<uint32_t>(b.size());
        l.pBindings = b.data();
        if (vkCreateDescriptorSetLayout(device, &l, nullptr, &gbufferSetLayout) != VK_SUCCESS)
            return false;

        // Blur set layout: a single sampler over the occlusion being blurred.
        VkDescriptorSetLayoutBinding bb{};
        bb.binding = 0;
        bb.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bb.descriptorCount = 1;
        bb.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        VkDescriptorSetLayoutCreateInfo bl{};
        bl.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        bl.bindingCount = 1;
        bl.pBindings = &bb;
        if (vkCreateDescriptorSetLayout(device, &bl, nullptr, &aoBlurSetLayout) != VK_SUCCESS)
            return false;

        // Pool feeds three sets: the G-buffer set (2 samplers) and the blur's two halves (1 each).
        VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 4};
        VkDescriptorPoolCreateInfo p{};
        p.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        p.poolSizeCount = 1;
        p.pPoolSizes = &size;
        p.maxSets = 3;
        if (vkCreateDescriptorPool(device, &p, nullptr, &aoPool) != VK_SUCCESS) return false;
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = aoPool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &gbufferSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &gbufferSet) != VK_SUCCESS) return false;
        a.pSetLayouts = &aoBlurSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &aoBlurSetH) != VK_SUCCESS) return false;
        if (vkAllocateDescriptorSets(device, &a, &aoBlurSetV) != VK_SUCCESS) return false;
    }
    updateAoDescriptors();

    if (gtaoPipeline == VK_NULL_HANDLE) {
        VkPushConstantRange pr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(GtaoPush)};
        std::array<VkDescriptorSetLayout, 2> setLayouts{descriptorSetLayout, gbufferSetLayout};
        VkPipelineLayoutCreateInfo pl{};
        pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl.setLayoutCount = static_cast<uint32_t>(setLayouts.size());
        pl.pSetLayouts = setLayouts.data();
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &pr;
        if (vkCreatePipelineLayout(device, &pl, nullptr, &gtaoPipelineLayout) != VK_SUCCESS)
            return false;

        VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/composite.vert.spv");
        VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/gtao.frag.spv");
        if (!vert || !frag) return false;
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = vert;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = frag;
        stages[1].pName = "main";
        VkPipelineVertexInputStateCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo vp{};
        vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        vp.viewportCount = 1;
        vp.scissorCount = 1;
        VkPipelineRasterizationStateCreateInfo raster{};
        raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        raster.polygonMode = VK_POLYGON_MODE_FILL;
        raster.cullMode = VK_CULL_MODE_NONE;
        raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
        raster.lineWidth = 1.0f;
        VkPipelineMultisampleStateCreateInfo ms{};
        ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        VkPipelineDepthStencilStateCreateInfo ds{};
        ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        VkPipelineColorBlendAttachmentState ba{};
        ba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT;
        VkPipelineColorBlendStateCreateInfo blend{};
        blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        blend.attachmentCount = 1;
        blend.pAttachments = &ba;
        std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dynamic{};
        dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
        dynamic.pDynamicStates = dyn.data();
        VkGraphicsPipelineCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        info.stageCount = 2;
        info.pStages = stages;
        info.pVertexInputState = &vi;
        info.pInputAssemblyState = &ia;
        info.pViewportState = &vp;
        info.pRasterizationState = &raster;
        info.pMultisampleState = &ms;
        info.pDepthStencilState = &ds;
        info.pColorBlendState = &blend;
        info.pDynamicState = &dynamic;
        info.layout = gtaoPipelineLayout;
        info.renderPass = aoRenderPass;
        info.subpass = 0;
        VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr,
                                                    &gtaoPipeline);
        vkDestroyShaderModule(device, vert, nullptr);
        vkDestroyShaderModule(device, frag, nullptr);
        if (result != VK_SUCCESS) {
            LOG_ERROR("[vulkan] GTAO pipeline creation failed");
            return false;
        }
    }

    if (aoBlurPipeline == VK_NULL_HANDLE) {
        VkPushConstantRange pr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(AoBlurPush)};
        VkPipelineLayoutCreateInfo pl{};
        pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl.setLayoutCount = 1;
        pl.pSetLayouts = &aoBlurSetLayout;
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &pr;
        if (vkCreatePipelineLayout(device, &pl, nullptr, &aoBlurPipelineLayout) != VK_SUCCESS)
            return false;

        VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/composite.vert.spv");
        VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/gtao_blur.frag.spv");
        if (!vert || !frag) return false;
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = vert;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = frag;
        stages[1].pName = "main";
        VkPipelineVertexInputStateCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo vp{};
        vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        vp.viewportCount = 1;
        vp.scissorCount = 1;
        VkPipelineRasterizationStateCreateInfo raster{};
        raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        raster.polygonMode = VK_POLYGON_MODE_FILL;
        raster.cullMode = VK_CULL_MODE_NONE;
        raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
        raster.lineWidth = 1.0f;
        VkPipelineMultisampleStateCreateInfo ms{};
        ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        VkPipelineDepthStencilStateCreateInfo ds{};
        ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        VkPipelineColorBlendAttachmentState ba{};
        ba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT;
        VkPipelineColorBlendStateCreateInfo blend{};
        blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        blend.attachmentCount = 1;
        blend.pAttachments = &ba;
        std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dynamic{};
        dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
        dynamic.pDynamicStates = dyn.data();
        VkGraphicsPipelineCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        info.stageCount = 2;
        info.pStages = stages;
        info.pVertexInputState = &vi;
        info.pInputAssemblyState = &ia;
        info.pViewportState = &vp;
        info.pRasterizationState = &raster;
        info.pMultisampleState = &ms;
        info.pDepthStencilState = &ds;
        info.pColorBlendState = &blend;
        info.pDynamicState = &dynamic;
        info.layout = aoBlurPipelineLayout;
        info.renderPass = aoRenderPass;
        info.subpass = 0;
        VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr,
                                                    &aoBlurPipeline);
        vkDestroyShaderModule(device, vert, nullptr);
        vkDestroyShaderModule(device, frag, nullptr);
        if (result != VK_SUCCESS) {
            LOG_ERROR("[vulkan] GTAO blur pipeline creation failed");
            return false;
        }
    }
    return true;
}

// THE AMBIENT OCCLUSION (ADR-0651), between the depth prepass and the scene pass: gtao.frag into aoImage, then the
// blur across into aoBlurImage and back down into aoImage, which the scene pass reads. Always run (it writes "no
// occlusion" when off), so the target the scene pass samples is always written this frame.
void VulkanRenderer::Impl::recordAo(VkCommandBuffer cmd) {
    VkViewport vp{0, 0, float(aoExtent.width), float(aoExtent.height), 0.0f, 1.0f};
    VkRect2D sc{{0, 0}, aoExtent};
    auto begin = [&](VkFramebuffer fb) {
        VkRenderPassBeginInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        rp.renderPass = aoRenderPass;
        rp.framebuffer = fb;
        rp.renderArea.extent = aoExtent;
        vkCmdBeginRenderPass(cmd, &rp, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);
    };
    begin(aoFramebuffer);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, gtaoPipeline);
    std::array<VkDescriptorSet, 2> sets{descriptorSets[currentFrame], gbufferSet};
    const uint32_t frameSlot = 0;   // (set 0's globals: the frame's view, ADR-0372)
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, gtaoPipelineLayout, 0,
                            static_cast<uint32_t>(sets.size()), sets.data(), 1, &frameSlot);
    GtaoPush push{};
    std::memcpy(push.invProjection, aoInvProjection, sizeof push.invProjection);
    push.params[0] = ssaoRadius;
    push.params[1] = ssaoIntensity;
    push.params[2] = aoFocal * float(aoExtent.height) * 0.5f;   // AO texels per metre at 1 m
    push.params[3] = float(std::max(ssaoSlices, 1));
    push.params2[0] = float(std::max(ssaoSteps, 1));
    push.params2[1] = kAoFadeNear;
    push.params2[2] = kAoFadeFar;
    push.params2[3] = ssaoEnabledFrame && prepassFrame ? 1.0f : 0.0f;
    // (the pattern turns every frame, through 64 turns, so a temporal filter's history -- when there is one -- sees
    // every sample; today the blur alone smooths each frame's)
    push.params3[0] = static_cast<float>(frameCounter % 64u);
    vkCmdPushConstants(cmd, gtaoPipelineLayout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(GtaoPush), &push);
    vkCmdDraw(cmd, 3, 1, 0, 0);
    vkCmdEndRenderPass(cmd);

    // the denoise, across then down (the render passes' external dependencies order each write before the next read)
    const AoBlurPush across{1.0f / float(aoExtent.width), 0.0f}, down{0.0f, 1.0f / float(aoExtent.height)};
    const std::array<std::pair<VkFramebuffer, VkDescriptorSet>, 2> halves{std::make_pair(aoBlurFramebuffer, aoBlurSetH),
                                                                          std::make_pair(aoFramebuffer, aoBlurSetV)};
    for (int k = 0; k < 2; ++k) {
        begin(halves[static_cast<std::size_t>(k)].first);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, aoBlurPipeline);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, aoBlurPipelineLayout, 0, 1,
                                &halves[static_cast<std::size_t>(k)].second, 0, nullptr);
        vkCmdPushConstants(cmd, aoBlurPipelineLayout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(AoBlurPush),
                           k == 0 ? &across : &down);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        vkCmdEndRenderPass(cmd);
    }
}

void VulkanRenderer::Impl::updateSsrDescriptors() {
    VkDescriptorImageInfo imgs[3]{};
    imgs[0].sampler = gbufferSampler;
    imgs[0].imageView = depthView;
    imgs[0].imageLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
    imgs[1].sampler = gbufferSampler;
    imgs[1].imageView = normalView;
    imgs[1].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    // createCompositeResources (which owns this sampler) runs after createSsrResources
    // — SSR feeds the composite — so create it on first use here, else this write
    // binds a null sampler (VUID-…-00325). Mirrors the lazy gbuffer/bloom samplers.
    if (compositeSampler == VK_NULL_HANDLE) {
        VkSamplerCreateInfo samp{};
        samp.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        samp.magFilter = VK_FILTER_LINEAR;
        samp.minFilter = VK_FILTER_LINEAR;
        samp.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        samp.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        samp.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        samp.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        vkCreateSampler(device, &samp, nullptr, &compositeSampler);
    }
    imgs[2].sampler = compositeSampler;   // linear, for the HDR color fetch
    imgs[2].imageView = hdrView;
    imgs[2].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    std::array<VkWriteDescriptorSet, 3> writes{};
    for (uint32_t i = 0; i < 3; ++i) {
        writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[i].dstSet = ssrSet;
        writes[i].dstBinding = i;
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[i].descriptorCount = 1;
        writes[i].pImageInfo = &imgs[i];
    }
    vkUpdateDescriptorSets(device, 3, writes.data(), 0, nullptr);
}

bool VulkanRenderer::Impl::createSsrResources() {
    ssrExtent = {std::max(1u, renderExtent.width / 2),
                 std::max(1u, renderExtent.height / 2)};
    // THE LAMPS' SHADOW MASK (ADR-0667): half the render resolution each way with ray queries -- one texel a 2x2 block,
    // traced from one of its pixels a frame in turn (one texel without: set 0 holds something), GENERAL from its first
    // frame (recordLampShadows); set 0 binding 26 reads it
    if (!createColorTarget(rayQuery ? (renderExtent.width + 1) / 2 : 1u, rayQuery ? (renderExtent.height + 1) / 2 : 1u,
                           VK_FORMAT_R32G32_UINT,
                           VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, lampMaskImage,
                           lampMaskMemory, lampMaskView))
        return false;
    lampMaskGeneral = false;
    {
        const VkDescriptorImageInfo maskInfo{gbufferSampler, lampMaskView, VK_IMAGE_LAYOUT_GENERAL};
        std::array<VkWriteDescriptorSet, MAX_FRAMES_IN_FLIGHT> w{};
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
            w[static_cast<std::size_t>(i)].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[static_cast<std::size_t>(i)].dstSet = descriptorSets[static_cast<std::size_t>(i)];
            w[static_cast<std::size_t>(i)].dstBinding = 26;
            w[static_cast<std::size_t>(i)].descriptorCount = 1;
            w[static_cast<std::size_t>(i)].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            w[static_cast<std::size_t>(i)].pImageInfo = &maskInfo;
        }
        vkUpdateDescriptorSets(device, static_cast<uint32_t>(w.size()), w.data(), 0, nullptr);
    }
    // THE RAIN SHEETS' NEAR LIGHT (ADR-0668): an eighth of the render size each way, a picture a ring, side by side
    // (recordRainLight); set 0 binding 27 reads it, filtered
    if (!createColorTarget(4u * std::max(1u, (renderExtent.width + 7) / 8), std::max(1u, (renderExtent.height + 7) / 8),
                           VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           rainLightImage, rainLightMemory, rainLightView))
        return false;
    rainLightGeneral = false;
    {
        const VkDescriptorImageInfo info{brdfLutSampler, rainLightView, VK_IMAGE_LAYOUT_GENERAL};   // (clamped, linear)
        std::array<VkWriteDescriptorSet, MAX_FRAMES_IN_FLIGHT> w{};
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
            w[static_cast<std::size_t>(i)].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[static_cast<std::size_t>(i)].dstSet = descriptorSets[static_cast<std::size_t>(i)];
            w[static_cast<std::size_t>(i)].dstBinding = 27;
            w[static_cast<std::size_t>(i)].descriptorCount = 1;
            w[static_cast<std::size_t>(i)].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            w[static_cast<std::size_t>(i)].pImageInfo = &info;
        }
        vkUpdateDescriptorSets(device, static_cast<uint32_t>(w.size()), w.data(), 0, nullptr);
    }
    if (!createColorTarget(ssrExtent.width, ssrExtent.height, kHdrFormat,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                               (rayQuery ? VK_IMAGE_USAGE_STORAGE_BIT : 0),   // (the rays write into it: ADR-0376)
                           ssrImage, ssrMemory, ssrView))
        return false;
    if (rayQuery) {
        if (!createColorTarget(ssrExtent.width, ssrExtent.height, kHdrFormat, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                               rtRawImage, rtRawMemory, rtRawView) ||
            !createColorTarget(ssrExtent.width, ssrExtent.height, kHdrFormat, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                               rtOutImage, rtOutMemory, rtOutView))
            return false;
        // ...and the window glass's (ADR-0649): its pre-pass's targets, its rays' results, its pre-pass's framebuffer
        // over the scene's depth (read only)
        const VkImageUsageFlags att = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        if (!createColorTarget(renderExtent.width, renderExtent.height, VK_FORMAT_R8G8B8A8_UNORM, att, glassGbufImage,
                               glassGbufMemory, glassGbufView) ||
            !createColorTarget(renderExtent.width, renderExtent.height, VK_FORMAT_R32_SFLOAT, att, glassDepthImage,
                               glassDepthMemory, glassDepthView) ||
            !createColorTarget(ssrExtent.width, ssrExtent.height, kHdrFormat, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                               rtGlassRawImage, rtGlassRawMemory, rtGlassRawView) ||
            !createColorTarget(ssrExtent.width, ssrExtent.height, kHdrFormat, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                               rtGlassOutImage, rtGlassOutMemory, rtGlassOutView) ||
            !ensureGlassRenderPass())
            return false;
        const VkImageView fbViews[3] = {glassGbufView, glassDepthView, depthView};
        VkFramebufferCreateInfo fb{};
        fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        fb.renderPass = glassRenderPass;
        fb.attachmentCount = 3;
        fb.pAttachments = fbViews;
        fb.width = renderExtent.width;
        fb.height = renderExtent.height;
        fb.layers = 1;
        if (vkCreateFramebuffer(device, &fb, nullptr, &glassFramebuffer) != VK_SUCCESS) return false;
        rtImagesGeneral = false;
    }

    if (ssrRenderPass == VK_NULL_HANDLE) {
        VkAttachmentDescription color{};
        color.format = kHdrFormat;
        color.samples = VK_SAMPLE_COUNT_1_BIT;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        color.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};
        subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount = 1;
        subpass.pColorAttachments = &ref;
        std::array<VkSubpassDependency, 2> deps{};
        deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
        deps[0].dstSubpass = 0;
        deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].srcSubpass = 0;
        deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        VkRenderPassCreateInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        rp.attachmentCount = 1;
        rp.pAttachments = &color;
        rp.subpassCount = 1;
        rp.pSubpasses = &subpass;
        rp.dependencyCount = static_cast<uint32_t>(deps.size());
        rp.pDependencies = deps.data();
        if (vkCreateRenderPass(device, &rp, nullptr, &ssrRenderPass) != VK_SUCCESS) return false;
    }

    VkFramebufferCreateInfo fb{};
    fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fb.renderPass = ssrRenderPass;
    fb.attachmentCount = 1;
    fb.pAttachments = &ssrView;
    fb.width = ssrExtent.width;
    fb.height = ssrExtent.height;
    fb.layers = 1;
    if (vkCreateFramebuffer(device, &fb, nullptr, &ssrFramebuffer) != VK_SUCCESS) return false;

    if (ssrSetLayout == VK_NULL_HANDLE) {
        std::array<VkDescriptorSetLayoutBinding, 3> b{};   // depth, normal, hdr
        for (uint32_t i = 0; i < 3; ++i) {
            b[i].binding = i;
            b[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            b[i].descriptorCount = 1;
            b[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        VkDescriptorSetLayoutCreateInfo l{};
        l.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        l.bindingCount = static_cast<uint32_t>(b.size());
        l.pBindings = b.data();
        if (vkCreateDescriptorSetLayout(device, &l, nullptr, &ssrSetLayout) != VK_SUCCESS)
            return false;
        VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 3};
        VkDescriptorPoolCreateInfo p{};
        p.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        p.poolSizeCount = 1;
        p.pPoolSizes = &size;
        p.maxSets = 1;
        if (vkCreateDescriptorPool(device, &p, nullptr, &ssrPool) != VK_SUCCESS) return false;
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = ssrPool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &ssrSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &ssrSet) != VK_SUCCESS) return false;
    }
    updateSsrDescriptors();

    if (ssrPipeline == VK_NULL_HANDLE) {
        VkPushConstantRange pr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SsrPush)};
        std::array<VkDescriptorSetLayout, 2> setLayouts{descriptorSetLayout, ssrSetLayout};
        VkPipelineLayoutCreateInfo pl{};
        pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl.setLayoutCount = static_cast<uint32_t>(setLayouts.size());
        pl.pSetLayouts = setLayouts.data();
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &pr;
        if (vkCreatePipelineLayout(device, &pl, nullptr, &ssrPipelineLayout) != VK_SUCCESS)
            return false;

        VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/composite.vert.spv");
        VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/ssr.frag.spv");
        if (!vert || !frag) return false;
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = vert;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = frag;
        stages[1].pName = "main";
        VkPipelineVertexInputStateCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo vp{};
        vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        vp.viewportCount = 1;
        vp.scissorCount = 1;
        VkPipelineRasterizationStateCreateInfo raster{};
        raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        raster.polygonMode = VK_POLYGON_MODE_FILL;
        raster.cullMode = VK_CULL_MODE_NONE;
        raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
        raster.lineWidth = 1.0f;
        VkPipelineMultisampleStateCreateInfo ms{};
        ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        VkPipelineDepthStencilStateCreateInfo ds{};
        ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        VkPipelineColorBlendAttachmentState ba{};
        ba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                            VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        VkPipelineColorBlendStateCreateInfo blend{};
        blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        blend.attachmentCount = 1;
        blend.pAttachments = &ba;
        std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dynamic{};
        dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
        dynamic.pDynamicStates = dyn.data();
        VkGraphicsPipelineCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        info.stageCount = 2;
        info.pStages = stages;
        info.pVertexInputState = &vi;
        info.pInputAssemblyState = &ia;
        info.pViewportState = &vp;
        info.pRasterizationState = &raster;
        info.pMultisampleState = &ms;
        info.pDepthStencilState = &ds;
        info.pColorBlendState = &blend;
        info.pDynamicState = &dynamic;
        info.layout = ssrPipelineLayout;
        info.renderPass = ssrRenderPass;
        info.subpass = 0;
        VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr,
                                                    &ssrPipeline);
        vkDestroyShaderModule(device, vert, nullptr);
        vkDestroyShaderModule(device, frag, nullptr);
        if (result != VK_SUCCESS) {
            LOG_ERROR("[vulkan] SSR pipeline creation failed");
            return false;
        }
    }
    return true;
}

void VulkanRenderer::Impl::recordSsr(VkCommandBuffer cmd) {
    VkRenderPassBeginInfo rp{};
    rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rp.renderPass = ssrRenderPass;
    rp.framebuffer = ssrFramebuffer;
    rp.renderArea.extent = ssrExtent;
    vkCmdBeginRenderPass(cmd, &rp, VK_SUBPASS_CONTENTS_INLINE);
    VkViewport vp{0, 0, float(ssrExtent.width), float(ssrExtent.height), 0.0f, 1.0f};
    VkRect2D sc{{0, 0}, ssrExtent};
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ssrPipeline);
    std::array<VkDescriptorSet, 2> sets{descriptorSets[currentFrame], ssrSet};
    const uint32_t frameSlot = 0;
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ssrPipelineLayout, 0,
                            static_cast<uint32_t>(sets.size()), sets.data(), 1, &frameSlot);
    SsrPush push{ssrMaxRayDist, ssrThickness, ssrMaxRoughness, ssrBlendStrength};
    vkCmdPushConstants(cmd, ssrPipelineLayout, VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                       sizeof(SsrPush), &push);
    vkCmdDraw(cmd, 3, 1, 0, 0);
    vkCmdEndRenderPass(cmd);
}

// ---- TEMPORAL ANTI-ALIASING (ADR-0661) ----------------------------------------------------------------------------
// The resolve's push: x the new frame's weight in the blend, y 1 when the history is valid, z 1 to mix the screen-space
// reflection in first (as the composite would), w the history's rescale (this frame's pre-exposure over last frame's)
struct TaaPush { float p[8]; };   // (taa.frag's p and q)

// THE GUARDS' PULLS (ADR-0663): how far the reactive mask, the open sky and disocclusion pull a pixel toward the new
// frame -- one table for the resolve and for FSR 2's reactive input (ADR-0664). RT_TAA_REACTIVE / _SKY / _DISOCC tune.
static const std::array<float, 3>& taaGuardPulls() {
    static const std::array<float, 3> pulls = [] {
        auto envPull = [](const char* name, float dflt) {
            const char* e = std::getenv(name);
            return e ? std::clamp(static_cast<float>(std::atof(e)), 0.0f, 1.0f) : dflt;
        };
        return std::array<float, 3>{envPull("RT_TAA_REACTIVE", 0.6f), envPull("RT_TAA_SKY", 0.5f), envPull("RT_TAA_DISOCC", 0.8f)};
    }();
    return pulls;
}

void VulkanRenderer::Impl::destroyTaaTargets() {
    for (int h = 0; h < 2; ++h) {
        if (taaHistFramebuffer[h]) vkDestroyFramebuffer(device, taaHistFramebuffer[h], nullptr);
        if (taaHistView[h]) vkDestroyImageView(device, taaHistView[h], nullptr);
        if (taaHistImage[h]) vkDestroyImage(device, taaHistImage[h], nullptr);
        if (taaHistMemory[h]) vkFreeMemory(device, taaHistMemory[h], nullptr);
        taaHistFramebuffer[h] = VK_NULL_HANDLE;
        taaHistView[h] = VK_NULL_HANDLE;
        taaHistImage[h] = VK_NULL_HANDLE;
        taaHistMemory[h] = VK_NULL_HANDLE;
    }
}

// Once: the render pass, the set layout and its two sets, the pipeline. Every call (init and resize): the two history
// images at the frame's size, their framebuffers, the sets' views. A failure leaves TAA off (taaPipeline null), never
// the renderer: the frame is drawn as without it.
bool VulkanRenderer::Impl::createTaaResources() {
    if (taaRenderPass == VK_NULL_HANDLE) {
        // one RGBA16F target written whole; left for the copy over the HDR image
        VkAttachmentDescription color{};
        color.format = kHdrFormat;
        color.samples = VK_SAMPLE_COUNT_1_BIT;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        color.finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};
        subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount = 1;
        subpass.pColorAttachments = &ref;
        std::array<VkSubpassDependency, 2> deps{};
        // in: the last reads of this history (last frame's resolve, and its copy) are done before it is overwritten
        deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
        deps[0].dstSubpass = 0;
        deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT;
        deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[0].srcAccessMask = 0;
        deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        // out: the writes visible to the copy
        deps[1].srcSubpass = 0;
        deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[1].dstStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT;
        deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        VkRenderPassCreateInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        rp.attachmentCount = 1;
        rp.pAttachments = &color;
        rp.subpassCount = 1;
        rp.pSubpasses = &subpass;
        rp.dependencyCount = static_cast<uint32_t>(deps.size());
        rp.pDependencies = deps.data();
        if (vkCreateRenderPass(device, &rp, nullptr, &taaRenderPass) != VK_SUCCESS) return false;

        // set 1: 0 the frame's HDR image, 1 the history read, 2 the depth, 3 the screen-space reflection, 4 the
        // motion target (the depth prepass's, ADR-0662)
        std::array<VkDescriptorSetLayoutBinding, 5> b{};
        for (uint32_t i = 0; i < 5; ++i) {
            b[i].binding = i;
            b[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            b[i].descriptorCount = 1;
            b[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        VkDescriptorSetLayoutCreateInfo l{};
        l.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        l.bindingCount = static_cast<uint32_t>(b.size());
        l.pBindings = b.data();
        if (vkCreateDescriptorSetLayout(device, &l, nullptr, &taaSetLayout) != VK_SUCCESS) return false;
        VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 10};
        VkDescriptorPoolCreateInfo p{};
        p.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        p.poolSizeCount = 1;
        p.pPoolSizes = &size;
        p.maxSets = 2;
        if (vkCreateDescriptorPool(device, &p, nullptr, &taaPool) != VK_SUCCESS) return false;
        const std::array<VkDescriptorSetLayout, 2> two{taaSetLayout, taaSetLayout};
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = taaPool;
        a.descriptorSetCount = 2;
        a.pSetLayouts = two.data();
        if (vkAllocateDescriptorSets(device, &a, taaSets.data()) != VK_SUCCESS) return false;

        // set 0 is the frame's globals (the matrices, the jitter); set 1 the above
        VkPushConstantRange pr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(TaaPush)};
        const std::array<VkDescriptorSetLayout, 2> setLayouts{descriptorSetLayout, taaSetLayout};
        VkPipelineLayoutCreateInfo pl{};
        pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl.setLayoutCount = static_cast<uint32_t>(setLayouts.size());
        pl.pSetLayouts = setLayouts.data();
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &pr;
        if (vkCreatePipelineLayout(device, &pl, nullptr, &taaPipelineLayout) != VK_SUCCESS) return false;
        VkPipelineColorBlendAttachmentState ba{};
        ba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        if (!makeFullscreenPipeline("taa.frag.spv", taaPipelineLayout, taaRenderPass, ba, &taaPipeline)) {
            LOG_ERROR("[vulkan] TAA resolve pipeline creation failed: no anti-aliasing");
            taaPipeline = VK_NULL_HANDLE;
            return true;   // (the frame draws without it)
        }
    }
    if (taaPipeline == VK_NULL_HANDLE) return true;

    // the histories at the frame's size: drawn into, copied from, sampled
    VkFramebufferCreateInfo fb{};
    fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fb.renderPass = taaRenderPass;
    fb.attachmentCount = 1;
    fb.width = renderExtent.width;
    fb.height = renderExtent.height;
    fb.layers = 1;
    for (int h = 0; h < 2; ++h) {
        if (!createColorTarget(renderExtent.width, renderExtent.height, kHdrFormat,
                               VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                               taaHistImage[h], taaHistMemory[h], taaHistView[h]))
            return false;
        fb.pAttachments = &taaHistView[h];
        if (vkCreateFramebuffer(device, &fb, nullptr, &taaHistFramebuffer[h]) != VK_SUCCESS) return false;
    }
    taaHistFresh = true;
    taaHistValid = false;   // (a resize: nothing from before it is kept)

    // the sets: [h] reads history h (the frame that writes the other)
    for (int h = 0; h < 2; ++h) {
        VkDescriptorImageInfo imgs[5]{};
        imgs[0] = {compositeSampler, hdrView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        imgs[1] = {compositeSampler, taaHistView[h], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        imgs[2] = {compositeSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
        imgs[3] = {compositeSampler, ssrView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        imgs[4] = {gbufferSampler, motionView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};   // (nearest: ADR-0662)
        std::array<VkWriteDescriptorSet, 5> w{};
        for (uint32_t i = 0; i < 5; ++i) {
            w[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[i].dstSet = taaSets[static_cast<std::size_t>(h)];
            w[i].dstBinding = i;
            w[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            w[i].descriptorCount = 1;
            w[i].pImageInfo = &imgs[i];
        }
        vkUpdateDescriptorSets(device, static_cast<uint32_t>(w.size()), w.data(), 0, nullptr);
    }
    return true;
}

// THE RESOLVE, after the reflections are in the HDR image (SSR mixed in here, the rays added before) and before the
// exposure meter, bloom, DOF and the composite read it: writes history[cur] from the HDR image and history[other], then
// copies it over the HDR image. Nothing when this frame is not jittered (TAA off, a debug view, the wireframe).
void VulkanRenderer::Impl::recordTaa(VkCommandBuffer cmd) {
    if (!taaFrame || !taaPipeline) return;
    auto barrier = [&](VkImage image, VkImageLayout from, VkImageLayout to, VkAccessFlags src, VkAccessFlags dst,
                       VkPipelineStageFlags srcStage, VkPipelineStageFlags dstStage) {
        VkImageMemoryBarrier ib{};
        ib.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        ib.srcAccessMask = src;
        ib.dstAccessMask = dst;
        ib.oldLayout = from;
        ib.newLayout = to;
        ib.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        ib.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        ib.image = image;
        ib.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(cmd, srcStage, dstStage, 0, 0, nullptr, 0, nullptr, 1, &ib);
    };
    if (taaHistFresh) {   // (new images: the one read first has never been written; the resolve ignores it then)
        for (int h = 0; h < 2; ++h)
            barrier(taaHistImage[static_cast<std::size_t>(h)], VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, 0,
                    VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
        taaHistFresh = false;
    }
    const std::size_t cur = static_cast<std::size_t>(taaHistCur), other = 1 - cur;
    VkRenderPassBeginInfo rp{};
    rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rp.renderPass = taaRenderPass;
    rp.framebuffer = taaHistFramebuffer[cur];
    rp.renderArea.extent = renderExtent;
    vkCmdBeginRenderPass(cmd, &rp, VK_SUBPASS_CONTENTS_INLINE);
    const VkViewport vp{0.0f, 0.0f, static_cast<float>(renderExtent.width), static_cast<float>(renderExtent.height), 0.0f, 1.0f};
    const VkRect2D sc{{0, 0}, renderExtent};
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, taaPipeline);
    const std::array<VkDescriptorSet, 2> sets{descriptorSets[currentFrame], taaSets[other]};
    const uint32_t frameSlot = 0;
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, taaPipelineLayout, 0, static_cast<uint32_t>(sets.size()), sets.data(), 1,
                            &frameSlot);
    // the new frame's weight: a tenth (about ten frames' memory, a little over one turn of the eight jitter phases)
    static const float kWeight = [] {
        const char* e = std::getenv("RT_TAA_WEIGHT");
        return e ? std::clamp(static_cast<float>(std::atof(e)), 0.02f, 1.0f) : 0.1f;
    }();
    const float preExposure = std::max(cpuGlobals.cameraPosition[3], 1e-30f);
    // THE GUARDS (ADR-0663): the reactive mask (glass, rain, particles, water), the open sky (the clouds' own history),
    // disocclusion; `overlay taaguards <0-7>` switches them (bits 1, 2, 4) for the A/B
    const float kReactive = taaGuardPulls()[0], kSky = taaGuardPulls()[1], kDisocc = taaGuardPulls()[2];
    TaaPush push{{kWeight, taaHistValid ? 1.0f : 0.0f, taaSsrFrame ? 1.0f : 0.0f,
                  taaHistValid ? preExposure / std::max(taaPrevPreExposure, 1e-30f) : 1.0f,
                  (taaGuards & 1) ? kReactive : 0.0f, (taaGuards & 2) ? kSky : 0.0f, (taaGuards & 4) ? kDisocc : 0.0f,
                  taaMaskView ? 1.0f : 0.0f}};
    vkCmdPushConstants(cmd, taaPipelineLayout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(TaaPush), &push);
    vkCmdDraw(cmd, 3, 1, 0, 0);
    vkCmdEndRenderPass(cmd);

    // over the HDR image: what reads it next (the meter, bloom, DOF, the composite, a `shot x.pfm`) reads the resolved frame
    const VkPipelineStageFlags readers = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    barrier(hdrImage, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_ACCESS_SHADER_READ_BIT,
            VK_ACCESS_TRANSFER_WRITE_BIT, readers, VK_PIPELINE_STAGE_TRANSFER_BIT);
    VkImageCopy region{};
    region.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    region.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    region.extent = {renderExtent.width, renderExtent.height, 1};
    vkCmdCopyImage(cmd, taaHistImage[cur], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, hdrImage, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
    barrier(hdrImage, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_TRANSFER_WRITE_BIT,
            VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, readers);
    barrier(taaHistImage[cur], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_TRANSFER_READ_BIT,
            VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
    taaHistCur = static_cast<int>(other);
    taaHistValid = true;
    taaPrevPreExposure = preExposure;
}

void VulkanRenderer::Impl::updateDofDescriptors() {
    // The composite sampler (linear, clamp) is created lazily by SSR/composite;
    // it exists by the time DOF resources are built (DOF is created after SSR).
    VkDescriptorImageInfo imgs[2]{};
    imgs[0].sampler = compositeSampler;
    imgs[0].imageView = postView;   // (the display-size image when upscaling: ADR-0664)
    imgs[0].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    imgs[1].sampler = gbufferSampler;
    imgs[1].imageView = depthView;
    imgs[1].imageLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
    std::array<VkWriteDescriptorSet, 2> writes{};
    for (uint32_t i = 0; i < 2; ++i) {
        writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[i].dstSet = dofSet;
        writes[i].dstBinding = i;
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[i].descriptorCount = 1;
        writes[i].pImageInfo = &imgs[i];
    }
    vkUpdateDescriptorSets(device, 2, writes.data(), 0, nullptr);
}

bool VulkanRenderer::Impl::createDofResources() {
    dofExtent = swapchainExtent;   // full-res
    if (!createColorTarget(dofExtent.width, dofExtent.height, kHdrFormat,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           dofImage, dofMemory, dofView))
        return false;

    // The composite statically samples dofView every frame, but the DOF pass
    // (which leaves it SHADER_READ) only runs when enabled. Put it in a valid
    // sampled layout up front so the DOF-off frames don't read an UNDEFINED image.
    {
        VkCommandBufferAllocateInfo cba{};
        cba.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        cba.commandPool = commandPool;
        cba.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        cba.commandBufferCount = 1;
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        vkAllocateCommandBuffers(device, &cba, &cmd);
        VkCommandBufferBeginInfo begin{};
        begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vkBeginCommandBuffer(cmd, &begin);
        VkImageMemoryBarrier b{};
        b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        b.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = dofImage;
        b.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        b.subresourceRange.levelCount = 1;
        b.subresourceRange.layerCount = 1;
        b.srcAccessMask = 0;
        b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                             VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0,
                             nullptr, 1, &b);
        vkEndCommandBuffer(cmd);
        VkSubmitInfo submit{};
        submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &cmd;
        vkQueueSubmit(graphicsQueue, 1, &submit, VK_NULL_HANDLE);
        vkQueueWaitIdle(graphicsQueue);
        vkFreeCommandBuffers(device, commandPool, 1, &cmd);
    }

    if (dofRenderPass == VK_NULL_HANDLE) {
        VkAttachmentDescription color{};
        color.format = kHdrFormat;
        color.samples = VK_SAMPLE_COUNT_1_BIT;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        color.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};
        subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount = 1;
        subpass.pColorAttachments = &ref;
        std::array<VkSubpassDependency, 2> deps{};
        deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
        deps[0].dstSubpass = 0;
        deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].srcSubpass = 0;
        deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        VkRenderPassCreateInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        rp.attachmentCount = 1;
        rp.pAttachments = &color;
        rp.subpassCount = 1;
        rp.pSubpasses = &subpass;
        rp.dependencyCount = static_cast<uint32_t>(deps.size());
        rp.pDependencies = deps.data();
        if (vkCreateRenderPass(device, &rp, nullptr, &dofRenderPass) != VK_SUCCESS) return false;
    }

    VkFramebufferCreateInfo fb{};
    fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fb.renderPass = dofRenderPass;
    fb.attachmentCount = 1;
    fb.pAttachments = &dofView;
    fb.width = dofExtent.width;
    fb.height = dofExtent.height;
    fb.layers = 1;
    if (vkCreateFramebuffer(device, &fb, nullptr, &dofFramebuffer) != VK_SUCCESS) return false;

    if (dofSetLayout == VK_NULL_HANDLE) {
        std::array<VkDescriptorSetLayoutBinding, 2> b{};   // hdr, depth
        for (uint32_t i = 0; i < 2; ++i) {
            b[i].binding = i;
            b[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            b[i].descriptorCount = 1;
            b[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        VkDescriptorSetLayoutCreateInfo l{};
        l.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        l.bindingCount = static_cast<uint32_t>(b.size());
        l.pBindings = b.data();
        if (vkCreateDescriptorSetLayout(device, &l, nullptr, &dofSetLayout) != VK_SUCCESS)
            return false;
        VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2};
        VkDescriptorPoolCreateInfo p{};
        p.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        p.poolSizeCount = 1;
        p.pPoolSizes = &size;
        p.maxSets = 1;
        if (vkCreateDescriptorPool(device, &p, nullptr, &dofPool) != VK_SUCCESS) return false;
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = dofPool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &dofSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &dofSet) != VK_SUCCESS) return false;
    }
    updateDofDescriptors();

    if (dofPipeline == VK_NULL_HANDLE) {
        VkPushConstantRange pr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(DofPush)};
        std::array<VkDescriptorSetLayout, 2> setLayouts{descriptorSetLayout, dofSetLayout};
        VkPipelineLayoutCreateInfo pl{};
        pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl.setLayoutCount = static_cast<uint32_t>(setLayouts.size());
        pl.pSetLayouts = setLayouts.data();
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &pr;
        if (vkCreatePipelineLayout(device, &pl, nullptr, &dofPipelineLayout) != VK_SUCCESS)
            return false;

        VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/composite.vert.spv");
        VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/dof.frag.spv");
        if (!vert || !frag) return false;
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = vert;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = frag;
        stages[1].pName = "main";
        VkPipelineVertexInputStateCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo vp{};
        vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        vp.viewportCount = 1;
        vp.scissorCount = 1;
        VkPipelineRasterizationStateCreateInfo raster{};
        raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        raster.polygonMode = VK_POLYGON_MODE_FILL;
        raster.cullMode = VK_CULL_MODE_NONE;
        raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
        raster.lineWidth = 1.0f;
        VkPipelineMultisampleStateCreateInfo ms{};
        ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        VkPipelineDepthStencilStateCreateInfo ds{};
        ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        VkPipelineColorBlendAttachmentState ba{};
        ba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                            VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        VkPipelineColorBlendStateCreateInfo blend{};
        blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        blend.attachmentCount = 1;
        blend.pAttachments = &ba;
        std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dynamic{};
        dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
        dynamic.pDynamicStates = dyn.data();
        VkGraphicsPipelineCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        info.stageCount = 2;
        info.pStages = stages;
        info.pVertexInputState = &vi;
        info.pInputAssemblyState = &ia;
        info.pViewportState = &vp;
        info.pRasterizationState = &raster;
        info.pMultisampleState = &ms;
        info.pDepthStencilState = &ds;
        info.pColorBlendState = &blend;
        info.pDynamicState = &dynamic;
        info.layout = dofPipelineLayout;
        info.renderPass = dofRenderPass;
        info.subpass = 0;
        VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr,
                                                    &dofPipeline);
        vkDestroyShaderModule(device, vert, nullptr);
        vkDestroyShaderModule(device, frag, nullptr);
        if (result != VK_SUCCESS) {
            LOG_ERROR("[vulkan] DOF pipeline creation failed");
            return false;
        }
    }
    return true;
}

void VulkanRenderer::Impl::recordDof(VkCommandBuffer cmd) {
    VkRenderPassBeginInfo rp{};
    rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rp.renderPass = dofRenderPass;
    rp.framebuffer = dofFramebuffer;
    rp.renderArea.extent = dofExtent;
    vkCmdBeginRenderPass(cmd, &rp, VK_SUBPASS_CONTENTS_INLINE);
    VkViewport vp{0, 0, float(dofExtent.width), float(dofExtent.height), 0.0f, 1.0f};
    VkRect2D sc{{0, 0}, dofExtent};
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, dofPipeline);
    std::array<VkDescriptorSet, 2> sets{descriptorSets[currentFrame], dofSet};
    const uint32_t frameSlot = 0;
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, dofPipelineLayout, 0,
                            static_cast<uint32_t>(sets.size()), sets.data(), 1, &frameSlot);
    DofPush push{dofFocusDistance, dofFocalLength, dofAperture,
                 dofExtent.height * 1000.0f / dofSensorHeight, 16.0f,
                 1.0f / float(dofExtent.width), 1.0f / float(dofExtent.height), 0.0f};
    vkCmdPushConstants(cmd, dofPipelineLayout, VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                       sizeof(DofPush), &push);
    vkCmdDraw(cmd, 3, 1, 0, 0);
    vkCmdEndRenderPass(cmd);
}

bool VulkanRenderer::Impl::createCompositeResources() {
    VkSamplerCreateInfo samp{};
    samp.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    samp.magFilter = VK_FILTER_LINEAR;
    samp.minFilter = VK_FILTER_LINEAR;
    samp.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    samp.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samp.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samp.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    if (compositeSampler == VK_NULL_HANDLE &&
        vkCreateSampler(device, &samp, nullptr, &compositeSampler) != VK_SUCCESS) return false;

    // 0 HDR, 1 bloom, 2 AO, 3 SSR, 4 depth, 5 normals (4,5 for debug views),
    // 6 DOF (the blurred scene, read instead of HDR when dofEnabled).
    std::array<VkDescriptorSetLayoutBinding, 7> bindings{};
    for (uint32_t i = 0; i < 7; ++i) {
        bindings[i].binding = i;
        bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bindings[i].descriptorCount = 1;
        bindings[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    VkDescriptorSetLayoutCreateInfo layout{};
    layout.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layout.bindingCount = static_cast<uint32_t>(bindings.size());
    layout.pBindings = bindings.data();
    if (vkCreateDescriptorSetLayout(device, &layout, nullptr, &compositeSetLayout) != VK_SUCCESS)
        return false;

    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 7};
    VkDescriptorPoolCreateInfo pool{};
    pool.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pool.poolSizeCount = 1;
    pool.pPoolSizes = &size;
    pool.maxSets = 1;
    if (vkCreateDescriptorPool(device, &pool, nullptr, &compositePool) != VK_SUCCESS) return false;

    VkDescriptorSetAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    alloc.descriptorPool = compositePool;
    alloc.descriptorSetCount = 1;
    alloc.pSetLayouts = &compositeSetLayout;
    if (vkAllocateDescriptorSets(device, &alloc, &compositeSet) != VK_SUCCESS) return false;
    updateCompositeDescriptor();

    VkPushConstantRange pushRange{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(CompositePush)};
    // set 0 = the frame's globals (camera + sky: the underwater pass rebuilds each pixel's world
    // position, #58), set 1 = the composite's images -- the SSR pass's arrangement
    const std::array<VkDescriptorSetLayout, 2> compositeLayouts{descriptorSetLayout, compositeSetLayout};
    VkPipelineLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    layoutInfo.setLayoutCount = static_cast<uint32_t>(compositeLayouts.size());
    layoutInfo.pSetLayouts = compositeLayouts.data();
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &pushRange;
    if (vkCreatePipelineLayout(device, &layoutInfo, nullptr, &compositePipelineLayout) != VK_SUCCESS)
        return false;

    VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/composite.vert.spv");
    VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/composite.frag.spv");
    if (!vert || !frag) return false;
    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vert;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = frag;
    stages[1].pName = "main";

    VkPipelineVertexInputStateCreateInfo vertexInput{};
    vertexInput.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    VkPipelineInputAssemblyStateCreateInfo ia{};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo vp{};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{};
    raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
    raster.lineWidth = 1.0f;
    VkPipelineMultisampleStateCreateInfo ms{};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo ds{};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    VkPipelineColorBlendAttachmentState ba{};
    ba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                        VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    VkPipelineColorBlendStateCreateInfo blend{};
    blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blend.attachmentCount = 1;
    blend.pAttachments = &ba;
    std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{};
    dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
    dynamic.pDynamicStates = dyn.data();
    VkGraphicsPipelineCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    info.stageCount = 2;
    info.pStages = stages;
    info.pVertexInputState = &vertexInput;
    info.pInputAssemblyState = &ia;
    info.pViewportState = &vp;
    info.pRasterizationState = &raster;
    info.pMultisampleState = &ms;
    info.pDepthStencilState = &ds;
    info.pColorBlendState = &blend;
    info.pDynamicState = &dynamic;
    info.layout = compositePipelineLayout;
    info.renderPass = compositeRenderPass;
    info.subpass = 0;
    VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr,
                                                &compositePipeline);
    vkDestroyShaderModule(device, vert, nullptr);
    vkDestroyShaderModule(device, frag, nullptr);
    if (result != VK_SUCCESS) {
        LOG_ERROR("[vulkan] composite pipeline creation failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createUiResources() {
    VkSamplerCreateInfo samp{};
    samp.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    samp.magFilter = VK_FILTER_LINEAR;
    samp.minFilter = VK_FILTER_LINEAR;
    samp.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    samp.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samp.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samp.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    if (vkCreateSampler(device, &samp, nullptr, &uiSampler) != VK_SUCCESS) return false;

    VkDescriptorSetLayoutBinding binding{};
    binding.binding = 0;
    binding.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    binding.descriptorCount = 1;
    binding.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    VkDescriptorSetLayoutCreateInfo layout{};
    layout.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layout.bindingCount = 1;
    layout.pBindings = &binding;
    if (vkCreateDescriptorSetLayout(device, &layout, nullptr, &uiSetLayout) != VK_SUCCESS)
        return false;

    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, kUiTexturesPerFrame};
    VkDescriptorPoolCreateInfo pool{};
    pool.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pool.poolSizeCount = 1;
    pool.pPoolSizes = &size;
    pool.maxSets = kUiTexturesPerFrame;
    for (VkDescriptorPool& p : uiPools)
        if (vkCreateDescriptorPool(device, &pool, nullptr, &p) != VK_SUCCESS) return false;

    // pos[4] + uv[4] (vertex), colour (fragment): 80 bytes, one range.
    VkPushConstantRange pushRange{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, 80};
    VkPipelineLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    layoutInfo.setLayoutCount = 1;
    layoutInfo.pSetLayouts = &uiSetLayout;
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &pushRange;
    if (vkCreatePipelineLayout(device, &layoutInfo, nullptr, &uiPipelineLayout) != VK_SUCCESS)
        return false;

    VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/ui.vert.spv");
    VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/ui.frag.spv");
    if (!vert || !frag) return false;
    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vert;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = frag;
    stages[1].pName = "main";
    VkPipelineVertexInputStateCreateInfo vertexInput{};
    vertexInput.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    VkPipelineInputAssemblyStateCreateInfo ia{};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo vp{};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{};
    raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
    raster.lineWidth = 1.0f;
    VkPipelineMultisampleStateCreateInfo ms{};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo ds{};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    VkPipelineColorBlendAttachmentState ba{};
    ba.blendEnable = VK_TRUE;
    ba.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    ba.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    ba.colorBlendOp = VK_BLEND_OP_ADD;
    ba.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    ba.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    ba.alphaBlendOp = VK_BLEND_OP_ADD;
    ba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                        VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    VkPipelineColorBlendStateCreateInfo blend{};
    blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blend.attachmentCount = 1;
    blend.pAttachments = &ba;
    std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{};
    dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
    dynamic.pDynamicStates = dyn.data();
    VkGraphicsPipelineCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    info.stageCount = 2;
    info.pStages = stages;
    info.pVertexInputState = &vertexInput;
    info.pInputAssemblyState = &ia;
    info.pViewportState = &vp;
    info.pRasterizationState = &raster;
    info.pMultisampleState = &ms;
    info.pDepthStencilState = &ds;
    info.pColorBlendState = &blend;
    info.pDynamicState = &dynamic;
    info.layout = uiPipelineLayout;
    info.renderPass = compositeRenderPass;
    info.subpass = 0;
    VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr,
                                                &uiPipeline);
    vkDestroyShaderModule(device, vert, nullptr);
    vkDestroyShaderModule(device, frag, nullptr);
    if (result != VK_SUCCESS) {
        LOG_ERROR("[vulkan] ui pipeline creation failed");
        return false;
    }
    return true;
}

// Inside the composite pass, after the tonemap: each quad its own draw, the
// descriptor bound only when the texture changes (one set per texture a frame).
void VulkanRenderer::Impl::recordUi(VkCommandBuffer cmd) {
    if (uiQuads.empty() || !uiPipeline) return;
    const float w = static_cast<float>(swapchainExtent.width);
    const float h = static_cast<float>(swapchainExtent.height);
    if (w <= 0 || h <= 0) return;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, uiPipeline);
    std::map<TextureHandle, VkDescriptorSet> sets;   // this frame's, one per texture
    VkDescriptorSet bound = VK_NULL_HANDLE;
    uint32_t drawn = 0;
    for (const Renderer::UiQuad& q : uiQuads) {
        if (drawn >= kUiQuadsPerFrame) break;
        VkDescriptorSet set = VK_NULL_HANDLE;
        const auto have = sets.find(q.texture);
        if (have != sets.end()) {
            set = have->second;
        } else {
            VkDescriptorSetAllocateInfo dsa{};
            dsa.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            dsa.descriptorPool = uiPools[currentFrame];
            dsa.descriptorSetCount = 1;
            dsa.pSetLayouts = &uiSetLayout;
            if (vkAllocateDescriptorSets(device, &dsa, &set) != VK_SUCCESS) break;
            VkDescriptorImageInfo img{};
            img.sampler = uiSampler;
            img.imageView = textureViewOr(q.texture);   // invalid: 1x1 white -> solid tint
            img.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            VkWriteDescriptorSet write{};
            write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            write.dstSet = set;
            write.dstBinding = 0;
            write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            write.descriptorCount = 1;
            write.pImageInfo = &img;
            vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
            sets[q.texture] = set;
        }
        ++drawn;
        if (set != bound) {
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, uiPipelineLayout, 0, 1,
                                    &set, 0, nullptr);
            bound = set;
        }
        float push[20];
        for (int k = 0; k < 4; ++k) {
            push[k * 2 + 0] = q.x[k] / w * 2.0f - 1.0f;   // Vulkan NDC: y down, like pixels
            push[k * 2 + 1] = q.y[k] / h * 2.0f - 1.0f;
            push[8 + k * 2 + 0] = q.u[k];
            push[8 + k * 2 + 1] = q.v[k];
        }
        push[16] = q.r; push[17] = q.g; push[18] = q.b; push[19] = q.a;
        vkCmdPushConstants(cmd, uiPipelineLayout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                           sizeof(push), push);
        vkCmdDraw(cmd, 6, 1, 0, 0);
    }
    uiQuads.clear();   // shown once: a tool that stops submitting disappears
}

bool VulkanRenderer::Impl::createCommandBuffers() {
    VkCommandBufferAllocateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    info.commandPool = commandPool;
    info.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    info.commandBufferCount = MAX_FRAMES_IN_FLIGHT;
    if (vkAllocateCommandBuffers(device, &info, commandBuffers.data()) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkAllocateCommandBuffers failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createSyncObjects() {
    renderFinished.resize(swapchainImages.size());
    imagesInFlight.assign(swapchainImages.size(), VK_NULL_HANDLE);
    VkSemaphoreCreateInfo sem{};
    sem.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
    VkFenceCreateInfo fence{};
    fence.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (vkCreateSemaphore(device, &sem, nullptr, &imageAvailable[i]) != VK_SUCCESS ||
            vkCreateFence(device, &fence, nullptr, &inFlightFences[i]) != VK_SUCCESS) {
            LOG_ERROR("[vulkan] failed to create per-frame sync objects");
            return false;
        }
    }
    for (size_t i = 0; i < renderFinished.size(); ++i)
        if (vkCreateSemaphore(device, &sem, nullptr, &renderFinished[i]) != VK_SUCCESS) {
            LOG_ERROR("[vulkan] failed to create render-finished semaphore");
            return false;
        }
    if (std::getenv("RT_GPU_TIMES") && !gpuTimePool[0]) {
        VkPhysicalDeviceProperties props;
        vkGetPhysicalDeviceProperties(physicalDevice, &props);
        gpuTickNs = props.limits.timestampPeriod;
        VkQueryPoolCreateInfo q{};
        q.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
        q.queryType = VK_QUERY_TYPE_TIMESTAMP;
        q.queryCount = kAllMarks;
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i)
            if (gpuTickNs <= 0 || vkCreateQueryPool(device, &q, nullptr, &gpuTimePool[i]) != VK_SUCCESS) gpuTimePool[i] = VK_NULL_HANDLE;
        LOG_INFO("[vulkan] GPU pass timing on (tick %.2f ns)", gpuTickNs);
    }
    return true;
}

bool VulkanRenderer::Impl::createDescriptorSetLayout() {
    std::array<VkDescriptorSetLayoutBinding, 28> bindings{};
    bindings[0].binding = 0;   // global UBO
    bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC;   // (slots: the frame's, the probe faces': ADR-0372)
    bindings[0].descriptorCount = 1;
    bindings[0].stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    bindings[1].binding = 1;   // cascaded shadow map (sampler2DArrayShadow)
    bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[1].descriptorCount = 1;
    bindings[1].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    bindings[2].binding = 2;   // HDR environment equirect (skybox + IBL)
    bindings[2].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[2].descriptorCount = 1;
    bindings[2].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    bindings[3].binding = 3;   // split-sum BRDF integration LUT
    bindings[3].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[3].descriptorCount = 1;
    bindings[3].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    bindings[4].binding = 4;   // terrain horizon map (mountain shadows)
    bindings[4].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[4].descriptorCount = 1;
    bindings[4].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    for (uint32_t b = 8; b < 11; ++b) {   // the clustered lights: lights, froxels, index lists (storage buffers)
        bindings[b].binding = b;
        bindings[b].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[b].descriptorCount = 1;
        bindings[b].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    for (uint32_t b = 11; b < 16; ++b) {   // the physical sky's view, transmittance (0367), aerial volume (0370), cube (0371)
        bindings[b].binding = b;
        bindings[b].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bindings[b].descriptorCount = 1;
        bindings[b].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    for (uint32_t b = 5; b < 8; ++b) {   // terrain normal map (ADR-0205); cover and macro maps (ADR-0208)
        bindings[b].binding = b;
        bindings[b].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bindings[b].descriptorCount = 1;
        bindings[b].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    // the reflection probes (ADR-0373): their positions and boxes (16), their relit cubes (17)
    bindings[16].binding = 16;
    bindings[16].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[16].descriptorCount = 1;
    bindings[17].binding = 17;
    bindings[17].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[17].descriptorCount = 1;
    // the clouds' weather map, for their shadow (ADR-0387)
    bindings[18].binding = 18;
    bindings[18].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[18].descriptorCount = 1;
    // the light probes (ADR-0627): their state (20), their irradiance and distance atlases (21, 22)
    bindings[19].binding = 20;
    bindings[19].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[19].descriptorCount = 1;
    bindings[19].stageFlags = VK_SHADER_STAGE_VERTEX_BIT;   // (the probes overlay places its discs from it: probes.vert)
    for (uint32_t k = 20; k < 22; ++k) {
        bindings[k].binding = k + 1;
        bindings[k].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bindings[k].descriptorCount = 1;
    }
    // the ambient occlusion (ADR-0651): gtao.frag's, blurred, half resolution (updateAoDescriptors)
    bindings[22].binding = 19;
    bindings[22].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[22].descriptorCount = 1;
    // the sun through glass: the glass map (ADR-0658)
    bindings[23].binding = 23;
    bindings[23].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[23].descriptorCount = 1;
    // the previous poses (ADR-0662): this frame's instance rows (24) and the crowd's (25), read by mesh.vert's motion
    for (uint32_t k = 24; k < 26; ++k) {
        bindings[k].binding = k;
        bindings[k].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[k].descriptorCount = 1;
        bindings[k].stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
    }
    // the lamps' shadows (ADR-0667): lamp_shadow.comp's mask, for mesh.frag's prepassed surfaces
    bindings[26].binding = 26;
    bindings[26].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[26].descriptorCount = 1;
    // the rain sheets' near light (ADR-0668): rain_light.comp's small picture, for mesh.frag's sheet path
    bindings[27].binding = 27;
    bindings[27].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[27].descriptorCount = 1;
    // every binding is the compute passes' too: probe_relight.comp lights a probe as mesh.frag lights a surface
    for (VkDescriptorSetLayoutBinding& b : bindings) b.stageFlags |= VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT;
    VkDescriptorSetLayoutCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    info.bindingCount = static_cast<uint32_t>(bindings.size());
    info.pBindings = bindings.data();
    if (vkCreateDescriptorSetLayout(device, &info, nullptr, &descriptorSetLayout) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreateDescriptorSetLayout failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createGlobalsBuffers() {
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (globalsStride == 0) {   // (each slot on the device's uniform-offset alignment)
            VkPhysicalDeviceProperties props;
            vkGetPhysicalDeviceProperties(physicalDevice, &props);
            const VkDeviceSize a = std::max<VkDeviceSize>(props.limits.minUniformBufferOffsetAlignment, 16);
            globalsStride = (sizeof(GlobalsUBO) + a - 1) / a * a;
        }
        if (!createBuffer(globalsStride * kGlobalsSlots, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                          globalsBuffers[i], globalsMemory[i]))
            return false;
        vkMapMemory(device, globalsMemory[i], 0, globalsStride * kGlobalsSlots, 0, &globalsMapped[i]);
        // (the cells with room for the world grid's header and boxes after them, ADR-0640: left zero when the lights are
        // binned on the CPU, so worldLightCellAt reads "not written")
        const VkDeviceSize sizes[3] = {kClusterMaxLights * sizeof(GpuLight),
                                       (static_cast<VkDeviceSize>(ClusterGrid{}.cells()) + kWorldLightHeader + kWorldLightCells) * sizeof(uint32_t),
                                       kClusterMaxIndices * sizeof(uint32_t)};
        for (int k = 0; k < 3; ++k) {
            if (!createBuffer(sizes[k], VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                              VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                              clusterBuf[k][i], clusterMem[k][i]))
                return false;
            vkMapMemory(device, clusterMem[k][i], 0, sizes[k], 0, &clusterMapped[k][i]);
            std::memset(clusterMapped[k][i], 0, static_cast<std::size_t>(sizes[k]));
        }
    }
    // the GPU's own lists (ADR-0364): device-local, written by cluster_bin.comp
    static const bool gpuWanted = [] { const char* e = std::getenv("RT_GPU_CLUSTERS"); return !(e && std::string(e) == "0"); }();
    if (gpuWanted) {
        // (and after the froxels, the world grid's header and boxes, ADR-0640: binned by the same shader)
        const VkDeviceSize binCells = static_cast<VkDeviceSize>(ClusterGrid{}.cells()) + kWorldLightHeader + kWorldLightCells;
        const VkDeviceSize binSizes[2] = {binCells * sizeof(uint32_t), binCells * 64u * sizeof(uint32_t)};
        bool ok = true;
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT && ok; ++i)
            for (int k = 0; k < 2 && ok; ++k) {
                ok = createBuffer(binSizes[k], VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                                  VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, binBuf[k][i], binMem[k][i]);
                if (ok && std::getenv("RT_CLUSTER_CHECK")) {
                    ok = createBuffer(binSizes[k], VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                      checkBuf[k][i], checkMem[k][i]);
                    if (ok) vkMapMemory(device, checkMem[k][i], 0, binSizes[k], 0, &checkMapped[k][i]);
                }
            }
        gpuBin = ok && createBinPipeline();
        LOG_INFO("[vulkan] clustered lights binned on the %s", gpuBin ? "GPU (cluster_bin.comp)" : "CPU (the GPU path failed)");
    }
    return true;
}

bool VulkanRenderer::Impl::createBinPipeline() {
    VkDescriptorSetLayoutBinding b[3]{};
    for (int k = 0; k < 3; ++k) {
        b[k].binding = static_cast<uint32_t>(k);
        b[k].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        b[k].descriptorCount = 1;
        b[k].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = 3;
    li.pBindings = b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &binSetLayout) != VK_SUCCESS) return false;
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3 * MAX_FRAMES_IN_FLIGHT};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = MAX_FRAMES_IN_FLIGHT;
    pi.poolSizeCount = 1;
    pi.pPoolSizes = &size;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &binPool) != VK_SUCCESS) return false;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = binPool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &binSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &binSets[i]) != VK_SUCCESS) return false;
        const VkBuffer bufs[3] = {clusterBuf[0][i], binBuf[0][i], binBuf[1][i]};
        VkDescriptorBufferInfo info[3];
        VkWriteDescriptorSet w[3]{};
        for (int k = 0; k < 3; ++k) {
            info[k] = {bufs[k], 0, VK_WHOLE_SIZE};
            w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[k].dstSet = binSets[i];
            w[k].dstBinding = static_cast<uint32_t>(k);
            w[k].descriptorCount = 1;
            w[k].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            w[k].pBufferInfo = &info[k];
        }
        vkUpdateDescriptorSets(device, 3, w, 0, nullptr);
    }
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 112};
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 1;
    pl.pSetLayouts = &binSetLayout;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &binLayout) != VK_SUCCESS) return false;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/cluster_bin.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = binLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &binPipe);
    vkDestroyShaderModule(device, mod, nullptr);
    if (r != VK_SUCCESS) { binPipe = VK_NULL_HANDLE; return false; }
    return true;
}

// The froxel lists, built by cluster_bin.comp from this frame's lights (already in clusterBuf[0]), before any pass reads
// them (ADR-0364)
void VulkanRenderer::Impl::recordClusterBin(VkCommandBuffer cmd) {
    if (!clustered || !gpuBin) return;
    VkMemoryBarrier toCompute{};
    toCompute.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toCompute.srcAccessMask = VK_ACCESS_HOST_WRITE_BIT | VK_ACCESS_SHADER_READ_BIT;
    toCompute.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_HOST_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         0, 1, &toCompute, 0, nullptr, 0, nullptr);
    struct Push { float view[3][4]; int32_t grid[4]; float depth[4]; float world[4]; int32_t worldGrid[4]; } push{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c) push.view[r][c] = static_cast<float>(camView.m[r][c]);
    push.grid[0] = clusterGrid.tilesX;
    push.grid[1] = clusterGrid.tilesY;
    push.grid[2] = clusterGrid.slices;
    push.grid[3] = static_cast<int32_t>(binLightCount);
    push.depth[0] = clusterGrid.zNear;
    push.depth[1] = clusterGrid.zFar;
    push.depth[2] = camTanHalfY * camAspect;
    push.depth[3] = camTanHalfY;
    static_assert(sizeof(Push) == 112, "cluster_bin.comp's push constants");
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, binPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, binLayout, 0, 1, &binSets[currentFrame], 0, nullptr);
    vkCmdPushConstants(cmd, binLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
    vkCmdDispatch(cmd, static_cast<uint32_t>(clusterGrid.cells()), 1, 1);
    // ...and the WORLD GRID's (ADR-0640): the same lights into boxes round the camera, its corner on the boxes' own
    // lattice (so a box does not slide as the camera moves), after the froxels' cells and the grid's header
    if (clusterGrid.cells() <= ClusterGrid{}.cells()) {
        const float cam[3] = {cpuGlobals.cameraPosition[0], cpuGlobals.cameraPosition[1], cpuGlobals.cameraPosition[2]};
        const int half[3] = {kWorldLightX / 2, kWorldLightY / 2, kWorldLightX / 2};
        for (int k = 0; k < 3; ++k)
            push.world[k] = (std::floor(cam[k] / kWorldLightSide) - static_cast<float>(half[k])) * kWorldLightSide;
        push.world[3] = kWorldLightSide;
        push.worldGrid[0] = kWorldLightX;
        push.worldGrid[1] = kWorldLightY;
        push.worldGrid[2] = kWorldLightX;
        push.worldGrid[3] = static_cast<int32_t>(clusterGrid.cells() + kWorldLightHeader);
        vkCmdPushConstants(cmd, binLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
        vkCmdDispatch(cmd, kWorldLightCells, 1, 1);
    }
    VkMemoryBarrier toRead{};
    toRead.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toRead.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    toRead.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_TRANSFER_READ_BIT;
    // (read by the scene pass, and by the probes' relight and the reflection rays, compute both: evaluateLighting)
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
                         0, 1, &toRead, 0, nullptr, 0, nullptr);
    if (checkThisFrame && checkBuf[0][currentFrame]) {
        for (int k = 0; k < 2; ++k) {
            VkBufferCopy cp{0, 0, k == 0 ? static_cast<VkDeviceSize>(clusterGrid.cells()) * sizeof(uint32_t)
                                         : static_cast<VkDeviceSize>(clusterGrid.cells()) * 64u * sizeof(uint32_t)};
            vkCmdCopyBuffer(cmd, binBuf[k][currentFrame], checkBuf[k][currentFrame], 1, &cp);
        }
        VkMemoryBarrier toHost{};
        toHost.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
        toHost.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        toHost.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &toHost, 0, nullptr, 0, nullptr);
        checkPending[currentFrame] = true;
    }
}

// RT_CLUSTER_CHECK: this slot's GPU lists (its fence has passed) against the CPU's from the same lights and camera
void VulkanRenderer::Impl::compareClusterCheck() {
    if (!checkPending[currentFrame]) return;
    checkPending[currentFrame] = false;
    const uint32_t* gc = static_cast<const uint32_t*>(checkMapped[0][currentFrame]);
    const uint32_t* gi = static_cast<const uint32_t*>(checkMapped[1][currentFrame]);
    const ClusterLists& cpu = checkCpu[currentFrame];
    int differ = 0, differCapped = 0, missing = 0, extra = 0;
    std::vector<uint32_t> a, b;
    for (int c = 0; c < clusterGrid.cells(); ++c) {
        const uint32_t oc = cpu.offsetCount[static_cast<std::size_t>(c)];
        a.assign(cpu.indices.begin() + (oc & 0xFFFFFFu), cpu.indices.begin() + (oc & 0xFFFFFFu) + (oc >> 24));
        b.assign(gi + (gc[c] & 0xFFFFFFu), gi + (gc[c] & 0xFFFFFFu) + (gc[c] >> 24));
        std::sort(a.begin(), a.end());
        std::sort(b.begin(), b.end());
        if (a == b) continue;
        if (a.size() >= 64 || b.size() >= 64) { ++differCapped; continue; }
        ++differ;
        std::vector<uint32_t> d;
        std::set_difference(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(d));
        missing += static_cast<int>(d.size());
        d.clear();
        std::set_difference(b.begin(), b.end(), a.begin(), a.end(), std::back_inserter(d));
        extra += static_cast<int>(d.size());
    }
    LOG_INFO("[clusters] check: GPU against CPU over %d froxels: %d differ (%d lights missing, %d extra), %d at the cap differ",
             clusterGrid.cells(), differ, missing, extra, differCapped);
}

bool VulkanRenderer::Impl::createDescriptorPool() {
    std::array<VkDescriptorPoolSize, 3> sizes{};
    sizes[0].type = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC;
    sizes[0].descriptorCount = MAX_FRAMES_IN_FLIGHT;
    sizes[2].type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;   // the clustered lights' three buffers, the probes'
    sizes[2].descriptorCount = MAX_FRAMES_IN_FLIGHT * 7;   // (+ the light probes' state, ADR-0627; + the previous poses' two, ADR-0662)
    sizes[1].type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;   // shadow map + env + BRDF LUT + horizon + 3 terrain maps
    sizes[1].descriptorCount = MAX_FRAMES_IN_FLIGHT * 20;   // (+ the rain sheets' near light, ADR-0668)   // (+ the lamps' shadow mask, ADR-0667)   // (+ the glass map, ADR-0658)   // (+ the ambient occlusion, ADR-0651)   // (+ the light probes' two atlases, ADR-0627)   // (+ the clouds' map for their shadow, ADR-0387)   // (+ the probes' cube array)   // + the sky view + transmittance + the aerial volume's two + the cube
    VkDescriptorPoolCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    info.poolSizeCount = static_cast<uint32_t>(sizes.size());
    info.pPoolSizes = sizes.data();
    info.maxSets = MAX_FRAMES_IN_FLIGHT;
    if (vkCreateDescriptorPool(device, &info, nullptr, &descriptorPool) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreateDescriptorPool failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createDescriptorSets() {
    if (!createGiResources()) return false;   // (the light probes' stand-in: set 0's bindings 20-22 hold something, ADR-0627)
    std::array<VkDescriptorSetLayout, MAX_FRAMES_IN_FLIGHT> layouts;
    layouts.fill(descriptorSetLayout);
    VkDescriptorSetAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    alloc.descriptorPool = descriptorPool;
    alloc.descriptorSetCount = MAX_FRAMES_IN_FLIGHT;
    alloc.pSetLayouts = layouts.data();
    if (vkAllocateDescriptorSets(device, &alloc, descriptorSets.data()) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkAllocateDescriptorSets failed");
        return false;
    }
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        VkDescriptorBufferInfo buf{globalsBuffers[i], 0, sizeof(GlobalsUBO)};
        VkDescriptorImageInfo shadow{};
        shadow.sampler = shadowSampler;
        shadow.imageView = shadowArrayView;
        shadow.imageLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
        VkDescriptorImageInfo lut{};
        lut.sampler = brdfLutSampler;
        lut.imageView = brdfLutView;
        lut.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkDescriptorImageInfo horizon{};
        horizon.sampler = brdfLutSampler;          // clamp + linear, like the LUT
        horizon.imageView = defaultTexture.view;   // gated off by the UBO flag
        horizon.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        std::array<VkWriteDescriptorSet, 4> writes{};
        writes[3].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[3].dstSet = descriptorSets[i];
        writes[3].dstBinding = 4;   // terrain horizon map
        writes[3].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[3].descriptorCount = 1;
        writes[3].pImageInfo = &horizon;
        writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[0].dstSet = descriptorSets[i];
        writes[0].dstBinding = 0;
        writes[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC;
        writes[0].descriptorCount = 1;
        writes[0].pBufferInfo = &buf;
        writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[1].dstSet = descriptorSets[i];
        writes[1].dstBinding = 1;
        writes[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[1].descriptorCount = 1;
        writes[1].pImageInfo = &shadow;
        writes[2].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[2].dstSet = descriptorSets[i];
        writes[2].dstBinding = 3;   // BRDF LUT (binding 2 = env, written later)
        writes[2].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[2].descriptorCount = 1;
        writes[2].pImageInfo = &lut;
        // (the horizon map, writes[3], waits for the default texture: updateGlobalHorizonDescriptor writes it once it exists)
        vkUpdateDescriptorSets(device, static_cast<uint32_t>(defaultTexture.view ? writes.size() : 3), writes.data(), 0, nullptr);
        {   // the glass map (ADR-0658)
            VkDescriptorImageInfo glassInfo{sunGlassSampler, sunGlassArrayView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            VkWriteDescriptorSet gw{};
            gw.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            gw.dstSet = descriptorSets[i];
            gw.dstBinding = 23;
            gw.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            gw.descriptorCount = 1;
            gw.pImageInfo = &glassInfo;
            vkUpdateDescriptorSets(device, 1, &gw, 0, nullptr);
        }
        VkDescriptorBufferInfo cb[3];
        VkWriteDescriptorSet cw[3]{};
        for (int k = 0; k < 3; ++k) {
            cb[k] = {k > 0 && gpuBin ? binBuf[k - 1][i] : clusterBuf[k][i], 0, VK_WHOLE_SIZE};   // (the GPU's lists, ADR-0364)
            cw[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            cw[k].dstSet = descriptorSets[i];
            cw[k].dstBinding = 8 + static_cast<uint32_t>(k);
            cw[k].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            cw[k].descriptorCount = 1;
            cw[k].pBufferInfo = &cb[k];
        }
        vkUpdateDescriptorSets(device, 3, cw, 0, nullptr);
    }
    {   // the previous poses' bindings (ADR-0662) hold a small buffer until the frame's rows exist (bindMotionRows)
        VkBufferCreateInfo bi{};
        bi.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bi.size = 256;
        bi.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
        VmaAllocationCreateInfo ai{};
        ai.usage = VMA_MEMORY_USAGE_AUTO;
        if (!motionDummy && vmaCreateBuffer(allocator, &bi, &ai, &motionDummy, &motionDummyAlloc, nullptr) != VK_SUCCESS) {
            LOG_ERROR("[vulkan] the previous poses' stand-in buffer failed");
            return false;
        }
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
            VkDescriptorBufferInfo db{motionDummy, 0, VK_WHOLE_SIZE};
            VkWriteDescriptorSet dw[2]{};
            for (int k = 0; k < 2; ++k) {
                dw[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                dw[k].dstSet = descriptorSets[i];
                dw[k].dstBinding = 24u + static_cast<uint32_t>(k);
                dw[k].descriptorCount = 1;
                dw[k].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
                dw[k].pBufferInfo = &db;
            }
            vkUpdateDescriptorSets(device, 2, dw, 0, nullptr);
            motionRowsBound[i] = motionDummy;
        }
        crowdRowsBound = motionDummy;
    }

    // Env equirect sampler (wrap-u/clamp-v, linear + mips for roughness LOD).
    VkSamplerCreateInfo s{};
    s.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    s.magFilter = VK_FILTER_LINEAR;
    s.minFilter = VK_FILTER_LINEAR;
    s.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    s.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    s.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    s.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    s.maxLod = VK_LOD_CLAMP_NONE;
    if (vkCreateSampler(device, &s, nullptr, &envSampler) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] env sampler creation failed");
        return false;
    }
    // Binding 2 (env) is written after createMaterialResources, once the default
    // texture exists (see initialize()).
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) writeGlobalGi(i);   // (the light probes, ADR-0627)
    return true;
}

void VulkanRenderer::Impl::updateGlobalEnvDescriptor() {
    VkImageView view = envView ? envView : defaultTexture.view;
    if (!view) return;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        VkDescriptorImageInfo img{};
        img.sampler = envSampler;
        img.imageView = view;
        img.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkWriteDescriptorSet write{};
        write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        write.dstSet = descriptorSets[i];
        write.dstBinding = 2;
        write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        write.descriptorCount = 1;
        write.pImageInfo = &img;
        vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    }
}

void VulkanRenderer::Impl::updateGlobalTerrainNormalDescriptor() {
    // bindings 5, 6, 7: the terrain's normal, cover and macro maps (the default texture where none is bound)
    if (!defaultTexture.view || !textureSampler) return;
    const VkImageView views[3] = {terrainNormalView, terrainCoverView, terrainMacroView};
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i)
        for (uint32_t k = 0; k < 3; ++k) {
            VkDescriptorImageInfo img{};
            // linear, mipped: a far slope reads its mips, not one aliased texel; upscaling, the LOD bias too (ADR-0666)
            img.sampler = materialSampler ? materialSampler : textureSampler;
            img.imageView = views[k] ? views[k] : defaultTexture.view;
            img.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            VkWriteDescriptorSet write{};
            write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            write.dstSet = descriptorSets[i];
            write.dstBinding = 5 + k;
            write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            write.descriptorCount = 1;
            write.pImageInfo = &img;
            vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
        }
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) writeGlobalCloudShadow(i);   // (binding 18 needs a view too)
}

void VulkanRenderer::Impl::writeGlobalCloudShadow(int frame) {
    if (!defaultTexture.view || !brdfLutSampler) return;
    VkDescriptorImageInfo img{};
    img.sampler = brdfLutSampler;   // clamp + linear
    img.imageView = cloudMapView ? cloudMapView : defaultTexture.view;
    img.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    VkWriteDescriptorSet write{};
    write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    write.dstSet = descriptorSets[frame];
    write.dstBinding = 18;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.descriptorCount = 1;
    write.pImageInfo = &img;
    vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    cloudShadowStale[frame] = false;
}

// bindings 11 (the sky view, GENERAL) and 12 (the transmittance table): the default texture until the sky has them
void VulkanRenderer::Impl::updateSkyDescriptors() {
    if (!defaultTexture.view || !brdfLutSampler) return;
    GpuTexture* tr = textures.get(skyTransTex);
    const bool viewOn = skyViewView != VK_NULL_HANDLE && skyViewGeneral;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i)
        for (uint32_t k = 0; k < 2; ++k) {
            VkDescriptorImageInfo img{};
            img.sampler = brdfLutSampler;   // linear, clamped
            if (k == 0) {
                img.imageView = viewOn ? skyViewView : defaultTexture.view;
                img.imageLayout = viewOn ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            } else {
                img.imageView = tr && tr->view ? tr->view : defaultTexture.view;
                img.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            }
            VkWriteDescriptorSet write{};
            write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            write.dstSet = descriptorSets[i];
            write.dstBinding = 11 + k;
            write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            write.descriptorCount = 1;
            write.pImageInfo = &img;
            vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
        }
    // 16, 17: the reflection probes' boxes and relit cubes (ADR-0373)
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT && probeRadCubeView && probeBuf[i]; ++i) {
        VkDescriptorBufferInfo bi{probeBuf[i], 0, VK_WHOLE_SIZE};
        VkDescriptorImageInfo img{brdfLutSampler, probeRadCubeView, VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet w[2]{};
        w[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[0].dstSet = descriptorSets[i];
        w[0].dstBinding = 16;
        w[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        w[0].descriptorCount = 1;
        w[0].pBufferInfo = &bi;
        w[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[1].dstSet = descriptorSets[i];
        w[1].dstBinding = 17;
        w[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        w[1].descriptorCount = 1;
        w[1].pImageInfo = &img;
        vkUpdateDescriptorSets(device, 2, w, 0, nullptr);
    }
    // 15: the sky cube (made at init; GENERAL once written)
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT && cubeOutView; ++i) {
        VkDescriptorImageInfo img{brdfLutSampler, cubeOutView, VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet write{};
        write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        write.dstSet = descriptorSets[i];
        write.dstBinding = 15;
        write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        write.descriptorCount = 1;
        write.pImageInfo = &img;
        vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    }
    // 13, 14: the aerial volume (made at init, so always a 3D view; GENERAL once it has been written)
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i)
        for (uint32_t k = 0; k < 2; ++k) {
            if (!aerialView[k]) continue;
            VkDescriptorImageInfo img{brdfLutSampler, aerialView[k], VK_IMAGE_LAYOUT_GENERAL};
            VkWriteDescriptorSet write{};
            write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            write.dstSet = descriptorSets[i];
            write.dstBinding = 13 + k;
            write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            write.descriptorCount = 1;
            write.pImageInfo = &img;
            vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
        }
}

bool VulkanRenderer::Impl::createSkyCubeImages() {
    auto make = [&](uint32_t mips, VkImageUsageFlags usage, VkImage& img, VkDeviceMemory& mem) {
        VkImageCreateInfo ii{};
        ii.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        ii.flags = VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT;
        ii.imageType = VK_IMAGE_TYPE_2D;
        ii.format = VK_FORMAT_R16G16B16A16_SFLOAT;
        ii.extent = {kCubeSize, kCubeSize, 1};
        ii.mipLevels = mips;
        ii.arrayLayers = 6;
        ii.samples = VK_SAMPLE_COUNT_1_BIT;
        ii.tiling = VK_IMAGE_TILING_OPTIMAL;
        ii.usage = usage;
        ii.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        if (vkCreateImage(device, &ii, nullptr, &img) != VK_SUCCESS) return false;
        VkMemoryRequirements req;
        vkGetImageMemoryRequirements(device, img, &req);
        VkMemoryAllocateInfo ai{};
        ai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        ai.allocationSize = req.size;
        ai.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (vkAllocateMemory(device, &ai, nullptr, &mem) != VK_SUCCESS) return false;
        vkBindImageMemory(device, img, mem, 0);
        return true;
    };
    auto view = [&](VkImage img, uint32_t mip0, uint32_t mips, VkImageView& out) {
        VkImageViewCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image = img;
        vi.viewType = VK_IMAGE_VIEW_TYPE_CUBE;
        vi.format = VK_FORMAT_R16G16B16A16_SFLOAT;
        vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, mip0, mips, 0, 6};
        return vkCreateImageView(device, &vi, nullptr, &out) == VK_SUCCESS;
    };
    if (!make(kCubeSrcMips, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                                VK_IMAGE_USAGE_TRANSFER_DST_BIT,
              cubeSrcImage, cubeSrcMemory) ||
        !make(kCubeOutMips, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, cubeOutImage, cubeOutMemory))
        return false;
    if (!view(cubeSrcImage, 0, kCubeSrcMips, cubeSrcView) || !view(cubeSrcImage, 0, 1, cubeSrcMip0) ||
        !view(cubeOutImage, 0, kCubeOutMips, cubeOutView))
        return false;
    for (uint32_t m = 0; m < kCubeOutMips; ++m)
        if (!view(cubeOutImage, m, 1, cubeOutMip[m])) return false;
    return true;
}

bool VulkanRenderer::Impl::ensureSkyCubePipelines() {
    if (cubePipe && prefPipe) return true;
    if (cubeFailed || !cubeOutView || !skyViewView) return false;
    cubeFailed = true;
    auto setLayout = [&](VkDescriptorType second, VkDescriptorSetLayout& out) {
        VkDescriptorSetLayoutBinding b[2]{};
        b[0].binding = 0; b[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE; b[0].descriptorCount = 1;
        b[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        b[1].binding = 1; b[1].descriptorType = second; b[1].descriptorCount = 1; b[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        VkDescriptorSetLayoutCreateInfo li{};
        li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        li.bindingCount = 2;
        li.pBindings = b;
        return vkCreateDescriptorSetLayout(device, &li, nullptr, &out) == VK_SUCCESS;
    };
    if (!setLayout(VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, cubeSetLayout) ||
        !setLayout(VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, prefSetLayout))
        return false;
    VkDescriptorPoolSize sz[2] = {{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1 + kCubeOutMips}, {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1 + kCubeOutMips}};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = 1 + kCubeOutMips;
    pi.poolSizeCount = 2;
    pi.pPoolSizes = sz;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &cubePool) != VK_SUCCESS) return false;
    auto alloc = [&](VkDescriptorSetLayout l, VkDescriptorSet& s) {
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = cubePool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &l;
        return vkAllocateDescriptorSets(device, &a, &s) == VK_SUCCESS;
    };
    auto write = [&](VkDescriptorSet s, VkImageView storage, VkImageView sampled, VkImageLayout sampledLayout) {
        VkDescriptorImageInfo img[2] = {{VK_NULL_HANDLE, storage, VK_IMAGE_LAYOUT_GENERAL}, {brdfLutSampler, sampled, sampledLayout}};
        VkWriteDescriptorSet w[2]{};
        for (int k = 0; k < 2; ++k) {
            w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[k].dstSet = s;
            w[k].dstBinding = static_cast<uint32_t>(k);
            w[k].descriptorCount = 1;
            w[k].descriptorType = k == 0 ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            w[k].pImageInfo = &img[k];
        }
        vkUpdateDescriptorSets(device, 2, w, 0, nullptr);
    };
    if (!alloc(cubeSetLayout, cubeSet)) return false;
    write(cubeSet, cubeSrcMip0, skyViewView, VK_IMAGE_LAYOUT_GENERAL);
    for (uint32_t m = 0; m < kCubeOutMips; ++m) {
        if (!alloc(prefSetLayout, prefSets[m])) return false;
        write(prefSets[m], cubeOutMip[m], cubeSrcView, VK_IMAGE_LAYOUT_GENERAL);
    }
    auto pipe = [&](VkDescriptorSetLayout sl, uint32_t pushBytes, const char* spv, VkPipelineLayout& layout, VkPipeline& out) {
        VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, pushBytes};
        VkPipelineLayoutCreateInfo pl{};
        pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl.setLayoutCount = 1;
        pl.pSetLayouts = &sl;
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &range;
        if (vkCreatePipelineLayout(device, &pl, nullptr, &layout) != VK_SUCCESS) return false;
        VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/" + spv);
        if (!mod) return false;
        VkComputePipelineCreateInfo ci{};
        ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
        ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        ci.stage.module = mod;
        ci.stage.pName = "main";
        ci.layout = layout;
        const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &out);
        vkDestroyShaderModule(device, mod, nullptr);
        return r == VK_SUCCESS;
    };
    if (!pipe(cubeSetLayout, 32, "sky_cube.comp.spv", cubeLayout, cubePipe) ||
        !pipe(prefSetLayout, 16, "sky_prefilter.comp.spv", prefLayout, prefPipe))
        return false;
    cubeFailed = false;
    LOG_INFO("[vulkan] physical sky: sky cubemap pipelines ready (%u^2, %u rough mips)", kCubeSize, kCubeOutMips);
    return true;
}

// The sky cube for this frame (ADR-0371): mip 0 from the sky view, box mips by blits, then the GGX mips
void VulkanRenderer::Impl::recordSkyCube(VkCommandBuffer cmd) {
    if (!skyPhysicalOn || !skyViewGeneral || !ensureSkyCubePipelines()) return;
    auto barrier = [&](VkImage img, uint32_t mip, uint32_t mips, VkAccessFlags src, VkAccessFlags dst, VkPipelineStageFlags s0,
                       VkPipelineStageFlags s1, bool fromUndefined) {
        VkImageMemoryBarrier b{};
        b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        b.srcAccessMask = src;
        b.dstAccessMask = dst;
        b.oldLayout = fromUndefined ? VK_IMAGE_LAYOUT_UNDEFINED : VK_IMAGE_LAYOUT_GENERAL;
        b.newLayout = VK_IMAGE_LAYOUT_GENERAL;
        b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = img;
        b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, mip, mips, 0, 6};
        vkCmdPipelineBarrier(cmd, s0, s1, 0, 0, nullptr, 0, nullptr, 1, &b);
    };
    const bool fresh = !cubeGeneral;
    const VkPipelineStageFlags prior = fresh ? VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT
                                             : (VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
    const VkAccessFlags priorRead = fresh ? 0 : VK_ACCESS_SHADER_READ_BIT;   // (nothing to wait on the first time)
    barrier(cubeSrcImage, 0, kCubeSrcMips, priorRead, VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT,
            prior, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT, fresh);
    barrier(cubeOutImage, 0, kCubeOutMips, priorRead, VK_ACCESS_SHADER_WRITE_BIT, prior,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, fresh);
    cubeGeneral = true;
    struct CubePush { float sun[4], planet[4]; } cp{};
    cp.sun[0] = static_cast<float>(skyFrame.lightDir.x); cp.sun[1] = static_cast<float>(skyFrame.lightDir.y);
    cp.sun[2] = static_cast<float>(skyFrame.lightDir.z);
    cp.planet[0] = skyFrame.groundRadius; cp.planet[1] = skyFrame.cameraHeight;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cubePipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cubeLayout, 0, 1, &cubeSet, 0, nullptr);
    vkCmdPushConstants(cmd, cubeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(cp), &cp);
    vkCmdDispatch(cmd, kCubeSize / 8, kCubeSize / 8, 6);
    // the box mips, each from the one above
    for (uint32_t m = 1; m < kCubeSrcMips; ++m) {
        barrier(cubeSrcImage, m - 1, 1, m == 1 ? VK_ACCESS_SHADER_WRITE_BIT : VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                m == 1 ? VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT : VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, false);
        VkImageBlit bl{};
        bl.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m - 1, 0, 6};
        bl.srcOffsets[1] = {static_cast<int32_t>(kCubeSize >> (m - 1)), static_cast<int32_t>(kCubeSize >> (m - 1)), 1};
        bl.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m, 0, 6};
        bl.dstOffsets[1] = {static_cast<int32_t>(kCubeSize >> m), static_cast<int32_t>(kCubeSize >> m), 1};
        vkCmdBlitImage(cmd, cubeSrcImage, VK_IMAGE_LAYOUT_GENERAL, cubeSrcImage, VK_IMAGE_LAYOUT_GENERAL, 1, &bl, VK_FILTER_LINEAR);
    }
    barrier(cubeSrcImage, 0, kCubeSrcMips, VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, false);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, prefPipe);
    for (uint32_t m = 0; m < kCubeOutMips; ++m) {
        const float rough = static_cast<float>(m) / static_cast<float>(kCubeOutMips - 1);
        const float push[4] = {rough, static_cast<float>(kCubeSize), static_cast<float>(kCubeSrcMips), 0.0f};
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, prefLayout, 0, 1, &prefSets[m], 0, nullptr);
        vkCmdPushConstants(cmd, prefLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push);
        const uint32_t s = std::max(1u, kCubeSize >> m);
        vkCmdDispatch(cmd, (s + 7) / 8, (s + 7) / 8, 6);
    }
    barrier(cubeOutImage, 0, kCubeOutMips, VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, false);
}

// THE PROBE CAPTURE'S TARGETS (ADR-0372): three 64^2 RGBA16F colour targets (albedo + metallic, normal + roughness,
// emission + distance) and a depth, their render pass and framebuffer; and the probes' G-buffer arrays the faces are
// blitted into (kMaxProbes * 6 layers each)
bool VulkanRenderer::Impl::createProbeTargets() {
    auto image = [&](VkFormat fmt, uint32_t layers, VkImageUsageFlags usage, VkImage& img, VkDeviceMemory& mem) {
        VkImageCreateInfo ii{};
        ii.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        ii.imageType = VK_IMAGE_TYPE_2D;
        ii.format = fmt;
        ii.extent = {kProbeFace, kProbeFace, 1};
        ii.mipLevels = 1;
        ii.arrayLayers = layers;
        ii.samples = VK_SAMPLE_COUNT_1_BIT;
        ii.tiling = VK_IMAGE_TILING_OPTIMAL;
        ii.usage = usage;
        ii.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        if (vkCreateImage(device, &ii, nullptr, &img) != VK_SUCCESS) return false;
        VkMemoryRequirements req;
        vkGetImageMemoryRequirements(device, img, &req);
        VkMemoryAllocateInfo ai{};
        ai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        ai.allocationSize = req.size;
        ai.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (vkAllocateMemory(device, &ai, nullptr, &mem) != VK_SUCCESS) return false;
        vkBindImageMemory(device, img, mem, 0);
        return true;
    };
    auto view = [&](VkImage img, VkFormat fmt, VkImageAspectFlags aspect, uint32_t layers, VkImageView& out) {
        VkImageViewCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image = img;
        vi.viewType = layers > 1 ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
        vi.format = fmt;
        vi.subresourceRange = {aspect, 0, 1, 0, layers};
        return vkCreateImageView(device, &vi, nullptr, &out) == VK_SUCCESS;
    };
    const VkFormat fmt = VK_FORMAT_R16G16B16A16_SFLOAT;
    for (int k = 0; k < 3; ++k) {
        if (!image(fmt, 1, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT, probeTargetImage[k], probeTargetMemory[k]) ||
            !view(probeTargetImage[k], fmt, VK_IMAGE_ASPECT_COLOR_BIT, 1, probeTargetView[k]))
            return false;
        if (!image(fmt, kMaxProbes * 6, VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                                            VK_IMAGE_USAGE_STORAGE_BIT,
                   probeGbufImage[k], probeGbufMemory[k]) ||
            !view(probeGbufImage[k], fmt, VK_IMAGE_ASPECT_COLOR_BIT, kMaxProbes * 6, probeGbufView[k]))
            return false;
    }
    {   // the radiance cube array (ADR-0373)
        VkImageCreateInfo ii{};
        ii.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        ii.flags = VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT;
        ii.imageType = VK_IMAGE_TYPE_2D;
        ii.format = fmt;
        ii.extent = {kProbeFace, kProbeFace, 1};
        ii.mipLevels = kProbeMips;
        ii.arrayLayers = kMaxProbes * 6;
        ii.samples = VK_SAMPLE_COUNT_1_BIT;
        ii.tiling = VK_IMAGE_TILING_OPTIMAL;
        ii.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        ii.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        if (vkCreateImage(device, &ii, nullptr, &probeRadImage) != VK_SUCCESS) return false;
        VkMemoryRequirements req;
        vkGetImageMemoryRequirements(device, probeRadImage, &req);
        VkMemoryAllocateInfo ai{};
        ai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        ai.allocationSize = req.size;
        ai.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (vkAllocateMemory(device, &ai, nullptr, &probeRadMemory) != VK_SUCCESS) return false;
        vkBindImageMemory(device, probeRadImage, probeRadMemory, 0);
        VkImageViewCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image = probeRadImage;
        vi.viewType = VK_IMAGE_VIEW_TYPE_CUBE_ARRAY;
        vi.format = fmt;
        vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, kProbeMips, 0, kMaxProbes * 6};
        if (vkCreateImageView(device, &vi, nullptr, &probeRadCubeView) != VK_SUCCESS) return false;
        for (uint32_t m = 0; m < kProbeMips; ++m) {
            vi.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
            vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, m, 1, 0, kMaxProbes * 6};
            if (vkCreateImageView(device, &vi, nullptr, &probeRadMipView[m]) != VK_SUCCESS) return false;
        }
        const VkDeviceSize bytes = 32 + kMaxProbes * 48 + ProbeGrid::kSize * ProbeGrid::kSize * 4;
        for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
            if (!createBuffer(bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                              probeBuf[i], probeBufMem[i]))
                return false;
            vkMapMemory(device, probeBufMem[i], 0, bytes, 0, &probeBufMapped[i]);
            std::memset(probeBufMapped[i], 0, static_cast<std::size_t>(bytes));
        }
    }
    if (!image(kDepthFormat, 1, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, probeDepthImage, probeDepthMemory) ||
        !view(probeDepthImage, kDepthFormat, VK_IMAGE_ASPECT_DEPTH_BIT, 1, probeDepthView))
        return false;
    VkAttachmentDescription att[4]{};
    for (int k = 0; k < 3; ++k) {
        att[k].format = fmt;
        att[k].samples = VK_SAMPLE_COUNT_1_BIT;
        att[k].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        att[k].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        att[k].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        att[k].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        att[k].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        att[k].finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    }
    att[3] = att[0];
    att[3].format = kDepthFormat;
    att[3].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    att[3].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    VkAttachmentReference colors[3] = {{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}, {1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL},
                                       {2, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}};
    VkAttachmentReference depth{3, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription sub{};
    sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    sub.colorAttachmentCount = 3;
    sub.pColorAttachments = colors;
    sub.pDepthStencilAttachment = &depth;
    VkSubpassDependency deps[2]{};
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    deps[0].srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT;
    deps[1].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    VkRenderPassCreateInfo rpi{};
    rpi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    rpi.attachmentCount = 4;
    rpi.pAttachments = att;
    rpi.subpassCount = 1;
    rpi.pSubpasses = &sub;
    rpi.dependencyCount = 2;
    rpi.pDependencies = deps;
    if (vkCreateRenderPass(device, &rpi, nullptr, &probeRenderPass) != VK_SUCCESS) return false;
    VkImageView fbViews[4] = {probeTargetView[0], probeTargetView[1], probeTargetView[2], probeDepthView};
    VkFramebufferCreateInfo fbi{};
    fbi.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fbi.renderPass = probeRenderPass;
    fbi.attachmentCount = 4;
    fbi.pAttachments = fbViews;
    fbi.width = kProbeFace;
    fbi.height = kProbeFace;
    fbi.layers = 1;
    return vkCreateFramebuffer(device, &fbi, nullptr, &probeFramebuffer) == VK_SUCCESS;
}

// This frame's probe faces (ADR-0372): each drawn into the targets with its own globals slot, then blitted, mirrored
// left to right (the cube convention, probeFaceBasis), into its probe's layer of the three G-buffer arrays
void VulkanRenderer::Impl::recordProbeCaptures(VkCommandBuffer cmd) {
    if (captureCount == 0 || !probeRenderPass || !probeCulled) return;
    const uint32_t layers = kMaxProbes * 6;
    if (!probeGbufGeneral) {
        VkImageMemoryBarrier b[3]{};   // (every layer: the helper's transition covers the first only)
        for (int k = 0; k < 3; ++k) {
            b[k].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            b[k].dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_SHADER_READ_BIT;
            b[k].oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            b[k].newLayout = VK_IMAGE_LAYOUT_GENERAL;
            b[k].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b[k].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b[k].image = probeGbufImage[k];
            b[k].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, layers};
        }
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0,
                             0, nullptr, 0, nullptr, 3, b);
        probeGbufGeneral = true;
    }
    for (uint32_t c = 0; c < captureCount; ++c) {
        const ProbeCaptureSlot& slot = captures[c];
        std::array<VkClearValue, 4> clears{};
        clears[0].color = {{0.0f, 0.0f, 0.0f, 0.0f}};    // (albedo alpha 0: nothing there -- the sky shows)
        clears[1].color = {{0.5f, 0.5f, 0.5f, 1.0f}};
        clears[2].color = {{0.0f, 0.0f, 0.0f, 1.0e4f}};  // (no surface: as far as the sky)
        clears[3].depthStencil = {0.0f, 0};              // reverse-Z
        VkRenderPassBeginInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        rp.renderPass = probeRenderPass;
        rp.framebuffer = probeFramebuffer;
        rp.renderArea.extent = {kProbeFace, kProbeFace};
        rp.clearValueCount = 4;
        rp.pClearValues = clears.data();
        vkCmdBeginRenderPass(cmd, &rp, VK_SUBPASS_CONTENTS_INLINE);
        VkViewport vp{0.0f, 0.0f, static_cast<float>(kProbeFace), static_cast<float>(kProbeFace), 0.0f, 1.0f};
        VkRect2D sc{{0, 0}, {kProbeFace, kProbeFace}};
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);
        const uint32_t slotOffset = static_cast<uint32_t>(globalsStride * (c + 1));
        VkPipeline bound = VK_NULL_HANDLE;
        for (const DrawItem& item : slot.items) {
            GpuMesh* m = meshes.get(item.mesh);
            if (!m || m->indexCount == 0 || item.terrain || item.crowd) continue;
            if (item.push.surfaceFlags[1] & (RenderMaterial::FLAG_SHADOW_ONLY | RenderMaterial::FLAG_OVERLAY)) continue;
            const bool two = (item.push.surfaceFlags[1] & RenderMaterial::FLAG_TWO_SIDED) || item.opacity < 1.0f;
            const VkPipeline want = two ? (m->packed ? probeTwoSidedPacked : probeTwoSided) : (m->packed ? probeCulledPacked : probeCulled);
            if (!want) continue;
            if (want != bound) {
                vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, want);
                if (bound == VK_NULL_HANDLE)
                    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout, 0, 1, &descriptorSets[currentFrame], 1,
                                            &slotOffset);
                bound = want;
            }
            const VkDescriptorSet matSet = allocMaterialSet(item);
            if (matSet == VK_NULL_HANDLE) continue;
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout, 1, 1, &matSet, 0, nullptr);
            vkCmdPushConstants(cmd, pipelineLayout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(MeshPush), &item.push);
            const VkBuffer vbs[2] = {m->vertexBuffer, instanceBuffers[currentFrame]};
            const VkDeviceSize offs[2] = {0, 0};
            vkCmdBindVertexBuffers(cmd, 0, 2, vbs, offs);
            vkCmdBindIndexBuffer(cmd, m->indexBuffer, 0, VK_INDEX_TYPE_UINT32);
            vkCmdDrawIndexed(cmd, m->indexCount, item.instanceCount, 0, 0, item.firstInstance);
        }
        // the ground: the frame's own terrain draws (TerrainLodSystem selects them for the camera; a probe near it sees
        // the same ground, if not all of it)
        if (probeTerrain) {
            bool boundT = false;
            for (const DrawItem& item : drawQueue) {
                if (!item.terrain) continue;
                GpuMesh* m = meshes.get(item.mesh);
                if (!m || m->indexCount == 0) continue;
                if (!boundT) {
                    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, probeTerrain);
                    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout, 0, 1, &descriptorSets[currentFrame], 1,
                                            &slotOffset);
                    boundT = true;
                }
                const VkDescriptorSet matSet = allocMaterialSet(item);
                if (matSet == VK_NULL_HANDLE) continue;
                vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout, 1, 1, &matSet, 0, nullptr);
                vkCmdPushConstants(cmd, pipelineLayout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(MeshPush), &item.push);
                const VkBuffer vbs[2] = {m->vertexBuffer, instanceBuffers[currentFrame]};
                const VkDeviceSize offs[2] = {0, 0};
                vkCmdBindVertexBuffers(cmd, 0, 2, vbs, offs);
                vkCmdBindIndexBuffer(cmd, m->indexBuffer, 0, VK_INDEX_TYPE_UINT32);
                vkCmdDrawIndexed(cmd, m->indexCount, item.instanceCount, 0, 0, item.firstInstance);
            }
        }
        vkCmdEndRenderPass(cmd);
        // into the probe's layer, mirrored left to right
        const uint32_t layer = std::min(slot.probe, kMaxProbes - 1) * 6 + static_cast<uint32_t>(slot.face % 6);
        probeFaces[std::min(slot.probe, kMaxProbes - 1)] |= static_cast<uint8_t>(1u << (slot.face % 6));
        VkImageMemoryBarrier toDst[3]{};
        for (int k = 0; k < 3; ++k) {
            toDst[k].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            toDst[k].srcAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
            toDst[k].dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            toDst[k].oldLayout = VK_IMAGE_LAYOUT_GENERAL;
            toDst[k].newLayout = VK_IMAGE_LAYOUT_GENERAL;
            toDst[k].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            toDst[k].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            toDst[k].image = probeGbufImage[k];
            toDst[k].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, layer, 1};
        }
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 3, toDst);
        for (int k = 0; k < 3; ++k) {
            VkImageBlit bl{};
            bl.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            bl.srcOffsets[0] = {static_cast<int32_t>(kProbeFace), 0, 0};   // (x reversed: the mirror)
            bl.srcOffsets[1] = {0, static_cast<int32_t>(kProbeFace), 1};
            bl.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, layer, 1};
            bl.dstOffsets[1] = {static_cast<int32_t>(kProbeFace), static_cast<int32_t>(kProbeFace), 1};
            vkCmdBlitImage(cmd, probeTargetImage[k], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, probeGbufImage[k], VK_IMAGE_LAYOUT_GENERAL, 1, &bl,
                           VK_FILTER_NEAREST);
        }
        for (int k = 0; k < 3; ++k) {
            toDst[k].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            toDst[k].dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_TRANSFER_READ_BIT;
        }
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0,
                             nullptr, 0, nullptr, 3, toDst);
    }
}

bool VulkanRenderer::Impl::ensureRelightPipelines() {
    if (relightPipe && pfPipe) return true;
    if (relightFailed || !probeRadCubeView) return false;
    relightFailed = true;
    VkDescriptorSetLayoutBinding rb[4]{};
    for (int k = 0; k < 4; ++k) {
        rb[k].binding = static_cast<uint32_t>(k);
        rb[k].descriptorType = k < 3 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER : VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        rb[k].descriptorCount = 1;
        rb[k].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = 4;
    li.pBindings = rb;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &relightSetLayout) != VK_SUCCESS) return false;
    VkDescriptorSetLayoutBinding pb[2]{};
    pb[0].binding = 0; pb[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE; pb[0].descriptorCount = 1; pb[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    pb[1].binding = 1; pb[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; pb[1].descriptorCount = 1;
    pb[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    li.bindingCount = 2;
    li.pBindings = pb;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &pfSetLayout) != VK_SUCCESS) return false;
    VkDescriptorPoolSize sz[2] = {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 3 + kProbeMips}, {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1 + kProbeMips}};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = 1 + kProbeMips;
    pi.poolSizeCount = 2;
    pi.pPoolSizes = sz;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &relightPool) != VK_SUCCESS) return false;
    VkDescriptorSetAllocateInfo a{};
    a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    a.descriptorPool = relightPool;
    a.descriptorSetCount = 1;
    a.pSetLayouts = &relightSetLayout;
    if (vkAllocateDescriptorSets(device, &a, &relightSet) != VK_SUCCESS) return false;
    {
        VkDescriptorImageInfo img[4]{};
        for (int k = 0; k < 3; ++k) img[k] = {brdfLutSampler, probeGbufView[k], VK_IMAGE_LAYOUT_GENERAL};
        img[3] = {VK_NULL_HANDLE, probeRadMipView[0], VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet w[4]{};
        for (int k = 0; k < 4; ++k) {
            w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[k].dstSet = relightSet;
            w[k].dstBinding = static_cast<uint32_t>(k);
            w[k].descriptorCount = 1;
            w[k].descriptorType = rb[k].descriptorType;
            w[k].pImageInfo = &img[k];
        }
        vkUpdateDescriptorSets(device, 4, w, 0, nullptr);
    }
    for (uint32_t m = 0; m < kProbeMips; ++m) {
        a.pSetLayouts = &pfSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &pfSets[m]) != VK_SUCCESS) return false;
        VkDescriptorImageInfo img[2] = {{VK_NULL_HANDLE, probeRadMipView[m], VK_IMAGE_LAYOUT_GENERAL},
                                        {brdfLutSampler, probeRadCubeView, VK_IMAGE_LAYOUT_GENERAL}};
        VkWriteDescriptorSet w[2]{};
        for (int k = 0; k < 2; ++k) {
            w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[k].dstSet = pfSets[m];
            w[k].dstBinding = static_cast<uint32_t>(k);
            w[k].descriptorCount = 1;
            w[k].descriptorType = pb[k].descriptorType;
            w[k].pImageInfo = &img[k];
        }
        vkUpdateDescriptorSets(device, 2, w, 0, nullptr);
    }
    auto pipe = [&](const VkDescriptorSetLayout* sls, uint32_t n, const char* spv, VkPipelineLayout& layout, VkPipeline& out) {
        VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 16};
        VkPipelineLayoutCreateInfo pl{};
        pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl.setLayoutCount = n;
        pl.pSetLayouts = sls;
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &range;
        if (vkCreatePipelineLayout(device, &pl, nullptr, &layout) != VK_SUCCESS) return false;
        VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/" + spv);
        if (!mod) return false;
        VkComputePipelineCreateInfo ci{};
        ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
        ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        ci.stage.module = mod;
        ci.stage.pName = "main";
        ci.layout = layout;
        const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &out);
        vkDestroyShaderModule(device, mod, nullptr);
        return r == VK_SUCCESS;
    };
    const VkDescriptorSetLayout relightSls[2] = {descriptorSetLayout, relightSetLayout};
    if (!pipe(relightSls, 2, "probe_relight.comp.spv", relightLayout, relightPipe) ||
        !pipe(&pfSetLayout, 1, "probe_prefilter.comp.spv", pfLayout, pfPipe))
        return false;
    relightFailed = false;
    LOG_INFO("[vulkan] reflection probes: relight pipelines ready");
    return true;
}

// THE PROBES RELIT (ADR-0373): up to four a frame, round the probes whose six faces have all been captured -- lit as the
// scene is now (set 0, the frame's slot), then blurred into their rough mips
void VulkanRenderer::Impl::recordProbeRelight(VkCommandBuffer cmd) {
    if (!probeRadGeneral && probeRadImage) {   // (sampled by mesh.frag from the first frame)
        VkImageMemoryBarrier b{};
        b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
        b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        b.newLayout = VK_IMAGE_LAYOUT_GENERAL;
        b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = probeRadImage;
        b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, kProbeMips, 0, kMaxProbes * 6};
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             0, 0, nullptr, 0, nullptr, 1, &b);
        probeRadGeneral = true;
    }
    // (only the physical sky's scene pass reads a probe: ProbeSystem captures none without it, and none is relit)
    if (!skyPhysicalOn || probes.empty() || !probeGbufGeneral || !ensureRelightPipelines()) return;
    const uint32_t n = static_cast<uint32_t>(std::min<std::size_t>(probes.size(), kMaxProbes));
    std::vector<uint32_t> pick;
    uint32_t walked = 0;   // (the cursor moves past what was looked at: past the picks, and past any still capturing)
    for (; walked < n && pick.size() < 4; ++walked) {
        const uint32_t i = (relightCursor + walked) % n;
        if (probeFaces[i] == 0x3F) pick.push_back(i);
    }
    relightCursor = (relightCursor + std::max(walked, 1u)) % std::max(n, 1u);
    if (pick.empty()) return;
    VkMemoryBarrier mb{};
    mb.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    mb.srcAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
    mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 1,
                         &mb, 0, nullptr, 0, nullptr);
    const uint32_t frameSlot = 0;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, relightPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, relightLayout, 0, 1, &descriptorSets[currentFrame], 1, &frameSlot);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, relightLayout, 1, 1, &relightSet, 0, nullptr);
    for (uint32_t i : pick) {
        const float push[4] = {static_cast<float>(probes[i].position.x), static_cast<float>(probes[i].position.y),
                               static_cast<float>(probes[i].position.z), static_cast<float>(i)};
        vkCmdPushConstants(cmd, relightLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push);
        vkCmdDispatch(cmd, kProbeFace / 8, kProbeFace / 8, 6);
        probeLit[i] = 1;
    }
    mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pfPipe);
    for (uint32_t m = 1; m < kProbeMips; ++m) {
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pfLayout, 0, 1, &pfSets[m], 0, nullptr);
        const uint32_t sz = kProbeFace >> m;
        for (uint32_t i : pick) {
            const float push[4] = {static_cast<float>(m) / static_cast<float>(kProbeMips - 1), static_cast<float>(i), 0.0f, 0.0f};
            vkCmdPushConstants(cmd, pfLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push);
            vkCmdDispatch(cmd, (sz + 7) / 8, (sz + 7) / 8, 6);
        }
    }
    mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
}

// RT_PROBE_DUMP (a check of the capture): probe `probe`'s six albedo faces, read back and written as one PPM strip
void VulkanRenderer::Impl::dumpProbe(uint32_t probe, const std::string& path) {
    if (!probeGbufImage[0] || !probeGbufGeneral) return;
    vkDeviceWaitIdle(device);
    const VkDeviceSize faceBytes = static_cast<VkDeviceSize>(kProbeFace) * kProbeFace * 8;
    VkBuffer buf = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    if (!createBuffer(faceBytes * 6 * 3, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, buf, mem))
        return;
    VkCommandBufferAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    ai.commandPool = commandPool;
    ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    ai.commandBufferCount = 1;
    VkCommandBuffer cb;
    vkAllocateCommandBuffers(device, &ai, &cb);
    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cb, &bi);
    for (int k = 0; k < 3; ++k) {
        VkBufferImageCopy cp{};
        cp.bufferOffset = faceBytes * 6 * static_cast<VkDeviceSize>(k);
        cp.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, std::min(probe, kMaxProbes - 1) * 6, 6};
        cp.imageExtent = {kProbeFace, kProbeFace, 1};
        vkCmdCopyImageToBuffer(cb, probeGbufImage[k], VK_IMAGE_LAYOUT_GENERAL, buf, 1, &cp);
    }
    vkEndCommandBuffer(cb);
    VkSubmitInfo si{};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cb;
    vkQueueSubmit(graphicsQueue, 1, &si, VK_NULL_HANDLE);
    vkQueueWaitIdle(graphicsQueue);
    void* mapped = nullptr;
    vkMapMemory(device, mem, 0, faceBytes * 18, 0, &mapped);
    const uint16_t* h = static_cast<const uint16_t*>(mapped);
    auto half = [](uint16_t v) {
        const uint32_t sgn = (v >> 15) & 1u, e = (v >> 10) & 31u, f = v & 1023u;
        float r = e == 0 ? std::ldexp(static_cast<float>(f), -24) : e == 31 ? 65504.0f : std::ldexp(static_cast<float>(f | 1024u), static_cast<int>(e) - 25);
        return sgn ? -r : r;
    };
    // three rows (albedo, normal, emission), six faces across
    const uint32_t W = kProbeFace * 6, Hh = kProbeFace * 3;
    std::vector<uint8_t> img(static_cast<std::size_t>(W) * Hh * 3);
    for (uint32_t k = 0; k < 3; ++k)
        for (uint32_t f = 0; f < 6; ++f)
            for (uint32_t y = 0; y < kProbeFace; ++y)
                for (uint32_t x = 0; x < kProbeFace; ++x) {
                    const std::size_t src = ((k * 6 + f) * kProbeFace * kProbeFace + y * kProbeFace + x) * 4;
                    const std::size_t dst = ((k * kProbeFace + y) * W + f * kProbeFace + x) * 3;
                    for (int ch = 0; ch < 3; ++ch) {
                        float v = half(h[src + ch]);
                        if (k == 2) v = v * 50.0f;   // (emission is small in units)
                        img[dst + ch] = static_cast<uint8_t>(std::clamp(std::pow(std::max(v, 0.0f), 1.0f / 2.2f), 0.0f, 1.0f) * 255.0f);
                    }
                }
    vkUnmapMemory(device, mem);
    if (FILE* fp = std::fopen(path.c_str(), "wb")) {
        std::fprintf(fp, "P6\n%u %u\n255\n", W, Hh);
        std::fwrite(img.data(), 1, img.size(), fp);
        std::fclose(fp);
        LOG_INFO("[probes] probe %u's faces written to %s", probe, path.c_str());
    }
    vkFreeCommandBuffers(device, commandPool, 1, &cb);
    vkDestroyBuffer(device, buf, nullptr);
    vkFreeMemory(device, mem, nullptr);
}

bool VulkanRenderer::Impl::createAerialImages() {
    for (int k = 0; k < 2; ++k) {
        VkImageCreateInfo ii{};
        ii.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        ii.imageType = VK_IMAGE_TYPE_3D;
        ii.format = VK_FORMAT_R16G16B16A16_SFLOAT;
        ii.extent = {kAerialSize, kAerialSize, kAerialSize};
        ii.mipLevels = 1;
        ii.arrayLayers = 1;
        ii.samples = VK_SAMPLE_COUNT_1_BIT;
        ii.tiling = VK_IMAGE_TILING_OPTIMAL;
        ii.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        ii.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        if (vkCreateImage(device, &ii, nullptr, &aerialImage[k]) != VK_SUCCESS) return false;
        VkMemoryRequirements req;
        vkGetImageMemoryRequirements(device, aerialImage[k], &req);
        VkMemoryAllocateInfo ai{};
        ai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        ai.allocationSize = req.size;
        ai.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (vkAllocateMemory(device, &ai, nullptr, &aerialMemory[k]) != VK_SUCCESS) return false;
        vkBindImageMemory(device, aerialImage[k], aerialMemory[k], 0);
        VkImageViewCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image = aerialImage[k];
        vi.viewType = VK_IMAGE_VIEW_TYPE_3D;
        vi.format = ii.format;
        vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        if (vkCreateImageView(device, &vi, nullptr, &aerialView[k]) != VK_SUCCESS) return false;
    }
    return true;
}

bool VulkanRenderer::Impl::ensureAerialPipeline() {
    if (aerialPipe) return true;
    if (!aerialView[0] || !aerialView[1]) return false;
    VkDescriptorSetLayoutBinding b[4]{};
    for (int k = 0; k < 4; ++k) {
        b[k].binding = static_cast<uint32_t>(k);
        b[k].descriptorType = k < 2 ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        b[k].descriptorCount = 1;
        b[k].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = 4;
    li.pBindings = b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &aerialSetLayout) != VK_SUCCESS) return false;
    VkDescriptorPoolSize sz[2] = {{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 2}, {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2}};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = 1;
    pi.poolSizeCount = 2;
    pi.pPoolSizes = sz;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &aerialPool) != VK_SUCCESS) return false;
    VkDescriptorSetAllocateInfo a{};
    a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    a.descriptorPool = aerialPool;
    a.descriptorSetCount = 1;
    a.pSetLayouts = &aerialSetLayout;
    if (vkAllocateDescriptorSets(device, &a, &aerialSet) != VK_SUCCESS) return false;
    GpuTexture* tr = textures.get(skyTransTex);
    GpuTexture* ms = textures.get(skyMsTex);
    if (!tr || !ms) return false;
    VkDescriptorImageInfo img[4]{};
    img[0] = {VK_NULL_HANDLE, aerialView[0], VK_IMAGE_LAYOUT_GENERAL};
    img[1] = {VK_NULL_HANDLE, aerialView[1], VK_IMAGE_LAYOUT_GENERAL};
    img[2] = {brdfLutSampler, tr->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    img[3] = {brdfLutSampler, ms->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet w[4]{};
    for (int k = 0; k < 4; ++k) {
        w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[k].dstSet = aerialSet;
        w[k].dstBinding = static_cast<uint32_t>(k);
        w[k].descriptorCount = 1;
        w[k].descriptorType = b[k].descriptorType;
        w[k].pImageInfo = &img[k];
    }
    vkUpdateDescriptorSets(device, 4, w, 0, nullptr);
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 128};
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 1;
    pl.pSetLayouts = &aerialSetLayout;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &aerialLayout) != VK_SUCCESS) return false;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/aerial_volume.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = aerialLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &aerialPipe);
    vkDestroyShaderModule(device, mod, nullptr);
    if (r != VK_SUCCESS) { aerialPipe = VK_NULL_HANDLE; return false; }
    LOG_INFO("[vulkan] physical sky: aerial perspective volume ready");
    return true;
}

// The aerial volume for this frame's camera (ADR-0370), before the scene samples it
void VulkanRenderer::Impl::recordAerial(VkCommandBuffer cmd) {
    if (!skyPhysicalOn || !ensureAerialPipeline()) return;
    VkImageMemoryBarrier bars[2]{};
    for (int k = 0; k < 2; ++k) {
        bars[k].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        bars[k].srcAccessMask = aerialGeneral ? VK_ACCESS_SHADER_READ_BIT : 0;
        bars[k].dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        bars[k].oldLayout = aerialGeneral ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_UNDEFINED;
        bars[k].newLayout = VK_IMAGE_LAYOUT_GENERAL;
        bars[k].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        bars[k].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        bars[k].image = aerialImage[k];
        bars[k].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    }
    vkCmdPipelineBarrier(cmd, aerialGeneral ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT : VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 2, bars);
    aerialGeneral = true;
    const PhysicalSkyFrame& f = skyFrame;
    struct Push { float planet[4], rayleigh[4], mie[4], sun[4], ozone[4], right[4], up[4], fwd[4]; } p{};
    p.planet[0] = f.groundRadius; p.planet[1] = f.topRadius; p.planet[2] = f.cameraHeight; p.planet[3] = f.mieG;
    p.rayleigh[0] = static_cast<float>(f.rayleigh.x); p.rayleigh[1] = static_cast<float>(f.rayleigh.y);
    p.rayleigh[2] = static_cast<float>(f.rayleigh.z); p.rayleigh[3] = f.rayleighHeight;
    p.mie[0] = f.mieScatter; p.mie[1] = f.mieExtinction; p.mie[2] = f.mieHeight; p.mie[3] = kAerialFar;
    p.sun[0] = static_cast<float>(f.lightDir.x); p.sun[1] = static_cast<float>(f.lightDir.y);
    p.sun[2] = static_cast<float>(f.lightDir.z); p.sun[3] = f.lightTop;
    p.ozone[0] = static_cast<float>(f.ozone.x); p.ozone[1] = static_cast<float>(f.ozone.y); p.ozone[2] = static_cast<float>(f.ozone.z);
    p.ozone[3] = cpuGlobals.skyPhysical5[2];   // (the air's density scale, RT_AERIAL)
    const float tanX = camTanHalfY * camAspect;
    for (int c = 0; c < 3; ++c) {   // the view's rows: x right, y up, z back (it looks down -Z)
        p.right[c] = static_cast<float>(camView.m[0][c]) * tanX;
        p.up[c] = static_cast<float>(camView.m[1][c]) * camTanHalfY;
        p.fwd[c] = -static_cast<float>(camView.m[2][c]);
    }
    static_assert(sizeof(Push) == 128, "aerial_volume.comp's push constants");
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, aerialPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, aerialLayout, 0, 1, &aerialSet, 0, nullptr);
    vkCmdPushConstants(cmd, aerialLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(p), &p);
    vkCmdDispatch(cmd, (kAerialSize + 7) / 8, (kAerialSize + 7) / 8, 1);
    for (int k = 0; k < 2; ++k) {
        bars[k].srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        bars[k].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        bars[k].oldLayout = VK_IMAGE_LAYOUT_GENERAL;
    }
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0,
                         nullptr, 2, bars);
}

// The sky view's image and the compute pipeline that fills it, made once the tables have come
bool VulkanRenderer::Impl::ensureSkyView() {
    if (skyPipe) return true;
    if (!createColorTarget(192, 108, VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           skyViewImage, skyViewMemory, skyViewView))
        return false;
    VkDescriptorSetLayoutBinding b[3]{};
    b[0].binding = 0; b[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE; b[0].descriptorCount = 1;
    b[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    for (int k = 1; k < 3; ++k) {
        b[k].binding = static_cast<uint32_t>(k);
        b[k].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        b[k].descriptorCount = 1;
        b[k].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = 3;
    li.pBindings = b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &skySetLayout) != VK_SUCCESS) return false;
    VkDescriptorPoolSize sz[2] = {{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1}, {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2}};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = 1;
    pi.poolSizeCount = 2;
    pi.pPoolSizes = sz;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &skyPool) != VK_SUCCESS) return false;
    VkDescriptorSetAllocateInfo a{};
    a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    a.descriptorPool = skyPool;
    a.descriptorSetCount = 1;
    a.pSetLayouts = &skySetLayout;
    if (vkAllocateDescriptorSets(device, &a, &skySet) != VK_SUCCESS) return false;
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 112};
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 1;
    pl.pSetLayouts = &skySetLayout;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &skyLayout) != VK_SUCCESS) return false;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/sky_view.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = skyLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &skyPipe);
    vkDestroyShaderModule(device, mod, nullptr);
    if (r != VK_SUCCESS) { skyPipe = VK_NULL_HANDLE; return false; }
    LOG_INFO("[vulkan] physical sky: sky-view pipeline ready");
    return true;
}

// The sky view for this frame (ADR-0367), before any pass samples it
void VulkanRenderer::Impl::recordSkyView(VkCommandBuffer cmd) {
    if (!skyPhysicalOn || !skyPipe || !skySet) return;
    VkImageMemoryBarrier toWrite{};
    toWrite.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    toWrite.srcAccessMask = skyViewGeneral ? VK_ACCESS_SHADER_READ_BIT : 0;
    toWrite.dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    toWrite.oldLayout = skyViewGeneral ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_UNDEFINED;
    toWrite.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    toWrite.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toWrite.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toWrite.image = skyViewImage;
    toWrite.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    vkCmdPipelineBarrier(cmd, skyViewGeneral ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT : VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &toWrite);
    const PhysicalSkyFrame& f = skyFrame;
    struct Push { float planet[4], rayleigh[4], mie[4], sun[4], moon[4], ground[4], ozone[4]; } p{};
    p.planet[0] = f.groundRadius; p.planet[1] = f.topRadius; p.planet[2] = f.cameraHeight; p.planet[3] = f.mieG;
    p.rayleigh[0] = static_cast<float>(f.rayleigh.x); p.rayleigh[1] = static_cast<float>(f.rayleigh.y);
    p.rayleigh[2] = static_cast<float>(f.rayleigh.z); p.rayleigh[3] = f.rayleighHeight;
    p.mie[0] = f.mieScatter; p.mie[1] = f.mieExtinction; p.mie[2] = f.mieHeight;
    p.sun[0] = static_cast<float>(f.lightDir.x); p.sun[1] = static_cast<float>(f.lightDir.y);
    p.sun[2] = static_cast<float>(f.lightDir.z); p.sun[3] = f.lightTop;
    p.moon[0] = static_cast<float>(f.otherDir.x); p.moon[1] = static_cast<float>(f.otherDir.y);
    p.moon[2] = static_cast<float>(f.otherDir.z); p.moon[3] = f.otherTop;
    p.ground[0] = static_cast<float>(f.groundAlbedo.x); p.ground[1] = static_cast<float>(f.groundAlbedo.y);
    p.ground[2] = static_cast<float>(f.groundAlbedo.z);
    p.ozone[0] = static_cast<float>(f.ozone.x); p.ozone[1] = static_cast<float>(f.ozone.y); p.ozone[2] = static_cast<float>(f.ozone.z);
    static_assert(sizeof(Push) == 112, "sky_view.comp's push constants");
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, skyPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, skyLayout, 0, 1, &skySet, 0, nullptr);
    vkCmdPushConstants(cmd, skyLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(p), &p);
    vkCmdDispatch(cmd, (192 + 7) / 8, (108 + 7) / 8, 1);
    VkImageMemoryBarrier toRead = toWrite;
    toRead.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    toRead.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    toRead.oldLayout = VK_IMAGE_LAYOUT_GENERAL;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0,
                         nullptr, 1, &toRead);
    if (!skyViewGeneral) {   // (the first frame: the sets now point at it, for the frames after; this one's are bound)
        skyViewGeneral = true;
        pendingSkyDescriptors = true;
    }
}

bool VulkanRenderer::Impl::ensureLumPipeline() {
    if (lumPipe) return true;
    if (lumFailed) return false;
    lumFailed = true;
    VkDescriptorSetLayoutBinding b[2]{};
    b[0].binding = 0; b[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; b[0].descriptorCount = 1;
    b[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    b[1].binding = 1; b[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER; b[1].descriptorCount = 1;
    b[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = 2;
    li.pBindings = b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &lumSetLayout) != VK_SUCCESS) return false;
    VkDescriptorPoolSize sz[2] = {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1}, {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1}};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = 1;
    pi.poolSizeCount = 2;
    pi.pPoolSizes = sz;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &lumPool) != VK_SUCCESS) return false;
    VkDescriptorSetAllocateInfo a{};
    a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    a.descriptorPool = lumPool;
    a.descriptorSetCount = 1;
    a.pSetLayouts = &lumSetLayout;
    if (vkAllocateDescriptorSets(device, &a, &lumSet) != VK_SUCCESS) return false;
    if (!createBuffer(64 * sizeof(uint32_t), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                                                 VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                      VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, lumBuf, lumMem))
        return false;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (!createBuffer(64 * sizeof(uint32_t), VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, lumRead[i], lumReadMem[i]))
            return false;
        vkMapMemory(device, lumReadMem[i], 0, 64 * sizeof(uint32_t), 0, &lumReadMapped[i]);
    }
    VkDescriptorBufferInfo bi{lumBuf, 0, VK_WHOLE_SIZE};
    VkWriteDescriptorSet w{};
    w.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    w.dstSet = lumSet;
    w.dstBinding = 1;
    w.descriptorCount = 1;
    w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w.pBufferInfo = &bi;
    vkUpdateDescriptorSets(device, 1, &w, 0, nullptr);
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 32};
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 1;
    pl.pSetLayouts = &lumSetLayout;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &lumLayout) != VK_SUCCESS) return false;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/lum_histogram.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = lumLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &lumPipe);
    vkDestroyShaderModule(device, mod, nullptr);
    if (r != VK_SUCCESS) { lumPipe = VK_NULL_HANDLE; return false; }
    lumFailed = false;
    return true;
}

// The histogram of this frame's scene (after the clouds, before the post), copied out for this slot's next turn
void VulkanRenderer::Impl::recordLumHistogram(VkCommandBuffer cmd) {
    lumPre[currentFrame] = 0.0f;
    // (only the physical sky's exposure reads it: DayNightSystem::applyPhysicalSky; and not in a debug view, whose
    // picture is not the scene -- the exposure holds where it was, so a pre-exposed view reads steady and the scene
    // comes back at its own exposure, not one adapted to the debug colours)
    if (debugViewFrame != 0 || !skyPhysicalOn || !postView || !ensureLumPipeline()) return;
    if (lumBoundHdr != postView) {   // (the swapchain's HDR target is new: point the set at it; ADR-0664: the post image)
        VkDescriptorImageInfo img{brdfLutSampler, postView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkWriteDescriptorSet w{};
        w.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w.dstSet = lumSet;
        w.dstBinding = 0;
        w.descriptorCount = 1;
        w.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        w.pImageInfo = &img;
        vkDeviceWaitIdle(device);   // (the set may be in a frame still in flight)
        vkUpdateDescriptorSets(device, 1, &w, 0, nullptr);
        lumBoundHdr = postView;
    }
    vkCmdFillBuffer(cmd, lumBuf, 0, VK_WHOLE_SIZE, 0u);
    VkMemoryBarrier toCompute{};
    toCompute.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toCompute.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    toCompute.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 1, &toCompute, 0, nullptr, 0, nullptr);
    const int stride = 4;
    struct Push { float range[4]; int32_t size[4]; } p{};
    p.range[0] = kLumLog2Min;
    p.range[1] = 64.0f / kLumLog2Range;
    p.size[0] = static_cast<int32_t>(swapchainExtent.width);
    p.size[1] = static_cast<int32_t>(swapchainExtent.height);
    p.size[2] = stride;
    p.size[3] = static_cast<int32_t>(std::lround(std::clamp(meterCentreFrame, 0.0f, 15.0f) * 16.0f));   // (centre weight x16, ADR-0643)
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, lumPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, lumLayout, 0, 1, &lumSet, 0, nullptr);
    vkCmdPushConstants(cmd, lumLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(p), &p);
    const uint32_t gx = (swapchainExtent.width / stride + 15) / 16, gy = (swapchainExtent.height / stride + 15) / 16;
    vkCmdDispatch(cmd, gx, gy, 1);
    VkMemoryBarrier toCopy{};
    toCopy.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toCopy.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    toCopy.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &toCopy, 0, nullptr, 0, nullptr);
    VkBufferCopy cp{0, 0, 64 * sizeof(uint32_t)};
    vkCmdCopyBuffer(cmd, lumBuf, lumRead[currentFrame], 1, &cp);
    VkMemoryBarrier toHost{};
    toHost.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toHost.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    toHost.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &toHost, 0, nullptr, 0, nullptr);
    lumPre[currentFrame] = std::max(preExposure(), 1e-30f);
}

// This slot's last histogram (its fence has passed): the mean log2 luminance between the 35th and the 95th
// percentiles (the dark half of a night street and the lamps themselves left out), back in scene units
void VulkanRenderer::Impl::readLumHistogram() {
    if (lumPre[currentFrame] <= 0.0f || !lumReadMapped[currentFrame]) return;
    const uint32_t* bins = static_cast<const uint32_t*>(lumReadMapped[currentFrame]);
    uint64_t total = 0;
    for (int i = 0; i < 64; ++i) total += bins[i];
    if (total == 0) return;
    const double lo = static_cast<double>(meterLowFrame) * static_cast<double>(total), hi = static_cast<double>(meterHighFrame) * static_cast<double>(total);
    double seen = 0, sum = 0, weight = 0;
    for (int i = 0; i < 64; ++i) {
        const double n = bins[i];
        const double a = std::max(seen, lo), b = std::min(seen + n, hi);
        if (b > a) {
            const double centre = kLumLog2Min + (i + 0.5) * (kLumLog2Range / 64.0);
            sum += centre * (b - a);
            weight += b - a;
        }
        seen += n;
    }
    if (weight <= 0) return;
    lumLog2 = static_cast<float>(sum / weight - std::log2(static_cast<double>(lumPre[currentFrame])));
    // the highlights: the bin the 97th percentile falls in
    seen = 0;
    for (int i = 0; i < 64; ++i) {
        seen += bins[i];
        if (seen >= 0.97 * static_cast<double>(total)) {
            lumHighLog2 = static_cast<float>(kLumLog2Min + (i + 0.5) * (kLumLog2Range / 64.0) -
                                             std::log2(static_cast<double>(lumPre[currentFrame])));
            break;
        }
    }
    lumValid = true;
}

void VulkanRenderer::Impl::updateGlobalHorizonDescriptor() {
    VkImageView view = horizonView ? horizonView : defaultTexture.view;
    if (!view) return;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        VkDescriptorImageInfo img{};
        img.sampler = brdfLutSampler;
        img.imageView = view;
        img.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkWriteDescriptorSet write{};
        write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        write.dstSet = descriptorSets[i];
        write.dstBinding = 4;
        write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        write.descriptorCount = 1;
        write.pImageInfo = &img;
        vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    }
}

bool VulkanRenderer::Impl::createBrdfLut() {
    const uint32_t SIZE = 256;
    const VkFormat fmt = VK_FORMAT_R16G16_SFLOAT;
    if (!createColorTarget(SIZE, SIZE, fmt,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           brdfLutImage, brdfLutMemory, brdfLutView))
        return false;

    VkSamplerCreateInfo ss{};
    ss.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    ss.magFilter = VK_FILTER_LINEAR;
    ss.minFilter = VK_FILTER_LINEAR;
    ss.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    ss.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    ss.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    ss.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    if (vkCreateSampler(device, &ss, nullptr, &brdfLutSampler) != VK_SUCCESS) return false;

    // One-time bake: a fullscreen pass integrating the split-sum BRDF (no inputs).
    VkAttachmentDescription color{};
    color.format = fmt;
    color.samples = VK_SAMPLE_COUNT_1_BIT;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    color.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &ref;
    VkRenderPassCreateInfo rpci{};
    rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    rpci.attachmentCount = 1;
    rpci.pAttachments = &color;
    rpci.subpassCount = 1;
    rpci.pSubpasses = &subpass;
    VkRenderPass rp = VK_NULL_HANDLE;
    if (vkCreateRenderPass(device, &rpci, nullptr, &rp) != VK_SUCCESS) return false;

    VkFramebufferCreateInfo fbci{};
    fbci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fbci.renderPass = rp;
    fbci.attachmentCount = 1;
    fbci.pAttachments = &brdfLutView;
    fbci.width = SIZE;
    fbci.height = SIZE;
    fbci.layers = 1;
    VkFramebuffer fb = VK_NULL_HANDLE;
    if (vkCreateFramebuffer(device, &fbci, nullptr, &fb) != VK_SUCCESS) return false;

    VkPipelineLayoutCreateInfo plci{};
    plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;   // no sets, no push
    VkPipelineLayout pl = VK_NULL_HANDLE;
    if (vkCreatePipelineLayout(device, &plci, nullptr, &pl) != VK_SUCCESS) return false;

    VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/composite.vert.spv");
    VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/brdf_lut.frag.spv");
    if (!vert || !frag) return false;
    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vert;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = frag;
    stages[1].pName = "main";
    VkPipelineVertexInputStateCreateInfo vi{};
    vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    VkPipelineInputAssemblyStateCreateInfo ia{};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkViewport vpr{0, 0, float(SIZE), float(SIZE), 0.0f, 1.0f};
    VkRect2D sc{{0, 0}, {SIZE, SIZE}};
    VkPipelineViewportStateCreateInfo vp{};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.pViewports = &vpr;
    vp.scissorCount = 1;
    vp.pScissors = &sc;
    VkPipelineRasterizationStateCreateInfo raster{};
    raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
    raster.lineWidth = 1.0f;
    VkPipelineMultisampleStateCreateInfo ms{};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo ds{};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    VkPipelineColorBlendAttachmentState ba{};
    ba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT;
    VkPipelineColorBlendStateCreateInfo blend{};
    blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blend.attachmentCount = 1;
    blend.pAttachments = &ba;
    VkGraphicsPipelineCreateInfo gpi{};
    gpi.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    gpi.stageCount = 2;
    gpi.pStages = stages;
    gpi.pVertexInputState = &vi;
    gpi.pInputAssemblyState = &ia;
    gpi.pViewportState = &vp;
    gpi.pRasterizationState = &raster;
    gpi.pMultisampleState = &ms;
    gpi.pDepthStencilState = &ds;
    gpi.pColorBlendState = &blend;
    gpi.layout = pl;
    gpi.renderPass = rp;
    VkPipeline pipe = VK_NULL_HANDLE;
    VkResult pr = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &gpi, nullptr, &pipe);
    vkDestroyShaderModule(device, vert, nullptr);
    vkDestroyShaderModule(device, frag, nullptr);
    if (pr != VK_SUCCESS) { LOG_ERROR("[vulkan] BRDF LUT pipeline creation failed"); return false; }

    VkCommandBufferAllocateInfo cba{};
    cba.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cba.commandPool = commandPool;
    cba.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cba.commandBufferCount = 1;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    vkAllocateCommandBuffers(device, &cba, &cmd);
    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &begin);
    VkRenderPassBeginInfo rpb{};
    rpb.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rpb.renderPass = rp;
    rpb.framebuffer = fb;
    rpb.renderArea.extent = {SIZE, SIZE};
    vkCmdBeginRenderPass(cmd, &rpb, VK_SUBPASS_CONTENTS_INLINE);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
    vkCmdDraw(cmd, 3, 1, 0, 0);
    vkCmdEndRenderPass(cmd);
    vkEndCommandBuffer(cmd);
    VkSubmitInfo submit{};
    submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &cmd;
    vkQueueSubmit(graphicsQueue, 1, &submit, VK_NULL_HANDLE);
    vkQueueWaitIdle(graphicsQueue);
    vkFreeCommandBuffers(device, commandPool, 1, &cmd);

    vkDestroyPipeline(device, pipe, nullptr);
    vkDestroyPipelineLayout(device, pl, nullptr);
    vkDestroyFramebuffer(device, fb, nullptr);
    vkDestroyRenderPass(device, rp, nullptr);
    return true;
}

VkShaderModule VulkanRenderer::Impl::loadShaderModule(const std::string& path) {
    std::vector<char> code = readFile(path);
    if (code.empty()) {
        LOG_ERROR("[vulkan] could not read SPIR-V: %s", path.c_str());
        return VK_NULL_HANDLE;
    }
    VkShaderModuleCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    info.codeSize = code.size();
    info.pCode = reinterpret_cast<const uint32_t*>(code.data());
    VkShaderModule module = VK_NULL_HANDLE;
    if (vkCreateShaderModule(device, &info, nullptr, &module) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreateShaderModule failed: %s", path.c_str());
        return VK_NULL_HANDLE;
    }
    return module;
}

bool VulkanRenderer::Impl::createPipeline() {
    VkPushConstantRange pushRange{};
    pushRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    pushRange.offset = 0;
    pushRange.size = sizeof(MeshPush);

    std::array<VkDescriptorSetLayout, 2> setLayouts{descriptorSetLayout, materialSetLayout};
    VkPipelineLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    layoutInfo.setLayoutCount = static_cast<uint32_t>(setLayouts.size());
    layoutInfo.pSetLayouts = setLayouts.data();
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &pushRange;
    if (vkCreatePipelineLayout(device, &layoutInfo, nullptr, &pipelineLayout) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreatePipelineLayout failed");
        return false;
    }

    VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh.vert.spv");
    VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh.frag.spv");
    if (!vert || !frag) return false;

    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vert;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = frag;
    stages[1].pName = "main";

    VkVertexInputBindingDescription binding{};
    binding.binding = 0;
    binding.stride = sizeof(GpuVertex);
    binding.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;

    std::array<VkVertexInputAttributeDescription, 5> attrs{};
    attrs[0] = {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(GpuVertex, position)};
    attrs[1] = {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(GpuVertex, normal)};
    attrs[2] = {2, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(GpuVertex, tangent)};
    attrs[3] = {3, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(GpuVertex, texcoord)};
    attrs[4] = {4, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(GpuVertex, color)};

    // Terrain's input: the mesh alone (terrain.vert ignores the model, its nodes are world-space).
    VkPipelineVertexInputStateCreateInfo vertexInputTerrain{};
    vertexInputTerrain.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    vertexInputTerrain.vertexBindingDescriptionCount = 1;
    vertexInputTerrain.pVertexBindingDescriptions = &binding;
    vertexInputTerrain.vertexAttributeDescriptionCount = static_cast<uint32_t>(attrs.size());
    vertexInputTerrain.pVertexAttributeDescriptions = attrs.data();

    // Every other mesh pipeline also reads its MODEL MATRIX per instance (ADR-0097): binding 1,
    // one mat4 (locations 5-8, a column each) per instance from the frame's instance buffer.
    const VkVertexInputBindingDescription instanceBinding{1, 16 * sizeof(float), VK_VERTEX_INPUT_RATE_INSTANCE};
    std::array<VkVertexInputBindingDescription, 2> bindings{binding, instanceBinding};
    std::array<VkVertexInputAttributeDescription, 9> attrsInst{};
    for (int k = 0; k < 5; ++k) attrsInst[k] = attrs[k];
    for (uint32_t c = 0; c < 4; ++c) attrsInst[5 + c] = {5 + c, 1, VK_FORMAT_R32G32B32A32_SFLOAT, c * 4 * static_cast<uint32_t>(sizeof(float))};
    VkPipelineVertexInputStateCreateInfo vertexInput{};
    vertexInput.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    vertexInput.vertexBindingDescriptionCount = static_cast<uint32_t>(bindings.size());
    vertexInput.pVertexBindingDescriptions = bindings.data();
    vertexInput.vertexAttributeDescriptionCount = static_cast<uint32_t>(attrsInst.size());
    vertexInput.pVertexAttributeDescriptions = attrsInst.data();

    // The standard (packed) vertex: same locations, narrower formats; mesh.vert decodes them
    // when its kPackedVertex specialisation constant is on (ADR-0096).
    VkVertexInputBindingDescription bindingPacked{0, sizeof(GpuVertexPacked), VK_VERTEX_INPUT_RATE_VERTEX};
    std::array<VkVertexInputAttributeDescription, 9> attrsPacked{};
    attrsPacked[0] = {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(GpuVertexPacked, position)};
    attrsPacked[1] = {1, 0, VK_FORMAT_R16G16_SNORM, offsetof(GpuVertexPacked, normal)};
    attrsPacked[2] = {2, 0, VK_FORMAT_R16G16_SNORM, offsetof(GpuVertexPacked, tangent)};
    attrsPacked[3] = {3, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(GpuVertexPacked, texcoord)};
    attrsPacked[4] = {4, 0, VK_FORMAT_R8G8B8A8_UNORM, offsetof(GpuVertexPacked, color)};
    for (int c = 5; c < 9; ++c) attrsPacked[c] = attrsInst[c];
    std::array<VkVertexInputBindingDescription, 2> bindingsPacked{bindingPacked, instanceBinding};
    VkPipelineVertexInputStateCreateInfo vertexInputPacked = vertexInput;
    vertexInputPacked.pVertexBindingDescriptions = bindingsPacked.data();
    vertexInputPacked.pVertexAttributeDescriptions = attrsPacked.data();
    const VkSpecializationMapEntry packedEntry{0, 0, sizeof(VkBool32)};
    const VkBool32 packedOn = VK_TRUE;
    VkSpecializationInfo packedSpec{1, &packedEntry, sizeof(VkBool32), &packedOn};

    VkPipelineInputAssemblyStateCreateInfo inputAssembly{};
    inputAssembly.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    inputAssembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

    VkPipelineViewportStateCreateInfo viewportState{};
    viewportState.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    viewportState.viewportCount = 1;
    viewportState.scissorCount = 1;

    VkPipelineRasterizationStateCreateInfo raster{};
    raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    // Phase 2 (2026-08-23, verified on device via the facing debug view): the
    // default is BACK-face culling, matching the Metal scene pass; batches whose
    // material carries FLAG_TWO_SIDED draw both faces through the unculled
    // two-sided variant, mirroring Metal's per-batch setCullMode in issuePass.
    // Rendering everything two-sided was not just perf debt — coplanar front/
    // back geometry (the flat-facade middle LOD, thin vehicle shells) self-
    // z-fights when both faces rasterize, dissolving view-dependently at
    // distance on the metro-scale levels. Metal never saw it because it culls.
    // API 1.0, so a second pipeline (not VK_DYNAMIC_STATE_CULL_MODE, core 1.3)
    // — consistent with the existing opaque/transparent/terrain/wire variants.
    raster.cullMode = VK_CULL_MODE_NONE;   // this base pipeline = two-sided
    raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
    raster.lineWidth = 1.0f;

    VkPipelineMultisampleStateCreateInfo multisample{};
    multisample.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

    VkPipelineDepthStencilStateCreateInfo depthStencil{};
    depthStencil.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    depthStencil.depthTestEnable = VK_TRUE;
    depthStencil.depthWriteEnable = VK_TRUE;
    depthStencil.depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;   // reverse-Z (near=1, far=0)

    // Two attachments (HDR color + world-normal G-buffer), both opaque writes.
    VkPipelineColorBlendAttachmentState blendAttachment{};
    blendAttachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                     VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    blendAttachment.blendEnable = VK_FALSE;
    std::array<VkPipelineColorBlendAttachmentState, 2> blendAttachments{blendAttachment, blendAttachment};
    VkPipelineColorBlendStateCreateInfo blend{};
    blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blend.attachmentCount = static_cast<uint32_t>(blendAttachments.size());
    blend.pAttachments = blendAttachments.data();

    std::array<VkDynamicState, 2> dynamics{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{};
    dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamic.dynamicStateCount = static_cast<uint32_t>(dynamics.size());
    dynamic.pDynamicStates = dynamics.data();

    VkGraphicsPipelineCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    info.stageCount = 2;
    info.pStages = stages;
    info.pVertexInputState = &vertexInput;
    info.pInputAssemblyState = &inputAssembly;
    info.pViewportState = &viewportState;
    info.pRasterizationState = &raster;
    info.pMultisampleState = &multisample;
    info.pDepthStencilState = &depthStencil;
    info.pColorBlendState = &blend;
    info.pDynamicState = &dynamic;
    info.layout = pipelineLayout;
    info.renderPass = renderPass;
    info.subpass = 0;

    // THE MOTION (ADR-0662): the depth prepass's vertex stage also works out where each vertex was last frame
    // (mesh.vert's kMotion, constant 1); every other pipeline leaves it off
    const VkSpecializationMapEntry motionEntries[2] = {{0, 0, sizeof(VkBool32)}, {1, sizeof(VkBool32), sizeof(VkBool32)}};
    const VkBool32 motionFullOn[2] = {VK_FALSE, VK_TRUE};
    const VkBool32 motionPackedOn[2] = {VK_TRUE, VK_TRUE};
    VkSpecializationInfo motionFullSpec{2, motionEntries, sizeof(motionFullOn), motionFullOn};
    VkSpecializationInfo motionPackedSpec{2, motionEntries, sizeof(motionPackedOn), motionPackedOn};
    bool motionTwin = false;
    // THE PREPASSED SURFACES (ADR-0667): the scene pass over what the prepass drew (depth-equal) is mesh.frag with its
    // kPrepassed constant (fragment constant 0) on -- its pixels are exactly the prepass's, so it may read what was
    // worked out from them before it ran (the lamps' shadow mask)
    const VkSpecializationMapEntry prepassedEntry{0, 0, sizeof(VkBool32)};
    const VkBool32 prepassedOn = VK_TRUE;
    const VkSpecializationInfo prepassedSpec{1, &prepassedEntry, sizeof(VkBool32), &prepassedOn};
    // One pipeline and its standard-vertex twin, from the state as it stands (packed == null: none).
    auto createTwin = [&](VkPipeline* full, VkPipeline* packed) {
        stages[0].pSpecializationInfo = motionTwin ? &motionFullSpec : nullptr;
        VkResult r = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, full);
        stages[0].pSpecializationInfo = nullptr;
        if (r != VK_SUCCESS || !packed) return r;
        info.pVertexInputState = &vertexInputPacked;
        stages[0].pSpecializationInfo = motionTwin ? &motionPackedSpec : &packedSpec;
        r = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, packed);
        info.pVertexInputState = &vertexInput;
        stages[0].pSpecializationInfo = nullptr;
        return r;
    };

    VkResult result = createTwin(&meshPipeline, &meshPipelinePacked);
    // Back-face-culled variant — the default path for opaque batches (see the
    // cull-mode comment above). Same state but cullMode; created while the
    // shader modules are still alive.
    raster.cullMode = VK_CULL_MODE_BACK_BIT;
    VkResult resultCulled = createTwin(&meshPipelineCulled, &meshPipelineCulledPacked);
    // THE DEPTH PREPASS (ADR-0651): its pipelines (mesh.frag with DEPTH_PREPASS into the prepass's one colour target,
    // depth written as the scene pass writes it), and the scene pass's over what it drew -- depth-EQUAL, no write, so
    // each pixel there is shaded once. Culled and two-sided, each with its standard-vertex twin.
    {
        depthStencil.depthWriteEnable = VK_FALSE;
        depthStencil.depthCompareOp = VK_COMPARE_OP_EQUAL;
        stages[1].pSpecializationInfo = &prepassedSpec;
        bool ok = createTwin(&meshEqCulled, &meshEqCulledPacked) == VK_SUCCESS;
        raster.cullMode = VK_CULL_MODE_NONE;
        ok = ok && createTwin(&meshEqTwoSided, &meshEqTwoSidedPacked) == VK_SUCCESS;
        stages[1].pSpecializationInfo = nullptr;
        depthStencil.depthWriteEnable = VK_TRUE;
        depthStencil.depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;
        VkShaderModule pfrag = ok ? loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_prepass.frag.spv") : VK_NULL_HANDLE;
        if (pfrag) {
            stages[1].module = pfrag;
            info.renderPass = prepassRenderPass;
            blend.attachmentCount = static_cast<uint32_t>(blendAttachments.size());   // (the normal target, the motion)
            blend.pAttachments = blendAttachments.data();
            raster.cullMode = VK_CULL_MODE_BACK_BIT;
            motionTwin = true;
            ok = createTwin(&prepassCulled, &prepassCulledPacked) == VK_SUCCESS;
            raster.cullMode = VK_CULL_MODE_NONE;
            ok = ok && createTwin(&prepassTwoSided, &prepassTwoSidedPacked) == VK_SUCCESS;
            motionTwin = false;
            stages[1].module = frag;
            info.renderPass = renderPass;
            blend.attachmentCount = static_cast<uint32_t>(blendAttachments.size());
            blend.pAttachments = blendAttachments.data();
            vkDestroyShaderModule(device, pfrag, nullptr);
        }
        prepassReady = ok && pfrag;
        if (!prepassReady) LOG_WARN("[vulkan] the depth prepass's pipelines failed: no prepass, no ambient occlusion");
        raster.cullMode = VK_CULL_MODE_BACK_BIT;
    }
    // THE PROBE CAPTURE'S PIPELINES (ADR-0372): the same state into the probe's three targets, mesh.frag compiled with
    // PROBE_CAPTURE; culled and two-sided, each with its standard-vertex twin
    if (!probeRenderPass && !createProbeTargets()) LOG_WARN("[vulkan] reflection probes: the capture targets failed");
    if (probeRenderPass) {
        VkShaderModule pfrag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_probe.frag.spv");
        if (pfrag) {
            stages[1].module = pfrag;
            info.renderPass = probeRenderPass;
            std::array<VkPipelineColorBlendAttachmentState, 3> pb{blendAttachment, blendAttachment, blendAttachment};
            blend.attachmentCount = 3;
            blend.pAttachments = pb.data();
            if (createTwin(&probeCulled, &probeCulledPacked) != VK_SUCCESS) probeCulled = VK_NULL_HANDLE;
            raster.cullMode = VK_CULL_MODE_NONE;
            if (createTwin(&probeTwoSided, &probeTwoSidedPacked) != VK_SUCCESS) probeTwoSided = VK_NULL_HANDLE;
            stages[1].module = frag;
            info.renderPass = renderPass;
            blend.attachmentCount = static_cast<uint32_t>(blendAttachments.size());
            blend.pAttachments = blendAttachments.data();
            vkDestroyShaderModule(device, pfrag, nullptr);
        }
    }
    raster.cullMode = VK_CULL_MODE_NONE;   // wire + transparent stay two-sided
    vkDestroyShaderModule(device, vert, nullptr);
    vkDestroyShaderModule(device, frag, nullptr);
    if (result != VK_SUCCESS || resultCulled != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkCreateGraphicsPipelines failed");
        return false;
    }

    // Wireframe variant (Renderer::wireframe debug view): same layout/state as the
    // mesh pipeline but LINE polygon mode and a flat-color fragment shader. Used
    // for both wireframe-only (mode 1, drawn in place of the fills) and overlay
    // (mode 2, re-drawn on top — LESS_OR_EQUAL + depth write lets coincident edges
    // pass). Needs the fillModeNonSolid device feature (enabled above).
    VkShaderModule wvert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh.vert.spv");
    VkShaderModule wfrag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_wire.frag.spv");
    if (!wvert || !wfrag) return false;
    stages[0].module = wvert;
    stages[1].module = wfrag;
    raster.polygonMode = VK_POLYGON_MODE_LINE;
    VkResult wresult = createTwin(&wirePipeline, &wirePipelinePacked);
    vkDestroyShaderModule(device, wvert, nullptr);
    vkDestroyShaderModule(device, wfrag, nullptr);
    if (wresult != VK_SUCCESS) {
        LOG_ERROR("[vulkan] wireframe pipeline creation failed");
        return false;
    }

    // Transparent variant (material opacity < 1): the same mesh shaders, but alpha
    // blend onto the HDR attachment, no depth write, and mask the normal G-buffer
    // (attachment 1) so SSAO/SSR keep the opaque surface seen through the glass.
    // Needs independentBlend (already enabled). Drawn back-to-front after opaque.
    VkShaderModule tvert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh.vert.spv");
    VkShaderModule tfrag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh.frag.spv");
    if (!tvert || !tfrag) return false;
    stages[0].module = tvert;
    stages[1].module = tfrag;
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    depthStencil.depthWriteEnable = VK_FALSE;
    blendAttachments[0].blendEnable = VK_TRUE;
    // PREMULTIPLIED (mesh.frag writes colour * alpha): glass ADDS its reflection over what it lets through, which
    // a straight alpha blend cannot say without a pane colour of its own greying the view
    blendAttachments[0].srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
    blendAttachments[0].dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    blendAttachments[0].colorBlendOp = VK_BLEND_OP_ADD;
    // THE REACTIVE MASK (ADR-0663), in the HDR image's alpha: the opaque scene and the sky write 1, and each layer of
    // glass, rain, particles over it multiplies it by (1 - its alpha), so 1 - alpha is how much of the pixel is
    // something the history cannot follow (taa.frag takes more of the new frame there)
    blendAttachments[0].srcAlphaBlendFactor = VK_BLEND_FACTOR_ZERO;
    blendAttachments[0].dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    blendAttachments[0].alphaBlendOp = VK_BLEND_OP_ADD;
    blendAttachments[1].colorWriteMask = 0;   // don't write the normal G-buffer
    VkResult tresult = createTwin(&transparentPipeline, &transparentPipelinePacked);
    if (tresult == VK_SUCCESS) {   // the water twin: depth + normals written
        depthStencil.depthWriteEnable = VK_TRUE;
        blendAttachments[1].colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                             VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        // (water marks the mask by a fixed share, not its alpha: its waves move with no motion of their own, and a
        //  near-opaque sea would otherwise lose all its history and shimmer)
        blendAttachments[0].dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_CONSTANT_ALPHA;
        blend.blendConstants[3] = 0.35f;
        tresult = createTwin(&waterPipeline, &waterPipelinePacked);
        blendAttachments[0].dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        blend.blendConstants[3] = 0.0f;
        depthStencil.depthWriteEnable = VK_FALSE;
        blendAttachments[1].colorWriteMask = 0;
    }
    // THE GLASS PRE-PASS (ADR-0649): the same panes, two-sided, no depth write, into the glass targets unblended (drawn
    // back to front as the transparent pass is, the nearest pane is the one kept); mesh.frag with GLASS_GBUF
    if (tresult == VK_SUCCESS && rayQuery && ensureGlassRenderPass()) {
        if (VkShaderModule gfrag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_glass.frag.spv")) {
            VkPipelineColorBlendAttachmentState plain{};
            plain.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
            const std::array<VkPipelineColorBlendAttachmentState, 2> gb{plain, plain};
            const VkPipelineColorBlendAttachmentState* was = blend.pAttachments;
            blend.pAttachments = gb.data();
            stages[1].module = gfrag;
            info.renderPass = glassRenderPass;
            if (createTwin(&glassPipeline, &glassPipelinePacked) != VK_SUCCESS) glassPipeline = glassPipelinePacked = VK_NULL_HANDLE;
            info.renderPass = renderPass;
            stages[1].module = tfrag;
            blend.pAttachments = was;
            vkDestroyShaderModule(device, gfrag, nullptr);
        }
        if (!glassPipeline) LOG_WARN("[vulkan] the glass pre-pass's pipeline failed: near windows keep the room's stand-in");
    }
    vkDestroyShaderModule(device, tvert, nullptr);
    vkDestroyShaderModule(device, tfrag, nullptr);
    if (tresult != VK_SUCCESS) {
        LOG_ERROR("[vulkan] transparent pipeline creation failed");
        return false;
    }

    // CDLOD terrain variant: opaque (reset the transparent state above) but with
    // terrain.vert, which morphs each vertex toward its coarser-LOD position by
    // camera distance. Same layout + mesh.frag shading.
    VkShaderModule cvert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/terrain.vert.spv");
    VkShaderModule cfrag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh.frag.spv");
    if (!cvert || !cfrag) return false;
    stages[0].module = cvert;
    stages[1].module = cfrag;
    // Terrain is never two-sided: cull back faces like Metal's scene-pass
    // encoder default (heightfield undersides are Metal-invisible too).
    raster.cullMode = VK_CULL_MODE_BACK_BIT;
    depthStencil.depthWriteEnable = VK_TRUE;
    blendAttachments[0].blendEnable = VK_FALSE;
    blendAttachments[0].colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                         VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    blendAttachments[1].colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                         VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    info.pVertexInputState = &vertexInputTerrain;
    VkResult cresult = createTwin(&terrainPipeline, nullptr);
    // ...and the depth prepass's terrain (ADR-0651): the prepass's own, and the scene pass's over it
    if (cresult == VK_SUCCESS && prepassReady) {
        depthStencil.depthWriteEnable = VK_FALSE;
        depthStencil.depthCompareOp = VK_COMPARE_OP_EQUAL;
        stages[1].pSpecializationInfo = &prepassedSpec;   // (ADR-0667, as the meshes' above)
        bool ok = createTwin(&terrainEq, nullptr) == VK_SUCCESS;
        stages[1].pSpecializationInfo = nullptr;
        depthStencil.depthWriteEnable = VK_TRUE;
        depthStencil.depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;
        if (VkShaderModule pfrag = ok ? loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_prepass.frag.spv") : VK_NULL_HANDLE) {
            stages[1].module = pfrag;
            info.renderPass = prepassRenderPass;
            const VkPipelineColorBlendAttachmentState* was = blend.pAttachments;
            const uint32_t wasCount = blend.attachmentCount;
            blend.attachmentCount = 2;   // (the normal target, the motion: ADR-0662)
            blend.pAttachments = blendAttachments.data();
            ok = createTwin(&prepassTerrain, nullptr) == VK_SUCCESS;
            blend.attachmentCount = wasCount;
            blend.pAttachments = was;
            info.renderPass = renderPass;
            stages[1].module = cfrag;
            vkDestroyShaderModule(device, pfrag, nullptr);
        } else {
            ok = false;
        }
        prepassReady = ok;
        if (!ok) LOG_WARN("[vulkan] the depth prepass's terrain pipelines failed: no prepass, no ambient occlusion");
    }
    // ...and its reflection-probe capture twin (ADR-0372): the ground the probes see
    if (probeRenderPass) {
        if (VkShaderModule pfrag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_probe.frag.spv")) {
            stages[1].module = pfrag;
            info.renderPass = probeRenderPass;
            VkPipelineColorBlendAttachmentState opaqueAll = blendAttachments[0];
            std::array<VkPipelineColorBlendAttachmentState, 3> pb{opaqueAll, opaqueAll, opaqueAll};
            const VkPipelineColorBlendAttachmentState* was = blend.pAttachments;
            const uint32_t wasCount = blend.attachmentCount;
            blend.attachmentCount = 3;
            blend.pAttachments = pb.data();
            if (createTwin(&probeTerrain, nullptr) != VK_SUCCESS) probeTerrain = VK_NULL_HANDLE;
            blend.attachmentCount = wasCount;
            blend.pAttachments = was;
            info.renderPass = renderPass;
            stages[1].module = cfrag;
            vkDestroyShaderModule(device, pfrag, nullptr);
        }
    }
    info.pVertexInputState = &vertexInput;
    vkDestroyShaderModule(device, cvert, nullptr);
    vkDestroyShaderModule(device, cfrag, nullptr);
    if (cresult != VK_SUCCESS) {
        LOG_ERROR("[vulkan] terrain pipeline creation failed");
        return false;
    }

    // Overlay variant (RenderMaterial::FLAG_OVERLAY — debug gizmos, ADR-0061): the
    // same opaque mesh shaders, but depth test AND write are off so the geometry
    // always draws over everything already in the frame (parity with the Metal
    // depthStateOverlay: Always-compare, no write). Drawn last, after opaque /
    // terrain / transparent. The terrain block above already reset color/blend to
    // the clean opaque state, so we only flip the depth flags here.
    VkShaderModule overt = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh.vert.spv");
    VkShaderModule ofrag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh.frag.spv");
    if (!overt || !ofrag) return false;
    stages[0].module = overt;
    stages[1].module = ofrag;
    depthStencil.depthTestEnable = VK_FALSE;
    depthStencil.depthWriteEnable = VK_FALSE;
    VkResult oresult = createTwin(&overlayPipeline, &overlayPipelinePacked);
    if (oresult == VK_SUCCESS && postOverlayRenderPass) {   // ...the same, over the upscaled frame (ADR-0664)
        const VkRenderPass was = info.renderPass;
        const uint32_t wasCount = blend.attachmentCount;
        info.renderPass = postOverlayRenderPass;
        blend.attachmentCount = 1;
        if (createTwin(&overlayPostPipeline, &overlayPostPipelinePacked) != VK_SUCCESS)
            overlayPostPipeline = overlayPostPipelinePacked = VK_NULL_HANDLE;
        info.renderPass = was;
        blend.attachmentCount = wasCount;
    }
    vkDestroyShaderModule(device, overt, nullptr);
    vkDestroyShaderModule(device, ofrag, nullptr);
    if (oresult != VK_SUCCESS) {
        LOG_ERROR("[vulkan] overlay pipeline creation failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createSkyPipeline() {
    // Fullscreen-triangle skybox; reads only the global UBO (set 0), no push, no
    // vertex buffer. Drawn first in the main pass with depth test/write off so it
    // fills the background; geometry then overwrites with depth.
    VkPipelineLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    layoutInfo.setLayoutCount = 1;
    layoutInfo.pSetLayouts = &descriptorSetLayout;
    if (vkCreatePipelineLayout(device, &layoutInfo, nullptr, &skyPipelineLayout) != VK_SUCCESS)
        return false;

    VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/sky.vert.spv");
    VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/sky.frag.spv");
    if (!vert || !frag) return false;

    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vert;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = frag;
    stages[1].pName = "main";

    VkPipelineVertexInputStateCreateInfo vertexInput{};
    vertexInput.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;

    VkPipelineInputAssemblyStateCreateInfo ia{};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

    VkPipelineViewportStateCreateInfo vp{};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.scissorCount = 1;

    VkPipelineRasterizationStateCreateInfo raster{};
    raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
    raster.lineWidth = 1.0f;

    VkPipelineMultisampleStateCreateInfo ms{};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

    VkPipelineDepthStencilStateCreateInfo ds{};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    ds.depthTestEnable = VK_FALSE;
    ds.depthWriteEnable = VK_FALSE;

    // Scene pass has 2 color attachments; the sky writes color (0), not the
    // normal G-buffer (1). SSAO ignores sky pixels via depth==far.
    std::array<VkPipelineColorBlendAttachmentState, 2> blendAttachments{};
    blendAttachments[0].colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                         VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    blendAttachments[1].colorWriteMask = 0;
    VkPipelineColorBlendStateCreateInfo blend{};
    blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blend.attachmentCount = static_cast<uint32_t>(blendAttachments.size());
    blend.pAttachments = blendAttachments.data();

    std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{};
    dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
    dynamic.pDynamicStates = dyn.data();

    VkGraphicsPipelineCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    info.stageCount = 2;
    info.pStages = stages;
    info.pVertexInputState = &vertexInput;
    info.pInputAssemblyState = &ia;
    info.pViewportState = &vp;
    info.pRasterizationState = &raster;
    info.pMultisampleState = &ms;
    info.pDepthStencilState = &ds;
    info.pColorBlendState = &blend;
    info.pDynamicState = &dynamic;
    info.layout = skyPipelineLayout;
    info.renderPass = renderPass;
    info.subpass = 0;
    VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &skyPipeline);
    vkDestroyShaderModule(device, vert, nullptr);
    vkDestroyShaderModule(device, frag, nullptr);
    if (result != VK_SUCCESS) {
        LOG_ERROR("[vulkan] sky pipeline creation failed");
        return false;
    }
    return true;
}

// THE LIGHT PROBES SHOWN (`overlay probes`, room-probes plan step 0): one instanced draw of camera-facing discs from the
// probes' own state buffer (set 0 binding 20), depth tested and written, after the opaque geometry
bool VulkanRenderer::Impl::createProbesPipeline() {
    VkPipelineLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    layoutInfo.setLayoutCount = 1;
    layoutInfo.pSetLayouts = &descriptorSetLayout;
    VkPushConstantRange range{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, 32};
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &layoutInfo, nullptr, &probesPipelineLayout) != VK_SUCCESS)
        return false;

    VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/probes.vert.spv");
    VkShaderModule frag = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/probes.frag.spv");
    if (!vert || !frag) return false;

    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vert;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = frag;
    stages[1].pName = "main";

    VkPipelineVertexInputStateCreateInfo vertexInput{};
    vertexInput.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;

    VkPipelineInputAssemblyStateCreateInfo ia{};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

    VkPipelineViewportStateCreateInfo vp{};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.scissorCount = 1;

    VkPipelineRasterizationStateCreateInfo raster{};
    raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
    raster.lineWidth = 1.0f;

    VkPipelineMultisampleStateCreateInfo ms{};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

    VkPipelineDepthStencilStateCreateInfo ds{};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    ds.depthTestEnable = VK_TRUE;
    ds.depthWriteEnable = VK_TRUE;
    ds.depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;   // (reverse-Z, as the scene pass: near 1, far 0 -- Glenn: "the z-depth for the probes seems off")

    // (both targets: the disc's colour and its ball's normal, so SSAO and the rays read a surface there)
    std::array<VkPipelineColorBlendAttachmentState, 2> blendAttachments{};
    blendAttachments[0].colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                         VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    blendAttachments[1].colorWriteMask = blendAttachments[0].colorWriteMask;
    VkPipelineColorBlendStateCreateInfo blend{};
    blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blend.attachmentCount = static_cast<uint32_t>(blendAttachments.size());
    blend.pAttachments = blendAttachments.data();

    std::array<VkDynamicState, 2> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{};
    dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
    dynamic.pDynamicStates = dyn.data();

    VkGraphicsPipelineCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    info.stageCount = 2;
    info.pStages = stages;
    info.pVertexInputState = &vertexInput;
    info.pInputAssemblyState = &ia;
    info.pViewportState = &vp;
    info.pRasterizationState = &raster;
    info.pMultisampleState = &ms;
    info.pDepthStencilState = &ds;
    info.pColorBlendState = &blend;
    info.pDynamicState = &dynamic;
    info.layout = probesPipelineLayout;
    info.renderPass = renderPass;
    info.subpass = 0;
    VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &probesPipeline);
    vkDestroyShaderModule(device, vert, nullptr);
    vkDestroyShaderModule(device, frag, nullptr);
    if (result != VK_SUCCESS) {
        LOG_ERROR("[vulkan] probes overlay pipeline creation failed");
        return false;
    }
    return true;
}

// ---- memory / buffer helpers ----

uint32_t VulkanRenderer::Impl::findMemoryType(uint32_t typeBits, VkMemoryPropertyFlags props) const {
    for (uint32_t i = 0; i < memProps.memoryTypeCount; ++i) {
        if ((typeBits & (1u << i)) &&
            (memProps.memoryTypes[i].propertyFlags & props) == props)
            return i;
    }
    LOG_ERROR("[vulkan] no suitable memory type");
    return 0;
}

bool VulkanRenderer::Impl::createBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                                        VkMemoryPropertyFlags props, VkBuffer& buffer,
                                        VkDeviceMemory& memory) {
    VkBufferCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    info.size = size;
    info.usage = usage;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(device, &info, nullptr, &buffer) != VK_SUCCESS) return false;
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(device, buffer, &req);
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = findMemoryType(req.memoryTypeBits, props);
    if (vkAllocateMemory(device, &alloc, nullptr, &memory) != VK_SUCCESS) {
        vkDestroyBuffer(device, buffer, nullptr);
        buffer = VK_NULL_HANDLE;
        return false;
    }
    vkBindBufferMemory(device, buffer, memory, 0);
    return true;
}

bool VulkanRenderer::Impl::createAllocator() {
    VmaAllocatorCreateInfo info{};
    info.vulkanApiVersion = apiVersion;
    info.physicalDevice = physicalDevice;
    info.device = device;
    info.instance = instance;
    // An extension entry point static linking against a 1.0 loader does not export:
    // the budget query needs it from the instance (without it VMA called null).
    VmaVulkanFunctions fns{};
    fns.vkGetPhysicalDeviceMemoryProperties2KHR = reinterpret_cast<PFN_vkGetPhysicalDeviceMemoryProperties2KHR>(
        vkGetInstanceProcAddr(instance, "vkGetPhysicalDeviceMemoryProperties2KHR"));
    if (!fns.vkGetPhysicalDeviceMemoryProperties2KHR) memoryBudgetExt = false;
    info.pVulkanFunctions = &fns;
    if (memoryBudgetExt) info.flags |= VMA_ALLOCATOR_CREATE_EXT_MEMORY_BUDGET_BIT;
    if (rayQuery) info.flags |= VMA_ALLOCATOR_CREATE_BUFFER_DEVICE_ADDRESS_BIT;   // (ADR-0376)
    if (vmaCreateAllocator(&info, &allocator) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vmaCreateAllocator failed");
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createGpuBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                                           VkBuffer& buffer, VmaAllocation& alloc) {
    VkBufferCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    info.size = size;
    info.usage = usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VmaAllocationCreateInfo ai{};
    ai.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
    if (vmaCreateBuffer(allocator, &info, &ai, &buffer, &alloc, nullptr) != VK_SUCCESS) {
        buffer = VK_NULL_HANDLE;
        alloc = nullptr;
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createGpuImage(const VkImageCreateInfo& info, VkImage& image, VmaAllocation& alloc) {
    VmaAllocationCreateInfo ai{};
    ai.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
    if (vmaCreateImage(allocator, &info, &ai, &image, &alloc, nullptr) != VK_SUCCESS) {
        image = VK_NULL_HANDLE;
        alloc = nullptr;
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::createUploads() {
    // 64 MB: a whole city's meshes stream through it in ~100 batches rather than
    // 25,000 submits, and a frame's worth of streaming fits in one.
    up.ringSize = 64ull << 20;
    VkBufferCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    info.size = up.ringSize;
    info.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VmaAllocationCreateInfo ai{};
    ai.usage = VMA_MEMORY_USAGE_AUTO_PREFER_HOST;
    ai.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT | VMA_ALLOCATION_CREATE_MAPPED_BIT;
    VmaAllocationInfo got{};
    if (vmaCreateBuffer(allocator, &info, &ai, &up.ring, &up.ringAlloc, &got) != VK_SUCCESS || !got.pMappedData) {
        LOG_ERROR("[vulkan] upload ring allocation failed");
        return false;
    }
    up.ringMapped = static_cast<uint8_t*>(got.pMappedData);
    VkCommandPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    pi.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
    pi.queueFamilyIndex = graphicsFamily;
    if (vkCreateCommandPool(device, &pi, nullptr, &up.pool) != VK_SUCCESS) return false;
    VkCommandBufferAllocateInfo cba{};
    cba.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cba.commandPool = up.pool;
    cba.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cba.commandBufferCount = 1;
    if (vkAllocateCommandBuffers(device, &cba, &up.cmd) != VK_SUCCESS) return false;
    VkFenceCreateInfo fi{};
    fi.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    return vkCreateFence(device, &fi, nullptr, &up.fence) == VK_SUCCESS;
}

uint32_t VulkanRenderer::Impl::pushPrevInstance(const Mat4& m) {
    const uint32_t row = static_cast<uint32_t>(prevInstanceData.size() / 16);
    prevInstanceData.resize(prevInstanceData.size() + 16);
    packMat4(m, prevInstanceData.data() + static_cast<std::size_t>(row) * 16, /*flipY=*/false);
    return row;
}

uint32_t VulkanRenderer::Impl::pushInstance(const Mat4& m) {
    const uint32_t row = static_cast<uint32_t>(instanceData.size() / 16);
    instanceData.resize(instanceData.size() + 16);
    packMat4(m, instanceData.data() + static_cast<std::size_t>(row) * 16, /*flipY=*/false);
    return row;
}

// This frame slot's instance buffer holds the frame's model matrices. Its previous use was the
// frame MAX_FRAMES_IN_FLIGHT ago, whose fence drawFrame has just waited on, so it is rewritten
// (or regrown, doubling) in place. Host-visible and mapped; VMA picks device-local BAR memory
// where the driver offers it.
bool VulkanRenderer::Impl::uploadInstances() {
    // (the frame's rows, then the moving draws' previous poses after them: ADR-0662)
    const VkDeviceSize need = std::max<VkDeviceSize>((instanceData.size() + prevInstanceData.size()) * sizeof(float), 64);
    const int f = currentFrame;
    if (instanceCapacity[f] < need) {
        if (instanceBuffers[f]) vmaDestroyBuffer(allocator, instanceBuffers[f], instanceAllocs[f]);
        instanceBuffers[f] = VK_NULL_HANDLE;
        VkDeviceSize cap = std::max<VkDeviceSize>(instanceCapacity[f] * 2, 64 * 4096);
        while (cap < need) cap *= 2;
        VkBufferCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        info.size = cap;
        info.usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;   // (mesh.vert reads the previous poses)
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        VmaAllocationCreateInfo ai{};
        ai.usage = VMA_MEMORY_USAGE_AUTO;
        ai.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT | VMA_ALLOCATION_CREATE_MAPPED_BIT;
        VmaAllocationInfo got{};
        if (vmaCreateBuffer(allocator, &info, &ai, &instanceBuffers[f], &instanceAllocs[f], &got) != VK_SUCCESS ||
            !got.pMappedData) {
            LOG_ERROR("[vulkan] instance buffer (%.1f MB) allocation failed", cap / 1048576.0);
            instanceBuffers[f] = VK_NULL_HANDLE;
            instanceCapacity[f] = 0;
            return false;
        }
        instanceMapped[f] = got.pMappedData;
        instanceCapacity[f] = cap;
        motionRowsBound[f] = VK_NULL_HANDLE;   // (a new buffer may reuse the old handle's value: rebind, ADR-0662)
    }
    if (!instanceData.empty()) {
        std::memcpy(instanceMapped[f], instanceData.data(), instanceData.size() * sizeof(float));
        if (!prevInstanceData.empty())
            std::memcpy(static_cast<float*>(instanceMapped[f]) + instanceData.size(), prevInstanceData.data(),
                        prevInstanceData.size() * sizeof(float));
        vmaFlushAllocation(allocator, instanceAllocs[f], 0, (instanceData.size() + prevInstanceData.size()) * sizeof(float));
    }
    cpuGlobals.motionRows[0] = static_cast<uint32_t>(instanceData.size() / 16);   // (where the previous poses start)
    bindMotionRows();
    return true;
}

// Set 0's bindings 24 (this frame's instance rows, the previous poses after them) and 25 (the crowd's rows, its
// previous poses after them) on what they are now (ADR-0662). Called after this frame slot's fence: its set is idle.
// The crowd's buffer is one for every frame set, so a regrown one waits for the device, as the crowd's own set does.
void VulkanRenderer::Impl::bindMotionRows() {
    const int f = currentFrame;
    VkBuffer inst = instanceBuffers[f] ? instanceBuffers[f] : motionDummy;
    VkBuffer crowd = crowdInst.buf ? crowdInst.buf : motionDummy;
    if (!inst || !crowd) return;
    std::array<VkDescriptorBufferInfo, 2> info{};
    std::array<VkWriteDescriptorSet, 2> w{};
    uint32_t n = 0;
    auto add = [&](VkDescriptorSet set, uint32_t binding, VkBuffer b) {
        info[n] = {b, 0, VK_WHOLE_SIZE};
        w[n].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[n].dstSet = set;
        w[n].dstBinding = binding;
        w[n].descriptorCount = 1;
        w[n].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        w[n].pBufferInfo = &info[n];
        ++n;
    };
    if (motionRowsBound[f] != inst) {
        add(descriptorSets[f], 24, inst);
        motionRowsBound[f] = inst;
    }
    if (n) vkUpdateDescriptorSets(device, n, w.data(), 0, nullptr);
    if (crowdRowsBound != crowd) {
        vkDeviceWaitIdle(device);
        for (int k = 0; k < MAX_FRAMES_IN_FLIGHT; ++k) {
            n = 0;
            add(descriptorSets[k], 25, crowd);
            vkUpdateDescriptorSets(device, n, w.data(), 0, nullptr);
        }
        crowdRowsBound = crowd;
    }
}

void VulkanRenderer::Impl::destroyInstanceBuffers() {
    for (int f = 0; f < MAX_FRAMES_IN_FLIGHT; ++f) {
        if (instanceBuffers[f]) vmaDestroyBuffer(allocator, instanceBuffers[f], instanceAllocs[f]);
        instanceBuffers[f] = VK_NULL_HANDLE;
        instanceMapped[f] = nullptr;
        instanceCapacity[f] = 0;
    }
}

void VulkanRenderer::Impl::destroyUploads() {
    flushUploads();
    if (up.fence) vkDestroyFence(device, up.fence, nullptr);
    if (up.pool) vkDestroyCommandPool(device, up.pool, nullptr);   // frees up.cmd
    if (up.ring) vmaDestroyBuffer(allocator, up.ring, up.ringAlloc);
    up = Uploads{};
}

VkCommandBuffer VulkanRenderer::Impl::uploadCmd() {
    if (!up.recording) {
        VkCommandBufferBeginInfo begin{};
        begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vkBeginCommandBuffer(up.cmd, &begin);
        up.recording = true;
    }
    return up.cmd;
}

bool VulkanRenderer::Impl::stage(const void* data, VkDeviceSize size, VkBuffer& src, VkDeviceSize& offset) {
    if (size > up.ringSize) {
        // Too big for the ring: its own staging buffer, released with the batch.
        VkBufferCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        info.size = size;
        info.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        VmaAllocationCreateInfo ai{};
        ai.usage = VMA_MEMORY_USAGE_AUTO_PREFER_HOST;
        ai.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT | VMA_ALLOCATION_CREATE_MAPPED_BIT;
        VkBuffer b = VK_NULL_HANDLE;
        VmaAllocation a = nullptr;
        VmaAllocationInfo got{};
        if (vmaCreateBuffer(allocator, &info, &ai, &b, &a, &got) != VK_SUCCESS || !got.pMappedData) return false;
        std::memcpy(got.pMappedData, data, static_cast<size_t>(size));
        up.oneOff.push_back({b, a});
        src = b;
        offset = 0;
        up.bytes += size;
        return true;
    }
    // 16-byte aligned: covers every texel size a buffer-to-image copy needs (the
    // offset must be a multiple of the format's texel size, and of 4).
    VkDeviceSize at = (up.head + 15) & ~VkDeviceSize(15);
    if (at + size > up.ringSize) {
        flushUploads();
        at = 0;
    }
    std::memcpy(up.ringMapped + at, data, static_cast<size_t>(size));
    up.head = at + size;
    src = up.ring;
    offset = at;
    up.bytes += size;
    return true;
}

void VulkanRenderer::Impl::uploadToBuffer(const void* data, VkDeviceSize size, VkBuffer dst) {
    VkBuffer src = VK_NULL_HANDLE;
    VkDeviceSize off = 0;
    if (!stage(data, size, src, off)) {
        LOG_ERROR("[vulkan] upload staging failed (%llu bytes)", static_cast<unsigned long long>(size));
        return;
    }
    VkBufferCopy copy{off, 0, size};
    vkCmdCopyBuffer(uploadCmd(), src, dst, 1, &copy);
    ++up.copies;
}

void VulkanRenderer::Impl::flushUploads() {
    if (!up.recording) return;
    // Everything this batch wrote is available to every later stage: vertex and index
    // fetch, shader reads, and further transfers.
    VkMemoryBarrier mb{};
    mb.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    mb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    mb.dstAccessMask = VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT | VK_ACCESS_INDEX_READ_BIT |
                       VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_TRANSFER_READ_BIT;
    vkCmdPipelineBarrier(up.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                         0, 1, &mb, 0, nullptr, 0, nullptr);
    vkEndCommandBuffer(up.cmd);
    VkSubmitInfo submit{};
    submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &up.cmd;
    vkQueueSubmit(graphicsQueue, 1, &submit, up.fence);
    vkWaitForFences(device, 1, &up.fence, VK_TRUE, UINT64_MAX);
    vkResetFences(device, 1, &up.fence);
    vkResetCommandPool(device, up.pool, 0);
    for (auto& [b, a] : up.oneOff) vmaDestroyBuffer(allocator, b, a);
    up.oneOff.clear();
    up.head = 0;
    up.recording = false;
    ++up.flushes;
}

void VulkanRenderer::Impl::collectRetired(bool all) {
    // A resource retired at counter R was last drawable by frame R-1; frames up to
    // frameCounter - MAX_FRAMES_IN_FLIGHT have finished once this frame's fence is
    // waited, so R + MAX_FRAMES_IN_FLIGHT <= frameCounter is safe (with a frame spare).
    auto done = [&](uint64_t r) { return all || r + MAX_FRAMES_IN_FLIGHT <= frameCounter; };
    std::size_t keep = 0;
    for (RetiredMesh& rm : retiredMeshes) {
        if (done(rm.frame)) destroyMesh(rm.m);
        else retiredMeshes[keep++] = rm;
    }
    retiredMeshes.resize(keep);
    keep = 0;
    for (RetiredTexture& rt : retiredTextures) {
        if (done(rt.frame)) destroyTexture(rt.t);
        else retiredTextures[keep++] = rt;
    }
    retiredTextures.resize(keep);
    rt.collect(frameCounter, MAX_FRAMES_IN_FLIGHT, all);
}

void VulkanRenderer::Impl::destroyMesh(GpuMesh& m) {
    if (m.allocated) {
        meshAllocs -= 2; meshBytes -= m.allocated; meshDataBytes -= m.data;
        --meshesByFit[m.fit]; vertexBytesByFit[m.fit] -= m.vertexData;
        if (m.packed) vertexBytesSaved -= m.vertexCount * (sizeof(GpuVertex) - sizeof(GpuVertexPacked));
    }
    if (m.vertexBuffer) vmaDestroyBuffer(allocator, m.vertexBuffer, m.vertexAlloc);
    if (m.indexBuffer) vmaDestroyBuffer(allocator, m.indexBuffer, m.indexAlloc);
    m = GpuMesh{};
}

void VulkanRenderer::Impl::transitionImageLayout(VkCommandBuffer cmd, VkImage image,
                                                 VkImageLayout from, VkImageLayout to) {
    VkImageMemoryBarrier barrier{};
    barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    barrier.oldLayout = from;
    barrier.newLayout = to;
    barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.image = image;
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    barrier.subresourceRange.levelCount = 1;
    barrier.subresourceRange.layerCount = 1;

    VkPipelineStageFlags srcStage, dstStage;
    if (from == VK_IMAGE_LAYOUT_UNDEFINED && to == VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) {   // (a target read before it is drawn)
        barrier.srcAccessMask = 0;
        barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        srcStage = VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT;
        dstStage = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    } else if (from == VK_IMAGE_LAYOUT_UNDEFINED && to == VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL) {
        barrier.srcAccessMask = 0;
        barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        srcStage = VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT;
        dstStage = VK_PIPELINE_STAGE_TRANSFER_BIT;
    } else {  // TRANSFER_DST -> SHADER_READ_ONLY
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        srcStage = VK_PIPELINE_STAGE_TRANSFER_BIT;
        dstStage = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    }
    vkCmdPipelineBarrier(cmd, srcStage, dstStage, 0, 0, nullptr, 0, nullptr, 1, &barrier);
}

bool VulkanRenderer::Impl::createImageRGBA8(const uint8_t* rgba, uint32_t w, uint32_t h,
                                            GpuTexture& out, VkFormat format, uint32_t bytesPerPixel) {
    // (`format` another 8-bit UNORM layout of `bytesPerPixel` -- R8G8 for a two-channel map; every one blits)
    VkDeviceSize size = static_cast<VkDeviceSize>(w) * h * bytesPerPixel;
    // Into the upload queue: staged now, copied and mip-blitted with the batch.
    VkBuffer staging = VK_NULL_HANDLE;
    VkDeviceSize stagingOffset = 0;
    if (!stage(rgba, size, staging, stagingOffset)) return false;

    // Full mip chain: floor(log2(max(w,h)))+1 levels, generated by blit downsample
    // (parity with Metal's generateMipmaps; kills minification aliasing/shimmer).
    uint32_t mipLevels = 1;
    for (uint32_t d = std::max(w, h); d > 1; d >>= 1) ++mipLevels;

    VkImageCreateInfo image{};
    image.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    image.imageType = VK_IMAGE_TYPE_2D;
    image.extent = {w, h, 1};
    image.mipLevels = mipLevels;
    image.arrayLayers = 1;
    image.format = format;   // RGBA8: matches Metal's RGBA8Unorm (no sRGB decode)
    image.tiling = VK_IMAGE_TILING_OPTIMAL;
    image.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    // TRANSFER_SRC too: each mip is the blit source for the next.
    image.usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                  VK_IMAGE_USAGE_SAMPLED_BIT;
    image.samples = VK_SAMPLE_COUNT_1_BIT;
    image.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (!createGpuImage(image, out.image, out.alloc)) return false;
    {
        VmaAllocationInfo ai{};
        vmaGetAllocationInfo(allocator, out.alloc, &ai);
        out.allocated = ai.size;
        ++texAllocs;
        texBytes += ai.size;
    }

    // Transition, copy, blit the mips, transition to shader-read: recorded into the
    // upload batch (after staging, which may have flushed it).
    VkCommandBuffer cmd = uploadCmd();

    // Helper: barrier one mip level between layouts/accesses.
    auto levelBarrier = [&](uint32_t level, VkImageLayout from, VkImageLayout to,
                            VkAccessFlags srcA, VkAccessFlags dstA,
                            VkPipelineStageFlags srcS, VkPipelineStageFlags dstS) {
        VkImageMemoryBarrier b{};
        b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        b.oldLayout = from;
        b.newLayout = to;
        b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = out.image;
        b.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        b.subresourceRange.baseMipLevel = level;
        b.subresourceRange.levelCount = 1;
        b.subresourceRange.layerCount = 1;
        b.srcAccessMask = srcA;
        b.dstAccessMask = dstA;
        vkCmdPipelineBarrier(cmd, srcS, dstS, 0, 0, nullptr, 0, nullptr, 1, &b);
    };

    // All levels UNDEFINED -> TRANSFER_DST, then upload mip 0.
    {
        VkImageMemoryBarrier b{};
        b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        b.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = out.image;
        b.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        b.subresourceRange.levelCount = mipLevels;
        b.subresourceRange.layerCount = 1;
        b.srcAccessMask = 0;
        b.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);
    }
    VkBufferImageCopy region{};
    region.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    region.imageSubresource.mipLevel = 0;
    region.imageSubresource.layerCount = 1;
    region.imageExtent = {w, h, 1};
    region.bufferOffset = stagingOffset;
    vkCmdCopyBufferToImage(cmd, staging, out.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
    ++up.copies;

    // Blit each level down from the previous, leaving each source in SHADER_READ.
    int32_t mw = static_cast<int32_t>(w), mh = static_cast<int32_t>(h);
    for (uint32_t i = 1; i < mipLevels; ++i) {
        levelBarrier(i - 1, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                     VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                     VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                     VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT);
        int32_t nw = mw > 1 ? mw / 2 : 1, nh = mh > 1 ? mh / 2 : 1;
        VkImageBlit blit{};
        blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, i - 1, 0, 1};
        blit.srcOffsets[1] = {mw, mh, 1};
        blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, i, 0, 1};
        blit.dstOffsets[1] = {nw, nh, 1};
        vkCmdBlitImage(cmd, out.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                       out.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &blit, VK_FILTER_LINEAR);
        levelBarrier(i - 1, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                     VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                     VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_SHADER_READ_BIT,
                     VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
        mw = nw; mh = nh;
    }
    // Last level is still TRANSFER_DST -> SHADER_READ.
    levelBarrier(mipLevels - 1, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                 VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                 VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
                 VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);

    VkImageViewCreateInfo view{};
    view.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    view.image = out.image;
    view.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view.format = format;
    view.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    view.subresourceRange.levelCount = mipLevels;
    view.subresourceRange.layerCount = 1;
    if (vkCreateImageView(device, &view, nullptr, &out.view) != VK_SUCCESS) {
        destroyTexture(out);
        return false;
    }
    return true;
}

void VulkanRenderer::Impl::destroyTexture(GpuTexture& t) {
    if (t.allocated) { --texAllocs; texBytes -= t.allocated; }
    if (t.view) vkDestroyImageView(device, t.view, nullptr);
    if (t.image) vmaDestroyImage(allocator, t.image, t.alloc);
    t = GpuTexture{};
}

VkImageView VulkanRenderer::Impl::textureViewOr(TextureHandle h) const {
    const GpuTexture* t = textures.get(h);
    return (t && t->view) ? t->view : defaultTexture.view;
}

bool VulkanRenderer::Impl::createMaterialResources() {
    // 5 combined image samplers (albedo, MR, normal, AO, emissive).
    std::array<VkDescriptorSetLayoutBinding, 5> bindings{};
    for (uint32_t i = 0; i < bindings.size(); ++i) {
        bindings[i].binding = i;
        bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bindings[i].descriptorCount = 1;
        // (the vertex stage too: the sea's rings lift themselves by their maps, ADR-0632)
        bindings[i].stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    VkDescriptorSetLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layoutInfo.bindingCount = static_cast<uint32_t>(bindings.size());
    layoutInfo.pBindings = bindings.data();
    if (vkCreateDescriptorSetLayout(device, &layoutInfo, nullptr, &materialSetLayout) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] material set layout creation failed");
        return false;
    }

    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        VkDescriptorPool pool = VK_NULL_HANDLE;
        if (!createMaterialPool(&pool)) return false;
        materialPools[i].push_back(pool);
    }

    VkSamplerCreateInfo sampler{};
    sampler.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sampler.magFilter = VK_FILTER_LINEAR;
    sampler.minFilter = VK_FILTER_LINEAR;
    sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sampler.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    sampler.addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    sampler.maxLod = VK_LOD_CLAMP_NONE;
    if (vkCreateSampler(device, &sampler, nullptr, &textureSampler) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] sampler creation failed");
        return false;
    }

    const uint8_t white[4] = {255, 255, 255, 255};
    if (!createImageRGBA8(white, 1, 1, defaultTexture)) {
        LOG_ERROR("[vulkan] default texture creation failed");
        return false;
    }
    updateGlobalTerrainNormalDescriptor();   // (binding 5 needs a view before the first frame: the default's)
    if (!aerialView[0]) createAerialImages();   // (13, 14 need 3D views from the start)
    if (!cubeOutView) createSkyCubeImages();    // (15 a cube view)
    updateSkyDescriptors();                  // (11..14 likewise)
    return true;
}

bool VulkanRenderer::Impl::createShadowResources() {
    // Depth array image: one layer per cascade.
    VkImageCreateInfo image{};
    image.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    image.imageType = VK_IMAGE_TYPE_2D;
    image.extent = {SHADOW_MAP_SIZE, SHADOW_MAP_SIZE, 1};
    image.mipLevels = 1;
    image.arrayLayers = SHADOW_LAYERS;   // (the cascades, and the rain map's: ADR-0612)
    image.format = kDepthFormat;
    image.tiling = VK_IMAGE_TILING_OPTIMAL;
    image.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    image.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    image.samples = VK_SAMPLE_COUNT_1_BIT;
    image.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateImage(device, &image, nullptr, &shadowImage) != VK_SUCCESS) return false;
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(device, shadowImage, &req);
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (vkAllocateMemory(device, &alloc, nullptr, &shadowMemory) != VK_SUCCESS) return false;
    vkBindImageMemory(device, shadowImage, shadowMemory, 0);

    // Array view for sampling; per-layer views for rendering each cascade.
    VkImageViewCreateInfo arrayView{};
    arrayView.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    arrayView.image = shadowImage;
    arrayView.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    arrayView.format = kDepthFormat;
    arrayView.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
    arrayView.subresourceRange.levelCount = 1;
    arrayView.subresourceRange.layerCount = SHADOW_LAYERS;
    if (vkCreateImageView(device, &arrayView, nullptr, &shadowArrayView) != VK_SUCCESS) return false;

    // Depth-only render pass; finalLayout READ_ONLY so the lit pass can sample it.
    VkAttachmentDescription depth{};
    depth.format = kDepthFormat;
    depth.samples = VK_SAMPLE_COUNT_1_BIT;
    depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    depth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    depth.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    depth.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depth.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    depth.finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
    VkAttachmentReference depthRef{0, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.pDepthStencilAttachment = &depthRef;
    std::array<VkSubpassDependency, 2> deps{};
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
    deps[0].dstAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    VkRenderPassCreateInfo rp{};
    rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    rp.attachmentCount = 1;
    rp.pAttachments = &depth;
    rp.subpassCount = 1;
    rp.pSubpasses = &subpass;
    rp.dependencyCount = static_cast<uint32_t>(deps.size());
    rp.pDependencies = deps.data();
    if (vkCreateRenderPass(device, &rp, nullptr, &shadowRenderPass) != VK_SUCCESS) return false;

    for (int c = 0; c < SHADOW_LAYERS; ++c) {
        VkImageViewCreateInfo lv{};
        lv.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        lv.image = shadowImage;
        lv.viewType = VK_IMAGE_VIEW_TYPE_2D;
        lv.format = kDepthFormat;
        lv.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
        lv.subresourceRange.baseArrayLayer = static_cast<uint32_t>(c);
        lv.subresourceRange.levelCount = 1;
        lv.subresourceRange.layerCount = 1;
        if (vkCreateImageView(device, &lv, nullptr, &shadowLayerViews[c]) != VK_SUCCESS) return false;
        VkFramebufferCreateInfo fb{};
        fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        fb.renderPass = shadowRenderPass;
        fb.attachmentCount = 1;
        fb.pAttachments = &shadowLayerViews[c];
        fb.width = SHADOW_MAP_SIZE;
        fb.height = SHADOW_MAP_SIZE;
        fb.layers = 1;
        if (vkCreateFramebuffer(device, &fb, nullptr, &shadowFramebuffers[c]) != VK_SUCCESS) return false;
    }

    // Comparison sampler for hardware PCF (sampler2DArrayShadow).
    VkSamplerCreateInfo s{};
    s.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    s.magFilter = VK_FILTER_LINEAR;
    s.minFilter = VK_FILTER_LINEAR;
    s.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    s.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    s.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    s.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    s.compareEnable = VK_TRUE;
    s.compareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
    if (vkCreateSampler(device, &s, nullptr, &shadowSampler) != VK_SUCCESS) return false;
    return createGlassShadowResources();
}

// THE GLASS MAP (ADR-0658): its array (a layer a cascade, colour target and sampled), the nearest-pane depth image, the
// render pass (both cleared: depth 1 and "no pane" -- depth 1.0's bits, transmittance all ones), a framebuffer a layer,
// and a nearest sampler (mesh.frag fetches texels, each its own depth test)
bool VulkanRenderer::Impl::createGlassShadowResources() {
    auto makeImage = [&](VkFormat format, VkImageUsageFlags usage, uint32_t layers, VkImage& img, VkDeviceMemory& mem) {
        VkImageCreateInfo image{};
        image.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        image.imageType = VK_IMAGE_TYPE_2D;
        image.extent = {SUN_GLASS_MAP_SIZE, SUN_GLASS_MAP_SIZE, 1};
        image.mipLevels = 1;
        image.arrayLayers = layers;
        image.format = format;
        image.tiling = VK_IMAGE_TILING_OPTIMAL;
        image.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        image.usage = usage;
        image.samples = VK_SAMPLE_COUNT_1_BIT;
        image.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        if (vkCreateImage(device, &image, nullptr, &img) != VK_SUCCESS) return false;
        VkMemoryRequirements req;
        vkGetImageMemoryRequirements(device, img, &req);
        VkMemoryAllocateInfo alloc{};
        alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        alloc.allocationSize = req.size;
        alloc.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (vkAllocateMemory(device, &alloc, nullptr, &mem) != VK_SUCCESS) return false;
        vkBindImageMemory(device, img, mem, 0);
        return true;
    };
    auto makeView = [&](VkImage img, VkFormat format, VkImageAspectFlags aspect, VkImageViewType type, uint32_t base, uint32_t count,
                        VkImageView& view) {
        VkImageViewCreateInfo v{};
        v.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        v.image = img;
        v.viewType = type;
        v.format = format;
        v.subresourceRange.aspectMask = aspect;
        v.subresourceRange.baseArrayLayer = base;
        v.subresourceRange.levelCount = 1;
        v.subresourceRange.layerCount = count;
        return vkCreateImageView(device, &v, nullptr, &view) == VK_SUCCESS;
    };
    constexpr VkFormat kGlassFormat = VK_FORMAT_R32G32_UINT;
    if (!makeImage(kGlassFormat, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, RT_MAX_CASCADES, sunGlassImage, sunGlassMemory) ||
        !makeImage(kDepthFormat, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, 1, sunGlassDepthImage, sunGlassDepthMemory) ||
        !makeView(sunGlassImage, kGlassFormat, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D_ARRAY, 0, RT_MAX_CASCADES, sunGlassArrayView) ||
        !makeView(sunGlassDepthImage, kDepthFormat, VK_IMAGE_ASPECT_DEPTH_BIT, VK_IMAGE_VIEW_TYPE_2D, 0, 1, sunGlassDepthView))
        return false;

    std::array<VkAttachmentDescription, 2> att{};
    att[0].format = kGlassFormat;
    att[0].samples = VK_SAMPLE_COUNT_1_BIT;
    att[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    att[0].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    att[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    att[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    att[0].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    att[0].finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    att[1] = att[0];
    att[1].format = kDepthFormat;
    att[1].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    att[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    VkAttachmentReference colourRef{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkAttachmentReference depthRef{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &colourRef;
    subpass.pDepthStencilAttachment = &depthRef;
    std::array<VkSubpassDependency, 2> deps{};
    // (the last frame's reads of the layer, and the last cascade's pass on the one depth image, before this one writes)
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                            VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    VkRenderPassCreateInfo rp{};
    rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    rp.attachmentCount = static_cast<uint32_t>(att.size());
    rp.pAttachments = att.data();
    rp.subpassCount = 1;
    rp.pSubpasses = &subpass;
    rp.dependencyCount = static_cast<uint32_t>(deps.size());
    rp.pDependencies = deps.data();
    if (vkCreateRenderPass(device, &rp, nullptr, &sunGlassRenderPass) != VK_SUCCESS) return false;
    for (int c = 0; c < RT_MAX_CASCADES; ++c) {
        if (!makeView(sunGlassImage, kGlassFormat, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, static_cast<uint32_t>(c), 1, sunGlassLayerViews[c]))
            return false;
        const std::array<VkImageView, 2> views{sunGlassLayerViews[c], sunGlassDepthView};
        VkFramebufferCreateInfo fb{};
        fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        fb.renderPass = sunGlassRenderPass;
        fb.attachmentCount = static_cast<uint32_t>(views.size());
        fb.pAttachments = views.data();
        fb.width = SUN_GLASS_MAP_SIZE;
        fb.height = SUN_GLASS_MAP_SIZE;
        fb.layers = 1;
        if (vkCreateFramebuffer(device, &fb, nullptr, &sunGlassFramebuffers[c]) != VK_SUCCESS) return false;
    }
    VkSamplerCreateInfo s{};
    s.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    s.magFilter = VK_FILTER_NEAREST;
    s.minFilter = VK_FILTER_NEAREST;
    s.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    s.addressModeU = s.addressModeV = s.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    return vkCreateSampler(device, &s, nullptr, &sunGlassSampler) == VK_SUCCESS;
}

bool VulkanRenderer::Impl::createShadowPipeline() {
    VkPushConstantRange pushRange{};
    pushRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
    pushRange.offset = 0;
    pushRange.size = sizeof(ShadowPush);
    VkPipelineLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &pushRange;
    if (vkCreatePipelineLayout(device, &layoutInfo, nullptr, &shadowPipelineLayout) != VK_SUCCESS)
        return false;

    VkShaderModule vert = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_shadow.vert.spv");
    if (!vert) return false;
    VkPipelineShaderStageCreateInfo stage{};
    stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stage.stage = VK_SHADER_STAGE_VERTEX_BIT;
    stage.module = vert;
    stage.pName = "main";

    // Position-only vertex input: the shadow vertex shader reads nothing else, so
    // declaring the full layout just triggers "attribute N not consumed"
    // validation warnings. The binding stride stays sizeof(GpuVertex) — the same
    // interleaved vertex buffer is bound, we only read position at offset 0.
    // ...plus the model matrix per instance (binding 1, locations 1-4; ADR-0097).
    std::array<VkVertexInputBindingDescription, 2> sbind{
        VkVertexInputBindingDescription{0, sizeof(GpuVertex), VK_VERTEX_INPUT_RATE_VERTEX},
        VkVertexInputBindingDescription{1, 16 * sizeof(float), VK_VERTEX_INPUT_RATE_INSTANCE}};
    VkVertexInputBindingDescription& binding = sbind[0];
    std::array<VkVertexInputAttributeDescription, 5> sattrs{};
    sattrs[0] = {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(GpuVertex, position)};
    for (uint32_t c = 0; c < 4; ++c) sattrs[1 + c] = {1 + c, 1, VK_FORMAT_R32G32B32A32_SFLOAT, c * 4 * static_cast<uint32_t>(sizeof(float))};
    VkPipelineVertexInputStateCreateInfo vertexInput{};
    vertexInput.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    vertexInput.vertexBindingDescriptionCount = static_cast<uint32_t>(sbind.size());
    vertexInput.pVertexBindingDescriptions = sbind.data();
    vertexInput.vertexAttributeDescriptionCount = static_cast<uint32_t>(sattrs.size());
    vertexInput.pVertexAttributeDescriptions = sattrs.data();

    VkPipelineInputAssemblyStateCreateInfo ia{};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

    VkPipelineViewportStateCreateInfo vp{};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.scissorCount = 1;

    VkPipelineRasterizationStateCreateInfo raster{};
    raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
    raster.depthBiasEnable = VK_TRUE;   // set dynamically per shadow pass
    raster.depthClampEnable = depthClamp ? VK_TRUE : VK_FALSE;   // casters past the light's near plane still cast
    raster.lineWidth = 1.0f;

    VkPipelineMultisampleStateCreateInfo ms{};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

    VkPipelineDepthStencilStateCreateInfo ds{};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    ds.depthTestEnable = VK_TRUE;
    ds.depthWriteEnable = VK_TRUE;
    ds.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;

    VkPipelineColorBlendStateCreateInfo blend{};
    blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blend.attachmentCount = 0;   // depth-only

    std::array<VkDynamicState, 3> dyn{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR,
                                      VK_DYNAMIC_STATE_DEPTH_BIAS};
    VkPipelineDynamicStateCreateInfo dynamic{};
    dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamic.dynamicStateCount = static_cast<uint32_t>(dyn.size());
    dynamic.pDynamicStates = dyn.data();

    VkGraphicsPipelineCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    info.stageCount = 1;
    info.pStages = &stage;
    info.pVertexInputState = &vertexInput;
    info.pInputAssemblyState = &ia;
    info.pViewportState = &vp;
    info.pRasterizationState = &raster;
    info.pMultisampleState = &ms;
    info.pDepthStencilState = &ds;
    info.pColorBlendState = &blend;
    info.pDynamicState = &dynamic;
    info.layout = shadowPipelineLayout;
    info.renderPass = shadowRenderPass;
    info.subpass = 0;
    VkResult result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &shadowPipeline);
    // the standard vertex's twin: position is float3 at offset 0 in both, only the stride differs
    binding.stride = sizeof(GpuVertexPacked);
    if (result == VK_SUCCESS) result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &shadowPipelinePacked);
    // A FACADE'S FRONT-ONLY PANE casts from its back only (ADR-0658, the rays' rule of ADR-0648): culled where it faces
    // the light, so the sun comes in through the panes that face it and the building's far panes still cast its shadow.
    // In the light's raster a pane facing the sun comes out a BACK face (measured: culling the back faces lets the sun
    // in through prefab_street's glass office; culling the front ones does not), so the back faces are culled. (RT_GLASS_SHADOW_CULL=front culls the other face: the A/B for the winding --
    // no sun comes in; =none casts both, as before)
    {
        static const char* const cullEnv = std::getenv("RT_GLASS_SHADOW_CULL");
        static const char* const offEnv = std::getenv("RT_GLASS_SHADOW");   // =0: every pane casts solid, as before
        const std::string cull = offEnv && std::string(offEnv) == "0" ? "none" : cullEnv ? cullEnv : "back";
        if (cull != "none" && result == VK_SUCCESS) {
            raster.cullMode = cull == "front" ? VK_CULL_MODE_FRONT_BIT : VK_CULL_MODE_BACK_BIT;
            binding.stride = sizeof(GpuVertex);
            result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &shadowFrontOnlyPipeline);
            binding.stride = sizeof(GpuVertexPacked);
            if (result == VK_SUCCESS) result = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &shadowFrontOnlyPipelinePacked);
            raster.cullMode = VK_CULL_MODE_NONE;
        }
    }
    vkDestroyShaderModule(device, vert, nullptr);
    // the alpha-cut twin: + texcoord (location 5), + the material set, + a fragment stage that cuts
    if (result == VK_SUCCESS) {
        VkPipelineLayoutCreateInfo al = layoutInfo;
        al.setLayoutCount = 1;
        al.pSetLayouts = &materialSetLayout;
        VkPushConstantRange alphaRange = pushRange;   // the fragment stage reads the band too
        alphaRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        al.pushConstantRangeCount = 1;
        al.pPushConstantRanges = &alphaRange;
        VkShaderModule av = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_shadow_alpha.vert.spv");
        VkShaderModule af = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_shadow_alpha.frag.spv");
        if (av && af && vkCreatePipelineLayout(device, &al, nullptr, &shadowAlphaLayout) == VK_SUCCESS) {
            std::array<VkPipelineShaderStageCreateInfo, 2> st{};
            for (auto& x : st) { x.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO; x.pName = "main"; }
            st[0].stage = VK_SHADER_STAGE_VERTEX_BIT; st[0].module = av;
            st[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT; st[1].module = af;
            std::array<VkVertexInputAttributeDescription, 6> aa{};
            for (int k = 0; k < 5; ++k) aa[k] = sattrs[k];
            aa[5] = {5, 0, VK_FORMAT_R32G32_SFLOAT, static_cast<uint32_t>(offsetof(GpuVertex, texcoord))};
            VkPipelineVertexInputStateCreateInfo avi = vertexInput;
            avi.vertexAttributeDescriptionCount = static_cast<uint32_t>(aa.size());
            avi.pVertexAttributeDescriptions = aa.data();
            VkGraphicsPipelineCreateInfo ai = info;
            ai.stageCount = 2;
            ai.pStages = st.data();
            ai.pVertexInputState = &avi;
            ai.layout = shadowAlphaLayout;
            binding.stride = sizeof(GpuVertex);
            VkResult r1 = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &ai, nullptr, &shadowAlphaPipeline);
            binding.stride = sizeof(GpuVertexPacked);
            aa[5].offset = static_cast<uint32_t>(offsetof(GpuVertexPacked, texcoord));
            if (r1 == VK_SUCCESS) r1 = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &ai, nullptr, &shadowAlphaPipelinePacked);
            if (r1 != VK_SUCCESS) LOG_WARN("[vulkan] alpha-cut shadow pipeline failed; cards cast solid shadows");
            // THE GLASS MAP'S CASTER (ADR-0658): the same vertex stage (the world position for the face's normal), a
            // fragment stage writing the pane's depth and transmittance, the nearest pane kept by the depth test
            static const char* const glassOff = std::getenv("RT_GLASS_SHADOW");
            VkShaderModule gf = glassOff && std::string(glassOff) == "0"
                                    ? VK_NULL_HANDLE
                                    : loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_shadow_glass.frag.spv");
            VkPipelineLayoutCreateInfo gl = layoutInfo;
            gl.pushConstantRangeCount = 1;
            gl.pPushConstantRanges = &alphaRange;
            if (gf && vkCreatePipelineLayout(device, &gl, nullptr, &sunGlassPipelineLayout) == VK_SUCCESS) {
                st[1].module = gf;
                VkPipelineColorBlendAttachmentState ca{};
                ca.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT;
                VkPipelineColorBlendStateCreateInfo gb{};
                gb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
                gb.attachmentCount = 1;
                gb.pAttachments = &ca;
                VkPipelineDepthStencilStateCreateInfo gd = ds;
                gd.depthCompareOp = VK_COMPARE_OP_LESS;
                VkGraphicsPipelineCreateInfo gi = ai;
                gi.layout = sunGlassPipelineLayout;
                gi.renderPass = sunGlassRenderPass;
                gi.pColorBlendState = &gb;
                gi.pDepthStencilState = &gd;
                binding.stride = sizeof(GpuVertex);
                aa[5].offset = static_cast<uint32_t>(offsetof(GpuVertex, texcoord));
                VkResult r2 = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &gi, nullptr, &sunGlassPipeline);
                binding.stride = sizeof(GpuVertexPacked);
                aa[5].offset = static_cast<uint32_t>(offsetof(GpuVertexPacked, texcoord));
                if (r2 == VK_SUCCESS) r2 = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &gi, nullptr, &sunGlassPipelinePacked);
                if (r2 != VK_SUCCESS) {
                    LOG_WARN("[vulkan] glass shadow pipeline failed; panes cast no sun shadow");
                    sunGlassPipeline = sunGlassPipelinePacked = VK_NULL_HANDLE;
                }
            }
            if (gf) vkDestroyShaderModule(device, gf, nullptr);
        }
        if (av) vkDestroyShaderModule(device, av, nullptr);
        if (af) vkDestroyShaderModule(device, af, nullptr);
    }
    // THE SKINNED CASTER (ADR-0691): position + the texcoord (joints, weights) + the instance; the crowd's set
    if (result == VK_SUCCESS && ensureCrowdSetLayout()) {
        VkPipelineLayoutCreateInfo kl = layoutInfo;
        kl.setLayoutCount = 1;
        kl.pSetLayouts = &crowdSetLayout;
        VkShaderModule kv = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/mesh_shadow_skin.vert.spv");
        if (kv && vkCreatePipelineLayout(device, &kl, nullptr, &shadowSkinLayout) == VK_SUCCESS) {
            VkPipelineShaderStageCreateInfo ks = stage;
            ks.module = kv;
            std::array<VkVertexInputAttributeDescription, 6> ka{};
            for (int k = 0; k < 5; ++k) ka[k] = sattrs[k];
            ka[5] = {5, 0, VK_FORMAT_R32G32_SFLOAT, static_cast<uint32_t>(offsetof(GpuVertex, texcoord))};
            VkPipelineVertexInputStateCreateInfo kvi = vertexInput;
            kvi.vertexAttributeDescriptionCount = static_cast<uint32_t>(ka.size());
            kvi.pVertexAttributeDescriptions = ka.data();
            VkGraphicsPipelineCreateInfo ki = info;
            ki.stageCount = 1;
            ki.pStages = &ks;
            ki.pVertexInputState = &kvi;
            ki.layout = shadowSkinLayout;
            binding.stride = sizeof(GpuVertex);
            VkResult r3 = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &ki, nullptr, &shadowSkinPipeline);
            binding.stride = sizeof(GpuVertexPacked);
            ka[5].offset = static_cast<uint32_t>(offsetof(GpuVertexPacked, texcoord));
            if (r3 == VK_SUCCESS) r3 = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &ki, nullptr, &shadowSkinPipelinePacked);
            if (r3 != VK_SUCCESS) {
                LOG_WARN("[vulkan] skinned shadow pipeline failed; the near crowd casts no shadow");
                shadowSkinPipeline = shadowSkinPipelinePacked = VK_NULL_HANDLE;
            }
        }
        if (kv) vkDestroyShaderModule(device, kv, nullptr);
    }
    if (result != VK_SUCCESS) {
        LOG_ERROR("[vulkan] shadow pipeline creation failed");
        return false;
    }
    return true;
}

VkDescriptorSet VulkanRenderer::Impl::allocMaterialSet(const DrawItem& item) {
    VkDescriptorSet matSet = VK_NULL_HANDLE;
    VkDescriptorSetAllocateInfo dsa{};
    dsa.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    dsa.descriptorSetCount = 1;
    dsa.pSetLayouts = &materialSetLayout;
    // Walk the frame's pool chain, growing it when every link is
    // full. A draw is dropped only if pool CREATION fails (OOM) —
    // never because a fixed cap was reached (the old behaviour,
    // which vanished buildings/terrain view-dependently at metro
    // scale as the visible set crossed the cap).
    auto& chain = materialPools[currentFrame];
    for (;;) {
        if (materialPoolUsed < kMaterialSetsPerPool) {
            dsa.descriptorPool = chain[materialPoolActive];
            if (vkAllocateDescriptorSets(device, &dsa, &matSet) == VK_SUCCESS) {
                ++materialPoolUsed;
                break;
            }
        }
        materialPoolUsed = 0;
        if (materialPoolActive + 1 < chain.size()) {
            ++materialPoolActive;
            continue;
        }
        VkDescriptorPool grown = VK_NULL_HANDLE;
        if (!createMaterialPool(&grown)) break;   // true OOM: drop draw
        chain.push_back(grown);
        ++materialPoolActive;
        LOG_INFO("[vulkan] material pool chain grew to %zu links (frame %u)",
                 chain.size(), currentFrame);
    }
    if (matSet == VK_NULL_HANDLE) {
        if (!materialPoolExhaustedWarned) {
            LOG_WARN("[vulkan] material pool allocation failed; draws dropped");
            materialPoolExhaustedWarned = true;
        }
        return VK_NULL_HANDLE;
    }
    std::array<VkDescriptorImageInfo, 5> imgs{};
    std::array<VkWriteDescriptorSet, 5> writes{};
    for (uint32_t k = 0; k < 5; ++k) {
        imgs[k].sampler = materialSampler ? materialSampler : textureSampler;   // (with the LOD bias: ADR-0664)
        imgs[k].imageView = textureViewOr(item.textures[k]);
        imgs[k].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        writes[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[k].dstSet = matSet;
        writes[k].dstBinding = k;
        writes[k].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[k].descriptorCount = 1;
        writes[k].pImageInfo = &imgs[k];
    }
    vkUpdateDescriptorSets(device, 5, writes.data(), 0, nullptr);
    return matSet;
}

// WHAT EACH CASCADE DRAWS (RT_SHADOW_STATS=1), averaged over 120 frames and logged: per kind of caster its draws,
// instances and triangles; what was culled, whole draws and single members of instanced draws (ADR-0580); and the
// members smaller than two of the cascade's texels (a shadow too small to see)
namespace {
enum ShadowKind { SK_TERRAIN, SK_BUILDING, SK_TREE_CARDS, SK_SCENERY_SOLID, SK_SIM_BODY, SK_WALKER, SK_FURNITURE, SK_GROUND_PAINT,
                  SK_OTHER, SK_COUNT };
const char* const kShadowKindName[SK_COUNT] = {"terrain", "buildings", "tree cards (alpha-cut)", "scenery solid (wood, rocks, props)",
                                               "sim bodies (cars, buses, trains)", "walkers (crowd)", "furniture", "ground paint",
                                               "other"};
struct ShadowTally {
    double draws[SK_COUNT] = {}, instances[SK_COUNT] = {}, tris[SK_COUNT] = {};
    double tested = 0, culled = 0, unbounded = 0;          // items tested against the sides, culled, with no sphere
    double shadowOnly = 0, shadowOnlyTris = 0;            // the occluded (FLAG_SHADOW_ONLY) casters among the drawn
    double outsideInstances = 0, outsideTris = 0;         // instanced draws' members outside the cascade, left out
    double copiedRows = 0;                                // ...and the members kept, copied to rows of their own
    double tinyInstances = 0, tinyTris = 0;               // members under two texels across
    double cutSets = 0, cpuMs = 0, texel = 0;             // alpha-cut material sets allocated, recording time, texel (m)
};
ShadowTally shadowTally[RT_MAX_CASCADES];   // (the one renderer's; RT_SHADOW_STATS only)
int shadowTallyFrames = 0;
const bool kShadowStats = std::getenv("RT_SHADOW_STATS") != nullptr;
// (DrawClass's numbers, engine/components.h: 1 terrain, 2 structure, 3 scenery, 4 furniture, 5 ground paint, 6 sim body)
ShadowKind shadowKindOf(const DrawItem& item, bool cut) {
    if (item.terrain) return SK_TERRAIN;
    if (item.crowd) return SK_WALKER;
    switch (item.drawClass) {
        case 1: return SK_TERRAIN;
        case 2: return SK_BUILDING;
        case 3: return cut ? SK_TREE_CARDS : SK_SCENERY_SOLID;
        case 4: return SK_FURNITURE;
        case 5: return SK_GROUND_PAINT;
        case 6: return SK_SIM_BODY;
        default: return SK_OTHER;
    }
}
}  // namespace

void VulkanRenderer::Impl::buildShadowDraws() {
    static const bool shadowCullOff = std::getenv("RT_NO_SHADOW_CULL") != nullptr;   // A/B: every caster everywhere
    // A/B: an instanced draw goes whole into each cascade its sphere touches, as before ADR-0580
    static const bool memberCullOff = std::getenv("RT_NO_SHADOW_MEMBER_CULL") != nullptr;
    const auto t0 = std::chrono::steady_clock::now();
    for (std::vector<ShadowDraw>& v : shadowDraws) v.clear();
    for (std::vector<ShadowDraw>& v : sunGlassDraws) v.clear();
    const int cc = activeCascadeCount;
    for (int c = 0; c < cc && kShadowStats; ++c) shadowTally[c].texel += cascadeFits[c].radius * 2.0 / SHADOW_MAP_SIZE;
    for (uint32_t i = 0; i < static_cast<uint32_t>(drawQueue.size()) && cc > 0; ++i) {
        const DrawItem& item = drawQueue[i];
        const GpuMesh* m = meshes.get(item.mesh);
        if (!m || m->indexCount == 0) continue;
        if (item.crowd && !item.crowdShadow) continue;   // far travellers: beyond the cascades' reach
        // Debug-gizmo overlays (FLAG_OVERLAY), ground cover (FLAG_GRASS), the camera-turned impostor cards
        // (FLAG_IMPOSTOR_VIEWS: their shadow-only crossed cards cast theirs) and SPRITES (FLAG_ALPHA_FROM_MAP: a
        // particle's puff, a beacon's glow -- each cast its whole quad, a hard square under every dust cloud;
        // Glenn, 2026-11-05: "you can see the alpha channel space around them") cast no shadows.
        if (item.push.surfaceFlags[1] & (RenderMaterial::FLAG_OVERLAY | RenderMaterial::FLAG_GRASS |
                                         RenderMaterial::FLAG_IMPOSTOR_VIEWS | RenderMaterial::FLAG_ALPHA_FROM_MAP)) continue;
        if (item.drawClass == 7) continue;   // (Effect: glows, lenses, halos, the lightning's bolt -- light, not a body)
        const bool bounded = item.worldRadius >= 0 && !shadowCullOff;
        const Vec3 centre(item.worldCenter[0], item.worldCenter[1], item.worldCenter[2]);
        // a pane goes into the glass map, not the depth cascades (ADR-0658; with no glass pipeline, as before)
        const bool glass = sunGlassPipeline && !item.crowd && RenderMaterial::castsGlassShadow(item.opacity, item.push.surfaceFlags[1]);
        // a batch's members, each its own sphere (from its row: column-major, the bottom row data), once for every cascade
        const bool members = bounded && !memberCullOff && !item.crowd && item.instanceCount > 1 && m->bounds.radius > 0;
        bool spheresMade = false;
        for (int c = 0; c < cc; ++c) {
            ShadowTally& st = shadowTally[c];
            // a near/far pair's near half leaves the widest cascade to its far half (ADR-0584)
            if (!RenderMaterial::castsInCascade(item.push.surfaceFlags[1], c, cc)) continue;
            if (kShadowStats) { if (item.worldRadius >= 0) st.tested += 1; else st.unbounded += 1; }
            if (bounded && !sphereInCascade(cascadeFits[c], centre, item.worldRadius)) {
                if (kShadowStats) st.culled += 1;
                continue;
            }
            std::vector<ShadowDraw>& out = glass ? sunGlassDraws[c] : shadowDraws[c];
            if (!members) {
                out.push_back(ShadowDraw{i, item.firstInstance, item.instanceCount});
                continue;
            }
            if (!spheresMade) {
                shadowSpheres.resize(item.instanceCount);
                const Vec3& b = m->bounds.center;
                for (uint32_t k = 0; k < item.instanceCount; ++k) {
                    const float* M = instanceData.data() + static_cast<std::size_t>(item.firstInstance + k) * 16;
                    std::array<float, 4>& s = shadowSpheres[k];
                    for (int r = 0; r < 3; ++r)
                        s[r] = M[r] * static_cast<float>(b.x) + M[4 + r] * static_cast<float>(b.y) + M[8 + r] * static_cast<float>(b.z) + M[12 + r];
                    float scale2 = 0;
                    for (int col = 0; col < 3; ++col)
                        scale2 = std::max(scale2, M[col * 4] * M[col * 4] + M[col * 4 + 1] * M[col * 4 + 1] + M[col * 4 + 2] * M[col * 4 + 2]);
                    s[3] = static_cast<float>(m->bounds.radius) * std::sqrt(scale2);
                    // outside the widest box, outside them all (ADR-0583): marked once, never asked per cascade
                    if (sphereOutsideAllCascades(cascadeFits, cc, Vec3(s[0], s[1], s[2]), s[3])) s[3] = -1.0f;
                }
                spheresMade = true;
            }
            // a pair's far half outside the widest cascade: its members nearer than its fade-in's middle are cut by the
            // band there (mesh_shadow*), so they are left out here rather than sent to be cut fragment by fragment
            // (RenderSystem keeps them, shadow-only, for the widest; ADR-0584)
            const float* band = &item.push.features[12];
            const bool farHalfCut = (item.push.surfaceFlags[1] & RenderMaterial::FLAG_SHADOW_FAR_HALF) && band[1] > band[0] &&
                                    RenderMaterial::fadesInInCascade(item.push.surfaceFlags[1], c, cc);
            const float cut2 = 0.25f * (band[0] + band[1]) * (band[0] + band[1]);
            shadowKeep.clear();
            for (uint32_t k = 0; k < item.instanceCount; ++k) {
                const std::array<float, 4>& s = shadowSpheres[k];
                if (s[3] < 0.0f) continue;
                if (farHalfCut) {
                    const float* M = instanceData.data() + static_cast<std::size_t>(item.firstInstance + k) * 16;
                    const float dx = M[12] - static_cast<float>(frameEye.x), dy = M[13] - static_cast<float>(frameEye.y),
                                dz = M[14] - static_cast<float>(frameEye.z);
                    if (dx * dx + dy * dy + dz * dz < cut2) continue;
                }
                if (sphereInCascade(cascadeFits[c], Vec3(s[0], s[1], s[2]), s[3])) shadowKeep.push_back(item.firstInstance + k);
            }
            if (kShadowStats) {
                const double out = static_cast<double>(item.instanceCount - shadowKeep.size());
                st.outsideInstances += out;
                st.outsideTris += out * m->indexCount / 3.0;
            }
            if (shadowKeep.empty()) continue;
            if (shadowKeep.size() == item.instanceCount) {   // every member in: the item's own rows
                out.push_back(ShadowDraw{i, item.firstInstance, item.instanceCount});
                continue;
            }
            const uint32_t first = static_cast<uint32_t>(instanceData.size() / 16);
            instanceData.resize(instanceData.size() + shadowKeep.size() * 16);
            for (std::size_t k = 0; k < shadowKeep.size(); ++k)
                std::memcpy(instanceData.data() + (first + k) * 16, instanceData.data() + static_cast<std::size_t>(shadowKeep[k]) * 16,
                            16 * sizeof(float));
            if (kShadowStats) st.copiedRows += static_cast<double>(shadowKeep.size());
            out.push_back(ShadowDraw{i, first, static_cast<uint32_t>(shadowKeep.size())});
        }
    }
    // THE RAIN MAP'S CASTERS (ADR-0612): only on a frame it is drawn -- what stands still (the ground, buildings,
    // scenery, furniture: not a sim body or a walker moving through, nor ground paint, an overlay or grass), each whole
    // draw whose sphere meets the square round the camera
    rainDraws.clear();
    for (uint32_t i = 0; i < static_cast<uint32_t>(drawQueue.size()) && rainRedraw; ++i) {
        const DrawItem& item = drawQueue[i];
        const GpuMesh* m = meshes.get(item.mesh);
        if (!m || m->indexCount == 0 || item.crowd) continue;
        if (item.drawClass == 5 || item.drawClass == 6 || item.drawClass == 7)
            continue;   // (ground paint, sim bodies, effects -- the bolt: engine/components.h DrawClass)
        if (item.push.surfaceFlags[1] & (RenderMaterial::FLAG_OVERLAY | RenderMaterial::FLAG_GRASS |
                                         RenderMaterial::FLAG_IMPOSTOR_VIEWS | RenderMaterial::FLAG_ALPHA_FROM_MAP)) continue;
        Vec3 p;
        if (item.worldRadius >= 0 &&
            !sphereInCascadeBox(rainFit, Vec3(item.worldCenter[0], item.worldCenter[1], item.worldCenter[2]), item.worldRadius, p))
            continue;
        rainDraws.push_back(ShadowDraw{i, item.firstInstance, item.instanceCount});
    }
    shadowListMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// ONE DEPTH LIST into the bound shadow layer: a cascade's casters (`cascade` its number) or the rain map's (-1), seen
// through `viewProj` -- the pipeline each needs (alpha-cut or not, the vertex stride), the LOD band's cut, the draw
void VulkanRenderer::Impl::recordShadowList(VkCommandBuffer cmd, const std::vector<ShadowDraw>& list, const float* viewProj,
                                            int cascade, bool stats) {
    VkPipeline bound = VK_NULL_HANDLE;
    ShadowTally& st = shadowTally[std::max(0, cascade)];
    for (const ShadowDraw& d : list) {
        const DrawItem& item = drawQueue[d.item];
        GpuMesh* m = meshes.get(item.mesh);   // (buildShadowDraws took only items with a mesh)
        // alpha-cut surfaces (leaf cards) cut their shadow too, when their albedo map is bound
        const bool cut = (item.push.surfaceFlags[1] & RenderMaterial::FLAG_ALPHA_TEST) && item.textures[0].valid() &&
                         shadowAlphaPipeline && shadowAlphaPipelinePacked;
        // (a facade's front-only pane: culled where it faces the sun, in the cascades only -- the rain map's sky is
        // stopped by every pane; ADR-0658)
        const bool frontOnly = !cut && cascade >= 0 && (item.push.surfaceFlags[1] & RenderMaterial::FLAG_FRONT_ONLY) &&
                               shadowFrontOnlyPipeline && shadowFrontOnlyPipelinePacked;
        // (a skinned crowd kind: posed by its joint palettes, ADR-0691)
        const bool skin = item.crowd && item.crowdSkinned;
        if (skin && (!shadowSkinPipeline || !shadowSkinPipelinePacked || !crowdSet)) continue;
        const VkPipeline want = skin ? (m->packed ? shadowSkinPipelinePacked : shadowSkinPipeline)
                                : cut ? (m->packed ? shadowAlphaPipelinePacked : shadowAlphaPipeline)
                                    : frontOnly ? (m->packed ? shadowFrontOnlyPipelinePacked : shadowFrontOnlyPipeline)
                                                : (m->packed ? shadowPipelinePacked : shadowPipeline);
        if (want != bound) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, want);
            if (skin) vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowSkinLayout, 0, 1, &crowdSet, 0, nullptr);
            bound = want;
        }
        const VkPipelineLayout layout = skin ? shadowSkinLayout : cut ? shadowAlphaLayout : shadowPipelineLayout;
        if (cut) {
            const VkDescriptorSet ms = allocMaterialSet(item);
            if (ms == VK_NULL_HANDLE) continue;
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowAlphaLayout, 0, 1, &ms, 0, nullptr);
        }
        ShadowPush push;
        std::memcpy(push.lightViewProj, viewProj, sizeof(push.lightViewProj));
        // The model slot (the shaders read the model per instance) carries the LOD band cut:
        // [0] the camera, [1] the band (features[3]), [2].x the flag
        std::memset(push.model, 0, sizeof(push.model));
        if (item.push.surfaceFlags[1] & RenderMaterial::FLAG_LOD_BAND) {
            push.model[0] = static_cast<float>(frameEye.x);
            push.model[1] = static_cast<float>(frameEye.y);
            push.model[2] = static_cast<float>(frameEye.z);
            for (int k = 0; k < 4; ++k) push.model[4 + k] = item.push.features[12 + k];
            // (a pair's far half in the widest cascade: from the camera out, its fade-in edge left open, ADR-0584)
            if (cascade >= 0 && !RenderMaterial::fadesInInCascade(item.push.surfaceFlags[1], cascade, activeCascadeCount))
                push.model[4] = push.model[5] = 0.0f;
            push.model[8] = 1.0f;
        }
        if (skin) {   // (where the crowd's rows end and its skinned rows begin: the palettes' place, ADR-0691)
            std::memcpy(&push.model[12], &crowdRunRows, sizeof(float));
            std::memcpy(&push.model[13], &crowdSkinStart, sizeof(float));
        }
        vkCmdPushConstants(cmd, layout, cut ? (VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT) : VK_SHADER_STAGE_VERTEX_BIT,
                           0, sizeof(ShadowPush), &push);
        const VkBuffer vbs[2] = {m->vertexBuffer, item.crowd ? crowdInst.buf : instanceBuffers[currentFrame]};
        const VkDeviceSize offs[2] = {0, 0};
        vkCmdBindVertexBuffers(cmd, 0, 2, vbs, offs);
        vkCmdBindIndexBuffer(cmd, m->indexBuffer, 0, VK_INDEX_TYPE_UINT32);
        if (item.crowd)   // (the near walkers: their count crowd.comp's, ADR-0528)
            vkCmdDrawIndexedIndirect(cmd, crowdCmds.buf, VkDeviceSize(item.crowdCmd) * 20u, 1, 20);
        else
            vkCmdDrawIndexed(cmd, m->indexCount, d.instanceCount, 0, 0, d.firstInstance);
        if (stats) {
            const ShadowKind k = shadowKindOf(item, cut);
            const double meshTris = m->indexCount / 3.0;
            // (a crowd draw's count is on the GPU: one draw, its instances unknown here)
            const double n = item.crowd ? 0.0 : d.instanceCount;
            st.draws[k] += 1;
            st.instances[k] += n;
            st.tris[k] += meshTris * n;
            if (cut) st.cutSets += 1;
            if (item.push.surfaceFlags[1] & RenderMaterial::FLAG_SHADOW_ONLY) {
                st.shadowOnly += 1;
                st.shadowOnlyTris += meshTris * n;
            }
            const float tiny = 2.0f * static_cast<float>(cascadeFits[std::max(0, cascade)].radius * 2.0 / SHADOW_MAP_SIZE);
            if (!item.crowd && d.instanceCount == 1 && item.instanceCount == 1 && item.worldRadius >= 0 &&
                2.0f * item.worldRadius < tiny) {
                st.tinyInstances += 1;
                st.tinyTris += meshTris;
            } else if (!item.crowd && item.instanceCount > 1 && m->bounds.radius > 0) {
                for (uint32_t i = 0; i < d.instanceCount; ++i) {
                    const float* M = instanceData.data() + static_cast<std::size_t>(d.firstInstance + i) * 16;
                    float scale2 = 0;
                    for (int col = 0; col < 3; ++col)
                        scale2 = std::max(scale2, M[col * 4] * M[col * 4] + M[col * 4 + 1] * M[col * 4 + 1] + M[col * 4 + 2] * M[col * 4 + 2]);
                    if (2.0f * static_cast<float>(m->bounds.radius) * std::sqrt(scale2) < tiny) { st.tinyInstances += 1; st.tinyTris += meshTris; }
                }
            }
        }
    }
}

// THE GLASS MAP'S PANES (ADR-0658) into the bound layer: each pane's transmittance, 1 - 0.4 x opacity (ADR-0648), in the
// push's spare column for the fragment stage
void VulkanRenderer::Impl::recordGlassList(VkCommandBuffer cmd, const std::vector<ShadowDraw>& list, const float* viewProj) {
    VkPipeline bound = VK_NULL_HANDLE;
    for (const ShadowDraw& d : list) {
        const DrawItem& item = drawQueue[d.item];
        GpuMesh* m = meshes.get(item.mesh);
        const VkPipeline want = m->packed ? sunGlassPipelinePacked : sunGlassPipeline;
        if (want != bound) { vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, want); bound = want; }
        ShadowPush push;
        std::memcpy(push.lightViewProj, viewProj, sizeof(push.lightViewProj));
        std::memset(push.model, 0, sizeof(push.model));
        const float T = 1.0f - 0.4f * std::clamp(item.opacity, 0.0f, 1.0f);
        push.model[12] = push.model[13] = push.model[14] = T;
        vkCmdPushConstants(cmd, sunGlassPipelineLayout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(ShadowPush), &push);
        const VkBuffer vbs[2] = {m->vertexBuffer, instanceBuffers[currentFrame]};
        const VkDeviceSize offs[2] = {0, 0};
        vkCmdBindVertexBuffers(cmd, 0, 2, vbs, offs);
        vkCmdBindIndexBuffer(cmd, m->indexBuffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, m->indexCount, d.instanceCount, 0, 0, d.firstInstance);
    }
}

void VulkanRenderer::Impl::recordShadowPass(VkCommandBuffer cmd) {
    // Render every cascade layer so all are in READ_ONLY layout for sampling;
    // inactive cascades are cleared only (no draws). cascadeCount==0 => sun casts
    // no shadow, but the clears still leave the array valid to sample (lit).
    VkViewport viewport{0, 0, float(SHADOW_MAP_SIZE), float(SHADOW_MAP_SIZE), 0.0f, 1.0f};
    VkRect2D scissor{{0, 0}, {SHADOW_MAP_SIZE, SHADOW_MAP_SIZE}};
    for (int c = 0; c < RT_MAX_CASCADES; ++c) {
        const auto statT0 = std::chrono::steady_clock::now();
        ShadowTally& st = shadowTally[c];
        VkClearValue clear{};
        clear.depthStencil = {1.0f, 0};
        VkRenderPassBeginInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        rp.renderPass = shadowRenderPass;
        rp.framebuffer = shadowFramebuffers[c];
        rp.renderArea.extent = {SHADOW_MAP_SIZE, SHADOW_MAP_SIZE};
        rp.clearValueCount = 1;
        rp.pClearValues = &clear;
        vkCmdBeginRenderPass(cmd, &rp, VK_SUBPASS_CONTENTS_INLINE);

        if (c < activeCascadeCount) {
            vkCmdSetViewport(cmd, 0, 1, &viewport);
            vkCmdSetScissor(cmd, 0, 1, &scissor);
            vkCmdSetDepthBias(cmd, shadowDepthBiasConst, 0.0f, shadowDepthBiasSlope);
            recordShadowList(cmd, shadowDraws[c], cpuGlobals.cascadeVP[c], c, kShadowStats);
        }
        vkCmdEndRenderPass(cmd);
        // ...and its glass map layer (ADR-0658): cleared to "no pane" whether or not the cascade is in use
        if (sunGlassRenderPass) {
            std::array<VkClearValue, 2> gc{};
            gc[0].color.uint32[0] = 0x3F800000u;   // (1.0f: no pane nearer than anything)
            gc[0].color.uint32[1] = 0xFFFFFFFFu;   // (all the sun through)
            gc[1].depthStencil = {1.0f, 0};
            VkRenderPassBeginInfo gp{};
            gp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
            gp.renderPass = sunGlassRenderPass;
            gp.framebuffer = sunGlassFramebuffers[c];
            gp.renderArea.extent = {SUN_GLASS_MAP_SIZE, SUN_GLASS_MAP_SIZE};
            gp.clearValueCount = static_cast<uint32_t>(gc.size());
            gp.pClearValues = gc.data();
            vkCmdBeginRenderPass(cmd, &gp, VK_SUBPASS_CONTENTS_INLINE);
            if (c < activeCascadeCount && !sunGlassDraws[c].empty()) {
                const VkViewport gv{0, 0, float(SUN_GLASS_MAP_SIZE), float(SUN_GLASS_MAP_SIZE), 0.0f, 1.0f};
                const VkRect2D gs{{0, 0}, {SUN_GLASS_MAP_SIZE, SUN_GLASS_MAP_SIZE}};
                vkCmdSetViewport(cmd, 0, 1, &gv);
                vkCmdSetScissor(cmd, 0, 1, &gs);
                vkCmdSetDepthBias(cmd, 0.0f, 0.0f, 0.0f);
                recordGlassList(cmd, sunGlassDraws[c], cpuGlobals.cascadeVP[c]);
            }
            vkCmdEndRenderPass(cmd);
        }
        gpuMark(cmd, kGpuMarks + 1 + c);
        if (kShadowStats) st.cpuMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - statT0).count();
    }
    // THE RAIN MAP (ADR-0612): drawn only on a frame it is due (the camera moved a step, or the rain began); cleared once
    // so the layer can be sampled from the first frame; else left as it is -- no pass at all while it is dry
    if (rainRedraw || !rainCleared) {
        VkClearValue clear{};
        clear.depthStencil = {1.0f, 0};
        VkRenderPassBeginInfo rp{};
        rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        rp.renderPass = shadowRenderPass;
        rp.framebuffer = shadowFramebuffers[RAIN_LAYER];
        rp.renderArea.extent = {SHADOW_MAP_SIZE, SHADOW_MAP_SIZE};
        rp.clearValueCount = 1;
        rp.pClearValues = &clear;
        vkCmdBeginRenderPass(cmd, &rp, VK_SUBPASS_CONTENTS_INLINE);
        if (rainRedraw) {
            vkCmdSetViewport(cmd, 0, 1, &viewport);
            vkCmdSetScissor(cmd, 0, 1, &scissor);
            vkCmdSetDepthBias(cmd, 0.0f, 0.0f, 0.0f);
            recordShadowList(cmd, rainDraws, cpuGlobals.rainVP, -1, false);
            ++rainDrawnFrames;
        }
        vkCmdEndRenderPass(cmd);
        rainCleared = true;
        rainRedraw = false;
    }
    if (rainOn) ++rainKeptFrames;
    if (kShadowStats && ++shadowTallyFrames == 120) {
        const double n = shadowTallyFrames;
        for (int c = 0; c < activeCascadeCount; ++c) {
            const ShadowTally& st = shadowTally[c];
            double draws = 0, tris = 0;
            for (int k = 0; k < SK_COUNT; ++k) { draws += st.draws[k]; tris += st.tris[k]; }
            std::string kinds;
            char buf[256];
            for (int k = 0; k < SK_COUNT; ++k) {
                if (st.draws[k] <= 0) continue;
                std::snprintf(buf, sizeof buf, "\n    %-36s %7.0f draws %8.0f instances %9.0f k tris", kShadowKindName[k], st.draws[k] / n,
                              st.instances[k] / n, st.tris[k] / n / 1000.0);
                kinds += buf;
            }
            LOG_INFO("[shadow] cascade %d (texel %.1f cm, %.0f m across): %.0f draws, %.0f k tris, recording %.2f ms on the CPU | "
                     "tested %.0f, culled %.0f, no sphere %.0f | shadow-only (occluded) %.0f draws %.0f k tris | "
                     "instanced draws' members left out %.0f (%.0f k tris), kept on rows of their own %.0f | under 2 texels %.0f "
                     "(%.0f k tris) | alpha-cut sets %.0f%s",
                     c, st.texel / n * 100.0, st.texel / n * SHADOW_MAP_SIZE, draws / n, tris / n / 1000.0, st.cpuMs / n,
                     st.tested / n, st.culled / n, st.unbounded / n, st.shadowOnly / n, st.shadowOnlyTris / n / 1000.0,
                     st.outsideInstances / n, st.outsideTris / n / 1000.0, st.copiedRows / n, st.tinyInstances / n,
                     st.tinyTris / n / 1000.0, st.cutSets / n, kinds.c_str());
        }
        for (ShadowTally& st : shadowTally) st = ShadowTally{};
        shadowTallyFrames = 0;
    }
}

// ---- swapchain lifecycle ----

void VulkanRenderer::Impl::cleanupSwapchain() {
    destroyTaaTargets();   // (the temporal histories, ADR-0661)
    for (int i = 0; i < 2; ++i) {
        if (bloomFramebuffer[i]) vkDestroyFramebuffer(device, bloomFramebuffer[i], nullptr);
        if (bloomView[i]) vkDestroyImageView(device, bloomView[i], nullptr);
        if (bloomImage[i]) vkDestroyImage(device, bloomImage[i], nullptr);
        if (bloomMemory[i]) vkFreeMemory(device, bloomMemory[i], nullptr);
        bloomFramebuffer[i] = VK_NULL_HANDLE;
        bloomView[i] = VK_NULL_HANDLE;
        bloomImage[i] = VK_NULL_HANDLE;
        bloomMemory[i] = VK_NULL_HANDLE;
    }
    if (ssrFramebuffer) vkDestroyFramebuffer(device, ssrFramebuffer, nullptr);
    if (ssrView) vkDestroyImageView(device, ssrView, nullptr);
    if (ssrImage) vkDestroyImage(device, ssrImage, nullptr);
    if (ssrMemory) vkFreeMemory(device, ssrMemory, nullptr);
    ssrFramebuffer = VK_NULL_HANDLE;
    ssrView = VK_NULL_HANDLE;
    ssrImage = VK_NULL_HANDLE;
    ssrMemory = VK_NULL_HANDLE;
    if (glassFramebuffer) vkDestroyFramebuffer(device, glassFramebuffer, nullptr);
    glassFramebuffer = VK_NULL_HANDLE;
    for (VkImageView* v : {&rtRawView, &rtOutView, &glassGbufView, &glassDepthView, &rtGlassRawView, &rtGlassOutView, &lampMaskView, &rainLightView}) {
        if (*v) vkDestroyImageView(device, *v, nullptr);
        *v = VK_NULL_HANDLE;
    }
    for (VkImage* i : {&rtRawImage, &rtOutImage, &glassGbufImage, &glassDepthImage, &rtGlassRawImage, &rtGlassOutImage, &lampMaskImage, &rainLightImage}) {
        if (*i) vkDestroyImage(device, *i, nullptr);
        *i = VK_NULL_HANDLE;
    }
    for (VkDeviceMemory* m : {&rtRawMemory, &rtOutMemory, &glassGbufMemory, &glassDepthMemory, &rtGlassRawMemory, &rtGlassOutMemory,
                              &lampMaskMemory, &rainLightMemory}) {
        if (*m) vkFreeMemory(device, *m, nullptr);
        *m = VK_NULL_HANDLE;
    }
    if (cloudFramebuffer) vkDestroyFramebuffer(device, cloudFramebuffer, nullptr);
    if (cloudCompositeFramebuffer) vkDestroyFramebuffer(device, cloudCompositeFramebuffer, nullptr);
    if (cloudView) vkDestroyImageView(device, cloudView, nullptr);
    if (cloudImage) vkDestroyImage(device, cloudImage, nullptr);
    if (cloudMemory) vkFreeMemory(device, cloudMemory, nullptr);
    if (cloudDepthView) vkDestroyImageView(device, cloudDepthView, nullptr);
    if (cloudDepthImage) vkDestroyImage(device, cloudDepthImage, nullptr);
    if (cloudDepthMemory) vkFreeMemory(device, cloudDepthMemory, nullptr);
    cloudDepthView = VK_NULL_HANDLE;
    cloudDepthImage = VK_NULL_HANDLE;
    cloudDepthMemory = VK_NULL_HANDLE;
    cloudFramebuffer = VK_NULL_HANDLE;
    cloudCompositeFramebuffer = VK_NULL_HANDLE;
    cloudView = VK_NULL_HANDLE;
    cloudImage = VK_NULL_HANDLE;
    cloudMemory = VK_NULL_HANDLE;
    for (int h = 0; h < 2; ++h) {
        if (cloudHistFramebuffer[h]) vkDestroyFramebuffer(device, cloudHistFramebuffer[h], nullptr);
        if (cloudHistView[h]) vkDestroyImageView(device, cloudHistView[h], nullptr);
        if (cloudHistImage[h]) vkDestroyImage(device, cloudHistImage[h], nullptr);
        if (cloudHistMemory[h]) vkFreeMemory(device, cloudHistMemory[h], nullptr);
        cloudHistFramebuffer[h] = VK_NULL_HANDLE;
        cloudHistView[h] = VK_NULL_HANDLE;
        cloudHistImage[h] = VK_NULL_HANDLE;
        cloudHistMemory[h] = VK_NULL_HANDLE;
    }
    if (dofFramebuffer) vkDestroyFramebuffer(device, dofFramebuffer, nullptr);
    if (dofView) vkDestroyImageView(device, dofView, nullptr);
    if (dofImage) vkDestroyImage(device, dofImage, nullptr);
    if (dofMemory) vkFreeMemory(device, dofMemory, nullptr);
    dofFramebuffer = VK_NULL_HANDLE;
    dofView = VK_NULL_HANDLE;
    dofImage = VK_NULL_HANDLE;
    dofMemory = VK_NULL_HANDLE;
    if (aoFramebuffer) vkDestroyFramebuffer(device, aoFramebuffer, nullptr);
    if (aoView) vkDestroyImageView(device, aoView, nullptr);
    if (aoImage) vkDestroyImage(device, aoImage, nullptr);
    if (aoMemory) vkFreeMemory(device, aoMemory, nullptr);
    aoFramebuffer = VK_NULL_HANDLE;
    aoView = VK_NULL_HANDLE;
    aoImage = VK_NULL_HANDLE;
    aoMemory = VK_NULL_HANDLE;
    if (aoBlurFramebuffer) vkDestroyFramebuffer(device, aoBlurFramebuffer, nullptr);
    if (aoBlurView) vkDestroyImageView(device, aoBlurView, nullptr);
    if (aoBlurImage) vkDestroyImage(device, aoBlurImage, nullptr);
    if (aoBlurMemory) vkFreeMemory(device, aoBlurMemory, nullptr);
    aoBlurFramebuffer = VK_NULL_HANDLE;
    aoBlurView = VK_NULL_HANDLE;
    aoBlurImage = VK_NULL_HANDLE;
    aoBlurMemory = VK_NULL_HANDLE;
    if (normalView) vkDestroyImageView(device, normalView, nullptr);
    if (normalImage) vkDestroyImage(device, normalImage, nullptr);
    if (normalMemory) vkFreeMemory(device, normalMemory, nullptr);
    normalView = VK_NULL_HANDLE;
    normalImage = VK_NULL_HANDLE;
    normalMemory = VK_NULL_HANDLE;
    if (motionView) vkDestroyImageView(device, motionView, nullptr);
    if (motionImage) vkDestroyImage(device, motionImage, nullptr);
    if (motionMemory) vkFreeMemory(device, motionMemory, nullptr);
    motionView = VK_NULL_HANDLE;
    motionImage = VK_NULL_HANDLE;
    motionMemory = VK_NULL_HANDLE;
    if (sceneFramebuffer) vkDestroyFramebuffer(device, sceneFramebuffer, nullptr);
    sceneFramebuffer = VK_NULL_HANDLE;
    if (prepassFramebuffer) vkDestroyFramebuffer(device, prepassFramebuffer, nullptr);
    prepassFramebuffer = VK_NULL_HANDLE;
    destroyUpscaler();   // (FSR 2's context and its targets, ADR-0664)
    if (hdrView) vkDestroyImageView(device, hdrView, nullptr);
    if (hdrImage) vkDestroyImage(device, hdrImage, nullptr);
    if (hdrMemory) vkFreeMemory(device, hdrMemory, nullptr);
    hdrView = VK_NULL_HANDLE;
    hdrImage = VK_NULL_HANDLE;
    hdrMemory = VK_NULL_HANDLE;
    if (depthView) vkDestroyImageView(device, depthView, nullptr);
    if (depthImage) vkDestroyImage(device, depthImage, nullptr);
    if (depthMemory) vkFreeMemory(device, depthMemory, nullptr);
    depthView = VK_NULL_HANDLE;
    depthImage = VK_NULL_HANDLE;
    depthMemory = VK_NULL_HANDLE;
    for (VkFramebuffer fb : framebuffers) if (fb) vkDestroyFramebuffer(device, fb, nullptr);
    framebuffers.clear();
    for (VkImageView view : swapchainImageViews) if (view) vkDestroyImageView(device, view, nullptr);
    swapchainImageViews.clear();
    if (captureBuffer) vkDestroyBuffer(device, captureBuffer, nullptr);
    if (captureMemory) vkFreeMemory(device, captureMemory, nullptr);
    captureBuffer = VK_NULL_HANDLE;
    captureMemory = VK_NULL_HANDLE;
    captureCapacity = 0;
    if (swapchain) { vkDestroySwapchainKHR(device, swapchain, nullptr); swapchain = VK_NULL_HANDLE; }
}

// the upscaler's inputs pass's bindings (fsr2_inputs.comp): 0-2 and 6 read, 3-5 and 7 written
static VkDescriptorType fsrInputsBindingType(uint32_t binding) {
    return binding < 3 || binding == 6 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER : VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
}

// THE UPSCALE'S DETAIL BIAS (ADR-0664; one value, from here, since ADR-0666): upscaling, a render pixel covers more of
// the scene than a window pixel, so texture mips and procedural detail would blur and fade as at the smaller size.
// FSR 2's guidance, log2(render / display) - 1 (-1.58 at quality; 0 at native), is the mip bias of the screen's
// textures (materialSampler: the materials, terrain layers included, and the terrain's normal, cover and macro maps),
// and 2^bias scales the pixel footprint the procedural surfaces fade their fine detail by (asphalt grain, the terrain's
// relief: g.taaJitter.w). RT_FSR_LODBIAS sets another bias for the A/B.
float VulkanRenderer::Impl::upscaleLodBias() const {
    if (upscaleMode == 0) return 0.0f;
    if (const char* e = std::getenv("RT_FSR_LODBIAS")) return static_cast<float>(std::atof(e));
    return static_cast<float>(std::log2(static_cast<double>(renderExtent.width) / std::max(1u, swapchainExtent.width)) - 1.0);
}

// THE UPSCALER (ADR-0664): the screen's textures' sampler with the render size's LOD bias, and -- upscaling -- FSR 2's or
// DLSS's context and the compute pass that prepares their inputs. Called at init and on every resize or change of
// preset (the swapchain's recreation: a preset is a new render size).
bool VulkanRenderer::Impl::createUpscaler() {
    if (materialSampler) vkDestroySampler(device, materialSampler, nullptr);
    materialSampler = VK_NULL_HANDLE;
    detailBias = upscaleLodBias();
    {   // (the textures as sharp as at display size)
        VkSamplerCreateInfo sm{};
        sm.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        sm.magFilter = VK_FILTER_LINEAR;
        sm.minFilter = VK_FILTER_LINEAR;
        sm.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
        sm.addressModeU = sm.addressModeV = sm.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
        sm.maxLod = VK_LOD_CLAMP_NONE;
        sm.mipLodBias = detailBias;
        if (vkCreateSampler(device, &sm, nullptr, &materialSampler) != VK_SUCCESS) materialSampler = VK_NULL_HANDLE;
    }
    updateGlobalTerrainNormalDescriptor();   // (the terrain's maps through it too: they named the sampler just remade)
    if (upscaleMode == 0) return true;
    if (postOverlayRenderPass && !postOverlayFramebuffer && postOwnView) {   // (at init the pass came after the image)
        VkFramebufferCreateInfo fb{};
        fb.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        fb.renderPass = postOverlayRenderPass;
        fb.attachmentCount = 1;
        fb.pAttachments = &postOwnView;
        fb.width = swapchainExtent.width;
        fb.height = swapchainExtent.height;
        fb.layers = 1;
        if (vkCreateFramebuffer(device, &fb, nullptr, &postOverlayFramebuffer) != VK_SUCCESS) postOverlayFramebuffer = VK_NULL_HANDLE;
    }
    if (!fsrInputsPipe) {   // the inputs' pass (fsr2_inputs.comp, FSR 2's and DLSS's), made once
        std::array<VkDescriptorSetLayoutBinding, 8> b{};
        for (uint32_t i = 0; i < 8; ++i) {
            b[i].binding = i;
            b[i].descriptorType = fsrInputsBindingType(i);
            b[i].descriptorCount = 1;
            b[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        }
        VkDescriptorSetLayoutCreateInfo li{};
        li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        li.bindingCount = static_cast<uint32_t>(b.size());
        li.pBindings = b.data();
        const VkDescriptorPoolSize sizes[2] = {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 4}, {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 4}};
        VkDescriptorPoolCreateInfo pi{};
        pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        pi.maxSets = 1;
        pi.poolSizeCount = 2;
        pi.pPoolSizes = sizes;
        const VkPushConstantRange pr{VK_SHADER_STAGE_COMPUTE_BIT, 0, 96};
        VkPipelineLayoutCreateInfo pl{};
        pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl.setLayoutCount = 1;
        pl.pSetLayouts = &fsrInputsSetLayout;
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &pr;
        VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/fsr2_inputs.comp.spv");
        bool ok = mod && vkCreateDescriptorSetLayout(device, &li, nullptr, &fsrInputsSetLayout) == VK_SUCCESS &&
                  vkCreateDescriptorPool(device, &pi, nullptr, &fsrInputsPool) == VK_SUCCESS &&
                  vkCreatePipelineLayout(device, &pl, nullptr, &fsrInputsLayout) == VK_SUCCESS;
        if (ok) {
            VkDescriptorSetAllocateInfo a{};
            a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            a.descriptorPool = fsrInputsPool;
            a.descriptorSetCount = 1;
            a.pSetLayouts = &fsrInputsSetLayout;
            VkComputePipelineCreateInfo ci{};
            ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
            ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
            ci.stage.module = mod;
            ci.stage.pName = "main";
            ci.layout = fsrInputsLayout;
            ok = vkAllocateDescriptorSets(device, &a, &fsrInputsSet) == VK_SUCCESS &&
                 vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &fsrInputsPipe) == VK_SUCCESS;
        }
        if (mod) vkDestroyShaderModule(device, mod, nullptr);
        if (!ok) {
            LOG_ERROR("[vulkan] the upscaler's inputs pass failed: upscaling off");
            fsrInputsPipe = VK_NULL_HANDLE;
            return true;
        }
    }
    {   // its targets are new with every size
        const VkDescriptorImageInfo imgs[8] = {
            {gbufferSampler, motionView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
            {gbufferSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL},
            {gbufferSampler, hdrView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
            {VK_NULL_HANDLE, fsrMotionView, VK_IMAGE_LAYOUT_GENERAL},
            {VK_NULL_HANDLE, fsrReactiveView, VK_IMAGE_LAYOUT_GENERAL},
            {VK_NULL_HANDLE, fsrDepthView, VK_IMAGE_LAYOUT_GENERAL},
            {compositeSampler, ssrView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},   // (as the resolve reads it)
            {VK_NULL_HANDLE, fsrColorView, VK_IMAGE_LAYOUT_GENERAL}};
        std::array<VkWriteDescriptorSet, 8> w{};
        for (uint32_t i = 0; i < 8; ++i) {
            w[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[i].dstSet = fsrInputsSet;
            w[i].dstBinding = i;
            w[i].descriptorType = fsrInputsBindingType(i);
            w[i].descriptorCount = 1;
            w[i].pImageInfo = &imgs[i];
        }
        vkUpdateDescriptorSets(device, static_cast<uint32_t>(w.size()), w.data(), 0, nullptr);
    }
    if (upscaleMode >= 4) {   // DLSS (ADR-0665)
#ifdef RT_HAVE_DLSS
        std::string why;
        static const bool off = [] { const char* e = std::getenv("RT_DLSS"); return e && e[0] == '0'; }();   // (the A/B)
        if (off) why = "RT_DLSS=0";
        bool ok = !off && (dlss.started() || dlss.start(instance, physicalDevice, device, why));
        if (ok) {   // the feature is made by a command buffer of its own, waited for
            VkCommandBufferAllocateInfo cba{};
            cba.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
            cba.commandPool = commandPool;
            cba.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
            cba.commandBufferCount = 1;
            VkCommandBuffer cmd = VK_NULL_HANDLE;
            ok = vkAllocateCommandBuffers(device, &cba, &cmd) == VK_SUCCESS;
            if (ok) {
                VkCommandBufferBeginInfo begin{};
                begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                vkBeginCommandBuffer(cmd, &begin);
                static const rt::dlss::Quality kQuality[4] = {rt::dlss::Quality::Quality, rt::dlss::Quality::Balanced,
                                                              rt::dlss::Quality::Performance, rt::dlss::Quality::Dlaa};
                ok = dlss.create(cmd, renderExtent.width, renderExtent.height, swapchainExtent.width,
                                 swapchainExtent.height, kQuality[std::clamp(upscaleMode - 4, 0, 3)], why);
                vkEndCommandBuffer(cmd);
                VkSubmitInfo submit{};
                submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
                submit.commandBufferCount = 1;
                submit.pCommandBuffers = &cmd;
                vkQueueSubmit(graphicsQueue, 1, &submit, VK_NULL_HANDLE);
                vkQueueWaitIdle(graphicsQueue);
                vkFreeCommandBuffers(device, commandPool, 1, &cmd);
            }
        }
        if (!ok) {   // (the next frame's beginFrame maps the preset to its fallback and resizes)
            LOG_WARN("[vulkan] DLSS unavailable (%s): its presets fall back to FSR 2 at the same size, DLAA to native",
                     why.c_str());
            dlssBroken = true;
            return true;
        }
        dlssLive = true;
        dlssReset = true;
        LOG_INFO("[vulkan] DLSS (ADR-0665): %ux%u -> %ux%u", renderExtent.width, renderExtent.height,
                 swapchainExtent.width, swapchainExtent.height);
#else
        dlssBroken = true;
#endif
        return true;
    }
#ifdef RT_HAVE_FSR2
    if (!storageWithoutFormat) {
        LOG_WARN("[vulkan] FSR 2 needs format-less storage images, which this device lacks: upscaling off");
        fsrBroken = true;
        return true;
    }
    // the context: HDR colour (pre-exposed: the dispatch says 1), reverse-Z depth, motion at render size
    const std::size_t scratch = ffxFsr2GetScratchMemorySizeVK(physicalDevice);
    fsrScratch.assign(scratch, 0);
    FfxFsr2ContextDescription d{};
    if (ffxFsr2GetInterfaceVK(&d.callbacks, fsrScratch.data(), scratch, physicalDevice, vkGetDeviceProcAddr) != FFX_OK) {
        LOG_ERROR("[vulkan] FSR 2: no Vulkan interface: upscaling off");
        fsrBroken = true;
        return true;
    }
    d.device = ffxGetDeviceVK(device);
    d.maxRenderSize = {renderExtent.width, renderExtent.height};
    d.displaySize = {swapchainExtent.width, swapchainExtent.height};
    d.flags = FFX_FSR2_ENABLE_HIGH_DYNAMIC_RANGE | FFX_FSR2_ENABLE_DEPTH_INVERTED;
    if (ffxFsr2ContextCreate(&fsrContext, &d) != FFX_OK) {
        LOG_ERROR("[vulkan] FSR 2: the context failed: upscaling off");
        fsrBroken = true;
        return true;
    }
    fsrLive = true;
    fsrReset = true;
    LOG_INFO("[vulkan] FSR 2 (ADR-0664): %ux%u -> %ux%u", renderExtent.width, renderExtent.height, swapchainExtent.width,
             swapchainExtent.height);
#endif
    return true;
}

void VulkanRenderer::Impl::destroyUpscaler() {
#ifdef RT_HAVE_DLSS
    dlss.release();   // (the feature; NGX itself stays up for the device's life)
#endif
    dlssLive = false;
#ifdef RT_HAVE_FSR2
    if (fsrLive) {
        vkDeviceWaitIdle(device);
        ffxFsr2ContextDestroy(&fsrContext);
        fsrLive = false;
    }
#endif
    auto drop = [&](VkImage& image, VkDeviceMemory& memory, VkImageView& view) {
        if (view) vkDestroyImageView(device, view, nullptr);
        if (image) vkDestroyImage(device, image, nullptr);
        if (memory) vkFreeMemory(device, memory, nullptr);
        view = VK_NULL_HANDLE;
        image = VK_NULL_HANDLE;
        memory = VK_NULL_HANDLE;
    };
    if (postOverlayFramebuffer) vkDestroyFramebuffer(device, postOverlayFramebuffer, nullptr);
    postOverlayFramebuffer = VK_NULL_HANDLE;
    drop(postOwnImage, postOwnMemory, postOwnView);
    drop(fsrMotionImage, fsrMotionMemory, fsrMotionView);
    drop(fsrReactiveImage, fsrReactiveMemory, fsrReactiveView);
    drop(fsrDepthImage, fsrDepthMemory, fsrDepthView);
    drop(fsrColorImage, fsrColorMemory, fsrColorView);
    postImage = VK_NULL_HANDLE;
    postView = VK_NULL_HANDLE;
}

// FSR 2, this frame (ADR-0664): its inputs prepared at render size, then its dispatch into the display-size post image
void VulkanRenderer::Impl::recordUpscale(VkCommandBuffer cmd) {
    upscaleSsrFrame = false;
    const bool viaDlss = dlssFrame && dlssLive && fsrInputsPipe;
    const bool viaFsr = fsrFrame && fsrLive && fsrInputsPipe;
    if (upscaleMode > 0 && postOwnImage && !viaDlss && !viaFsr) {
        // (a debug view, the wireframe, or no FSR 2: the render-size frame stretched to the display size as it is)
        const VkImageLayout was = postOwnFresh ? VK_IMAGE_LAYOUT_UNDEFINED : VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        std::array<VkImageMemoryBarrier, 2> b{};
        for (VkImageMemoryBarrier& ib : b) {
            ib.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            ib.srcQueueFamilyIndex = ib.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            ib.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        }
        b[0].image = hdrImage;
        b[0].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_SHADER_WRITE_BIT;
        b[0].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        b[0].oldLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        b[0].newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        b[1].image = postOwnImage;
        b[1].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        b[1].dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        b[1].oldLayout = was;
        b[1].newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT |
                                      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 2, b.data());
        VkImageBlit blit{};
        blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        blit.dstSubresource = blit.srcSubresource;
        blit.srcOffsets[1] = {static_cast<int32_t>(renderExtent.width), static_cast<int32_t>(renderExtent.height), 1};
        blit.dstOffsets[1] = {static_cast<int32_t>(swapchainExtent.width), static_cast<int32_t>(swapchainExtent.height), 1};
        vkCmdBlitImage(cmd, hdrImage, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, postOwnImage,
                       VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &blit, VK_FILTER_LINEAR);
        for (VkImageMemoryBarrier& ib : b) {
            ib.srcAccessMask = ib.dstAccessMask == VK_ACCESS_TRANSFER_READ_BIT ? VK_ACCESS_TRANSFER_READ_BIT : VK_ACCESS_TRANSFER_WRITE_BIT;
            ib.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
            ib.oldLayout = ib.newLayout;
            ib.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        }
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT,
                             VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, nullptr, 0,
                             nullptr, 2, b.data());
        postOwnFresh = false;
        return;
    }
    if (!viaDlss && !viaFsr) return;
    auto barrier = [&](VkImage image, VkImageLayout from, VkImageLayout to, VkAccessFlags src, VkAccessFlags dst,
                       VkPipelineStageFlags srcStage, VkPipelineStageFlags dstStage) {
        VkImageMemoryBarrier ib{};
        ib.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        ib.srcAccessMask = src;
        ib.dstAccessMask = dst;
        ib.oldLayout = from;
        ib.newLayout = to;
        ib.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        ib.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        ib.image = image;
        ib.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(cmd, srcStage, dstStage, 0, 0, nullptr, 0, nullptr, 1, &ib);
    };
    const VkImageLayout was = fsrImagesFresh ? VK_IMAGE_LAYOUT_UNDEFINED : VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    const VkPipelineStageFlags anyRead = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    for (VkImage image : {fsrMotionImage, fsrReactiveImage, fsrDepthImage, fsrColorImage})
        barrier(image, was, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_SHADER_WRITE_BIT, anyRead,
                VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
    struct { float reproject[16]; float p[4]; float q[4]; } push{};
    std::memcpy(push.reproject, cpuGlobals.taaReproject, sizeof(push.reproject));
    push.p[0] = cpuGlobals.taaJitter[0];
    push.p[1] = cpuGlobals.taaJitter[1];
    push.p[2] = (taaGuards & 1) ? taaGuardPulls()[0] : 0.0f;
    push.p[3] = (taaGuards & 2) ? taaGuardPulls()[1] : 0.0f;
    // (the reflections into the upscaler's colour, before it: ADR-0666; RT_SSR_AFTER_UPSCALE=1 the A/B, the old way)
    static const bool ssrAfter = [] { const char* e = std::getenv("RT_SSR_AFTER_UPSCALE"); return e && e[0] == '1'; }();
    upscaleSsrFrame = ssrEnabledFrame && !ssrAfter;
    push.q[0] = upscaleSsrFrame ? 1.0f : 0.0f;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, fsrInputsPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, fsrInputsLayout, 0, 1, &fsrInputsSet, 0, nullptr);
    vkCmdPushConstants(cmd, fsrInputsLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
    vkCmdDispatch(cmd, (renderExtent.width + 7) / 8, (renderExtent.height + 7) / 8, 1);
    for (VkImage image : {fsrMotionImage, fsrReactiveImage, fsrDepthImage, fsrColorImage})
        barrier(image, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_SHADER_WRITE_BIT,
                VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
    barrier(postOwnImage, postOwnFresh ? VK_IMAGE_LAYOUT_UNDEFINED : VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
            VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_SHADER_WRITE_BIT, anyRead,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
    fsrImagesFresh = false;
    postOwnFresh = false;

    const double now = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
    const float frameMs = fsrLastTime > 0.0 ? static_cast<float>(std::clamp(now - fsrLastTime, 0.1, 200.0)) : 16.7f;
    fsrLastTime = now;
#ifdef RT_HAVE_DLSS
    if (viaDlss) {   // DLSS (ADR-0665): the same inputs, the bias mask is the reactive one
        rt::dlss::Upscaler::Frame f;
        f.color = {fsrColorImage, fsrColorView, kHdrFormat, renderExtent.width, renderExtent.height, false};
        f.depth = {fsrDepthImage, fsrDepthView, VK_FORMAT_R32_SFLOAT, renderExtent.width, renderExtent.height, false};
        f.motion = {fsrMotionImage, fsrMotionView, VK_FORMAT_R16G16_SFLOAT, renderExtent.width, renderExtent.height, false};
        f.bias = {fsrReactiveImage, fsrReactiveView, VK_FORMAT_R8_UNORM, renderExtent.width, renderExtent.height, false};
        f.output = {postOwnImage, postOwnView, kHdrFormat, swapchainExtent.width, swapchainExtent.height, true};
        // (as the camera moved the picture: all four sign pairs tried on a still camera, these the clean ones)
        f.jitterX = fsrJitterPx[0];
        f.jitterY = fsrJitterPx[1];
        // (uv this frame less last frame, to pixels last frame less this: as FSR 2's)
        f.motionScaleX = -static_cast<float>(renderExtent.width);
        f.motionScaleY = -static_cast<float>(renderExtent.height);
        f.frameMs = frameMs;
        f.reset = dlssReset;
        if (!dlss.evaluate(cmd, f)) {
            static bool warned = false;
            if (!warned) LOG_WARN("[vulkan] DLSS's evaluation failed");
            warned = true;
        }
        dlssReset = false;
        barrier(postOwnImage, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_SHADER_WRITE_BIT,
                VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
        return;
    }
#endif
#ifdef RT_HAVE_FSR2
    static const float kSharpness = [] {
        const char* e = std::getenv("RT_FSR_SHARPNESS");
        return e ? std::clamp(static_cast<float>(std::atof(e)), 0.0f, 1.0f) : 0.3f;
    }();
    FfxFsr2DispatchDescription d{};
    d.commandList = ffxGetCommandListVK(cmd);
    d.color = ffxGetTextureResourceVK(&fsrContext, fsrColorImage, fsrColorView, renderExtent.width, renderExtent.height, kHdrFormat,
                                      L"rt_color", FFX_RESOURCE_STATE_COMPUTE_READ);
    d.depth = ffxGetTextureResourceVK(&fsrContext, fsrDepthImage, fsrDepthView, renderExtent.width, renderExtent.height,
                                      VK_FORMAT_R32_SFLOAT, L"rt_depth", FFX_RESOURCE_STATE_COMPUTE_READ);
    d.motionVectors = ffxGetTextureResourceVK(&fsrContext, fsrMotionImage, fsrMotionView, renderExtent.width,
                                              renderExtent.height, VK_FORMAT_R16G16_SFLOAT, L"rt_motion",
                                              FFX_RESOURCE_STATE_COMPUTE_READ);
    d.reactive = ffxGetTextureResourceVK(&fsrContext, fsrReactiveImage, fsrReactiveView, renderExtent.width,
                                         renderExtent.height, VK_FORMAT_R8_UNORM, L"rt_reactive", FFX_RESOURCE_STATE_COMPUTE_READ);
    d.output = ffxGetTextureResourceVK(&fsrContext, postOwnImage, postOwnView, swapchainExtent.width, swapchainExtent.height,
                                       kHdrFormat, L"rt_output", FFX_RESOURCE_STATE_UNORDERED_ACCESS);
    // (the camera moved the picture by +jitter, so the sample a pixel holds is the un-jittered point at its centre less
    //  the jitter: FSR 2's own convention, the offsets passed as it gave them)
    d.jitterOffset = {fsrJitterPx[0], fsrJitterPx[1]};
    // (the engine keeps uv this frame less last frame; FSR 2 wants last frame less this, in pixels it scales to uv)
    d.motionVectorScale = {-static_cast<float>(renderExtent.width), -static_cast<float>(renderExtent.height)};
    d.renderSize = {renderExtent.width, renderExtent.height};
    d.enableSharpening = kSharpness > 0.0f;
    d.sharpness = kSharpness;
    d.frameTimeDelta = frameMs;
    // (the colour is already exposed, ADR-0366, and is left so: FSR 2 divides by preExposure and, with no exposure
    //  texture of ours, works on what is left -- at night raw radiance, down in fp16's subnormals in its history.
    //  Owed: an exposure texture of the camera's exposure with preExposure the same, so an adapting exposure's
    //  history is rescaled in range)
    d.preExposure = 1.0f;
    d.reset = fsrReset;
    d.cameraNear = camFar;   // (reverse-Z: FSR 2 takes the planes swapped)
    d.cameraFar = camNear;
    d.cameraFovAngleVertical = 2.0f * std::atan(camTanHalfY);
    d.viewSpaceToMetersFactor = 1.0f;
    if (ffxFsr2ContextDispatch(&fsrContext, &d) != FFX_OK) LOG_WARN("[vulkan] FSR 2's dispatch failed");
    fsrReset = false;
    barrier(postOwnImage, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_SHADER_WRITE_BIT,
            VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
#endif
}

bool VulkanRenderer::Impl::recreateSwapchain() {
    if (window) window->getFramebufferSize(width, height);
    if (width == 0 || height == 0) return true;  // minimized: stay idle

    vkDeviceWaitIdle(device);
    for (VkSemaphore s : renderFinished) if (s) vkDestroySemaphore(device, s, nullptr);
    renderFinished.clear();
    cleanupSwapchain();

    if (!createSwapchain() || !createImageViews() || !createDepthResources() ||
        !createHdrResources() || !createSceneFramebuffer() || !createFramebuffers() ||
        !createBloomResources() || !createAoResources() || !createSsrResources() ||
        !createDofResources() || !createCloudResources() || !createTaaResources() || !createUpscaler())
        return false;
    updateCompositeDescriptor();   // HDR + bloom + AO + SSR + DOF views were recreated

    renderFinished.resize(swapchainImages.size());
    imagesInFlight.assign(swapchainImages.size(), VK_NULL_HANDLE);
    VkSemaphoreCreateInfo sem{};
    sem.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
    for (size_t i = 0; i < renderFinished.size(); ++i)
        if (vkCreateSemaphore(device, &sem, nullptr, &renderFinished[i]) != VK_SUCCESS) return false;
    framebufferResized = false;
    return true;
}

bool VulkanRenderer::Impl::ensureOcclusion() {
    if (occPipeline) return true;
    if (occFailed) return false;
    occFailed = true;   // until everything below succeeds
    VkDescriptorSetLayoutBinding b[2]{};
    b[0].binding = 0;
    b[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    b[0].descriptorCount = 1;
    b[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    b[1].binding = 1;
    b[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    b[1].descriptorCount = 1;
    b[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = 2;
    li.pBindings = b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &occSetLayout) != VK_SUCCESS) return false;
    VkDescriptorPoolSize sizes[2] = {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, MAX_FRAMES_IN_FLIGHT},
                                     {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, MAX_FRAMES_IN_FLIGHT}};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = MAX_FRAMES_IN_FLIGHT;
    pi.poolSizeCount = 2;
    pi.pPoolSizes = sizes;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &occPool) != VK_SUCCESS) return false;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = occPool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &occSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &occSets[i]) != VK_SUCCESS) return false;
        const VkDeviceSize bytes = sizeof(float) * kOccMaxTexels;
        if (!createBuffer(bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, occBuffers[i],
                          occMemory[i]))
            return false;
        vkMapMemory(device, occMemory[i], 0, bytes, 0, &occMapped[i]);
    }
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(int32_t) * 5};
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 1;
    pl.pSetLayouts = &occSetLayout;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &occPipelineLayout) != VK_SUCCESS) return false;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/occlusion_reduce.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = occPipelineLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &occPipeline);
    vkDestroyShaderModule(device, mod, nullptr);
    if (r != VK_SUCCESS) { occPipeline = VK_NULL_HANDLE; return false; }
    occFailed = false;
    return true;
}

void VulkanRenderer::Impl::recordOcclusion(VkCommandBuffer cmd) {
    static const bool off = [] { const char* e = std::getenv("RT_NO_OCCLUSION"); return e && e[0] == '1'; }();
    if (off || !depthView || !compositeSampler || !ensureOcclusion()) return;
    const int inW = static_cast<int>(renderExtent.width), inH = static_cast<int>(renderExtent.height);
    const int outW = (inW + kOccTile - 1) / kOccTile, outH = (inH + kOccTile - 1) / kOccTile;
    if (outW * outH > kOccMaxTexels || outW <= 0 || outH <= 0) return;
    // the set for this frame: the (possibly recreated) depth view and this slot's buffer
    VkDescriptorImageInfo img{compositeSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
    VkDescriptorBufferInfo buf{occBuffers[currentFrame], 0, VK_WHOLE_SIZE};
    VkWriteDescriptorSet w[2]{};
    for (int k = 0; k < 2; ++k) {
        w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[k].dstSet = occSets[currentFrame];
        w[k].dstBinding = static_cast<uint32_t>(k);
        w[k].descriptorCount = 1;
    }
    w[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    w[0].pImageInfo = &img;
    w[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w[1].pBufferInfo = &buf;
    vkUpdateDescriptorSets(device, 2, w, 0, nullptr);
    // the scene pass's depth writes, before the compute reads
    VkMemoryBarrier toCompute{};
    toCompute.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toCompute.srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    toCompute.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 1, &toCompute, 0, nullptr, 0, nullptr);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, occPipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, occPipelineLayout, 0, 1, &occSets[currentFrame], 0, nullptr);
    const int32_t push[5] = {outW, outH, inW, inH, kOccTile};
    vkCmdPushConstants(cmd, occPipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push);
    vkCmdDispatch(cmd, static_cast<uint32_t>((outW + 7) / 8), static_cast<uint32_t>((outH + 7) / 8), 1);
    // ...and the compute's writes before the host reads them (after this frame's fence)
    VkBufferMemoryBarrier toHost{};
    toHost.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
    toHost.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    toHost.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    toHost.srcQueueFamilyIndex = toHost.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toHost.buffer = occBuffers[currentFrame];
    toHost.size = VK_WHOLE_SIZE;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 0, nullptr, 1, &toHost,
                         0, nullptr);
    OcclusionDepth& o = occPending[currentFrame];
    o.width = outW;
    o.height = outH;
    o.tilePixels = kOccTile;
    o.viewProj = frameViewProj;
    o.eye = frameEye;
    o.forward = frameForward;
    o.frame = frameCounter;
    o.valid = true;
}

void VulkanRenderer::Impl::recordCommandBuffer(VkCommandBuffer cmd, uint32_t imageIndex) {
    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    vkBeginCommandBuffer(cmd, &begin);
    if (gpuTimePool[currentFrame]) {
        vkCmdResetQueryPool(cmd, gpuTimePool[currentFrame], 0, kAllMarks);
        gpuTimeWritten[currentFrame] = true;
    }
    gpuMark(cmd, 0);
    // THE STORAGE IMAGES' WORKING LAYOUT, once (ADR-0373): the aerial volume, the sky cubes and the probes' arrays are
    // sampled by set 0 from the first frame -- before the features that write them have run -- so they go to GENERAL
    // together here, and each feature's own first-use transition finds them there
    if (!initialGeneral) {
        std::vector<VkImageMemoryBarrier> bs;
        auto add = [&](VkImage img, uint32_t mips, uint32_t layers) {
            if (!img) return;
            VkImageMemoryBarrier b{};
            b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
            b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            b.newLayout = VK_IMAGE_LAYOUT_GENERAL;
            b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.image = img;
            b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, mips, 0, layers};
            bs.push_back(b);
        };
        add(aerialImage[0], 1, 1);
        add(aerialImage[1], 1, 1);
        add(cubeSrcImage, kCubeSrcMips, 6);
        add(cubeOutImage, kCubeOutMips, 6);
        for (int k = 0; k < 3; ++k) add(probeGbufImage[k], 1, kMaxProbes * 6);
        add(probeRadImage, kProbeMips, kMaxProbes * 6);
        if (!bs.empty())
            vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0, nullptr, 0, nullptr,
                                 static_cast<uint32_t>(bs.size()), bs.data());
        aerialGeneral = cubeGeneral = probeGbufGeneral = probeRadGeneral = true;
        initialGeneral = true;
    }
    recordClusterBin(cmd);   // the froxels' light lists (ADR-0364), before the scene pass reads them
    recordSkyView(cmd);      // the physical sky's view (ADR-0367), before the sky and the scene sample it
    recordAerial(cmd);       // ...and the air between the camera and everything it sees (ADR-0370)
    recordSkyCube(cmd);      // ...and the sky as a cubemap for the reflections (ADR-0371)
    recordCrowd(cmd);   // the far travellers' instances, before any pass draws them

    // Cascaded shadow maps first (writes the depth array the lit pass samples).
    gpuMark(cmd, kGpuMarks);
    recordShadowPass(cmd);
    recordRainCover(cmd);   // who is under cover, from the rain map just drawn (ADR-0616)
    gpuMark(cmd, 1);
    recordProbeCaptures(cmd);   // this frame's reflection-probe faces (ADR-0372: after the shadows, which set 0 samples)
    recordProbeRelight(cmd);    // ...and a few probes relit as the scene is now (ADR-0373)
    recordRayScene(cmd);        // the near acceleration structures for the reflection rays (ADR-0376)
    gpuMark(cmd, 2);

    const uint32_t frameSlot = 0;   // (set 0's globals: the frame's view, ADR-0372)
    VkViewport viewport{};
    viewport.x = 0.0f;
    viewport.y = 0.0f;
    viewport.width = static_cast<float>(renderExtent.width);
    viewport.height = static_cast<float>(renderExtent.height);
    viewport.minDepth = 0.0f;
    viewport.maxDepth = 1.0f;
    VkRect2D scissor{{0, 0}, renderExtent};

    // Geometry. The wireframe debug view (Renderer::wireframe) shares the mesh
    // pipeline layout: mode 1 replaces the fills with the LINE-mode wire pipeline;
    // mode 2 draws the shaded fills then re-draws edges on top. Wire draws read a
    // flat color from the push (mesh_wire.frag) and skip the material set.
    // Split opaque (depth write, no blend) from transparent (alpha blend, no depth
    // write, sorted back-to-front). Wireframe modes draw everything as lines.
    std::vector<const DrawItem*> opaque, terrainItems, transparent, overlay, water;
    for (const DrawItem& item : drawQueue) {
        GpuMesh* m = meshes.get(item.mesh);
        if (!m || m->indexCount == 0) continue;
        if (item.push.surfaceFlags[1] & RenderMaterial::FLAG_SHADOW_ONLY) continue;   // hidden: shadows only
        // FLAG_OVERLAY draws last with depth off, regardless of opacity/terrain.
        if (item.push.surfaceFlags[1] & RenderMaterial::FLAG_OVERLAY) overlay.push_back(&item);
        else if (item.terrain) terrainItems.push_back(&item);
        else if (item.opacity < 1.0f &&
                 (item.push.surfaceFlags[0] == static_cast<uint32_t>(RenderMaterial::Surface::Water) ||
                  item.push.surfaceFlags[0] == static_cast<uint32_t>(RenderMaterial::Surface::River)))
            water.push_back(&item);
        else if (item.opacity < 1.0f) transparent.push_back(&item);
        else opaque.push_back(&item);
    }
    const float cx = cpuGlobals.cameraPosition[0], cy = cpuGlobals.cameraPosition[1],
                cz = cpuGlobals.cameraPosition[2];
    auto camDistSq = [&](const DrawItem* it) {
        float dx = it->sortPos[0] - cx, dy = it->sortPos[1] - cy,
              dz = it->sortPos[2] - cz;
        return dx * dx + dy * dy + dz * dz;
    };
    std::sort(transparent.begin(), transparent.end(),
              [&](const DrawItem* a, const DrawItem* b) { return camDistSq(a) > camDistSq(b); });
    std::vector<const DrawItem*> allItems = opaque;
    allItems.insert(allItems.end(), terrainItems.begin(), terrainItems.end());
    allItems.insert(allItems.end(), water.begin(), water.end());
    allItems.insert(allItems.end(), transparent.begin(), transparent.end());
    allItems.insert(allItems.end(), overlay.begin(), overlay.end());

    // `pipe` draws full-layout meshes, `pipePacked` its standard-vertex twin (ADR-0096); a
    // mesh draws through the one its layout needs. Both share pipelineLayout, so the bound
    // descriptor sets and push ranges survive the switch.
    frameMaterialSets.assign(drawQueue.size(), VK_NULL_HANDLE);
    auto recordGeometry = [&](const std::vector<const DrawItem*>& items, VkPipeline pipe, VkPipeline pipePacked,
                              bool wire, bool countStats) {
        VkPipeline bound = VK_NULL_HANDLE;
        for (const DrawItem* itemPtr : items) {
            const DrawItem& item = *itemPtr;
            GpuMesh* m = meshes.get(item.mesh);
            if (!m || m->indexCount == 0) continue;
            const VkPipeline want = m->packed ? pipePacked : pipe;
            if (!want) continue;   // a standard-vertex mesh on the terrain path: nothing can draw it
            if (want != bound) {
                vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, want);
                if (bound == VK_NULL_HANDLE)
                    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout, 0, 1,
                                            &descriptorSets[currentFrame], 1, &frameSlot);
                bound = want;
            }

            MeshPush push = item.push;
            if (wire) {
                push.albedoMetallic[0] = wireColor[0];   // flat line color
                push.albedoMetallic[1] = wireColor[1];
                push.albedoMetallic[2] = wireColor[2];
            } else {
                // Material textures (set 1): a transient set from this frame's pool, made by the first pass to draw
                // the item (the depth prepass or the scene pass) and reused by the next
                VkDescriptorSet& matSet = frameMaterialSets[static_cast<std::size_t>(itemPtr - drawQueue.data())];
                if (matSet == VK_NULL_HANDLE) matSet = allocMaterialSet(item);
                if (matSet == VK_NULL_HANDLE) continue;
                vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout, 1, 1,
                                        &matSet, 0, nullptr);
            }

            vkCmdPushConstants(cmd, pipelineLayout,
                               VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                               0, sizeof(MeshPush), &push);
            // binding 0 the mesh, binding 1 the frame's model matrices (terrain's pipeline has
            // no binding 1; binding it anyway is harmless)
            const VkBuffer vbs[2] = {m->vertexBuffer, item.crowd ? crowdInst.buf : instanceBuffers[currentFrame]};
            const VkDeviceSize offs[2] = {0, 0};
            vkCmdBindVertexBuffers(cmd, 0, 2, vbs, offs);
            vkCmdBindIndexBuffer(cmd, m->indexBuffer, 0, VK_INDEX_TYPE_UINT32);
            if (item.crowd)   // its count is crowd.comp's (VkDrawIndexedIndirectCommand: 20 bytes each)
                vkCmdDrawIndexedIndirect(cmd, crowdCmds.buf, VkDeviceSize(item.crowdCmd) * 20u, 1, 20);
            else
                vkCmdDrawIndexed(cmd, m->indexCount, item.instanceCount, 0, 0, item.firstInstance);
            if (countStats) {
                stats.drawCalls++;
                stats.trianglesDrawn += static_cast<uint64_t>(m->indexCount / 3) * item.instanceCount;
                stats.totalInstances += item.instanceCount;
                if (item.instanceCount > 1) stats.instancedDrawCalls++;
            }
        }
    };

    // THE DEPTH PREPASS (ADR-0651): the opaque things and the terrain within the occlusion's reach (and grass never:
    // a lawn's blades would occlude the ground they stand on), drawn first for depth and what the occlusion reads.
    // FLAG_TWO_SIDED selects the unculled variant per batch (Metal parity: issuePass sets encoder cull mode per
    // batch; here it picks the pipeline). The pass always runs -- it is what clears the depth and the normal target
    // -- with nothing in it when the prepass is off (Renderer::depthPrepassEnabled, RT_NO_PREPASS=1) or in the
    // wireframe-only view.
    const bool prepassOn = prepassFrame && prepassReady && wireframeFrame != 1;
    auto inPrepass = [&](const DrawItem* it) {
        if (!prepassOn || (it->push.surfaceFlags[1] & RenderMaterial::FLAG_GRASS)) return false;
        if (it->worldRadius < 0.0f) return true;   // (no bounds: it may be anywhere)
        const float dx = it->worldCenter[0] - cx, dy = it->worldCenter[1] - cy, dz = it->worldCenter[2] - cz;
        return std::sqrt(dx * dx + dy * dy + dz * dz) - it->worldRadius < kPrepassReach;
    };
    std::vector<const DrawItem*> preCulled, preTwoSided, preTerrain, opaqueCulled, opaqueTwoSided, terrainRest;
    opaqueCulled.reserve(opaque.size());
    for (const DrawItem* it : opaque) {
        const bool two = (it->push.surfaceFlags[1] & RenderMaterial::FLAG_TWO_SIDED) != 0;
        (inPrepass(it) ? (two ? preTwoSided : preCulled) : (two ? opaqueTwoSided : opaqueCulled)).push_back(it);
    }
    for (const DrawItem* it : terrainItems) (inPrepass(it) ? preTerrain : terrainRest).push_back(it);
    // (the lamp mask and the rain's light picture are bound in set 0 as GENERAL, and the prepass binds set 0 before
    // their own passes first write them: after each (re)creation they leave UNDEFINED here, once)
    {
        VkImage firstUse[2] = {lampMaskGeneral ? VK_NULL_HANDLE : lampMaskImage, rainLightGeneral ? VK_NULL_HANDLE : rainLightImage};
        for (VkImage img : firstUse) {
            if (!img) continue;
            VkImageMemoryBarrier ib{};
            ib.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            ib.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            ib.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            ib.image = img;
            ib.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            ib.srcAccessMask = 0;
            ib.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
            ib.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            ib.newLayout = VK_IMAGE_LAYOUT_GENERAL;
            vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                                 VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, nullptr, 0,
                                 nullptr, 1, &ib);
        }
        if (lampMaskImage) lampMaskGeneral = true;
        if (rainLightImage) rainLightGeneral = true;
    }
    {
        std::array<VkClearValue, 3> pclears{};
        pclears[0].color = {{0.5f, 0.5f, 1.0f, 0.0f}};   // normal (+Z, unused for sky)
        pclears[1].color = {{kMotionNone, 0.0f, 0.0f, 0.0f}};   // motion: nothing drawn here (ADR-0662)
        pclears[2].depthStencil = {0.0f, 0};              // reverse-Z: far = 0
        VkRenderPassBeginInfo prp{};
        prp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        prp.renderPass = prepassRenderPass;
        prp.framebuffer = prepassFramebuffer;
        prp.renderArea.extent = renderExtent;
        prp.clearValueCount = static_cast<uint32_t>(pclears.size());
        prp.pClearValues = pclears.data();
        vkCmdBeginRenderPass(cmd, &prp, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &viewport);
        vkCmdSetScissor(cmd, 0, 1, &scissor);
        recordGeometry(preCulled, prepassCulled, prepassCulledPacked, /*wire=*/false, /*countStats=*/false);
        recordGeometry(preTwoSided, prepassTwoSided, prepassTwoSidedPacked, /*wire=*/false, /*countStats=*/false);
        recordGeometry(preTerrain, prepassTerrain, VK_NULL_HANDLE, /*wire=*/false, /*countStats=*/false);
        vkCmdEndRenderPass(cmd);
        stats.prepassDraws = static_cast<uint32_t>(preCulled.size() + preTwoSided.size() + preTerrain.size());
    }
    recordAo(cmd);   // the ambient occlusion from it, for the scene pass's indirect light (ADR-0651)
    gpuMark(cmd, 3);
    recordLampShadows(cmd);   // ...and the lamps' shadow rays from it, for the scene pass's lamps (ADR-0667)
    recordRainLight(cmd);     // ...and the rain sheets' near light (ADR-0668)
    gpuMark(cmd, 4);

    // Scene pass → offscreen HDR + world-normal G-buffer (sky + geometry), over the prepass's depth.
    std::array<VkClearValue, 3> clears{};
    clears[0].color = {{0.05f, 0.06f, 0.08f, 1.0f}};   // HDR (the normal target and the depth are loaded)
    VkRenderPassBeginInfo rp{};
    rp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rp.renderPass = renderPass;
    rp.framebuffer = sceneFramebuffer;
    rp.renderArea.offset = {0, 0};
    rp.renderArea.extent = renderExtent;
    rp.clearValueCount = static_cast<uint32_t>(clears.size());
    rp.pClearValues = clears.data();
    vkCmdBeginRenderPass(cmd, &rp, VK_SUBPASS_CONTENTS_INLINE);
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &scissor);

    // Skybox first (fills the background; depth untouched), then geometry.
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, skyPipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, skyPipelineLayout, 0, 1,
                            &descriptorSets[currentFrame], 1, &frameSlot);
    vkCmdDraw(cmd, 3, 1, 0, 0);

    if (wireframeFrame == 1) {
        recordGeometry(allItems, wirePipeline, wirePipelinePacked, /*wire=*/true, /*countStats=*/true);
    } else {
        // what the prepass drew, depth-equal with no write; then the rest as before
        recordGeometry(preCulled, meshEqCulled, meshEqCulledPacked, /*wire=*/false, /*countStats=*/true);
        recordGeometry(preTwoSided, meshEqTwoSided, meshEqTwoSidedPacked, /*wire=*/false, /*countStats=*/true);
        recordGeometry(preTerrain, terrainEq, VK_NULL_HANDLE, /*wire=*/false, /*countStats=*/true);
        recordGeometry(opaqueCulled, meshPipelineCulled, meshPipelineCulledPacked, /*wire=*/false, /*countStats=*/true);
        recordGeometry(opaqueTwoSided, meshPipeline, meshPipelinePacked, /*wire=*/false, /*countStats=*/true);
        recordGeometry(terrainRest, terrainPipeline, VK_NULL_HANDLE, /*wire=*/false, /*countStats=*/true);
        // THE LIGHT PROBES SHOWN (`overlay probes on`): one draw, six vertices a probe slot, after the opaque geometry
        if (showProbesFrame && probesPipeline && giProbes > 1 && giSet.on) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, probesPipeline);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, probesPipelineLayout, 0, 1, &descriptorSets[currentFrame], 1,
                                    &frameSlot);
            vkCmdPushConstants(cmd, probesPipelineLayout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(probesPushFrame),
                               probesPushFrame);
            vkCmdDraw(cmd, 6, static_cast<uint32_t>(giProbes), 0, 0);
        }
        recordGeometry(water, waterPipeline, waterPipelinePacked, /*wire=*/false, /*countStats=*/true);
        recordGeometry(transparent, transparentPipeline, transparentPipelinePacked, /*wire=*/false, /*countStats=*/true);
        // Debug gizmos on top, after everything, with depth off (ADR-0061) -- after the temporal resolve when it runs
        // (ADR-0661: below)
        if ((!taaFrame || !taaPipeline) && !((fsrFrame || dlssFrame) && overlayPostPipeline && postOverlayFramebuffer))
            recordGeometry(overlay, overlayPipeline, overlayPipelinePacked, /*wire=*/false, /*countStats=*/true);
        if (wireframeFrame == 2)
            recordGeometry(allItems, wirePipeline, wirePipelinePacked, /*wire=*/true, /*countStats=*/false);
    }

    vkCmdEndRenderPass(cmd);
    gpuMark(cmd, 5);

    // Volumetric clouds (port of the Metal cinematic-sky wiring): half-res
    // march, then the bilateral composite onto the HDR scene — BEFORE the post
    // chain so SSR/bloom/DOF all see the clouded scene.
    if (cloudsActive && cloudMarchPipeline && cloudCompositePipeline && cloudFramebuffer) {
        VkRenderPassBeginInfo mrp{};
        mrp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        mrp.renderPass = cloudMarchRenderPass;
        mrp.framebuffer = cloudFramebuffer;
        mrp.renderArea.extent = cloudExtent;
        vkCmdBeginRenderPass(cmd, &mrp, VK_SUBPASS_CONTENTS_INLINE);
        VkViewport cvp{0.0f, 0.0f, static_cast<float>(cloudExtent.width),
                       static_cast<float>(cloudExtent.height), 0.0f, 1.0f};
        VkRect2D csc{{0, 0}, cloudExtent};
        vkCmdSetViewport(cmd, 0, 1, &cvp);
        vkCmdSetScissor(cmd, 0, 1, &csc);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, cloudMarchPipeline);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                cloudMarchPipelineLayout, 0, 1,
                                &cloudMarchSets[currentFrame], 0, nullptr);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        vkCmdEndRenderPass(cmd);

        // THE HISTORY: this frame's march and the other history (reprojected) into history[cur]
        const bool resolve = cloudResolvePipeline && cloudHistFramebuffer[0] && cloudHistFramebuffer[1];
        if (resolve) {
            if (cloudHistFresh) {   // (new targets: the one read first has never been written)
                for (int h = 0; h < 2; ++h)
                    transitionImageLayout(cmd, cloudHistImage[static_cast<std::size_t>(h)], VK_IMAGE_LAYOUT_UNDEFINED,
                                          VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
                cloudHistFresh = false;
            }
            VkRenderPassBeginInfo rrp = mrp;
            rrp.renderPass = cloudRenderPass;   // (one target: the march's pass has two)
            rrp.framebuffer = cloudHistFramebuffer[static_cast<std::size_t>(cloudHistCur)];
            vkCmdBeginRenderPass(cmd, &rrp, VK_SUBPASS_CONTENTS_INLINE);
            vkCmdSetViewport(cmd, 0, 1, &cvp);
            vkCmdSetScissor(cmd, 0, 1, &csc);
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, cloudResolvePipeline);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, cloudMarchPipelineLayout, 0, 1,
                                    &cloudResolveSets[currentFrame][static_cast<std::size_t>(cloudHistCur)], 0, nullptr);
            vkCmdDraw(cmd, 3, 1, 0, 0);
            vkCmdEndRenderPass(cmd);
        }

        VkRenderPassBeginInfo crp2{};
        crp2.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        crp2.renderPass = cloudCompositeRenderPass;
        crp2.framebuffer = cloudCompositeFramebuffer;
        crp2.renderArea.extent = renderExtent;
        vkCmdBeginRenderPass(cmd, &crp2, VK_SUBPASS_CONTENTS_INLINE);
        VkViewport fvp{0.0f, 0.0f, static_cast<float>(renderExtent.width),
                       static_cast<float>(renderExtent.height), 0.0f, 1.0f};
        VkRect2D fsc{{0, 0}, renderExtent};
        vkCmdSetViewport(cmd, 0, 1, &fvp);
        vkCmdSetScissor(cmd, 0, 1, &fsc);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, cloudCompositePipeline);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                cloudCompositePipelineLayout, 0, 1,
                                resolve ? &cloudCompositeSets[static_cast<std::size_t>(cloudHistCur)] : &cloudCompositeSet, 0, nullptr);
        float nearFar[2] = {camNear, camFar};
        vkCmdPushConstants(cmd, cloudCompositePipelineLayout, VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(nearFar), nearFar);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        vkCmdEndRenderPass(cmd);
        if (resolve) cloudHistCur = 1 - cloudHistCur;   // next frame writes the other, reading this one
    }

    gpuMark(cmd, 6);
    // SSR, and near the camera the rays that replace it (ADR-0376) -- the rays ADDED into the HDR image here, before
    // the exposure reads it and bloom spreads it: a bright thing seen in a ray's reflection blooms as one seen in a
    // probe's does. (SSR reads the image without them: the rays' denoise mutes SSR where they stand, so SSR first.)
    // THE GLASS PRE-PASS (ADR-0649): the viewer's own panes within reach, back to front over the scene's depth, into the
    // glass targets the rays' second dispatch reads (recordRtReflect)
    if (glassRaysFrame && raysFrame) {
        std::vector<const DrawItem*> panes;
        for (const DrawItem* it : transparent)
            if (nearGlass(*it)) panes.push_back(it);
        VkClearValue clears[3]{};
        VkRenderPassBeginInfo grp{};
        grp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        grp.renderPass = glassRenderPass;
        grp.framebuffer = glassFramebuffer;
        grp.renderArea.extent = renderExtent;
        grp.clearValueCount = 3;
        grp.pClearValues = clears;
        vkCmdBeginRenderPass(cmd, &grp, VK_SUBPASS_CONTENTS_INLINE);
        const VkViewport gvp{0.0f, 0.0f, static_cast<float>(renderExtent.width), static_cast<float>(renderExtent.height), 0.0f, 1.0f};
        const VkRect2D gsc{{0, 0}, renderExtent};
        vkCmdSetViewport(cmd, 0, 1, &gvp);
        vkCmdSetScissor(cmd, 0, 1, &gsc);
        recordGeometry(panes, glassPipeline, glassPipelinePacked, /*wire=*/false, /*countStats=*/false);
        vkCmdEndRenderPass(cmd);
    }
    recordSsr(cmd);
    recordRtReflect(cmd);
    gpuMark(cmd, 7);
    // THE TEMPORAL RESOLVE (ADR-0661): the frame with its reflections, blended into its history and copied back over the
    // HDR image, before anything reads it to meter, bloom, blur or show it
    recordTaa(cmd);
    recordUpscale(cmd);   // ...or, upscaling, FSR 2 into the display-size post image (ADR-0664)
    if (((fsrFrame && fsrLive) || (dlssFrame && dlssLive)) && overlayPostPipeline && postOverlayFramebuffer &&
        !overlay.empty()) {   // the gizmos over it (FSR 2's or DLSS's output, not through their history)
        VkRenderPassBeginInfo orp{};
        orp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        orp.renderPass = postOverlayRenderPass;
        orp.framebuffer = postOverlayFramebuffer;
        orp.renderArea.extent = swapchainExtent;
        vkCmdBeginRenderPass(cmd, &orp, VK_SUBPASS_CONTENTS_INLINE);
        const VkViewport dvp{0.0f, 0.0f, static_cast<float>(swapchainExtent.width), static_cast<float>(swapchainExtent.height), 0.0f, 1.0f};
        const VkRect2D dsc{{0, 0}, swapchainExtent};
        vkCmdSetViewport(cmd, 0, 1, &dvp);
        vkCmdSetScissor(cmd, 0, 1, &dsc);
        recordGeometry(overlay, overlayPostPipeline, overlayPostPipelinePacked, /*wire=*/false, /*countStats=*/true);
        vkCmdEndRenderPass(cmd);
    }
    if (taaFrame && taaPipeline && !overlay.empty()) {   // ...and the debug gizmos over the resolved frame, un-jittered
        VkRenderPassBeginInfo orp{};
        orp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        orp.renderPass = overlayRenderPass;
        orp.framebuffer = sceneFramebuffer;
        orp.renderArea.extent = renderExtent;
        vkCmdBeginRenderPass(cmd, &orp, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &viewport);
        vkCmdSetScissor(cmd, 0, 1, &scissor);
        recordGeometry(overlay, overlayPipeline, overlayPipelinePacked, /*wire=*/false, /*countStats=*/true);
        vkCmdEndRenderPass(cmd);
    }
    gpuMark(cmd, 8);
    recordLumHistogram(cmd);   // the frame's brightness, for the auto exposure (ADR-0368)
    // Bloom reads the scene output (always run so its view stays sampleable; composite gates whether it's applied).
    recordBloom(cmd);
    gpuMark(cmd, 9);
    recordOcclusion(cmd);
    // DOF (off by default) blurs the HDR scene; composite reads dofView when on.
    if (dofEnabledFrame) recordDof(cmd);
    gpuMark(cmd, 10);

    // Composite pass → swapchain: tonemap (ACES/AgX) + grade + exposure of the
    // HDR scene target, plus bloom. (Phase 5b continues with SSAO/SSR/lens/DOF.)
    VkRenderPassBeginInfo crp{};
    crp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    crp.renderPass = compositeRenderPass;
    crp.framebuffer = framebuffers[imageIndex];
    crp.renderArea.offset = {0, 0};
    crp.renderArea.extent = swapchainExtent;
    crp.clearValueCount = 0;
    vkCmdBeginRenderPass(cmd, &crp, VK_SUBPASS_CONTENTS_INLINE);
    // (from here on the display size: the scene above was drawn at the render size, ADR-0664)
    viewport.width = static_cast<float>(swapchainExtent.width);
    viewport.height = static_cast<float>(swapchainExtent.height);
    scissor.extent = swapchainExtent;
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &scissor);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, compositePipeline);
    const std::array<VkDescriptorSet, 2> compositeSets{descriptorSets[currentFrame], compositeSet};
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, compositePipelineLayout, 0,
                            static_cast<uint32_t>(compositeSets.size()), compositeSets.data(), 1, &frameSlot);
    CompositePush cpush{};
    cpush.exposure = preExposureOn() ? 1.0f : sceneExposure;   // (pre-exposed: ADR-0366)
    cpush.tonemapOp = tonemapOp;          // mirrored from the Renderer in endFrame
    cpush.gradeContrast = gradeContrast;
    cpush.gradeSaturation = gradeSaturation;
    cpush.bloomEnabled = bloomEnabledFrame ? 1 : 0;
    cpush.bloomIntensity = bloomIntensity;
    // (the temporal resolve mixed it in already, ADR-0661, or the upscaler's inputs pass, ADR-0666)
    cpush.ssrEnabled = ssrEnabledFrame && !taaSsrFrame && !upscaleSsrFrame ? 1 : 0;
    cpush.lensEnabled = lensEnabledFrame ? 1 : 0;
    cpush.lensK1 = lensK1;
    cpush.lensK2 = lensK2;
    cpush.lensCA = lensCA;
    cpush.lensVignette = lensVignette;
    cpush.lensAspect = lensAspect;
    cpush.debugView = debugViewFrame;
    cpush.dofEnabled = dofEnabledFrame ? 1 : 0;
    {
        // THE RESOLVE'S SHARPEN (ADR-0661): the history's blend of jittered frames is about a pixel's box filter, which
        // softens fine texture; this gives back `taaSharpen` of each pixel's difference from its four neighbours,
        // held within their range (no halo). RT_TAA_SHARPEN=<0..1> sets it, 0 off
        static const float kSharpen = [] {
            const char* e = std::getenv("RT_TAA_SHARPEN");
            return e ? std::clamp(static_cast<float>(std::atof(e)), 0.0f, 1.0f) : 0.5f;
        }();
        cpush.taaSharpen = taaFrame && taaPipeline && !dofEnabledFrame ? kSharpen : 0.0f;
    }
    cpush.underwater[0] = underwater.active ? 1.0f : 0.0f;
    cpush.underwater[1] = underwater.surfaceY;
    cpush.underwater[2] = std::max(0.5f, underwater.visibility);
    cpush.underwater[3] = cpuGlobals.wind1[3];   // the wind clock: seconds, runs with the scene
    cpush.underwaterColor[0] = static_cast<float>(underwater.color.x);
    cpush.underwaterColor[1] = static_cast<float>(underwater.color.y);
    cpush.underwaterColor[2] = static_cast<float>(underwater.color.z);
    {
        // THE LIGHT COMING DOWN INTO THE WATER, in engine units (E / pi on a level surface: the sky's harmonics up,
        // and the sun's or the moon's beam), under the physical sky; 0: the old sky, whose colours are the light.
        // composite.frag lit the water with the day model's sky colours, display values that the pre-applied night
        // exposure turned white (Glenn, 2026-11-08: "going underwater at night the screen turns bright white")
        float down = 0.0f;
        if (cpuGlobals.counts[2] == 2) {
            // (all nine terms: straight up reads band 2 as well -- the one evaluation, sky_atmosphere.h)
            Vec3 sh[9];
            for (int k = 0; k < 9; ++k) sh[k] = Vec3(cpuGlobals.skySH[k][0], cpuGlobals.skySH[k][1], cpuGlobals.skySH[k][2]);
            const Vec3 up = evalIrradianceSH(sh, Vec3(0, 1, 0));
            down = static_cast<float>(std::max(0.0, 0.2126 * up.x + 0.7152 * up.y + 0.0722 * up.z));
            const GpuLight& l0 = cpuGlobals.lights[0];
            if (cpuGlobals.counts[0] > 0 && static_cast<int>(l0.typeRange[0]) == 1) {
                const float cosZ = std::max(0.0f, l0.directionInner[1]);
                const float lum = 0.2126f * l0.colorOuter[0] + 0.7152f * l0.colorOuter[1] + 0.0722f * l0.colorOuter[2];
                down += lum * l0.positionIntensity[3] * cosZ / 3.14159265f;
            }
            down = std::max(down, 1e-9f);
        }
        cpush.underwaterColor[3] = down;
    }
    vkCmdPushConstants(cmd, compositePipelineLayout, VK_SHADER_STAGE_FRAGMENT_BIT,
                       0, sizeof(CompositePush), &cpush);
    vkCmdDraw(cmd, 3, 1, 0, 0);
    // The game UI (a player's map), over the finished image and under the
    // debug UI.
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &scissor);
    recordUi(cmd);
#ifdef RT_ENABLE_IMGUI
    // ImGui overlay, into the same swapchain pass (draw data finalized in endFrame).
    if (imguiInitialized) {
        ImDrawData* dd = ImGui::GetDrawData();
        if (dd) ImGui_ImplVulkan_RenderDrawData(dd, cmd);
    }
#endif
    vkCmdEndRenderPass(cmd);
    gpuMark(cmd, 11);

    // Frame capture (armed this frame): copy the composited swapchain image
    // into the host-visible capture buffer — the same post-composite,
    // pre-present point where the Metal backend blits its drawable.
    dumpHdr = dumpInFlightPath.size() > 4 && dumpInFlightPath.compare(dumpInFlightPath.size() - 4, 4, ".pfm") == 0;
    if (!dumpInFlightPath.empty() && dumpHdr) {
        // THE HDR SCENE TARGET (RGBA16F, sampled by the composite just now), and what the frame drew it with
        const VkDeviceSize need = VkDeviceSize(swapchainExtent.width) * swapchainExtent.height * 8;
        if (!ensureCaptureBuffer(need)) {
            LOG_ERROR("[vulkan] HDR capture: no readback buffer");
            dumpInFlightPath.clear();
        } else {
            dumpPreExposure = std::max(cpuGlobals.cameraPosition[3], 1e-30f);
            dumpExposure = sceneExposure;
            dumpTanHalfY = camTanHalfY;
            dumpAspect = camAspect;
            dumpEye = frameEye;
            dumpForward = frameForward;
            VkImageMemoryBarrier toSrc{};
            toSrc.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            toSrc.oldLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            toSrc.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
            toSrc.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            toSrc.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            toSrc.image = postImage;   // (the display-size frame when upscaling: ADR-0664)
            toSrc.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            toSrc.srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
            toSrc.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
            vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr,
                                 0, nullptr, 1, &toSrc);
            VkBufferImageCopy region{};
            region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            region.imageExtent = {swapchainExtent.width, swapchainExtent.height, 1};
            vkCmdCopyImageToBuffer(cmd, postImage, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, captureBuffer, 1, &region);
            VkImageMemoryBarrier back = toSrc;
            back.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
            back.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            back.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
            back.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
            vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr,
                                 0, nullptr, 1, &back);
        }
    } else if (!dumpInFlightPath.empty()) {
        const VkDeviceSize need =
            VkDeviceSize(swapchainExtent.width) * swapchainExtent.height * 4;
        if (!captureSupported || !ensureCaptureBuffer(need)) {
            LOG_ERROR("[vulkan] frame capture unavailable (no TRANSFER_SRC swapchain)");
            dumpInFlightPath.clear();
        } else {
            VkImageMemoryBarrier toSrc{};
            toSrc.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            toSrc.oldLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
            toSrc.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
            toSrc.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            toSrc.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            toSrc.image = swapchainImages[imageIndex];
            toSrc.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            toSrc.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
            toSrc.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
            vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                                 VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr,
                                 0, nullptr, 1, &toSrc);
            VkBufferImageCopy region{};
            region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            region.imageExtent = {swapchainExtent.width, swapchainExtent.height, 1};
            vkCmdCopyImageToBuffer(cmd, swapchainImages[imageIndex],
                                   VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                   captureBuffer, 1, &region);
            VkImageMemoryBarrier toPresent = toSrc;
            toPresent.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
            toPresent.newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
            toPresent.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
            toPresent.dstAccessMask = 0;
            vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0, 0, nullptr,
                                 0, nullptr, 1, &toPresent);
        }
    }

    vkEndCommandBuffer(cmd);
}

void VulkanRenderer::Impl::drawFrame() {
    if (!initialized || width == 0 || height == 0) return;

    using GpuClock = std::chrono::steady_clock;
    cpuPart(CP_OTHER);   // (endFrame before this)
    const auto cw0 = GpuClock::now();
    vkWaitForFences(device, 1, &inFlightFences[currentFrame], VK_TRUE, UINT64_MAX);
    readLumHistogram();   // (this slot's last measurement, now its fence has passed: ADR-0368)
    readGiDump();         // (...and the probes' copy, `gi?`)
    readRainCover();      // (...and who was under cover, ADR-0616)
    if (pendingSkyDescriptors) {   // the sky view's first frame is drawn: every frame's set 0 now samples it (ADR-0367)
        vkDeviceWaitIdle(device);
        updateSkyDescriptors();
        pendingSkyDescriptors = false;
    }
    if (crowdReadback[currentFrame].mapped && crowdReadKinds[currentFrame] > 0) {   // the crowd's emitted counts
        vmaInvalidateAllocation(allocator, crowdReadback[currentFrame].alloc, 0, VK_WHOLE_SIZE);
        const uint32_t* c = static_cast<const uint32_t*>(crowdReadback[currentFrame].mapped);
        uint32_t sum = 0;
        for (uint32_t k = 0; k < crowdReadKinds[currentFrame]; ++k) sum += c[k * 5 + 1];
        crowdDrawnLast = sum;
    }
    if (gpuTimePool[currentFrame]) cpuWaitMs += std::chrono::duration<double, std::milli>(GpuClock::now() - cw0).count();
    cpuPart(CP_FENCE);
    // This slot's GPU pass times are in (its fence passed): read, accumulate, report every 120 frames
    if (gpuTimePool[currentFrame] && gpuTimeWritten[currentFrame]) {
        uint64_t ts[kAllMarks] = {};
        if (vkGetQueryPoolResults(device, gpuTimePool[currentFrame], 0, kAllMarks, sizeof ts, ts, sizeof(uint64_t),
                                  VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) {
            for (int k = 1; k < kGpuMarks; ++k) gpuAccumMs[k] += (ts[k] - ts[k - 1]) * gpuTickNs * 1e-6;
            gpuAccumMs[0] += (ts[kGpuMarks - 1] - ts[0]) * gpuTickNs * 1e-6;
            gpuShadowMs[0] += (ts[kGpuMarks] - ts[0]) * gpuTickNs * 1e-6;
            for (int c = 1; c < kShadowMarks; ++c) gpuShadowMs[c] += (ts[kGpuMarks + c] - ts[kGpuMarks + c - 1]) * gpuTickNs * 1e-6;
            if (++gpuFrames == 120) {
                const double n = gpuFrames;
                LOG_INFO("[gpu] ms per frame: shadows %.2f probes+rays %.2f prepass+ao %.2f lamp shadows+rain light %.2f scene %.2f clouds %.2f "
                         "ssr+rays %.2f taa %.2f bloom %.2f occlusion+dof %.2f composite+ui %.2f | total %.2f || cpu in endFrame: "
                         "fence wait %.2f record %.2f submit+present %.2f | lights %d",
                         gpuAccumMs[1] / n, gpuAccumMs[2] / n, gpuAccumMs[3] / n, gpuAccumMs[4] / n, gpuAccumMs[5] / n,
                         gpuAccumMs[6] / n, gpuAccumMs[7] / n, gpuAccumMs[8] / n, gpuAccumMs[9] / n, gpuAccumMs[10] / n,
                         gpuAccumMs[11] / n, gpuAccumMs[0] / n,
                         cpuWaitMs / n, cpuRecordMs / n, cpuQueueMs / n, static_cast<int>(cpuGlobals.counts[0]));
                LOG_INFO("[gpu] the shadows' share, ms per frame: before the cascades (light bins, sky, air, sky cube, crowd) %.2f"
                         " | cascade 0 %.2f, 1 %.2f, 2 %.2f, 3 %.2f | cpu: the cascades' draw lists %.2f",
                         gpuShadowMs[0] / n, gpuShadowMs[1] / n, gpuShadowMs[2] / n, gpuShadowMs[3] / n, gpuShadowMs[4] / n,
                         shadowListMs / n);
                static_assert(kShadowMarks == 5, "the line above names four cascades");
                shadowListMs = 0;
                for (double& m : gpuShadowMs) m = 0;
                for (double& m : gpuAccumMs) m = 0;
                cpuWaitMs = cpuRecordMs = cpuQueueMs = 0;
                gpuFrames = 0;
            }
        }
    }
    // This slot's occlusion depth is finished: it becomes the snapshot the next culling reads.
    if (occPending[currentFrame].valid && occMapped[currentFrame]) {
        OcclusionDepth& o = occPending[currentFrame];
        occSnapshot.width = o.width;
        occSnapshot.height = o.height;
        occSnapshot.tilePixels = o.tilePixels;
        occSnapshot.viewProj = o.viewProj;
        occSnapshot.eye = o.eye;
        occSnapshot.forward = o.forward;
        occSnapshot.frame = o.frame;
        occSnapshot.depth.resize(static_cast<std::size_t>(o.width) * o.height);
        std::memcpy(occSnapshot.depth.data(), occMapped[currentFrame], occSnapshot.depth.size() * sizeof(float));
        occSnapshot.valid = true;
        o.valid = false;
    }
    cpuPart(CP_READBACK);

    // Whatever was uploaded since the last frame goes to the GPU as one batch, before
    // this frame can draw it; resources retired MAX_FRAMES_IN_FLIGHT frames ago are
    // now out of every frame in flight (ADR-0094).
    flushUploads();
    ++frameCounter;
    collectRetired(false);
    cpuPart(CP_UPLOADS);
    // Each cascade's casters, member by member (ADR-0580): their rows join the frame's before the upload.
    buildShadowDraws();
    cpuPart(CP_SHADOW_LISTS);
    // The frame's model matrices, for every draw recorded below (ADR-0097).
    if (!uploadInstances()) return;

    // This frame's prior submission is done: recycle its transient material sets.
    for (VkDescriptorPool pool : materialPools[currentFrame])
        vkResetDescriptorPool(device, pool, 0);
    if (uiPools[currentFrame]) vkResetDescriptorPool(device, uiPools[currentFrame], 0);
    materialPoolActive = 0;
    materialPoolUsed = 0;
    materialPoolExhaustedWarned = false;

    uint32_t imageIndex = 0;
    VkResult acquire = vkAcquireNextImageKHR(device, swapchain, UINT64_MAX,
                                             imageAvailable[currentFrame], VK_NULL_HANDLE, &imageIndex);
    if (acquire == VK_ERROR_OUT_OF_DATE_KHR) { recreateSwapchain(); return; }
    if (acquire != VK_SUCCESS && acquire != VK_SUBOPTIMAL_KHR) {
        LOG_ERROR("[vulkan] vkAcquireNextImageKHR failed (%d)", static_cast<int>(acquire));
        return;
    }
    cpuPart(CP_INSTANCES_ACQUIRE);

    // CLUSTERED LIGHTS: bin this frame's lights into the froxels and upload the three buffers -- on the GPU (ADR-0364:
    // the lights only; cluster_bin.comp writes the lists in recordCommandBuffer), else here
    if (clustered && gpuBin) {
        compareClusterCheck();   // (RT_CLUSTER_CHECK: this slot's last read-back, its fence passed)
        std::memcpy(clusterMapped[0][currentFrame], clusterLights.data(), clusterLights.size() * sizeof(GpuLight));
        binLightCount = static_cast<uint32_t>(clusterLights.size());
        static int checkEvery = 0;
        checkThisFrame = checkBuf[0][currentFrame] != VK_NULL_HANDLE && ++checkEvery % 120 == 0;
        if (checkThisFrame) {
            std::vector<ClusterLight> cl;
            for (const GpuLight& l : clusterLights)
                cl.push_back({Vec3(l.positionIntensity[0], l.positionIntensity[1], l.positionIntensity[2]), l.typeRange[1]});
            buildClusters(clusterGrid, camView, camTanHalfY, camAspect, cl, checkCpu[currentFrame]);
        }
        if (++clusterLogEvery >= 240) {
            clusterLogEvery = 0;
            LOG_INFO("[clusters] %zu lights, binned on the GPU", clusterLights.size());
        }
        cpuGlobals.clusterGrid[0] = clusterGrid.tilesX;
        cpuGlobals.clusterGrid[1] = clusterGrid.tilesY;
        cpuGlobals.clusterGrid[2] = clusterGrid.slices;
        cpuGlobals.clusterGrid[3] = 1;
        cpuGlobals.clusterDepth[0] = clusterGrid.zNear;
        cpuGlobals.clusterDepth[1] = 1.0f / std::log(clusterGrid.zFar / clusterGrid.zNear);
        cpuGlobals.clusterDepth[2] = static_cast<float>(renderExtent.width);
        cpuGlobals.clusterDepth[3] = static_cast<float>(renderExtent.height);
    } else if (clustered) {
        std::vector<ClusterLight> cl;
        cl.reserve(clusterLights.size());
        for (const GpuLight& l : clusterLights)
            cl.push_back({Vec3(l.positionIntensity[0], l.positionIntensity[1], l.positionIntensity[2]), l.typeRange[1]});
        const auto t0 = std::chrono::steady_clock::now();
        buildClusters(clusterGrid, camView, camTanHalfY, camAspect, cl, clusterLists);
        const double binMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        const std::size_t nIdx = std::min<std::size_t>(clusterLists.indices.size(), kClusterMaxIndices);
        std::memcpy(clusterMapped[0][currentFrame], clusterLights.data(), clusterLights.size() * sizeof(GpuLight));
        std::memcpy(clusterMapped[1][currentFrame], clusterLists.offsetCount.data(), clusterLists.offsetCount.size() * sizeof(uint32_t));
        std::memcpy(clusterMapped[2][currentFrame], clusterLists.indices.data(), nIdx * sizeof(uint32_t));
        if (nIdx < clusterLists.indices.size())   // (a froxel whose list runs past the buffer: emptied, not read off the end)
            for (uint32_t& oc : clusterLists.offsetCount) if ((oc & 0xFFFFFFu) + (oc >> 24) > nIdx) oc = 0;
        if (++clusterLogEvery >= 240) {
            clusterLogEvery = 0;
            LOG_INFO("[clusters] %zu lights, %zu list entries, busiest froxel %d (%d capped), binned in %.2f ms",
                     clusterLights.size(), clusterLists.indices.size(), clusterLists.maxInCell, clusterLists.capped, binMs);
        }
        cpuGlobals.clusterGrid[0] = clusterGrid.tilesX;
        cpuGlobals.clusterGrid[1] = clusterGrid.tilesY;
        cpuGlobals.clusterGrid[2] = clusterGrid.slices;
        cpuGlobals.clusterGrid[3] = 1;
        cpuGlobals.clusterDepth[0] = clusterGrid.zNear;
        cpuGlobals.clusterDepth[1] = 1.0f / std::log(clusterGrid.zFar / clusterGrid.zNear);
        cpuGlobals.clusterDepth[2] = static_cast<float>(renderExtent.width);
        cpuGlobals.clusterDepth[3] = static_cast<float>(renderExtent.height);
    } else {
        cpuGlobals.clusterGrid[3] = 0;
    }
    // PRE-EXPOSURE (ADR-0366): the scene is exposed as it is drawn -- mesh.frag, sky.frag and the clouds scale their
    // radiance by it, rides cameraPosition.w -- so the HDR targets hold values near 1 whatever the units (physical
    // light: a noon street ~10^4, a moonlit one ~10^-2, far past what fp16 keeps). The composite then exposes by 1.
    // RT_PREEXPOSE=0: the old order (exposure in the composite), the A/B.
    cpuGlobals.cameraPosition[3] = preExposure();
    // THE CLOUDS' SHADOW (ADR-0387): the weather map's square and the drift, read where the sun's line crosses the
    // deck's middle; off without a map or the deck
    {
        const VolumetricCloudParams& cp = cloudParams;
        static const bool kNoCloudShadow = [] { const char* e = std::getenv("RT_CLOUD_SHADOW"); return e && e[0] == '0'; }();
        const bool on = cloudMapView && cloudMapRect[3] > 0.5f && cloudsActive && !kNoCloudShadow;   // (RT_CLOUD_SHADOW=0: the A/B)
        cpuGlobals.cloudShadow[0] = cloudMapRect[0];
        cpuGlobals.cloudShadow[1] = cloudMapRect[1];
        cpuGlobals.cloudShadow[2] = cloudMapRect[2];
        cpuGlobals.cloudShadow[3] = on ? cp.shadow : 0.0f;
        cpuGlobals.cloudShadow2[0] = static_cast<float>(cp.driftX);
        cpuGlobals.cloudShadow2[1] = static_cast<float>(cp.driftZ);
        cpuGlobals.cloudShadow2[2] = 0.5f * (cp.bottom + cp.top);
        cpuGlobals.cloudShadow2[3] = 0.0f;
        // (every type the book gives a span: the simulation's cells reach a little past the weather's range)
        for (std::size_t k = 0; k < 4; ++k) {
            const VolumetricCloudParams::CloudType& t = cp.types[k];
            cpuGlobals.cloudTypeBase[k] = t.base;
            cpuGlobals.cloudTypeMid[k] = t.top > t.base ? 0.5f * (t.base + t.top) : t.base - 1.0f;
        }
        if (cloudShadowStale[currentFrame]) writeGlobalCloudShadow(currentFrame);
    }
    // WHETHER THE RAYS RUN THIS FRAME, decided once, here: mesh.frag's rules (below) and the ray pass (recordRtReflect)
    // both follow it. (Asked again after the near scene's build, a top level that came or went in between left a
    // frame with the reflection twice, or with none.)
    raysFrame = raysThisFrame();
    // ...and over the window glass (ADR-0649): inside an enclosure with glass as a filter, a pane within reach queued,
    // the pre-pass built; RT_GLASS_RAYS=0 keeps the room's stand-in (the A/B). mesh.frag reads the reach as glassMode.z
    {
        static const bool glassOff = [] { const char* v = std::getenv("RT_GLASS_RAYS"); return v && std::strcmp(v, "0") == 0; }();
        glassRaysFrame = raysFrame && !glassOff && glassRules[0] > 0.0f && glassPipeline && glassFramebuffer &&
                         cpuGlobals.viewerBoxA[3] > 0.0f && cpuGlobals.glassMode[0] == 1.0f &&
                         std::any_of(drawQueue.begin(), drawQueue.end(), [&](const DrawItem& it) { return nearGlass(it); });
        cpuGlobals.glassMode[2] = glassRaysFrame ? glassRules[0] : 0.0f;
        cpuGlobals.glassMode[3] = glassRaysFrame ? glassRules[1] : 0.0f;
    }
    // ...and the lamps' shadows (ADR-0667): wanted, the lights clustered (the mask names a lamp by its place in their
    // list), the prepass drawn (its depth and normal are what the rays start from), a near scene to trace
    // (a pixel of four traced a frame, the disc point moving: TAA, FSR 2 or DLSS averages it -- without one, a crawling
    //  block pattern, so the lamps go unshadowed; a debug view keeps it, to be looked at)
    const bool temporalHere = taaFrame || fsrFrame || dlssFrame || debugViewFrame != 0;
    lampShadowFrame = lampShadowsWanted() && temporalHere && clustered && prepassFrame && prepassReady && wireframeFrame != 1 && rt.hasTopLevel() &&
                      !rtRows.empty() && ensureLampShadowPipeline();
    cpuGlobals.lampShadow[0] = lampShadowFrame ? 1.0f : 0.0f;
    {   // (the rain sheets' near light, ADR-0668: while the far rain falls, and not RT_RAIN_LIGHT_PASS=0, the A/B)
        static const bool off = [] { const char* v = std::getenv("RT_RAIN_LIGHT_PASS"); return v && std::strcmp(v, "0") == 0; }();
        rainLightFrame = !off && rainLightImage && cpuGlobals.rainMap[1] > 0.0f && cpuGlobals.rainDrops[3] > 0.0f &&
                         wireframeFrame != 1 && ensureRainLightPipeline();
        cpuGlobals.rainLit[0] = rainLightFrame ? 1.0f : 0.0f;
    }
    // Upload this frame's globals into its persistently mapped UBO.
    std::memcpy(globalsMapped[currentFrame], &cpuGlobals, sizeof(GlobalsUBO));
    // THE PROBES for mesh.frag (ADR-0373/0374): count and the plan grid's corner and cell, its size, then each one's
    // position (w 1: relit), box min, box max, then the grid's cells
    if (probeBufMapped[currentFrame]) {
        float* pb = static_cast<float*>(probeBufMapped[currentFrame]);
        const uint32_t n = static_cast<uint32_t>(std::min<std::size_t>(probes.size(), kMaxProbes));
        pb[0] = static_cast<float>(n);
        pb[1] = probeGrid.originX;
        pb[2] = probeGrid.originZ;
        pb[3] = probeGrid.cell;
        pb[4] = static_cast<float>(ProbeGrid::kSize);
        // the reflection rays' rules, when they will run this frame (mesh.frag fades the probe out where they fade in;
        // otherwise the probes and the sky cube stand, as on a GPU without ray tracing)
        const bool rays = raysFrame;
        pb[5] = rays ? rtRules[0] : 0.0f;
        pb[6] = rays ? rtRules[1] : 0.0f;
        pb[7] = rays ? rtRules[2] : 0.0f;
        std::memcpy(pb + 8 + kMaxProbes * 12, probeGrid.cells.data(), probeGrid.cells.size() * sizeof(uint32_t));
        for (uint32_t i = 0; i < n; ++i) {
            const ReflectionProbe& rp = probes[i];
            float* q = pb + 8 + i * 12;
            q[0] = static_cast<float>(rp.position.x); q[1] = static_cast<float>(rp.position.y); q[2] = static_cast<float>(rp.position.z);
            q[3] = probeLit[i] ? 1.0f : 0.0f;
            q[4] = static_cast<float>(rp.boxMin.x); q[5] = static_cast<float>(rp.boxMin.y); q[6] = static_cast<float>(rp.boxMin.z);
            q[7] = rp.indoor ? 1.0f : 0.0f;   // (ADR-0380)
            q[8] = static_cast<float>(rp.boxMax.x); q[9] = static_cast<float>(rp.boxMax.y); q[10] = static_cast<float>(rp.boxMax.z); q[11] = 0.0f;
        }
    }
    // ...and each probe face's, in the slots after it (ADR-0372): its view and eye, no lights or shadows (the capture
    // writes the surface, not its light)
    for (uint32_t c = 0; c < captureCount; ++c) {
        GlobalsUBO face = cpuGlobals;
        std::memcpy(face.viewProjection, captures[c].vp, sizeof(face.viewProjection));
        std::memcpy(face.view, captures[c].view, sizeof(face.view));
        std::memcpy(face.viewProjectionNoJitter, captures[c].vp, sizeof(face.viewProjectionNoJitter));   // (never jittered)
        face.cameraPosition[0] = static_cast<float>(captures[c].eye.x);
        face.cameraPosition[1] = static_cast<float>(captures[c].eye.y);
        face.cameraPosition[2] = static_cast<float>(captures[c].eye.z);
        face.cameraPosition[3] = 1.0f;
        face.counts[0] = 0;
        face.counts[1] = 0;
        face.counts[3] = 0;   // (never a debug view: a face captured in one kept its colours as the surface, until recaptured)
        face.clusterGrid[3] = 0;
        std::memcpy(static_cast<uint8_t*>(globalsMapped[currentFrame]) + globalsStride * (c + 1), &face, sizeof(GlobalsUBO));
    }
    // RT_PROBE_DUMP=<file.ppm>: probe 0's faces, rewritten every 600 of its faces captured (so the file follows the
    // camera; a check)
    {
        static const char* dumpPath = std::getenv("RT_PROBE_DUMP");
        static int captured = 0;
        for (uint32_t c = 0; c < captureCount; ++c)
            if (captures[c].probe == 0 && dumpPath && ++captured % 600 == 0) dumpProbe(0, dumpPath);
    }

    // Volumetric-cloud uniforms (began as the Metal endFrame CloudUniforms fill; under the physical sky the deck's
    // sun is tinted by the air above it, ADR-0369 -- below).
    if (cloudsActive && cloudUboMapped[currentFrame]) {
        const VolumetricCloudParams& cp = cloudParams;
        CloudUniformsGPU cu{};
        // CAMERA-RELATIVE (ADR-0335): the clouds' rays and their reprojection are built from matrices about the camera,
        // composed and inverted in double -- in float the shaders subtracted kilometre-scale positions, and with a still
        // camera every pixel's history read landed a fraction of a texel off its own, a little differently in bands
        // across the screen: resampled frame after frame, that drew thin wavy lines across every close cloud (Glenn,
        // 2026-11-05: "horizontal striping going through each cloud"; without the reprojection they more than halved).
        // invViewProjection: clip -> the offset from the camera; prevViewProjection: that offset -> last frame's clip.
        const Mat4 toCam = Mat4::translate(frameEye.x, frameEye.y, frameEye.z);
        packMat4((frameViewProj * toCam).inverse(), cu.invViewProjection, /*flipY=*/false);
        std::memcpy(cu.cameraPosition, cpuGlobals.cameraPosition, sizeof(cu.cameraPosition));
        if (cpuGlobals.counts[0] > 0) {   // sun = light 0, like Metal
            std::memcpy(cu.sunDirection, cpuGlobals.lights[0].directionInner,
                        3 * sizeof(float));
            std::memcpy(cu.sunColor, cpuGlobals.lights[0].colorOuter, 3 * sizeof(float));
            cu.sunColor[3] = cpuGlobals.lights[0].positionIntensity[3] * preExposure();
        } else {
            std::memcpy(cu.sunDirection, cpuGlobals.skySunDir, 3 * sizeof(float));
            std::memcpy(cu.sunColor, cpuGlobals.skySunColor, 3 * sizeof(float));
            cu.sunColor[3] = preExposure();
        }
        if (skyPhysicalOn) {   // (the physical sky: the deck's own sun, from its height -- ADR-0369)
            const Vec3 d = normalize(skyFrame.cloudLightDir);
            const Vec3 c = skyFrame.cloudLightColor;
            const double peak = std::max(c.x, std::max(c.y, c.z));
            cu.sunDirection[0] = static_cast<float>(d.x); cu.sunDirection[1] = static_cast<float>(d.y);
            cu.sunDirection[2] = static_cast<float>(d.z);
            cu.sunColor[0] = static_cast<float>(peak > 0 ? c.x / peak : 0.0);
            cu.sunColor[1] = static_cast<float>(peak > 0 ? c.y / peak : 0.0);
            cu.sunColor[2] = static_cast<float>(peak > 0 ? c.z / peak : 0.0);
            cu.sunColor[3] = static_cast<float>(peak) * preExposure();
        }
        for (int k = 0; k < 3; ++k)   // sky zenith/horizon mix reaching interiors (pre-exposed, like the sun above)
            cu.skyAmbient[k] = (cpuGlobals.skyZenith[k] + cpuGlobals.skyHorizon[k]) *
                               0.5f * cp.ambient * preExposure();
        cu.skyAmbient[3] = cpuGlobals.wind1[3];   // windTime drives the drift
        cu.flash[0] = flashFrame[0]; cu.flash[1] = flashFrame[1]; cu.flash[2] = flashFrame[2];
        cu.flash[3] = flashFrame[3] * preExposure();   // (ADR-0635: 0 between strikes)
        cu.layer[0] = cp.bottom;
        cu.layer[1] = cp.top;    // z planetRadius, w domainMode stay 0 (SLAB)
        int steps = cloudStepsFrame > 0 ? cloudStepsFrame : cp.steps;
        cu.params[0] = cp.coverage;
        cu.params[1] = cp.density;
        cu.params[2] = cp.noiseScale;
        cu.params[3] = cp.wind;
        cu.march[0] = static_cast<float>(std::max(steps, 2));
        cu.march[1] = static_cast<float>(std::max(cp.lightSteps, 1));
        cu.march[2] = cp.phaseG;
        cu.march[3] = cp.farDistance;
        cu.detail[0] = cp.detailStrength;
        for (int k = 0; k < 4; ++k) {   // the cloud types (ADR-0336)
            for (int i = 0; i < 4; ++i) cu.typeProfile[k][i] = cp.types[static_cast<std::size_t>(k)].profile[i];
            cu.typeParams[k][0] = cp.types[static_cast<std::size_t>(k)].density;
            cu.typeParams[k][1] = cp.types[static_cast<std::size_t>(k)].erosion;
            cu.typeParams[k][2] = cp.types[static_cast<std::size_t>(k)].anvil;
            cu.typeParams[k][3] = 0.0f;
        }
        cu.typeRange[0] = cp.typeLo;
        cu.typeRange[1] = cp.typeHi;
        cu.wind[0] = static_cast<float>(cp.driftX);   // (CloudMapSystem's, ADR-0386)
        cu.wind[1] = static_cast<float>(cp.driftZ);
        for (int k = 0; k < 4; ++k) {
            cu.typeHeights[k][0] = cp.types[static_cast<std::size_t>(k)].base;
            cu.typeHeights[k][1] = cp.types[static_cast<std::size_t>(k)].top;
            cu.typeHeights[k][2] = cu.typeHeights[k][3] = 0.0f;
        }
        std::memcpy(cu.mapRect, cloudMapRect, sizeof(cu.mapRect));
        cu.shape[0] = cp.shapeScale;
        cu.shape[1] = cp.cirrusSweepX;
        cu.shape[2] = cp.cirrusSweepZ;
        cu.shape[3] = 0.0f;
        // a new weather map: this frame's march set takes it now (its fence is behind us)
        if (cloudMapStale[currentFrame]) {
            VkDescriptorImageInfo wi{textureSampler, cloudWeatherViewNow(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            VkWriteDescriptorSet wr{};
            wr.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            wr.dstSet = cloudMarchSets[currentFrame];
            wr.dstBinding = 5;
            wr.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            wr.descriptorCount = 1;
            wr.pImageInfo = &wi;
            vkUpdateDescriptorSets(device, 1, &wr, 0, nullptr);
            cloudMapStale[currentFrame] = false;
        }
        // RT_CLOUD_TYPES=0: the base volume's slice and one profile, as before (the A/B)
        static const bool kNoTypes = [] { const char* e = std::getenv("RT_CLOUD_TYPES"); return e && e[0] == '0'; }();
        cu.detail[3] = kNoTypes ? 1.0f : 0.0f;
        // each pixel's own march offset, each sample at it within its own step (clouds.frag, ADR-0332);
        // RT_CLOUD_JITTER=coherent the old 2x2 pattern, step-start samples and straight sun line (the A/B)
        static const bool kCoherentJitter = [] { const char* e = std::getenv("RT_CLOUD_JITTER"); return e && std::string(e) == "coherent"; }();
        cu.detail[1] = kCoherentJitter ? 1.0f : 0.0f;
        // the history reprojects by each pixel's cloud depth (clouds_resolve.frag, ADR-0334); RT_CLOUD_DEPTH=0 by the deck's
        // middle height, as before (the A/B: clouds slid flying near or over the deck)
        static const bool kCloudDepth = [] { const char* e = std::getenv("RT_CLOUD_DEPTH"); return !(e && e[0] == '0'); }();
        cu.detail[2] = kCloudDepth ? 1.0f : 0.0f;
        // THE HISTORY'S INPUTS: last frame's camera, and how much of the history to keep -- none on the first frame
        // after new targets or a jump (a teleport, a cut: over 50 m in a frame); RT_CLOUD_HISTORY=0 turns it off (the
        // A/B), any other number sets the weight (0.9: about ten frames' memory)
        static const float kHistory = [] {
            const char* e = std::getenv("RT_CLOUD_HISTORY");
            return e ? std::clamp(static_cast<float>(std::atof(e)), 0.0f, 0.97f) : 0.9f;
        }();
        const float dx = cpuGlobals.cameraPosition[0] - cloudPrevCam[0], dy = cpuGlobals.cameraPosition[1] - cloudPrevCam[1],
                    dz = cpuGlobals.cameraPosition[2] - cloudPrevCam[2];
        const bool jumped = dx * dx + dy * dy + dz * dz > 50.0f * 50.0f;
        packMat4((cloudHistValid ? cloudPrevFlipVP : frameViewProj) * toCam, cu.prevViewProjection, /*flipY=*/false);
        cu.frame[0] = kHistory > 0.0f ? static_cast<float>(std::fmod(static_cast<double>(cloudFrames) * 0.6180339887, 1.0)) : 0.0f;
        cu.frame[1] = cloudHistValid && !jumped ? kHistory : 0.0f;
        // the wisps and the cirrus (clouds.frag, ADR-0384); RT_CLOUD_WISPS=0 the old solid clouds, no cirrus (the A/B)
        static const bool kNoWisps = [] { const char* e = std::getenv("RT_CLOUD_WISPS"); return e && e[0] == '0'; }();
        cu.frame[2] = kNoWisps ? 0.0f : std::max(0.0f, cp.wisps);
        cu.frame[3] = kNoWisps ? 0.0f : std::clamp(cp.cirrus, 0.0f, 1.0f);
        std::memcpy(cloudUboMapped[currentFrame], &cu, sizeof(cu));
        cloudPrevFlipVP = frameViewProj;
        std::memcpy(cloudPrevCam, cpuGlobals.cameraPosition, sizeof(cloudPrevCam));
        cloudHistValid = true;
        ++cloudFrames;
    }

    cpuPart(CP_PREP);
    if (imagesInFlight[imageIndex] != VK_NULL_HANDLE)
        vkWaitForFences(device, 1, &imagesInFlight[imageIndex], VK_TRUE, UINT64_MAX);
    cpuPart(CP_IMAGE_WAIT);   // (the GPU behind: waiting for the frame that last drew into this swapchain image)
    imagesInFlight[imageIndex] = inFlightFences[currentFrame];

    // Frame-dump arming (see the capture members): env arm waits for frame 90,
    // the control channel's `shot` fires on the next frame. Last request wins.
    if (frameDumpPath && ++frameDumpCounter == 90)
        dumpInFlightPath = frameDumpPath;
    else if (!runtimeDumpPath.empty())
        dumpInFlightPath.swap(runtimeDumpPath);

    VkCommandBuffer cmd = commandBuffers[currentFrame];
    vkResetCommandBuffer(cmd, 0);
    cpuPart(CP_PREP);
    const auto cr0 = GpuClock::now();
    recordCommandBuffer(cmd, imageIndex);
    const auto cr1 = GpuClock::now();
    cpuPart(CP_RECORD);
    if (gpuTimePool[currentFrame]) cpuRecordMs += std::chrono::duration<double, std::milli>(cr1 - cr0).count();

    VkPipelineStageFlags waitStage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo submit{};
    submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit.waitSemaphoreCount = 1;
    submit.pWaitSemaphores = &imageAvailable[currentFrame];
    submit.pWaitDstStageMask = &waitStage;
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &cmd;
    submit.signalSemaphoreCount = 1;
    submit.pSignalSemaphores = &renderFinished[imageIndex];

    vkResetFences(device, 1, &inFlightFences[currentFrame]);
    if (vkQueueSubmit(graphicsQueue, 1, &submit, inFlightFences[currentFrame]) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] vkQueueSubmit failed");
        return;
    }

    VkPresentInfoKHR present{};
    present.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
    present.waitSemaphoreCount = 1;
    present.pWaitSemaphores = &renderFinished[imageIndex];
    present.swapchainCount = 1;
    present.pSwapchains = &swapchain;
    present.pImageIndices = &imageIndex;
    VkResult result = vkQueuePresentKHR(presentQueue, &present);
    if (gpuTimePool[currentFrame]) cpuQueueMs += std::chrono::duration<double, std::milli>(GpuClock::now() - cr1).count();
    cpuPart(CP_SUBMIT);
    if (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR || framebufferResized)
        recreateSwapchain();
    else if (result != VK_SUCCESS)
        LOG_ERROR("[vulkan] vkQueuePresentKHR failed (%d)", static_cast<int>(result));

    // A capture was recorded into this frame: wait for the GPU and write the
    // PNG now. One-shot stall by design (presentation is already queued),
    // mirroring the Metal backend's waitUntilCompleted on dump frames.
    if (!dumpInFlightPath.empty() && dumpHdr) {
        vkWaitForFences(device, 1, &inFlightFences[currentFrame], VK_TRUE, UINT64_MAX);
        const int w = static_cast<int>(swapchainExtent.width);
        const int h = static_cast<int>(swapchainExtent.height);
        void* mapped = nullptr;
        if (vkMapMemory(device, captureMemory, 0, VK_WHOLE_SIZE, 0, &mapped) == VK_SUCCESS) {
            auto halfToFloat = [](uint16_t hb) {
                const uint32_t sign = (hb & 0x8000u) << 16, ex = (hb >> 10) & 0x1Fu, man = hb & 0x3FFu;
                float v;
                if (ex == 0) v = std::ldexp(static_cast<float>(man), -24);
                else if (ex == 31) v = man ? std::numeric_limits<float>::quiet_NaN() : std::numeric_limits<float>::infinity();
                else v = std::ldexp(static_cast<float>(man | 0x400u), static_cast<int>(ex) - 25);
                return sign ? -v : v;
            };
            const uint16_t* src = static_cast<const uint16_t*>(mapped);
            // PFM: a text header, then little-endian float RGB rows from the BOTTOM row up
            std::vector<float> rgb(static_cast<size_t>(w) * h * 3);
            const float unexpose = 1.0f / dumpPreExposure;
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x)
                    for (int c = 0; c < 3; ++c)
                        rgb[(static_cast<size_t>(h - 1 - y) * w + x) * 3 + c] =
                            halfToFloat(src[(static_cast<size_t>(y) * w + x) * 4 + c]) * unexpose;
            vkUnmapMemory(device, captureMemory);
            std::ofstream out(dumpInFlightPath, std::ios::binary);
            out << "PF\n" << w << " " << h << "\n-1.0\n";
            out.write(reinterpret_cast<const char*>(rgb.data()), static_cast<std::streamsize>(rgb.size() * sizeof(float)));
            std::ofstream meta(dumpInFlightPath + ".json");
            char buf[640];
            std::snprintf(buf, sizeof(buf),
                          "{\"width\": %d, \"height\": %d, \"units\": \"engine radiance (1 = 20000 cd/m2), pre-exposure divided out\",\n"
                          " \"eye\": [%.4f, %.4f, %.4f], \"forward\": [%.6f, %.6f, %.6f], \"vfov_deg\": %.4f, \"aspect\": %.6f,\n"
                          " \"pre_exposure\": %.6g, \"exposure\": %.6g, \"tonemap\": \"%s\", \"grade_contrast\": %.4f,"
                          " \"grade_saturation\": %.4f}\n",
                          w, h, dumpEye.x, dumpEye.y, dumpEye.z, dumpForward.x, dumpForward.y, dumpForward.z,
                          2.0 * std::atan(static_cast<double>(dumpTanHalfY)) * 180.0 / 3.14159265358979, dumpAspect,
                          dumpPreExposure, dumpExposure, tonemapOp == 1 ? "agx" : "aces", gradeContrast, gradeSaturation);
            meta << buf;
            LOG_INFO("[FRAME DUMP] wrote %s (%dx%d HDR, pre-exposure %.4g)", dumpInFlightPath.c_str(), w, h, dumpPreExposure);
        }
        dumpInFlightPath.clear();
    } else if (!dumpInFlightPath.empty()) {
        vkWaitForFences(device, 1, &inFlightFences[currentFrame], VK_TRUE, UINT64_MAX);
        const int w = static_cast<int>(swapchainExtent.width);
        const int h = static_cast<int>(swapchainExtent.height);
        void* mapped = nullptr;
        if (vkMapMemory(device, captureMemory, 0, VK_WHOLE_SIZE, 0, &mapped) ==
            VK_SUCCESS) {
            std::vector<uint8_t> pixels(static_cast<size_t>(w) * h * 4);
            std::memcpy(pixels.data(), mapped, pixels.size());
            vkUnmapMemory(device, captureMemory);
            const bool bgra = swapchainFormat == VK_FORMAT_B8G8R8A8_UNORM ||
                              swapchainFormat == VK_FORMAT_B8G8R8A8_SRGB;
            for (size_t i = 0; i < pixels.size(); i += 4) {
                if (bgra) std::swap(pixels[i], pixels[i + 2]);   // BGRA -> RGBA
                pixels[i + 3] = 255;   // compositor alpha is meaningless in a PNG
            }
            stbi_write_png(dumpInFlightPath.c_str(), w, h, 4, pixels.data(), w * 4);
            LOG_INFO("[FRAME DUMP] wrote %s (%dx%d)", dumpInFlightPath.c_str(), w, h);
        }
        dumpInFlightPath.clear();
    }

    currentFrame = (currentFrame + 1) % MAX_FRAMES_IN_FLIGHT;
}

// ---------------------------------------------------------------------------
// Renderer interface

VulkanRenderer::VulkanRenderer() : impl(std::make_unique<Impl>()) {}
VulkanRenderer::~VulkanRenderer() { shutdown(); }

void VulkanRenderer::setWindow(Window* window) { impl->window = window; }

bool VulkanRenderer::requestFrameDump(const std::string& path) {
    // Fires on the next drawFrame (see the dump arm there); last request wins —
    // the control channel is serial, so in practice this doesn't happen.
    if (!impl->captureSupported) return false;
    impl->runtimeDumpPath = path;
    return true;
}

// THE SCENE CAPTURE (ADR-0656): arm it; endFrame collects the draws and, after the last frame, reads them back
bool VulkanRenderer::requestSceneCapture(const Vec3& lo, const Vec3& hi, int frames, std::function<void(SceneCapture&&)> done) {
    if (!impl->device || !done || impl->sceneFramesLeft > 0) return false;
    impl->sceneLo = Vec3(std::min(lo.x, hi.x), std::min(lo.y, hi.y), std::min(lo.z, hi.z));
    impl->sceneHi = Vec3(std::max(lo.x, hi.x), std::max(lo.y, hi.y), std::max(lo.z, hi.z));
    impl->sceneFramesLeft = std::max(1, frames);
    impl->sceneDone = std::move(done);
    impl->sceneTakes.clear();
    impl->sceneTakeOf.clear();
    impl->sceneSeen.clear();
    return true;
}

// this frame's draws reaching into the box, each instance once over the whole capture
void VulkanRenderer::Impl::collectSceneTakes() {
    for (const DrawItem& it : drawQueue) {
        if (it.crowd) continue;
        const uint32_t flags = it.push.surfaceFlags[1];
        // the sea, grass, and shadow-only casters (never seen: a reference renderer would see them, and they bury what
        // they stand for)
        if (flags & (RenderMaterial::FLAG_CAMERA_GRID | RenderMaterial::FLAG_GRASS | RenderMaterial::FLAG_SHADOW_ONLY)) continue;
        const GpuMesh* m = meshes.get(it.mesh);
        if (!m || m->indexCount == 0 || m->vertexCount == 0) continue;
        std::string key(reinterpret_cast<const char*>(&it.mesh), sizeof(it.mesh));
        key.append(reinterpret_cast<const char*>(&it.push), sizeof(it.push));
        for (uint32_t k = 0; k < it.instanceCount; ++k) {
            const std::size_t row = static_cast<std::size_t>(it.firstInstance + k) * 16;
            if (row + 16 > instanceData.size()) break;
            const float* M = instanceData.data() + row;
            // the instance's sphere (affine: rows 0..2 of the column-major matrix) against the box
            const Vec3& bc = m->bounds.center;
            float c[3], scale2 = 0;
            for (int r = 0; r < 3; ++r)
                c[r] = M[r] * static_cast<float>(bc.x) + M[4 + r] * static_cast<float>(bc.y) + M[8 + r] * static_cast<float>(bc.z) + M[12 + r];
            for (int col = 0; col < 3; ++col)
                scale2 = std::max(scale2, M[col * 4] * M[col * 4] + M[col * 4 + 1] * M[col * 4 + 1] + M[col * 4 + 2] * M[col * 4 + 2]);
            const float rad = static_cast<float>(m->bounds.radius) * std::sqrt(scale2);
            const float lo[3] = {static_cast<float>(sceneLo.x), static_cast<float>(sceneLo.y), static_cast<float>(sceneLo.z)};
            const float hi[3] = {static_cast<float>(sceneHi.x), static_cast<float>(sceneHi.y), static_cast<float>(sceneHi.z)};
            bool in = true;
            for (int a = 0; a < 3; ++a) in = in && c[a] + rad >= lo[a] && c[a] - rad <= hi[a];
            if (!in) continue;
            // once: the mesh and the matrix to the centimetre
            std::string seen(reinterpret_cast<const char*>(&it.mesh), sizeof(it.mesh));
            for (int e = 0; e < 16; ++e) {
                if (e % 4 == 3) continue;   // (the bottom row is data)
                const int32_t q = static_cast<int32_t>(std::lround(M[e] * 100.0f));
                seen.append(reinterpret_cast<const char*>(&q), sizeof(q));
            }
            if (!sceneSeen.insert(seen).second) continue;
            std::unordered_map<std::string, std::size_t>::const_iterator found = sceneTakeOf.find(key);
            if (found == sceneTakeOf.end()) {
                SceneTake t;
                t.mesh = it.mesh;
                t.push = it.push;
                t.textured = it.textures[0].valid();
                t.terrain = it.terrain;
                found = sceneTakeOf.emplace(key, sceneTakes.size()).first;
                sceneTakes.push_back(std::move(t));
            }
            std::array<float, 16> mat;
            std::copy(M, M + 16, mat.begin());
            sceneTakes[found->second].instances.push_back(mat);
        }
    }
}

// read the collected meshes and the sky cube back, bake each take's instances into world space, hand it over
void VulkanRenderer::Impl::finishSceneCapture() {
    SceneCapture out;
    out.lo = sceneLo;
    out.hi = sceneHi;
    out.eye = Vec3(cpuGlobals.cameraPosition[0], cpuGlobals.cameraPosition[1], cpuGlobals.cameraPosition[2]);
    out.lighting = sceneLights;
    vkDeviceWaitIdle(device);
    // one host buffer for everything: each distinct mesh's vertices and indices, and the sky cube's mip 0
    struct Span { VkDeviceSize vOff = 0, vSize = 0, iOff = 0, iSize = 0; };
    std::unordered_map<uint64_t, Span> spans;
    VkDeviceSize total = 0;
    auto keyOf = [](MeshHandle h) { return (static_cast<uint64_t>(h.generation) << 32) | h.index; };
    for (const SceneTake& t : sceneTakes) {
        const uint64_t k = keyOf(t.mesh);
        if (spans.count(k)) continue;
        const GpuMesh* m = meshes.get(t.mesh);
        if (!m) continue;
        Span s;
        s.vSize = m->vertexCount * (m->packed ? sizeof(GpuVertexPacked) : sizeof(GpuVertex));
        s.iSize = static_cast<VkDeviceSize>(m->indexCount) * sizeof(uint32_t);
        s.vOff = total;
        total += (s.vSize + 15) & ~VkDeviceSize(15);
        s.iOff = total;
        total += (s.iSize + 15) & ~VkDeviceSize(15);
        spans[k] = s;
    }
    const bool sky = skyPhysicalOn && cubeGeneral && cubeSrcImage != VK_NULL_HANDLE;
    const VkDeviceSize skyOff = total, skyBytes = sky ? static_cast<VkDeviceSize>(kCubeSize) * kCubeSize * 6 * 8 : 0;
    total += skyBytes;
    VkBuffer host = VK_NULL_HANDLE;
    VkDeviceMemory hostMem = VK_NULL_HANDLE;
    VkCommandPool pool = VK_NULL_HANDLE;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    bool ok = total > 0 && createBuffer(total, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                                        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, host, hostMem);
    if (ok) {
        VkCommandPoolCreateInfo pi{};
        pi.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        pi.queueFamilyIndex = graphicsFamily;
        VkCommandBufferAllocateInfo ai{};
        ai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        ai.commandBufferCount = 1;
        ok = vkCreateCommandPool(device, &pi, nullptr, &pool) == VK_SUCCESS &&
             (ai.commandPool = pool, vkAllocateCommandBuffers(device, &ai, &cmd) == VK_SUCCESS);
    }
    if (ok) {
        VkCommandBufferBeginInfo bi{};
        bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vkBeginCommandBuffer(cmd, &bi);
        for (const std::pair<const uint64_t, Span>& kv : spans) {
            MeshHandle h;
            h.index = static_cast<uint32_t>(kv.first & 0xFFFFFFFFu);
            h.generation = static_cast<uint32_t>(kv.first >> 32);
            const GpuMesh* m = meshes.get(h);
            if (!m) continue;
            VkBufferCopy vc{0, kv.second.vOff, kv.second.vSize}, ic{0, kv.second.iOff, kv.second.iSize};
            vkCmdCopyBuffer(cmd, m->vertexBuffer, host, 1, &vc);
            vkCmdCopyBuffer(cmd, m->indexBuffer, host, 1, &ic);
        }
        if (sky) {   // (the cube is GENERAL between frames: a transfer reads it as it is)
            VkBufferImageCopy bc{};
            bc.bufferOffset = skyOff;
            bc.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 6};
            bc.imageExtent = {kCubeSize, kCubeSize, 1};
            vkCmdCopyImageToBuffer(cmd, cubeSrcImage, VK_IMAGE_LAYOUT_GENERAL, host, 1, &bc);
        }
        vkEndCommandBuffer(cmd);
        VkSubmitInfo si{};
        si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
        si.commandBufferCount = 1;
        si.pCommandBuffers = &cmd;
        ok = vkQueueSubmit(graphicsQueue, 1, &si, VK_NULL_HANDLE) == VK_SUCCESS && vkQueueWaitIdle(graphicsQueue) == VK_SUCCESS;
    }
    void* mapped = nullptr;
    if (ok) ok = vkMapMemory(device, hostMem, 0, VK_WHOLE_SIZE, 0, &mapped) == VK_SUCCESS;
    if (ok) {
        const uint8_t* bytes = static_cast<const uint8_t*>(mapped);
        for (const SceneTake& t : sceneTakes) {
            const std::unordered_map<uint64_t, Span>::const_iterator s = spans.find(keyOf(t.mesh));
            const GpuMesh* m = meshes.get(t.mesh);
            if (s == spans.end() || !m) continue;
            // the mesh in its own space
            std::vector<Vertex> local(m->vertexCount);
            for (std::size_t i = 0; i < m->vertexCount; ++i) {
                Vertex& v = local[i];
                if (m->packed) {
                    GpuVertexPacked p;
                    std::memcpy(&p, bytes + s->second.vOff + i * sizeof(p), sizeof(p));
                    v.position = Vec3(p.position[0], p.position[1], p.position[2]);
                    double x, y, z;
                    engine::octDecode(p.normal, x, y, z);
                    v.normal = Vec3(x, y, z);
                    engine::octDecode(p.tangent, x, y, z);
                    v.tangent = Vec3(x, y, z);
                    v.u = p.texcoord[0];
                    v.v = p.texcoord[1];
                    v.color = Vec3(p.color[0] / 255.0, p.color[1] / 255.0, p.color[2] / 255.0);
                } else {
                    GpuVertex f;
                    std::memcpy(&f, bytes + s->second.vOff + i * sizeof(f), sizeof(f));
                    v.position = Vec3(f.position[0], f.position[1], f.position[2]);
                    v.normal = Vec3(f.normal[0], f.normal[1], f.normal[2]);
                    v.tangent = t.terrain ? Vec3(1, 0, 0) : Vec3(f.tangent[0], f.tangent[1], f.tangent[2]);   // (terrain: a morph target)
                    v.u = f.texcoord[0];
                    v.v = f.texcoord[1];
                    v.color = Vec3(f.color[0], f.color[1], f.color[2]);
                }
            }
            std::vector<uint32_t> idx(m->indexCount);
            std::memcpy(idx.data(), bytes + s->second.iOff, idx.size() * sizeof(uint32_t));
            SceneCapture::Piece piece;
            piece.albedo = Vec3(t.push.albedoMetallic[0], t.push.albedoMetallic[1], t.push.albedoMetallic[2]);
            piece.metallic = t.push.albedoMetallic[3];
            piece.emission = Vec3(t.push.emissionRough[0], t.push.emissionRough[1], t.push.emissionRough[2]);
            piece.roughness = t.push.emissionRough[3];
            std::memcpy(&piece.opacity, &t.push.surfaceFlags[3], sizeof(float));
            piece.surface = t.push.surfaceFlags[0];
            piece.flags = t.push.surfaceFlags[1];
            piece.textured = t.textured;
            piece.terrain = t.terrain;
            piece.instances = static_cast<int>(t.instances.size());
            RenderMesh& w = piece.mesh;
            w.vertices.reserve(local.size() * t.instances.size());
            w.indices.reserve(idx.size() * t.instances.size());
            for (const std::array<float, 16>& M : t.instances) {
                // the normal's matrix: the inverse transpose of the upper 3x3 (its cofactors; the scale drops out)
                const double a[3][3] = {{M[0], M[4], M[8]}, {M[1], M[5], M[9]}, {M[2], M[6], M[10]}};
                double n[3][3];
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        n[r][c] = a[(r + 1) % 3][(c + 1) % 3] * a[(r + 2) % 3][(c + 2) % 3] -
                                  a[(r + 1) % 3][(c + 2) % 3] * a[(r + 2) % 3][(c + 1) % 3];
                const uint32_t base = static_cast<uint32_t>(w.vertices.size());
                for (const Vertex& v : local) {
                    Vertex o = v;
                    const double p[3] = {v.position.x, v.position.y, v.position.z};
                    const double q[3] = {v.normal.x, v.normal.y, v.normal.z};
                    const double tg[3] = {v.tangent.x, v.tangent.y, v.tangent.z};
                    double P[3], N[3], T[3];
                    for (int r = 0; r < 3; ++r) {
                        P[r] = a[r][0] * p[0] + a[r][1] * p[1] + a[r][2] * p[2] + M[12 + r];
                        N[r] = n[r][0] * q[0] + n[r][1] * q[1] + n[r][2] * q[2];
                        T[r] = a[r][0] * tg[0] + a[r][1] * tg[1] + a[r][2] * tg[2];
                    }
                    o.position = Vec3(P[0], P[1], P[2]);
                    const Vec3 nn(N[0], N[1], N[2]);
                    o.normal = nn.length() > 1e-12 ? nn / nn.length() : v.normal;
                    o.tangent = Vec3(T[0], T[1], T[2]);
                    w.vertices.push_back(o);
                }
                for (uint32_t i : idx) w.indices.push_back(base + i);
            }
            out.pieces.push_back(std::move(piece));
        }
        if (sky) {
            const uint16_t* src = reinterpret_cast<const uint16_t*>(bytes + skyOff);
            auto halfToFloat = [](uint16_t hb) {
                const uint32_t ex = (hb >> 10) & 0x1Fu, man = hb & 0x3FFu;
                float v = ex == 0 ? std::ldexp(static_cast<float>(man), -24)
                                  : ex == 31 ? 0.0f : std::ldexp(static_cast<float>(man | 0x400u), static_cast<int>(ex) - 25);
                return (hb & 0x8000u) ? -v : v;
            };
            out.skyCubeSize = static_cast<int>(kCubeSize);
            out.skyCube.resize(static_cast<std::size_t>(kCubeSize) * kCubeSize * 6 * 3);
            for (std::size_t p = 0; p < static_cast<std::size_t>(kCubeSize) * kCubeSize * 6; ++p)
                for (int c = 0; c < 3; ++c) out.skyCube[p * 3 + c] = halfToFloat(src[p * 4 + c]);
        }
        vkUnmapMemory(device, hostMem);
    }
    if (pool) vkDestroyCommandPool(device, pool, nullptr);
    if (host) vkDestroyBuffer(device, host, nullptr);
    if (hostMem) vkFreeMemory(device, hostMem, nullptr);
    if (!ok) LOG_ERROR("[scene capture] the read back failed");
    std::function<void(SceneCapture&&)> done = std::move(sceneDone);
    sceneDone = nullptr;
    sceneTakes.clear();
    sceneTakeOf.clear();
    sceneSeen.clear();
    if (done) done(std::move(out));
}

bool VulkanRenderer::initialize(void* /*windowHandle*/, int width, int height) {
    impl->width = width;
    impl->height = height;
    if (const char* e = std::getenv("RT_UPSCALE")) {   // (the upscaler's preset at start: ADR-0664)
        const int m = upscaleModeFromName(e);
        if (m >= 0) upscaleMode = m;
    }
    impl->upscaleMode = impl->runnableUpscaleMode(upscaleMode);
    bool ok = impl->createInstance() &&
              impl->createSurface() &&
              impl->pickPhysicalDevice() &&
              impl->createLogicalDevice() &&
              impl->createAllocator() &&
              impl->createSwapchain() &&
              impl->createImageViews() &&
              impl->createDepthResources() &&
              impl->createHdrResources() &&
              impl->createRenderPass() &&
              impl->createCompositeRenderPass() &&
              impl->createSceneFramebuffer() &&
              impl->createFramebuffers() &&
              impl->createCommandPool() &&
              impl->createUploads() &&
              impl->createCommandBuffers() &&
              impl->createSyncObjects() &&
              impl->createShadowResources() &&
              impl->createDescriptorSetLayout() &&
              impl->createGlobalsBuffers() &&
              impl->createDescriptorPool() &&
              impl->createBrdfLut() &&
              impl->createDescriptorSets() &&
              impl->createMaterialResources() &&
              impl->createBloomResources() &&
              impl->createAoResources() &&
              impl->createSsrResources() &&
              impl->createDofResources() && impl->createCloudResources() && impl->createTaaResources() &&
              impl->createUpscaler() &&
              impl->createCompositeResources() &&
              impl->createUiResources() &&
              impl->createShadowPipeline() &&
              impl->createPipeline() &&
              impl->createSkyPipeline() &&
              impl->createProbesPipeline();
    if (!ok) {
        LOG_ERROR("[vulkan] initialization failed");
        return false;
    }
    // Env binding 2 defaults to the 1x1 white texture until setEnvironmentMap.
    impl->envView = impl->defaultTexture.view;
    impl->updateGlobalEnvDescriptor();
    impl->initialized = true;
    LOG_INFO("[vulkan] backend initialized (%dx%d, Phase 4b: + HDR equirect IBL)", width, height);
    return true;
}

void VulkanRenderer::shutdown() {
    if (!impl) return;
    if (impl->device == VK_NULL_HANDLE) {
        if (impl->instance) { vkDestroyInstance(impl->instance, nullptr); impl->instance = VK_NULL_HANDLE; }
        return;
    }
    vkDeviceWaitIdle(impl->device);
    impl->flushUploads();
    impl->collectRetired(true);

    impl->meshes.forEach([&](MeshHandle, GpuMesh& m) { impl->destroyMesh(m); });
    impl->meshes.clear();
    impl->textures.forEach([&](TextureHandle, GpuTexture& t) { impl->destroyTexture(t); });
    impl->textures.clear();
    impl->destroyTexture(impl->defaultTexture);
    if (impl->envSampler) vkDestroySampler(impl->device, impl->envSampler, nullptr);
    impl->envSampler = VK_NULL_HANDLE;
    if (impl->brdfLutSampler) vkDestroySampler(impl->device, impl->brdfLutSampler, nullptr);
    if (impl->brdfLutView) vkDestroyImageView(impl->device, impl->brdfLutView, nullptr);
    if (impl->brdfLutImage) vkDestroyImage(impl->device, impl->brdfLutImage, nullptr);
    if (impl->brdfLutMemory) vkFreeMemory(impl->device, impl->brdfLutMemory, nullptr);
    impl->brdfLutSampler = VK_NULL_HANDLE;
    impl->brdfLutView = VK_NULL_HANDLE;
    impl->brdfLutImage = VK_NULL_HANDLE;
    impl->brdfLutMemory = VK_NULL_HANDLE;
    if (impl->textureSampler) vkDestroySampler(impl->device, impl->textureSampler, nullptr);
    if (impl->materialSampler) vkDestroySampler(impl->device, impl->materialSampler, nullptr);
    impl->materialSampler = VK_NULL_HANDLE;
    for (VkPipeline* pp : {&impl->overlayPostPipeline, &impl->overlayPostPipelinePacked, &impl->fsrInputsPipe}) {
        if (*pp) vkDestroyPipeline(impl->device, *pp, nullptr);
        *pp = VK_NULL_HANDLE;
    }
    if (impl->fsrInputsLayout) vkDestroyPipelineLayout(impl->device, impl->fsrInputsLayout, nullptr);
    if (impl->fsrInputsPool) vkDestroyDescriptorPool(impl->device, impl->fsrInputsPool, nullptr);
    if (impl->fsrInputsSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->fsrInputsSetLayout, nullptr);
    if (impl->postOverlayRenderPass) vkDestroyRenderPass(impl->device, impl->postOverlayRenderPass, nullptr);
    impl->fsrInputsLayout = VK_NULL_HANDLE;
    impl->fsrInputsPool = VK_NULL_HANDLE;
    impl->fsrInputsSetLayout = VK_NULL_HANDLE;
    impl->postOverlayRenderPass = VK_NULL_HANDLE;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        for (VkDescriptorPool pool : impl->materialPools[i])
            if (pool) vkDestroyDescriptorPool(impl->device, pool, nullptr);
        impl->materialPools[i].clear();
    }
    if (impl->materialSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->materialSetLayout, nullptr);
    impl->textureSampler = VK_NULL_HANDLE;
    impl->materialSetLayout = VK_NULL_HANDLE;

    // Shadow resources.
    if (impl->shadowPipeline) vkDestroyPipeline(impl->device, impl->shadowPipeline, nullptr);
    if (impl->shadowPipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->shadowPipelineLayout, nullptr);
    if (impl->shadowAlphaLayout) vkDestroyPipelineLayout(impl->device, impl->shadowAlphaLayout, nullptr);
    impl->shadowAlphaLayout = VK_NULL_HANDLE;
    for (VkPipeline* p : {&impl->shadowSkinPipeline, &impl->shadowSkinPipelinePacked}) {
        if (*p) vkDestroyPipeline(impl->device, *p, nullptr);
        *p = VK_NULL_HANDLE;
    }
    if (impl->shadowSkinLayout) vkDestroyPipelineLayout(impl->device, impl->shadowSkinLayout, nullptr);
    impl->shadowSkinLayout = VK_NULL_HANDLE;
    if (impl->shadowSampler) vkDestroySampler(impl->device, impl->shadowSampler, nullptr);
    for (int c = 0; c < Impl::SHADOW_LAYERS; ++c) {
        if (impl->shadowFramebuffers[c]) vkDestroyFramebuffer(impl->device, impl->shadowFramebuffers[c], nullptr);
        if (impl->shadowLayerViews[c]) vkDestroyImageView(impl->device, impl->shadowLayerViews[c], nullptr);
    }
    if (impl->shadowArrayView) vkDestroyImageView(impl->device, impl->shadowArrayView, nullptr);
    if (impl->shadowRenderPass) vkDestroyRenderPass(impl->device, impl->shadowRenderPass, nullptr);
    if (impl->shadowImage) vkDestroyImage(impl->device, impl->shadowImage, nullptr);
    if (impl->shadowMemory) vkFreeMemory(impl->device, impl->shadowMemory, nullptr);
    for (VkPipeline p : {impl->sunGlassPipeline, impl->sunGlassPipelinePacked, impl->shadowFrontOnlyPipeline, impl->shadowFrontOnlyPipelinePacked})
        if (p) vkDestroyPipeline(impl->device, p, nullptr);
    if (impl->sunGlassPipelineLayout) vkDestroyPipelineLayout(impl->device, impl->sunGlassPipelineLayout, nullptr);
    if (impl->sunGlassSampler) vkDestroySampler(impl->device, impl->sunGlassSampler, nullptr);
    for (int c = 0; c < RT_MAX_CASCADES; ++c) {
        if (impl->sunGlassFramebuffers[c]) vkDestroyFramebuffer(impl->device, impl->sunGlassFramebuffers[c], nullptr);
        if (impl->sunGlassLayerViews[c]) vkDestroyImageView(impl->device, impl->sunGlassLayerViews[c], nullptr);
    }
    if (impl->sunGlassArrayView) vkDestroyImageView(impl->device, impl->sunGlassArrayView, nullptr);
    if (impl->sunGlassDepthView) vkDestroyImageView(impl->device, impl->sunGlassDepthView, nullptr);
    if (impl->sunGlassRenderPass) vkDestroyRenderPass(impl->device, impl->sunGlassRenderPass, nullptr);
    if (impl->sunGlassImage) vkDestroyImage(impl->device, impl->sunGlassImage, nullptr);
    if (impl->sunGlassDepthImage) vkDestroyImage(impl->device, impl->sunGlassDepthImage, nullptr);
    if (impl->sunGlassMemory) vkFreeMemory(impl->device, impl->sunGlassMemory, nullptr);
    if (impl->sunGlassDepthMemory) vkFreeMemory(impl->device, impl->sunGlassDepthMemory, nullptr);
    impl->shadowPipeline = VK_NULL_HANDLE;
    impl->shadowPipelineLayout = VK_NULL_HANDLE;
    impl->shadowSampler = VK_NULL_HANDLE;
    impl->shadowArrayView = VK_NULL_HANDLE;
    impl->shadowRenderPass = VK_NULL_HANDLE;
    impl->shadowImage = VK_NULL_HANDLE;
    impl->shadowMemory = VK_NULL_HANDLE;

    if (impl->skyPipeline) vkDestroyPipeline(impl->device, impl->skyPipeline, nullptr);
    if (impl->skyPipelineLayout) vkDestroyPipelineLayout(impl->device, impl->skyPipelineLayout, nullptr);
    impl->skyPipeline = VK_NULL_HANDLE;
    impl->skyPipelineLayout = VK_NULL_HANDLE;
    if (impl->probesPipeline) vkDestroyPipeline(impl->device, impl->probesPipeline, nullptr);
    if (impl->probesPipelineLayout) vkDestroyPipelineLayout(impl->device, impl->probesPipelineLayout, nullptr);
    impl->probesPipeline = VK_NULL_HANDLE;
    impl->probesPipelineLayout = VK_NULL_HANDLE;
    if (impl->meshPipeline) vkDestroyPipeline(impl->device, impl->meshPipeline, nullptr);
    if (impl->meshPipelineCulled) vkDestroyPipeline(impl->device, impl->meshPipelineCulled, nullptr);
    if (impl->wirePipeline) vkDestroyPipeline(impl->device, impl->wirePipeline, nullptr);
    impl->wirePipeline = VK_NULL_HANDLE;
    if (impl->transparentPipeline) vkDestroyPipeline(impl->device, impl->transparentPipeline, nullptr);
    impl->transparentPipeline = VK_NULL_HANDLE;
    for (VkPipeline* p : {&impl->glassPipeline, &impl->glassPipelinePacked}) {
        if (*p) vkDestroyPipeline(impl->device, *p, nullptr);
        *p = VK_NULL_HANDLE;
    }
    if (impl->glassRenderPass) vkDestroyRenderPass(impl->device, impl->glassRenderPass, nullptr);
    impl->glassRenderPass = VK_NULL_HANDLE;
    if (impl->waterPipeline) vkDestroyPipeline(impl->device, impl->waterPipeline, nullptr);
    impl->waterPipeline = VK_NULL_HANDLE;
    if (impl->overlayPipeline) vkDestroyPipeline(impl->device, impl->overlayPipeline, nullptr);
    impl->overlayPipeline = VK_NULL_HANDLE;
    if (impl->terrainPipeline) vkDestroyPipeline(impl->device, impl->terrainPipeline, nullptr);
    impl->terrainPipeline = VK_NULL_HANDLE;
    for (VkPipeline* p : {&impl->prepassCulled, &impl->prepassCulledPacked, &impl->prepassTwoSided, &impl->prepassTwoSidedPacked,
                          &impl->prepassTerrain, &impl->meshEqCulled, &impl->meshEqCulledPacked, &impl->meshEqTwoSided,
                          &impl->meshEqTwoSidedPacked, &impl->terrainEq}) {
        if (*p) vkDestroyPipeline(impl->device, *p, nullptr);
        *p = VK_NULL_HANDLE;
    }
    for (VkPipeline* p : {&impl->meshPipelinePacked, &impl->meshPipelineCulledPacked, &impl->wirePipelinePacked,
                          &impl->transparentPipelinePacked, &impl->waterPipelinePacked, &impl->overlayPipelinePacked,
                          &impl->shadowPipelinePacked, &impl->shadowAlphaPipeline, &impl->shadowAlphaPipelinePacked}) {
        if (*p) vkDestroyPipeline(impl->device, *p, nullptr);
        *p = VK_NULL_HANDLE;
    }
    if (impl->pipelineLayout) vkDestroyPipelineLayout(impl->device, impl->pipelineLayout, nullptr);
    if (impl->binPipe) vkDestroyPipeline(impl->device, impl->binPipe, nullptr);
    if (impl->skyPipe) vkDestroyPipeline(impl->device, impl->skyPipe, nullptr);
    if (impl->aerialPipe) vkDestroyPipeline(impl->device, impl->aerialPipe, nullptr);
    if (impl->cubePipe) vkDestroyPipeline(impl->device, impl->cubePipe, nullptr);
    for (VkPipeline pp : {impl->probeCulled, impl->probeCulledPacked, impl->probeTwoSided, impl->probeTwoSidedPacked, impl->probeTerrain})
        if (pp) vkDestroyPipeline(impl->device, pp, nullptr);
    if (impl->probeFramebuffer) vkDestroyFramebuffer(impl->device, impl->probeFramebuffer, nullptr);
    for (VkPipeline pp : {impl->relightPipe, impl->pfPipe}) if (pp) vkDestroyPipeline(impl->device, pp, nullptr);
    for (VkPipelineLayout pl : {impl->relightLayout, impl->pfLayout}) if (pl) vkDestroyPipelineLayout(impl->device, pl, nullptr);
    if (impl->relightPool) vkDestroyDescriptorPool(impl->device, impl->relightPool, nullptr);
    if (impl->rainLightPipe) vkDestroyPipeline(impl->device, impl->rainLightPipe, nullptr);
    if (impl->rainLightLayout) vkDestroyPipelineLayout(impl->device, impl->rainLightLayout, nullptr);
    if (impl->rainLightPool) vkDestroyDescriptorPool(impl->device, impl->rainLightPool, nullptr);
    if (impl->rainLightSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->rainLightSetLayout, nullptr);
    for (VkDescriptorSetLayout dl : {impl->relightSetLayout, impl->pfSetLayout}) if (dl) vkDestroyDescriptorSetLayout(impl->device, dl, nullptr);
    for (uint32_t m = 0; m < Impl::kProbeMips; ++m) if (impl->probeRadMipView[m]) vkDestroyImageView(impl->device, impl->probeRadMipView[m], nullptr);
    if (impl->probeRadCubeView) vkDestroyImageView(impl->device, impl->probeRadCubeView, nullptr);
    if (impl->probeRadImage) vkDestroyImage(impl->device, impl->probeRadImage, nullptr);
    if (impl->probeRadMemory) vkFreeMemory(impl->device, impl->probeRadMemory, nullptr);
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (impl->probeBufMem[i]) vkUnmapMemory(impl->device, impl->probeBufMem[i]);
        if (impl->probeBuf[i]) vkDestroyBuffer(impl->device, impl->probeBuf[i], nullptr);
        if (impl->probeBufMem[i]) vkFreeMemory(impl->device, impl->probeBufMem[i], nullptr);
    }
    if (impl->probeRenderPass) vkDestroyRenderPass(impl->device, impl->probeRenderPass, nullptr);
    for (int k = 0; k < 3; ++k) {
        if (impl->probeTargetView[k]) vkDestroyImageView(impl->device, impl->probeTargetView[k], nullptr);
        if (impl->probeTargetImage[k]) vkDestroyImage(impl->device, impl->probeTargetImage[k], nullptr);
        if (impl->probeTargetMemory[k]) vkFreeMemory(impl->device, impl->probeTargetMemory[k], nullptr);
        if (impl->probeGbufView[k]) vkDestroyImageView(impl->device, impl->probeGbufView[k], nullptr);
        if (impl->probeGbufImage[k]) vkDestroyImage(impl->device, impl->probeGbufImage[k], nullptr);
        if (impl->probeGbufMemory[k]) vkFreeMemory(impl->device, impl->probeGbufMemory[k], nullptr);
    }
    if (impl->probeDepthView) vkDestroyImageView(impl->device, impl->probeDepthView, nullptr);
    if (impl->probeDepthImage) vkDestroyImage(impl->device, impl->probeDepthImage, nullptr);
    if (impl->probeDepthMemory) vkFreeMemory(impl->device, impl->probeDepthMemory, nullptr);
    if (impl->prefPipe) vkDestroyPipeline(impl->device, impl->prefPipe, nullptr);
    if (impl->cubeLayout) vkDestroyPipelineLayout(impl->device, impl->cubeLayout, nullptr);
    if (impl->prefLayout) vkDestroyPipelineLayout(impl->device, impl->prefLayout, nullptr);
    if (impl->cubePool) vkDestroyDescriptorPool(impl->device, impl->cubePool, nullptr);
    if (impl->cubeSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->cubeSetLayout, nullptr);
    if (impl->prefSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->prefSetLayout, nullptr);
    for (uint32_t m = 0; m < Impl::kCubeOutMips; ++m)
        if (impl->cubeOutMip[m]) vkDestroyImageView(impl->device, impl->cubeOutMip[m], nullptr);
    for (VkImageView v : {impl->cubeSrcView, impl->cubeSrcMip0, impl->cubeOutView})
        if (v) vkDestroyImageView(impl->device, v, nullptr);
    if (impl->cubeSrcImage) vkDestroyImage(impl->device, impl->cubeSrcImage, nullptr);
    if (impl->cubeOutImage) vkDestroyImage(impl->device, impl->cubeOutImage, nullptr);
    if (impl->cubeSrcMemory) vkFreeMemory(impl->device, impl->cubeSrcMemory, nullptr);
    if (impl->cubeOutMemory) vkFreeMemory(impl->device, impl->cubeOutMemory, nullptr);
    if (impl->aerialLayout) vkDestroyPipelineLayout(impl->device, impl->aerialLayout, nullptr);
    if (impl->aerialPool) vkDestroyDescriptorPool(impl->device, impl->aerialPool, nullptr);
    if (impl->aerialSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->aerialSetLayout, nullptr);
    for (int k = 0; k < 2; ++k) {
        if (impl->aerialView[k]) vkDestroyImageView(impl->device, impl->aerialView[k], nullptr);
        if (impl->aerialImage[k]) vkDestroyImage(impl->device, impl->aerialImage[k], nullptr);
        if (impl->aerialMemory[k]) vkFreeMemory(impl->device, impl->aerialMemory[k], nullptr);
    }
    if (impl->lumPipe) vkDestroyPipeline(impl->device, impl->lumPipe, nullptr);
    if (impl->lumLayout) vkDestroyPipelineLayout(impl->device, impl->lumLayout, nullptr);
    if (impl->lumPool) vkDestroyDescriptorPool(impl->device, impl->lumPool, nullptr);
    if (impl->lumSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->lumSetLayout, nullptr);
    if (impl->lumBuf) vkDestroyBuffer(impl->device, impl->lumBuf, nullptr);
    if (impl->lumMem) vkFreeMemory(impl->device, impl->lumMem, nullptr);
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (impl->lumReadMem[i]) vkUnmapMemory(impl->device, impl->lumReadMem[i]);
        if (impl->lumRead[i]) vkDestroyBuffer(impl->device, impl->lumRead[i], nullptr);
        if (impl->lumReadMem[i]) vkFreeMemory(impl->device, impl->lumReadMem[i], nullptr);
    }
    if (impl->skyLayout) vkDestroyPipelineLayout(impl->device, impl->skyLayout, nullptr);
    if (impl->skyPool) vkDestroyDescriptorPool(impl->device, impl->skyPool, nullptr);
    if (impl->skySetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->skySetLayout, nullptr);
    if (impl->skyViewView) vkDestroyImageView(impl->device, impl->skyViewView, nullptr);
    if (impl->skyViewImage) vkDestroyImage(impl->device, impl->skyViewImage, nullptr);
    if (impl->skyViewMemory) vkFreeMemory(impl->device, impl->skyViewMemory, nullptr);
    if (impl->binLayout) vkDestroyPipelineLayout(impl->device, impl->binLayout, nullptr);
    if (impl->binPool) vkDestroyDescriptorPool(impl->device, impl->binPool, nullptr);
    if (impl->binSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->binSetLayout, nullptr);
    if (impl->descriptorPool) vkDestroyDescriptorPool(impl->device, impl->descriptorPool, nullptr);
    if (impl->descriptorSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->descriptorSetLayout, nullptr);
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (impl->globalsMemory[i]) vkUnmapMemory(impl->device, impl->globalsMemory[i]);
        if (impl->globalsBuffers[i]) vkDestroyBuffer(impl->device, impl->globalsBuffers[i], nullptr);
        if (impl->globalsMemory[i]) vkFreeMemory(impl->device, impl->globalsMemory[i], nullptr);
        for (int k = 0; k < 3; ++k) {
            if (impl->clusterMem[k][i]) vkUnmapMemory(impl->device, impl->clusterMem[k][i]);
            if (impl->clusterBuf[k][i]) vkDestroyBuffer(impl->device, impl->clusterBuf[k][i], nullptr);
            if (impl->clusterMem[k][i]) vkFreeMemory(impl->device, impl->clusterMem[k][i], nullptr);
        }
        for (int k = 0; k < 2; ++k) {
            if (impl->binBuf[k][i]) vkDestroyBuffer(impl->device, impl->binBuf[k][i], nullptr);
            if (impl->binMem[k][i]) vkFreeMemory(impl->device, impl->binMem[k][i], nullptr);
            if (impl->checkMem[k][i]) vkUnmapMemory(impl->device, impl->checkMem[k][i]);
            if (impl->checkBuf[k][i]) vkDestroyBuffer(impl->device, impl->checkBuf[k][i], nullptr);
            if (impl->checkMem[k][i]) vkFreeMemory(impl->device, impl->checkMem[k][i], nullptr);
        }
    }
    impl->meshPipeline = VK_NULL_HANDLE;
    impl->meshPipelineCulled = VK_NULL_HANDLE;
    impl->pipelineLayout = VK_NULL_HANDLE;
    impl->descriptorPool = VK_NULL_HANDLE;
    impl->descriptorSetLayout = VK_NULL_HANDLE;

    for (VkSemaphore s : impl->renderFinished) if (s) vkDestroySemaphore(impl->device, s, nullptr);
    impl->renderFinished.clear();
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (impl->imageAvailable[i]) vkDestroySemaphore(impl->device, impl->imageAvailable[i], nullptr);
        if (impl->inFlightFences[i]) vkDestroyFence(impl->device, impl->inFlightFences[i], nullptr);
        if (impl->gpuTimePool[i]) vkDestroyQueryPool(impl->device, impl->gpuTimePool[i], nullptr);
        impl->gpuTimePool[i] = VK_NULL_HANDLE;
        impl->imageAvailable[i] = VK_NULL_HANDLE;
        impl->inFlightFences[i] = VK_NULL_HANDLE;
    }

    impl->cleanupSwapchain();

    // SSR resources (size-independent; target/framebuffer go via cleanupSwapchain).
    if (impl->ssrPipeline) vkDestroyPipeline(impl->device, impl->ssrPipeline, nullptr);
    if (impl->ssrPipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->ssrPipelineLayout, nullptr);
    if (impl->ssrPool) vkDestroyDescriptorPool(impl->device, impl->ssrPool, nullptr);
    if (impl->ssrSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->ssrSetLayout, nullptr);
    if (impl->ssrRenderPass) vkDestroyRenderPass(impl->device, impl->ssrRenderPass, nullptr);
    impl->ssrPipeline = VK_NULL_HANDLE;
    impl->ssrPipelineLayout = VK_NULL_HANDLE;
    impl->ssrPool = VK_NULL_HANDLE;
    impl->ssrSetLayout = VK_NULL_HANDLE;
    impl->ssrRenderPass = VK_NULL_HANDLE;

    // DOF resources (size-independent; target/framebuffer go via cleanupSwapchain).
    if (impl->dofPipeline) vkDestroyPipeline(impl->device, impl->dofPipeline, nullptr);
    if (impl->dofPipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->dofPipelineLayout, nullptr);
    if (impl->dofPool) vkDestroyDescriptorPool(impl->device, impl->dofPool, nullptr);
    if (impl->dofSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->dofSetLayout, nullptr);
    if (impl->dofRenderPass) vkDestroyRenderPass(impl->device, impl->dofRenderPass, nullptr);
    impl->dofPipeline = VK_NULL_HANDLE;
    impl->dofPipelineLayout = VK_NULL_HANDLE;
    impl->dofPool = VK_NULL_HANDLE;
    impl->dofSetLayout = VK_NULL_HANDLE;
    impl->dofRenderPass = VK_NULL_HANDLE;

    // The ambient occlusion's resources (size-independent; targets/framebuffer go via cleanupSwapchain).
    if (impl->gtaoPipeline) vkDestroyPipeline(impl->device, impl->gtaoPipeline, nullptr);
    if (impl->gtaoPipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->gtaoPipelineLayout, nullptr);
    if (impl->aoBlurPipeline) vkDestroyPipeline(impl->device, impl->aoBlurPipeline, nullptr);
    if (impl->aoBlurPipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->aoBlurPipelineLayout, nullptr);
    if (impl->aoPool) vkDestroyDescriptorPool(impl->device, impl->aoPool, nullptr);
    if (impl->gbufferSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->gbufferSetLayout, nullptr);
    if (impl->aoBlurSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->aoBlurSetLayout, nullptr);
    if (impl->gbufferSampler) vkDestroySampler(impl->device, impl->gbufferSampler, nullptr);
    if (impl->aoRenderPass) vkDestroyRenderPass(impl->device, impl->aoRenderPass, nullptr);
    impl->gtaoPipeline = VK_NULL_HANDLE;
    impl->gtaoPipelineLayout = VK_NULL_HANDLE;
    impl->aoBlurPipeline = VK_NULL_HANDLE;
    impl->aoBlurPipelineLayout = VK_NULL_HANDLE;
    impl->aoPool = VK_NULL_HANDLE;
    impl->gbufferSetLayout = VK_NULL_HANDLE;
    impl->aoBlurSetLayout = VK_NULL_HANDLE;
    impl->gbufferSampler = VK_NULL_HANDLE;
    impl->aoRenderPass = VK_NULL_HANDLE;

    // The temporal resolve's (ADR-0661; its histories went with the swapchain).
    if (impl->taaPipeline) vkDestroyPipeline(impl->device, impl->taaPipeline, nullptr);
    if (impl->taaPipelineLayout) vkDestroyPipelineLayout(impl->device, impl->taaPipelineLayout, nullptr);
    if (impl->taaPool) vkDestroyDescriptorPool(impl->device, impl->taaPool, nullptr);
    if (impl->taaSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->taaSetLayout, nullptr);
    if (impl->taaRenderPass) vkDestroyRenderPass(impl->device, impl->taaRenderPass, nullptr);
    impl->taaPipeline = VK_NULL_HANDLE;
    impl->taaPipelineLayout = VK_NULL_HANDLE;
    impl->taaPool = VK_NULL_HANDLE;
    impl->taaSetLayout = VK_NULL_HANDLE;
    impl->taaRenderPass = VK_NULL_HANDLE;
    if (impl->overlayRenderPass) vkDestroyRenderPass(impl->device, impl->overlayRenderPass, nullptr);
    impl->overlayRenderPass = VK_NULL_HANDLE;

    // Volumetric-cloud resources (size-independent parts).
    if (impl->cloudMarchPipeline) vkDestroyPipeline(impl->device, impl->cloudMarchPipeline, nullptr);
    if (impl->cloudResolvePipeline) vkDestroyPipeline(impl->device, impl->cloudResolvePipeline, nullptr);
    if (impl->cloudMarchPipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->cloudMarchPipelineLayout, nullptr);
    if (impl->cloudCompositePipeline)
        vkDestroyPipeline(impl->device, impl->cloudCompositePipeline, nullptr);
    if (impl->cloudCompositePipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->cloudCompositePipelineLayout, nullptr);
    if (impl->cloudPool) vkDestroyDescriptorPool(impl->device, impl->cloudPool, nullptr);
    if (impl->cloudMarchSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->cloudMarchSetLayout, nullptr);
    if (impl->cloudCompositeSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->cloudCompositeSetLayout, nullptr);
    if (impl->cloudRenderPass) vkDestroyRenderPass(impl->device, impl->cloudRenderPass, nullptr);
    if (impl->cloudMarchRenderPass) vkDestroyRenderPass(impl->device, impl->cloudMarchRenderPass, nullptr);
    impl->cloudMarchRenderPass = VK_NULL_HANDLE;
    if (impl->cloudCompositeRenderPass)
        vkDestroyRenderPass(impl->device, impl->cloudCompositeRenderPass, nullptr);
    if (impl->cloudBaseView) vkDestroyImageView(impl->device, impl->cloudBaseView, nullptr);
    if (impl->cloudBaseImage) vkDestroyImage(impl->device, impl->cloudBaseImage, nullptr);
    if (impl->cloudBaseMemory) vkFreeMemory(impl->device, impl->cloudBaseMemory, nullptr);
    if (impl->cloudDetailView) vkDestroyImageView(impl->device, impl->cloudDetailView, nullptr);
    if (impl->cloudDetailImage) vkDestroyImage(impl->device, impl->cloudDetailImage, nullptr);
    if (impl->cloudDetailMemory) vkFreeMemory(impl->device, impl->cloudDetailMemory, nullptr);
    impl->destroyTexture(impl->cloudWeatherTex);
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (impl->occBuffers[i]) vkDestroyBuffer(impl->device, impl->occBuffers[i], nullptr);
        if (impl->occMemory[i]) vkFreeMemory(impl->device, impl->occMemory[i], nullptr);
        impl->occBuffers[i] = VK_NULL_HANDLE;
        impl->occMemory[i] = VK_NULL_HANDLE;
        impl->occMapped[i] = nullptr;
    }
    if (impl->occPipeline) vkDestroyPipeline(impl->device, impl->occPipeline, nullptr);
    if (impl->occPipelineLayout) vkDestroyPipelineLayout(impl->device, impl->occPipelineLayout, nullptr);
    if (impl->occPool) vkDestroyDescriptorPool(impl->device, impl->occPool, nullptr);
    if (impl->occSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->occSetLayout, nullptr);
    impl->occPipeline = VK_NULL_HANDLE;
    impl->occPipelineLayout = VK_NULL_HANDLE;
    impl->occPool = VK_NULL_HANDLE;
    impl->occSetLayout = VK_NULL_HANDLE;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (impl->cloudUboBuffers[i]) vkDestroyBuffer(impl->device, impl->cloudUboBuffers[i], nullptr);
        if (impl->cloudUboMemory[i]) vkFreeMemory(impl->device, impl->cloudUboMemory[i], nullptr);
        impl->cloudUboBuffers[i] = VK_NULL_HANDLE;
        impl->cloudUboMemory[i] = VK_NULL_HANDLE;
        impl->cloudUboMapped[i] = nullptr;
    }
    impl->cloudMarchPipeline = VK_NULL_HANDLE;
    impl->cloudMarchPipelineLayout = VK_NULL_HANDLE;
    impl->cloudCompositePipeline = VK_NULL_HANDLE;
    impl->cloudCompositePipelineLayout = VK_NULL_HANDLE;
    impl->cloudPool = VK_NULL_HANDLE;
    impl->cloudMarchSetLayout = VK_NULL_HANDLE;
    impl->cloudCompositeSetLayout = VK_NULL_HANDLE;
    impl->cloudRenderPass = VK_NULL_HANDLE;
    impl->cloudCompositeRenderPass = VK_NULL_HANDLE;
    impl->cloudBaseView = VK_NULL_HANDLE;
    impl->cloudBaseImage = VK_NULL_HANDLE;
    impl->cloudBaseMemory = VK_NULL_HANDLE;
    impl->cloudDetailView = VK_NULL_HANDLE;
    impl->cloudDetailImage = VK_NULL_HANDLE;
    impl->cloudDetailMemory = VK_NULL_HANDLE;

    // Bloom resources (size-independent; the targets/framebuffers go via cleanupSwapchain).
    if (impl->bloomPipeline) vkDestroyPipeline(impl->device, impl->bloomPipeline, nullptr);
    if (impl->bloomPipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->bloomPipelineLayout, nullptr);
    if (impl->bloomPool) vkDestroyDescriptorPool(impl->device, impl->bloomPool, nullptr);
    if (impl->bloomSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->bloomSetLayout, nullptr);
    if (impl->bloomSampler) vkDestroySampler(impl->device, impl->bloomSampler, nullptr);
    if (impl->bloomRenderPass) vkDestroyRenderPass(impl->device, impl->bloomRenderPass, nullptr);
    impl->bloomPipeline = VK_NULL_HANDLE;
    impl->bloomPipelineLayout = VK_NULL_HANDLE;
    impl->bloomPool = VK_NULL_HANDLE;
    impl->bloomSetLayout = VK_NULL_HANDLE;
    impl->bloomSampler = VK_NULL_HANDLE;
    impl->bloomRenderPass = VK_NULL_HANDLE;

    // Game UI layer.
    if (impl->uiPipeline) vkDestroyPipeline(impl->device, impl->uiPipeline, nullptr);
    if (impl->uiPipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->uiPipelineLayout, nullptr);
    for (VkDescriptorPool& p : impl->uiPools)
        if (p) { vkDestroyDescriptorPool(impl->device, p, nullptr); p = VK_NULL_HANDLE; }
    if (impl->uiSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->uiSetLayout, nullptr);
    if (impl->uiSampler) vkDestroySampler(impl->device, impl->uiSampler, nullptr);
    impl->uiPipeline = VK_NULL_HANDLE;
    impl->uiPipelineLayout = VK_NULL_HANDLE;
    impl->uiSetLayout = VK_NULL_HANDLE;
    impl->uiSampler = VK_NULL_HANDLE;

    // Composite (tonemap) resources.
    if (impl->compositePipeline) vkDestroyPipeline(impl->device, impl->compositePipeline, nullptr);
    if (impl->compositePipelineLayout)
        vkDestroyPipelineLayout(impl->device, impl->compositePipelineLayout, nullptr);
    if (impl->compositePool) vkDestroyDescriptorPool(impl->device, impl->compositePool, nullptr);
    if (impl->compositeSetLayout)
        vkDestroyDescriptorSetLayout(impl->device, impl->compositeSetLayout, nullptr);
    if (impl->compositeSampler) vkDestroySampler(impl->device, impl->compositeSampler, nullptr);
    if (impl->compositeRenderPass)
        vkDestroyRenderPass(impl->device, impl->compositeRenderPass, nullptr);
    impl->compositePipeline = VK_NULL_HANDLE;
    impl->compositePipelineLayout = VK_NULL_HANDLE;
    impl->compositePool = VK_NULL_HANDLE;
    impl->compositeSetLayout = VK_NULL_HANDLE;
    impl->compositeSampler = VK_NULL_HANDLE;
    impl->compositeRenderPass = VK_NULL_HANDLE;

    if (impl->commandPool) vkDestroyCommandPool(impl->device, impl->commandPool, nullptr);
    if (impl->renderPass) vkDestroyRenderPass(impl->device, impl->renderPass, nullptr);
    if (impl->prepassRenderPass) vkDestroyRenderPass(impl->device, impl->prepassRenderPass, nullptr);
    impl->commandPool = VK_NULL_HANDLE;
    impl->renderPass = VK_NULL_HANDLE;
    impl->prepassRenderPass = VK_NULL_HANDLE;

    impl->destroyInstanceBuffers();
    if (impl->motionDummy) vmaDestroyBuffer(impl->allocator, impl->motionDummy, impl->motionDummyAlloc);
    impl->motionDummy = VK_NULL_HANDLE;
    impl->destroyCrowd();
    impl->destroyRainCover();
    impl->destroyUploads();
    impl->rt.shutdown();
    for (int f = 0; f < MAX_FRAMES_IN_FLIGHT; ++f)
        if (impl->rtRowBuf[f]) { vmaDestroyBuffer(impl->allocator, impl->rtRowBuf[f], impl->rtRowAlloc[f]); impl->rtRowBuf[f] = VK_NULL_HANDLE; }
    if (impl->rtPipe) vkDestroyPipeline(impl->device, impl->rtPipe, nullptr);
    if (impl->rtDenoisePipe) vkDestroyPipeline(impl->device, impl->rtDenoisePipe, nullptr);
    if (impl->rtApplyPipe) vkDestroyPipeline(impl->device, impl->rtApplyPipe, nullptr);
    impl->rtDenoisePipe = VK_NULL_HANDLE; impl->rtApplyPipe = VK_NULL_HANDLE;
    if (impl->rtLayout) vkDestroyPipelineLayout(impl->device, impl->rtLayout, nullptr);
    if (impl->rtPool) vkDestroyDescriptorPool(impl->device, impl->rtPool, nullptr);
    if (impl->rtSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->rtSetLayout, nullptr);
    impl->rtPipe = VK_NULL_HANDLE; impl->rtLayout = VK_NULL_HANDLE; impl->rtPool = VK_NULL_HANDLE; impl->rtSetLayout = VK_NULL_HANDLE;
    // the light probes (ADR-0627)
    impl->destroyGiResources();
    if (impl->giPipe) vkDestroyPipeline(impl->device, impl->giPipe, nullptr);
    if (impl->giLayout) vkDestroyPipelineLayout(impl->device, impl->giLayout, nullptr);
    if (impl->giPool) vkDestroyDescriptorPool(impl->device, impl->giPool, nullptr);
    if (impl->giSetLayout) vkDestroyDescriptorSetLayout(impl->device, impl->giSetLayout, nullptr);
    for (VkQueryPool& q : impl->giTimePool) if (q) { vkDestroyQueryPool(impl->device, q, nullptr); q = VK_NULL_HANDLE; }
    impl->giPipe = VK_NULL_HANDLE; impl->giLayout = VK_NULL_HANDLE; impl->giPool = VK_NULL_HANDLE; impl->giSetLayout = VK_NULL_HANDLE;
#ifdef RT_HAVE_DLSS
    impl->dlss.shutdown();   // (NGX before its device: ADR-0665)
#endif
    if (impl->allocator) { vmaDestroyAllocator(impl->allocator); impl->allocator = nullptr; }
    vkDestroyDevice(impl->device, nullptr);
    impl->device = VK_NULL_HANDLE;

    if (impl->debugMessenger) {
        auto destroy = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
            vkGetInstanceProcAddr(impl->instance, "vkDestroyDebugUtilsMessengerEXT"));
        if (destroy) destroy(impl->instance, impl->debugMessenger, nullptr);
        impl->debugMessenger = VK_NULL_HANDLE;
    }
    if (impl->surface) vkDestroySurfaceKHR(impl->instance, impl->surface, nullptr);
    if (impl->instance) vkDestroyInstance(impl->instance, nullptr);
    impl->surface = VK_NULL_HANDLE;
    impl->instance = VK_NULL_HANDLE;
    impl->initialized = false;
}

void VulkanRenderer::resize(int width, int height) {
    impl->width = width;
    impl->height = height;
    impl->framebufferResized = true;
}

namespace {
// The mesh's vertices in the layout it fits, as bytes (ADR-0096). Reads only the mesh, so it
// runs on any thread: prepareMesh calls it from a residency worker, uploadMesh in place.
// RT_VERTEX_FULL=1 keeps every mesh full, for A/B comparisons.
VertexFit packVertices(const RenderMesh& mesh, std::vector<uint8_t>& out) {
    static const bool forceFull = std::getenv("RT_VERTEX_FULL") != nullptr;
    const VertexFit fit = forceFull ? VertexFit::FullHdrColor : vertexFitFor(mesh);
    const std::size_t n = mesh.vertices.size();
    if (fit == VertexFit::Packed) {
        out.resize(n * sizeof(GpuVertexPacked));
        auto* gv = reinterpret_cast<GpuVertexPacked*>(out.data());
        using engine::unorm8;
        for (std::size_t i = 0; i < n; ++i) {
            const Vertex& v = mesh.vertices[i];
            GpuVertexPacked& g = gv[i];
            g.position[0] = static_cast<float>(v.position.x);
            g.position[1] = static_cast<float>(v.position.y);
            g.position[2] = static_cast<float>(v.position.z);
            octEncode(v.normal.x, v.normal.y, v.normal.z, g.normal);
            octEncode(v.tangent.x, v.tangent.y, v.tangent.z, g.tangent);
            g.texcoord[0] = v.u;
            g.texcoord[1] = v.v;
            g.color[0] = unorm8(v.color.x);
            g.color[1] = unorm8(v.color.y);
            g.color[2] = unorm8(v.color.z);
            g.color[3] = 255;
        }
    } else {
        out.resize(n * sizeof(GpuVertex));
        auto* gv = reinterpret_cast<GpuVertex*>(out.data());
        for (std::size_t i = 0; i < n; ++i) {
            const Vertex& v = mesh.vertices[i];
            GpuVertex& g = gv[i];
            g.position[0] = static_cast<float>(v.position.x);
            g.position[1] = static_cast<float>(v.position.y);
            g.position[2] = static_cast<float>(v.position.z);
            g.normal[0] = static_cast<float>(v.normal.x);
            g.normal[1] = static_cast<float>(v.normal.y);
            g.normal[2] = static_cast<float>(v.normal.z);
            g.tangent[0] = static_cast<float>(v.tangent.x);
            g.tangent[1] = static_cast<float>(v.tangent.y);
            g.tangent[2] = static_cast<float>(v.tangent.z);
            g.texcoord[0] = v.u;
            g.texcoord[1] = v.v;
            g.color[0] = static_cast<float>(v.color.x);
            g.color[1] = static_cast<float>(v.color.y);
            g.color[2] = static_cast<float>(v.color.z);
        }
    }
    return fit;
}
}  // namespace

MeshHandle VulkanRenderer::Impl::uploadMeshBytes(const BoundingSphere& bounds, const std::vector<uint8_t>& vertexBytes,
                                                 const uint32_t* indices, std::size_t indexCount, VertexFit fit,
                                                 std::size_t vertexCount) {
    GpuMesh record;
    record.bounds = bounds;
    record.indexCount = static_cast<uint32_t>(indexCount);
    if (device && !vertexBytes.empty() && indexCount > 0) {
        record.packed = fit == VertexFit::Packed;
        record.fit = static_cast<uint8_t>(fit);
        record.vertexCount = vertexCount;
        const VkDeviceSize vsize = vertexBytes.size();
        const VkDeviceSize isize = indexCount * sizeof(uint32_t);
        // Suballocated by VMA; the data goes through the upload queue and is on the
        // device by the next frame (ADR-0094).
        // with ray queries, a bottom-level build reads the mesh where it lies (ADR-0376)
        const VkBufferUsageFlags rtRead = rayQuery ? VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
                                          VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT : 0;
        // (TRANSFER_SRC: the scene capture reads a mesh back, ADR-0656)
        bool ok = createGpuBuffer(vsize, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT | rtRead,
                                  record.vertexBuffer, record.vertexAlloc) &&
                  createGpuBuffer(isize, VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT | rtRead,
                                  record.indexBuffer, record.indexAlloc);
        if (!ok) {
            LOG_ERROR("[vulkan] uploadMesh buffer creation failed");
            destroyMesh(record);
            record.indexCount = 0;
        } else {
            uploadToBuffer(vertexBytes.data(), vsize, record.vertexBuffer);
            uploadToBuffer(indices, isize, record.indexBuffer);
            VmaAllocationInfo vi{}, ii{};
            vmaGetAllocationInfo(allocator, record.vertexAlloc, &vi);
            vmaGetAllocationInfo(allocator, record.indexAlloc, &ii);
            record.allocated = vi.size + ii.size;
            record.data = vsize + isize;
            meshAllocs += 2;
            meshBytes += record.allocated;
            meshDataBytes += vsize + isize;
            record.vertexData = vsize;
            ++meshesByFit[record.fit];
            vertexBytesByFit[record.fit] += vsize;
            if (record.packed) vertexBytesSaved += record.vertexCount * (sizeof(GpuVertex) - sizeof(GpuVertexPacked));
        }
    }
    return meshes.insert(record);
}

MeshHandle VulkanRenderer::uploadMesh(const RenderMesh& mesh) {
    std::vector<uint8_t> bytes;
    VertexFit fit = VertexFit::Packed;
    if (!mesh.vertices.empty() && !mesh.indices.empty()) fit = packVertices(mesh, bytes);
    return impl->uploadMeshBytes(computeBoundingSphere(mesh.vertices.data(), mesh.vertices.size()), bytes,
                                 mesh.indices.data(), mesh.indices.size(), fit, mesh.vertices.size());
}

PreparedMesh VulkanRenderer::prepareMesh(RenderMesh&& mesh) const {
    PreparedMesh p;
    p.bounds = computeBoundingSphere(mesh.vertices.data(), mesh.vertices.size());
    p.vertexCount = mesh.vertices.size();
    p.indexCount = mesh.indices.size();
    if (!mesh.vertices.empty() && !mesh.indices.empty()) p.layout = static_cast<uint32_t>(packVertices(mesh, p.vertexBytes));
    p.indices = std::move(mesh.indices);
    return p;
}

MeshHandle VulkanRenderer::uploadPrepared(PreparedMesh&& p) {
    if (p.vertexBytes.empty() && !p.raw.vertices.empty()) return uploadMesh(p.raw);   // prepared elsewhere, raw
    return impl->uploadMeshBytes(p.bounds, p.vertexBytes, p.indices.data(), p.indices.size(),
                                 static_cast<VertexFit>(p.layout), p.vertexCount);
}

std::string VulkanRenderer::memoryReport() const {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "meshes %ld buffers %.0f MB (%.0f MB of data), textures %ld %.0f MB; uploads %ld copies %.0f MB in %ld batches",
                  impl->meshAllocs, impl->meshBytes / 1048576.0, impl->meshDataBytes / 1048576.0,
                  impl->texAllocs, impl->texBytes / 1048576.0, impl->up.copies, impl->up.bytes / 1048576.0, impl->up.flushes);
    std::string out = buf;
    std::snprintf(buf, sizeof(buf), "; vertices: %ld meshes standard %.0f MB, %ld full for a tint above 1 %.0f MB, %ld full for tangent data %.0f MB; %.0f MB saved",
                  impl->meshesByFit[0], impl->vertexBytesByFit[0] / 1048576.0, impl->meshesByFit[1], impl->vertexBytesByFit[1] / 1048576.0,
                  impl->meshesByFit[2], impl->vertexBytesByFit[2] / 1048576.0, impl->vertexBytesSaved / 1048576.0);
    out += buf;
    if (!impl->allocator) return out;
    // The heaps, as VMA sees them: its blocks (device allocations) and what is in them,
    // against the budget -- the driver's own figures with VK_EXT_memory_budget.
    VmaBudget budgets[VK_MAX_MEMORY_HEAPS];
    vmaGetHeapBudgets(impl->allocator, budgets);
    const VkPhysicalDeviceMemoryProperties* props = nullptr;
    vmaGetMemoryProperties(impl->allocator, &props);
    for (uint32_t h = 0; props && h < props->memoryHeapCount; ++h) {
        const VmaBudget& b = budgets[h];
        if (b.statistics.blockCount == 0 && b.usage == 0) continue;
        std::snprintf(buf, sizeof(buf), "; heap %u%s: %u blocks %.0f MB holding %u allocations %.0f MB, usage %.0f of budget %.0f MB%s",
                      h, (props->memoryHeaps[h].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) ? " (device)" : " (host)",
                      b.statistics.blockCount, b.statistics.blockBytes / 1048576.0, b.statistics.allocationCount,
                      b.statistics.allocationBytes / 1048576.0, b.usage / 1048576.0, b.budget / 1048576.0,
                      impl->memoryBudgetExt ? "" : " (estimated)");
        out += buf;
    }
    return out;
}

void VulkanRenderer::removeMesh(MeshHandle handle) {
    GpuMesh* m = impl->meshes.get(handle);
    if (!m) return;
    // Retired, not destroyed: the frames in flight may still draw it (collectRetired). Its ray structure too.
    impl->retiredMeshes.push_back({*m, impl->frameCounter});
    const uint64_t rtKey = (static_cast<uint64_t>(handle.generation) << 32) | handle.index;
    impl->rt.forget(rtKey, impl->frameCounter);
    // (its rows keep their custom indices: the instance leaves the list, its row stays unread until the next hand-over)
    impl->rtInstances.erase(std::remove_if(impl->rtInstances.begin(), impl->rtInstances.end(),
                                           [&](const RtScene::Instance& in) { return in.key == rtKey; }), impl->rtInstances.end());
    {   // ...and from the kept static half, its rows and distances in step
        std::size_t k = 0;
        for (std::size_t i = 0; i < impl->rtStatic.size(); ++i) {
            if (impl->rtStatic[i].key == rtKey) continue;
            impl->rtStatic[k] = impl->rtStatic[i];
            impl->rtStaticRows[k] = impl->rtStaticRows[i];
            impl->rtStaticDist[k] = impl->rtStaticDist[i];
            ++k;
        }
        impl->rtStatic.resize(k);
        impl->rtStaticRows.resize(k);
        impl->rtStaticDist.resize(k);
    }
    impl->meshes.erase(handle);
}

BoundingSphere VulkanRenderer::getMeshBounds(MeshHandle handle) const {
    const GpuMesh* m = impl->meshes.get(handle);
    return m ? m->bounds : BoundingSphere{};
}

TextureHandle VulkanRenderer::uploadTexture(int width, int height, int channels,
                                            const uint8_t* data) {
    GpuTexture tex;
    if (impl->device && data && width > 0 && height > 0 && channels == 2) {
        // two channels stay two (a normal's x and z: the terrain normal map, ADR-0205): half the memory of RGBA
        if (!impl->createImageRGBA8(data, static_cast<uint32_t>(width), static_cast<uint32_t>(height), tex,
                                    VK_FORMAT_R8G8_UNORM, 2)) {
            LOG_ERROR("[vulkan] uploadTexture (RG8) failed");
            tex = GpuTexture{};
        }
    } else if (impl->device && data && width > 0 && height > 0) {
        // Expand to RGBA8 (the engine hands us 1..4 channels; the GPU image is
        // always 4-channel to match the Metal backend's upload path).
        std::vector<uint8_t> rgba(static_cast<size_t>(width) * height * 4, 255);
        for (size_t p = 0; p < static_cast<size_t>(width) * height; ++p) {
            for (int c = 0; c < 4; ++c) {
                rgba[p * 4 + c] = (c < channels) ? data[p * channels + c]
                                                 : (c == 3 ? 255 : 0);
            }
        }
        if (!impl->createImageRGBA8(rgba.data(), static_cast<uint32_t>(width),
                                    static_cast<uint32_t>(height), tex)) {
            LOG_ERROR("[vulkan] uploadTexture failed");
            tex = GpuTexture{};
        }
    }
    return impl->textures.insert(tex);
}

void VulkanRenderer::submitUi(const std::vector<UiQuad>& quads) {
    impl->uiQuads.insert(impl->uiQuads.end(), quads.begin(), quads.end());   // every system's, in order
}

TextureHandle VulkanRenderer::uploadTextureHDR(int width, int height, int channels,
                                               const float* data) {
    // RGBA16F equirectangular env map, single mip (roughness blur is approximated
    // in the shader by blending toward the N-direction sample; a real GGX-
    // prefiltered mip chain is a later refinement).
    GpuTexture tex;
    if (impl->device && data && width > 0 && height > 0) {
        uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height);
        std::vector<uint16_t> half(static_cast<size_t>(w) * h * 4);
        for (size_t p = 0; p < static_cast<size_t>(w) * h; ++p)
            for (int c = 0; c < 4; ++c) {
                float v = (c < channels) ? data[p * channels + c] : (c == 3 ? 1.0f : 0.0f);
                half[p * 4 + c] = floatToHalf(v);
            }
        VkDeviceSize size = half.size() * sizeof(uint16_t);
        VkBuffer staging = VK_NULL_HANDLE;
        VkDeviceSize stagingOffset = 0;
        if (impl->stage(half.data(), size, staging, stagingOffset)) {

            VkImageCreateInfo image{};
            image.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
            image.imageType = VK_IMAGE_TYPE_2D;
            image.extent = {w, h, 1};
            image.mipLevels = 1;
            image.arrayLayers = 1;
            image.format = kHdrFormat;
            image.tiling = VK_IMAGE_TILING_OPTIMAL;
            image.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            image.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
            image.samples = VK_SAMPLE_COUNT_1_BIT;
            image.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
            if (impl->createGpuImage(image, tex.image, tex.alloc)) {
                VmaAllocationInfo ai{};
                vmaGetAllocationInfo(impl->allocator, tex.alloc, &ai);
                tex.allocated = ai.size;
                ++impl->texAllocs;
                impl->texBytes += ai.size;
                VkCommandBuffer cmd = impl->uploadCmd();
                impl->transitionImageLayout(cmd, tex.image, VK_IMAGE_LAYOUT_UNDEFINED,
                                            VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
                VkBufferImageCopy region{};
                region.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
                region.imageSubresource.layerCount = 1;
                region.imageExtent = {w, h, 1};
                region.bufferOffset = stagingOffset;
                vkCmdCopyBufferToImage(cmd, staging, tex.image,
                                       VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
                impl->transitionImageLayout(cmd, tex.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                            VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
                ++impl->up.copies;

                VkImageViewCreateInfo view{};
                view.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
                view.image = tex.image;
                view.viewType = VK_IMAGE_VIEW_TYPE_2D;
                view.format = kHdrFormat;
                view.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
                view.subresourceRange.levelCount = 1;
                view.subresourceRange.layerCount = 1;
                vkCreateImageView(impl->device, &view, nullptr, &tex.view);
            }
        }
        if (!tex.view) { impl->destroyTexture(tex); LOG_ERROR("[vulkan] uploadTextureHDR failed"); }
    }
    return impl->textures.insert(tex);
}

void VulkanRenderer::setEnvironmentMap(TextureHandle equirect) {
    GpuTexture* t = impl->textures.get(equirect);
    if (impl->device) vkDeviceWaitIdle(impl->device);   // descriptor in-use safety
    if (t && t->view) {
        impl->envView = t->view;
        impl->envBound = true;
    } else {
        impl->envView = impl->defaultTexture.view;   // restore procedural sky
        impl->envBound = false;
    }
    impl->updateGlobalEnvDescriptor();
}

// THE REFLECTION PROBES (ADR-0373): slot i is probes[i]; one that moved (or is new) is unlit until its six faces are
// captured again
bool VulkanRenderer::supportsRayQuery() const { return impl->rayQuery; }

// THE NEAR SCENE FOR RAYS (ADR-0376): the engine's near instances, their meshes' buffers resolved now (a mesh removed
// before the frame records is simply not there). The budget is set at the first call, from what is free then.
bool VulkanRenderer::Impl::resolveRay(const Renderer::RayInstance& r, RtScene::Instance& in, RtInstGpu& row) {
    GpuMesh* m = meshes.get(r.mesh);
    if (!m || m->indexCount == 0) return false;
    in = RtScene::Instance{};
    in.key = (static_cast<uint64_t>(r.mesh.generation) << 32) | r.mesh.index;
    in.vertexBuffer = m->vertexBuffer;
    in.indexBuffer = m->indexBuffer;
    in.vertexCount = static_cast<uint32_t>(m->vertexCount);
    in.indexCount = m->indexCount;
    in.stride = m->packed ? 32u : 56u;
    Renderer::rayTransformRows(r.transform, in.transform);   // (the top three rows: the bottom one is data)
    row = RtInstGpu{};
    const RenderMaterial& mat = r.material;
    row.albedoRough[0] = static_cast<float>(mat.albedo.x); row.albedoRough[1] = static_cast<float>(mat.albedo.y);
    row.albedoRough[2] = static_cast<float>(mat.albedo.z); row.albedoRough[3] = mat.roughness;
    row.emissionMetal[0] = static_cast<float>(mat.emission.x); row.emissionMetal[1] = static_cast<float>(mat.emission.y);
    row.emissionMetal[2] = static_cast<float>(mat.emission.z); row.emissionMetal[3] = mat.metallic;
    VkBufferDeviceAddressInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO;
    ai.buffer = m->vertexBuffer;
    row.vertices = vkGetBufferDeviceAddress(device, &ai);
    ai.buffer = m->indexBuffer;
    row.indices = vkGetBufferDeviceAddress(device, &ai);
    row.strideWords = m->packed ? 8u : 14u;
    row.packed = m->packed ? 1u : 0u;
    row.flags = mat.flags;
    // (glass: its own mask bit, and its opacity in the row's last word -- what a probe's ray takes through it, ADR-0648)
    const bool glass = mat.opacity < 0.999f;
    in.mask = glass ? RtScene::kGlass : (mat.flags & RenderMaterial::FLAG_ALPHA_TEST) ? RtScene::kCutout : RtScene::kSolid;
    in.frontOnly = (mat.flags & RenderMaterial::FLAG_FRONT_ONLY) != 0;
    const float opacity = std::clamp(mat.opacity, 0.0f, 1.0f);
    std::memcpy(&row.pad, &opacity, sizeof(float));
    return true;
}

void VulkanRenderer::setRayScene(const RayNear& staticNearestFirst, uint64_t staticRevision, const RayNear& moversNearestFirst,
                                 float memoryShare, const float rules[7]) {
    if (!impl->rayQuery) return;
    if (!impl->rt.ready()) {
        VkDeviceSize freeBytes = 0;
        VmaBudget budgets[VK_MAX_MEMORY_HEAPS];
        vmaGetHeapBudgets(impl->allocator, budgets);
        const VkPhysicalDeviceMemoryProperties* props = nullptr;
        vmaGetMemoryProperties(impl->allocator, &props);
        for (uint32_t h = 0; props && h < props->memoryHeapCount; ++h)
            if ((props->memoryHeaps[h].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) && budgets[h].budget > budgets[h].usage)
                freeBytes = std::max<VkDeviceSize>(freeBytes, budgets[h].budget - budgets[h].usage);
        // a share of what is free, and never more than 1.5 GB whatever the card
        const VkDeviceSize budget = std::min<VkDeviceSize>(static_cast<VkDeviceSize>(static_cast<double>(freeBytes) *
                                                                std::clamp(memoryShare, 0.0f, 0.5f)), VkDeviceSize(1536) << 20);
        if (!impl->rt.init(impl->device, impl->allocator, impl->physicalDevice, budget)) {
            LOG_WARN << "[rt] the acceleration-structure entry points are missing: no ray-traced reflections";
            impl->rayQuery = false;
            return;
        }
        LOG_INFO << "[rt] near scene: budget " << budget / 1048576.0 << " MB (" << memoryShare * 100.0f << "% of "
                 << freeBytes / 1048576.0 << " MB free)";
    }
    for (int k = 0; k < 3; ++k) impl->rtRules[k] = rules[k];
    impl->glassRules[0] = rules[3];
    impl->glassRules[1] = rules[4];
    impl->lampShadowCount = std::clamp(static_cast<int>(rules[5]), 0, 4);   // (the lamps' shadows, ADR-0667)
    impl->lampShadowShare = std::clamp(rules[6], 0.0f, 1.0f);
    // the static half again only when it was picked again; the movers every call
    const auto resolveAll = [&](const RayNear& from, std::vector<RtScene::Instance>& ins, std::vector<Impl::RtInstGpu>& rows,
                                std::vector<Real>& dist) {
        ins.clear();
        rows.clear();
        dist.clear();
        ins.reserve(from.size());
        rows.reserve(from.size());
        dist.reserve(from.size());
        for (const std::pair<Real, RayInstance>& r : from) {
            RtScene::Instance in;
            Impl::RtInstGpu row;
            if (!impl->resolveRay(r.second, in, row)) continue;
            ins.push_back(in);
            rows.push_back(row);
            dist.push_back(r.first);
        }
    };
    if (staticRevision != impl->rtStaticRevision) {
        impl->rtStaticRevision = staticRevision;
        resolveAll(staticNearestFirst, impl->rtStatic, impl->rtStaticRows, impl->rtStaticDist);
    }
    resolveAll(moversNearestFirst, impl->rtMovers, impl->rtMoverRows, impl->rtMoverDist);
    // ...merged nearest first (a static instance ahead of a mover at the same distance, as the engine merged them), each
    // instance's custom index its row's
    const std::size_t ns = impl->rtStatic.size(), nm = impl->rtMovers.size();
    impl->rtInstances.resize(ns + nm);
    impl->rtRows.resize(ns + nm);
    std::size_t a = 0, b = 0;
    for (std::size_t k = 0; k < ns + nm; ++k) {
        const bool fromStatic = b >= nm || (a < ns && !(impl->rtMoverDist[b] < impl->rtStaticDist[a]));
        if (fromStatic) {
            impl->rtInstances[k] = impl->rtStatic[a];
            impl->rtRows[k] = impl->rtStaticRows[a++];
        } else {
            impl->rtInstances[k] = impl->rtMovers[b];
            impl->rtRows[k] = impl->rtMoverRows[b++];
        }
        impl->rtInstances[k].custom = static_cast<uint32_t>(k);
    }
}

void VulkanRenderer::Impl::recordRayScene(VkCommandBuffer cmd) {
    // (the rays reflect only under the physical sky -- raysThisFrame -- so without it the structures are not built)
    // (...or for the light probes: ADR-0627)
    if (!rayQuery || !(rtReflectFrame || giSet.on || lampShadowsWanted()) || !rt.ready() || cpuGlobals.counts[2] != 2) {
        recordGi(cmd);   // (no near scene this frame: the probes' resources made ready, nothing gathered)
        return;
    }
    // (a mesh removed since the engine handed the list over has left it: removeMesh)
    const int tf = currentFrame;
    if (giTimePool[tf]) {
        if (giTimeWritten[tf]) {   // (this slot's last frame has finished: its fence was waited)
            uint64_t t[4] = {};
            if (vkGetQueryPoolResults(device, giTimePool[tf], 0, 3, sizeof(t), t, sizeof(uint64_t), VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) {
                giSceneMs += (t[1] - t[0]) * gpuTickNs * 1e-6;
                giUpdateMs += (t[2] - t[1]) * gpuTickNs * 1e-6;
                if (++giTimeFrames == 120) {
                    LOG_INFO << "[gi] ms per frame on the GPU: the near scene's build " << giSceneMs / 120 << ", the light probes' update "
                             << giUpdateMs / 120 << " (" << (giSet.on ? std::min(giSet.probesPerFrame, giProbes) : 0) << " probes of " << giProbes << ")";
                    giSceneMs = giUpdateMs = 0;
                    giTimeFrames = 0;
                }
            }
        }
        vkCmdResetQueryPool(cmd, giTimePool[tf], 0, 3);
        vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, giTimePool[tf], 0);
        giTimeWritten[tf] = true;
    }
    rt.record(cmd, currentFrame, frameCounter, rtInstances);
    if (giTimePool[tf]) vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, giTimePool[tf], 1);
    recordGi(cmd);
    if (giTimePool[tf]) vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, giTimePool[tf], 2);
    static const bool log = std::getenv("RT_DUMP_STATS") != nullptr;
    if (log && frameCounter >= rtLogged + 300) {
        rtLogged = frameCounter;
        const RtScene::Stats st = rt.stats();
        LOG_INFO << "[rt] near scene: " << st.instances << " instances in the top level (" << st.skipped << " left out), "
                 << st.structures << " bottom levels, " << st.builtThisFrame << " built this frame; " << st.bytes / 1048576.0
                 << " of " << st.budget / 1048576.0 << " MB (bottom levels " << st.bottomBytes / 1048576.0 << ", scratch "
                 << st.scratchBytes / 1048576.0 << ")";
    }
}

// THE GLASS PRE-PASS'S RENDER PASS (ADR-0649): the near panes into the glass G-buffer and the glass depth, cleared,
// tested against the scene's depth (read only: the scene pass left it so, and the rays sample it after)
bool VulkanRenderer::Impl::ensureGlassRenderPass() {
    if (glassRenderPass) return true;
    VkAttachmentDescription a[3]{};
    for (int k = 0; k < 2; ++k) {
        a[k].format = k == 0 ? VK_FORMAT_R8G8B8A8_UNORM : VK_FORMAT_R32_SFLOAT;
        a[k].samples = VK_SAMPLE_COUNT_1_BIT;
        a[k].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        a[k].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        a[k].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        a[k].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        a[k].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        a[k].finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    }
    a[2].format = kDepthFormat;
    a[2].samples = VK_SAMPLE_COUNT_1_BIT;
    a[2].loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    a[2].storeOp = VK_ATTACHMENT_STORE_OP_STORE;   // (kept as it is: read only here)
    a[2].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    a[2].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    a[2].initialLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
    a[2].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
    const VkAttachmentReference colorRefs[2] = {{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}, {1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}};
    const VkAttachmentReference depthRef{2, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
    VkSubpassDescription sub{};
    sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    sub.colorAttachmentCount = 2;
    sub.pColorAttachments = colorRefs;
    sub.pDepthStencilAttachment = &depthRef;
    VkSubpassDependency deps[2]{};
    // in: the scene pass's depth written before it is tested here; last frame's ray passes done reading the targets
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT |
                           VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[0].srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[0].dstAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    // out: the targets read by the rays' passes
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    VkRenderPassCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    info.attachmentCount = 3;
    info.pAttachments = a;
    info.subpassCount = 1;
    info.pSubpasses = &sub;
    info.dependencyCount = 2;
    info.pDependencies = deps;
    return vkCreateRenderPass(device, &info, nullptr, &glassRenderPass) == VK_SUCCESS;
}

// Is this a pane the glass pre-pass may draw: a see-through surface (not water, a sprite or the rain) whose bounds come
// within the glass rays' reach of the camera. (mesh.frag GLASS_GBUF keeps, of it, the viewer's own panes in reach.)
bool VulkanRenderer::Impl::nearGlass(const DrawItem& item) const {
    if (item.opacity >= 1.0f || item.crowd) return false;
    const uint32_t surface = item.push.surfaceFlags[0];
    if (surface == static_cast<uint32_t>(RenderMaterial::Surface::Water) || surface == static_cast<uint32_t>(RenderMaterial::Surface::River) ||
        (item.push.surfaceFlags[1] & (RenderMaterial::FLAG_OVERLAY | RenderMaterial::FLAG_SHADOW_ONLY | RenderMaterial::FLAG_ALPHA_FROM_MAP)) != 0u)
        return false;
    if (item.worldRadius < 0.0f) return true;
    const float dx = item.worldCenter[0] - cpuGlobals.cameraPosition[0], dy = item.worldCenter[1] - cpuGlobals.cameraPosition[1],
                dz = item.worldCenter[2] - cpuGlobals.cameraPosition[2];
    const float reach = glassRules[0] + item.worldRadius;
    return dx * dx + dy * dy + dz * dz <= reach * reach;
}

// THE REFLECTION RAYS' PASS (ADR-0376 step 3c): rt_reflect.comp, set 0 the frame's (dynamic offset 0), set 1 its own
// per frame in flight -- depth, normal, the screen-space target as storage, the near scene, the hit-shading rows
bool VulkanRenderer::Impl::ensureRtReflectPipeline() {
    if (rtPipe && rtDenoisePipe && rtApplyPipe) return true;
    if (rtPipeFailed) return false;
    rtPipeFailed = true;
    // set 1, shared by the three passes (each reads its own few): 0 depth, 1 normal, 2 the SSR target, 3 the near
    // scene, 4 the hit-shading rows, 5 the raw result, 6 the filtered one (written), 7 the filtered one (sampled), 8 the
    // scene's HDR target
    VkDescriptorSetLayoutBinding b[9]{};
    const VkDescriptorType types[9] = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                       VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR,
                                       VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
                                       VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                       VK_DESCRIPTOR_TYPE_STORAGE_IMAGE};
    for (int k = 0; k < 9; ++k) {
        b[k].binding = static_cast<uint32_t>(k);
        b[k].descriptorType = types[k];
        b[k].descriptorCount = 1;
        b[k].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = 9;
    li.pBindings = b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &rtSetLayout) != VK_SUCCESS) return false;
    // (three sets a frame in flight: the scene's G-buffer's, the window glass's -- ADR-0649 -- and the lamps' shadows',
    // ADR-0667)
    VkDescriptorPoolSize sz[4] = {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 3 * 3 * MAX_FRAMES_IN_FLIGHT},
                                  {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 3 * 4 * MAX_FRAMES_IN_FLIGHT},
                                  {VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 3 * MAX_FRAMES_IN_FLIGHT},
                                  {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3 * MAX_FRAMES_IN_FLIGHT}};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = 3 * MAX_FRAMES_IN_FLIGHT;
    pi.poolSizeCount = 4;
    pi.pPoolSizes = sz;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &rtPool) != VK_SUCCESS) return false;
    for (int f = 0; f < MAX_FRAMES_IN_FLIGHT; ++f) {
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = rtPool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &rtSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &rtSets[f]) != VK_SUCCESS) return false;
        if (vkAllocateDescriptorSets(device, &a, &rtGlassSets[f]) != VK_SUCCESS) return false;
        if (vkAllocateDescriptorSets(device, &a, &lampSets[f]) != VK_SUCCESS) return false;
    }
    const VkDescriptorSetLayout sls[2] = {descriptorSetLayout, rtSetLayout};
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 32};   // rules, mode
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 2;
    pl.pSetLayouts = sls;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &rtLayout) != VK_SUCCESS) return false;
    auto pipe = [&](const char* spv, VkPipeline& out) {
        VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/" + spv);
        if (!mod) return false;
        VkComputePipelineCreateInfo ci{};
        ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
        ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        ci.stage.module = mod;
        ci.stage.pName = "main";
        ci.layout = rtLayout;
        const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &out);
        vkDestroyShaderModule(device, mod, nullptr);
        return r == VK_SUCCESS;
    };
    if (!pipe("rt_reflect.comp.spv", rtPipe) || !pipe("rt_denoise.comp.spv", rtDenoisePipe) || !pipe("rt_apply.comp.spv", rtApplyPipe))
        return false;
    rtPipeFailed = false;
    LOG_INFO << "[rt] reflection rays ready (rt_reflect, rt_denoise, rt_apply)";
    return true;
}
// THE LAMPS' SHADOW PIPELINE (ADR-0667): lamp_shadow.comp on the rays' layouts (ensureRtReflectPipeline makes them)
bool VulkanRenderer::Impl::ensureLampShadowPipeline() {
    if (lampPipe) return true;
    if (lampPipeFailed || !ensureRtReflectPipeline()) return false;
    lampPipeFailed = true;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/lamp_shadow.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = rtLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &lampPipe);
    vkDestroyShaderModule(device, mod, nullptr);
    if (r != VK_SUCCESS) {
        lampPipe = VK_NULL_HANDLE;
        LOG_WARN << "[rt] the lamps' shadow pipeline could not be built (lamp_shadow.comp.spv): lamps unshadowed";
        return false;
    }
    lampPipeFailed = false;
    LOG_INFO << "[rt] lamp shadows ready (lamp_shadow.comp)";
    return true;
}
// ...whether they are wanted at all: a lamp a pixel, and not RT_LAMP_SHADOWS=0 (the A/B)
bool VulkanRenderer::Impl::lampShadowsWanted() const {
    static const bool off = [] { const char* v = std::getenv("RT_LAMP_SHADOWS"); return v && std::strcmp(v, "0") == 0; }();
    return !off && rayQuery && lampShadowCount > 0;
}

// THE ONE ANSWER to "do the rays run this frame" (ADR-0376), read by both sides: the scene pass drops the probe's
// reflection only where the rays will put theirs. Off -- and the probes and sky cube stand, as before -- when the GPU
// has no ray queries (or Vulkan 1.0: RT_VK_1_0), RT_RT_REFLECT=0 or the Debug window's switch is off, the near scene
// is empty, the screen-space target is off in the composite (the rays write into it), or the ray pipeline could not be built.
bool VulkanRenderer::Impl::raysThisFrame() {
    static const bool off = [] { const char* v = std::getenv("RT_RT_REFLECT"); return v && std::strcmp(v, "0") == 0; }();
    // (the physical sky's branch of mesh.frag is the one that takes the probe's reflection out where the rays put
    // theirs: under the old sky the rays would reflect twice)
    if (off || !rtReflectFrame || !rayQuery || !ssrEnabledFrame || !ssrImage || !rtRawImage || cpuGlobals.counts[2] != 2 || !rt.hasTopLevel() ||
        rtRows.empty() || rtInstances.empty())
        return false;
    if (ensureRtReflectPipeline()) return true;
    static bool warned = false;
    if (!warned) LOG_WARN << "[rt] the reflection rays' pipeline could not be built (rt_reflect.comp.spv): the probes and sky cube reflect instead";
    warned = true;
    return false;
}

// THE HIT-SHADING ROWS for this frame's slot (rt_hit.glsl's RtInsts), uploaded once a frame by whichever pass wants them
// first -- the light probes' update (before the scene pass) or the reflection rays (after it)
bool VulkanRenderer::Impl::uploadRtRows(int f) {
    if (rtRowsUploadedFrame == frameCounter) return rtRowBuf[f] != VK_NULL_HANDLE;
    const VkDeviceSize bytes = rtRows.size() * sizeof(RtInstGpu);
    if (bytes == 0) return false;
    if (rtRowCap[f] < bytes) {
        if (rtRowBuf[f]) vmaDestroyBuffer(allocator, rtRowBuf[f], rtRowAlloc[f]);   // (this slot's last frame has finished)
        rtRowBuf[f] = VK_NULL_HANDLE;
        rtRowCap[f] = 0;
        VkBufferCreateInfo bi{};
        bi.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bi.size = std::max<VkDeviceSize>(bytes * 2, 64 * 1024);
        bi.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
        VmaAllocationCreateInfo ai{};
        ai.usage = VMA_MEMORY_USAGE_AUTO;
        ai.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT | VMA_ALLOCATION_CREATE_MAPPED_BIT;
        VmaAllocationInfo got{};
        if (vmaCreateBuffer(allocator, &bi, &ai, &rtRowBuf[f], &rtRowAlloc[f], &got) != VK_SUCCESS) return false;
        rtRowMapped[f] = got.pMappedData;
        rtRowCap[f] = bi.size;
    }
    std::memcpy(rtRowMapped[f], rtRows.data(), static_cast<std::size_t>(bytes));
    vmaFlushAllocation(allocator, rtRowAlloc[f], 0, bytes);
    rtRowsUploadedFrame = frameCounter;
    return true;
}

// ---- THE LIGHT PROBES (ADR-0627) ----

void VulkanRenderer::Impl::destroyGiResources() {
    if (giIrrView) vkDestroyImageView(device, giIrrView, nullptr);
    if (giDistView) vkDestroyImageView(device, giDistView, nullptr);
    if (giIrrImage) vkDestroyImage(device, giIrrImage, nullptr);
    if (giDistImage) vkDestroyImage(device, giDistImage, nullptr);
    if (giIrrMemory) vkFreeMemory(device, giIrrMemory, nullptr);
    if (giDistMemory) vkFreeMemory(device, giDistMemory, nullptr);
    if (giStateBuf) vkDestroyBuffer(device, giStateBuf, nullptr);
    if (giStateMem) vkFreeMemory(device, giStateMem, nullptr);
    giIrrView = giDistView = VK_NULL_HANDLE;
    giIrrImage = giDistImage = VK_NULL_HANDLE;
    giIrrMemory = giDistMemory = giStateMem = VK_NULL_HANDLE;
    giStateBuf = VK_NULL_HANDLE;
    if (giPrevIrrView) vkDestroyImageView(device, giPrevIrrView, nullptr);
    if (giPrevDistView) vkDestroyImageView(device, giPrevDistView, nullptr);
    if (giPrevIrrImage) vkDestroyImage(device, giPrevIrrImage, nullptr);
    if (giPrevDistImage) vkDestroyImage(device, giPrevDistImage, nullptr);
    if (giPrevIrrMemory) vkFreeMemory(device, giPrevIrrMemory, nullptr);
    if (giPrevDistMemory) vkFreeMemory(device, giPrevDistMemory, nullptr);
    if (giPrevSlotBuf) vkDestroyBuffer(device, giPrevSlotBuf, nullptr);
    if (giPrevSlotMem) vkFreeMemory(device, giPrevSlotMem, nullptr);
    giPrevIrrView = giPrevDistView = VK_NULL_HANDLE;
    giPrevIrrImage = giPrevDistImage = VK_NULL_HANDLE;
    giPrevIrrMemory = giPrevDistMemory = giPrevSlotMem = VK_NULL_HANDLE;
    giPrevSlotBuf = VK_NULL_HANDLE;
    if (giDumpBuf) vkDestroyBuffer(device, giDumpBuf, nullptr);
    if (giDumpMem) vkFreeMemory(device, giDumpMem, nullptr);
    giDumpBuf = VK_NULL_HANDLE;
    giDumpMem = VK_NULL_HANDLE;
    giDumpBytes = 0;
    giDumpSlot = -1;
}

// the atlases (a tile a probe: 8 x 8 irradiance, 16 x 16 distance, 128 probes to an atlas row) and the state buffer,
// for the settings' probes -- or one probe's worth when off, so set 0's bindings always hold something
bool VulkanRenderer::Impl::createGiResources() {
    destroyGiResources();
    int probes = 1;
    if (giSet.on) {
        probes = 0;
        for (int c = 0; c < 2; ++c) probes += giSet.counts[c][0] * giSet.counts[c][1] * giSet.counts[c][2];
    }
    giCameraProbes = probes;
    if (giSet.on) probes += kRoomPool;
    giProbes = probes;
    // (new resources: every held grid uploaded again, and gathered again before its light counts; the let-go ones go)
    giRoomWrite.clear();
    giRoomHeld.erase(std::remove_if(giRoomHeld.begin(), giRoomHeld.end(), [](const RoomHeld& h) { return h.leftAt >= 0.0; }),
                     giRoomHeld.end());
    giRoomTop = 0;
    for (RoomHeld& h : giRoomHeld) {
        giRoomWrite.push_back({h.grid.first, h.points, true});
        h.readyAt = -1.0;
        giRoomTop = std::max(giRoomTop, h.grid.first + h.points);
    }
    for (RoomHeld& h : giRoomHeld) h.gatherLeft = giRoomTop;
    giPerRow = std::min(probes, 128);
    giRows = (probes + giPerRow - 1) / giPerRow;
    const VkImageUsageFlags use = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                                  VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    const VkImageUsageFlags prevUse = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    const uint32_t irrW = static_cast<uint32_t>(giPerRow * 8), irrH = static_cast<uint32_t>(giRows * 8);
    const uint32_t distW = static_cast<uint32_t>(giPerRow * 16), distH = static_cast<uint32_t>(giRows * 16);
    if (!createColorTarget(irrW, irrH, VK_FORMAT_R16G16B16A16_SFLOAT, use, giIrrImage, giIrrMemory, giIrrView) ||
        !createColorTarget(distW, distH, VK_FORMAT_R16G16_SFLOAT, use, giDistImage, giDistMemory, giDistView) ||
        !createColorTarget(irrW, irrH, VK_FORMAT_R16G16B16A16_SFLOAT, prevUse, giPrevIrrImage, giPrevIrrMemory, giPrevIrrView) ||
        !createColorTarget(distW, distH, VK_FORMAT_R16G16_SFLOAT, prevUse, giPrevDistImage, giPrevDistMemory, giPrevDistView))
        return false;
    const VkDeviceSize bytes = sizeof(GiHeader) + 2 * kGiGroundMax * sizeof(float) + static_cast<VkDeviceSize>(probes) * 16;
    giGroundDirty[0] = giGroundDirty[1] = !giGroundH[0].empty() || !giGroundH[1].empty();
    if (!createBuffer(bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                      VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, giStateBuf, giStateMem) ||
        !createBuffer(static_cast<VkDeviceSize>(probes) * 16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                      VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, giPrevSlotBuf, giPrevSlotMem))
        return false;
    giFresh = true;
    giCursor = 0;
    return true;
}

// set 0's bindings 20-22 in one frame's set
void VulkanRenderer::Impl::writeGlobalGi(int frame) {
    if (!giStateBuf || !giIrrView || !giDistView || !brdfLutSampler) return;
    VkDescriptorBufferInfo state{giStateBuf, 0, VK_WHOLE_SIZE};
    VkDescriptorImageInfo irr{brdfLutSampler, giIrrView, VK_IMAGE_LAYOUT_GENERAL};    // (clamp + linear)
    VkDescriptorImageInfo dist{brdfLutSampler, giDistView, VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet w[3]{};
    for (int k = 0; k < 3; ++k) {
        w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[k].dstSet = descriptorSets[frame];
        w[k].dstBinding = static_cast<uint32_t>(20 + k);
        w[k].descriptorCount = 1;
        w[k].descriptorType = k == 0 ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    }
    w[0].pBufferInfo = &state;
    w[1].pImageInfo = &irr;
    w[2].pImageInfo = &dist;
    vkUpdateDescriptorSets(device, 3, w, 0, nullptr);
}

// gi_update.comp's pipeline: set 0 the frame's, set 1 the near scene (0), the hit rows (1), the two atlases (2, 3)
// the update's set 1 (gi_update.comp): 0 the near scene, 1 its rows, 2-3 the atlases written, 4-7 the terrain's layers,
// 8-9 last frame's atlases read, 10 last frame's slots
constexpr int kGiBindings = 11;
constexpr VkDescriptorType kGiBindingTypes[kGiBindings] = {
    VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
    VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,              VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
    VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,     VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
    VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,     VK_DESCRIPTOR_TYPE_STORAGE_BUFFER};

bool VulkanRenderer::Impl::ensureGiPipeline() {
    if (giPipe) return true;
    if (giPipeFailed) return false;
    giPipeFailed = true;
    // (+ 4..7 the terrain's layer textures: rays landing on the ground; 8..10 last frame's atlases and slots, ADR-0646)
    VkDescriptorSetLayoutBinding b[kGiBindings]{};
    for (int k = 0; k < kGiBindings; ++k) {
        b[k].binding = static_cast<uint32_t>(k);
        b[k].descriptorType = kGiBindingTypes[k];
        b[k].descriptorCount = 1;
        b[k].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = kGiBindings;
    li.pBindings = b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &giSetLayout) != VK_SUCCESS) return false;
    VkDescriptorPoolSize sz[4] = {{VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, MAX_FRAMES_IN_FLIGHT},
                                  {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2 * MAX_FRAMES_IN_FLIGHT},
                                  {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 2 * MAX_FRAMES_IN_FLIGHT},
                                  {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 6 * MAX_FRAMES_IN_FLIGHT}};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = MAX_FRAMES_IN_FLIGHT;
    pi.poolSizeCount = 4;
    pi.pPoolSizes = sz;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &giPool) != VK_SUCCESS) return false;
    for (int f = 0; f < MAX_FRAMES_IN_FLIGHT; ++f) {
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = giPool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &giSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &giSets[f]) != VK_SUCCESS) return false;
    }
    const VkDescriptorSetLayout sls[2] = {descriptorSetLayout, giSetLayout};
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 32};
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 2;
    pl.pSetLayouts = sls;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &giLayout) != VK_SUCCESS) return false;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/gi_update.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = giLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &giPipe);
    vkDestroyShaderModule(device, mod, nullptr);
    if (r != VK_SUCCESS) return false;
    giPipeFailed = false;
    LOG_INFO << "[gi] the light probes' update ready (gi_update.comp)";
    return true;
}

// This frame's probes: new resources cleared first; then the boxes placed round the camera (the header), and this
// frame's share of the probes gathered against the near scene just built. Called after the near scene's build, before
// the scene pass reads the atlases.
void VulkanRenderer::Impl::recordGi(VkCommandBuffer cmd) {
    if (!giStateBuf || !giIrrImage || !giDistImage) return;
    // (FS: the draws that read the probes -- the fragments, and probes.vert's `overlay probes` reading the slots)
    const VkPipelineStageFlags CS = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                               FS = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_VERTEX_SHADER_BIT;
    auto imageBarrier = [&](VkImage image, VkImageLayout from, VkAccessFlags src, VkAccessFlags dst, VkPipelineStageFlags srcStage,
                            VkPipelineStageFlags dstStage) {
        VkImageMemoryBarrier ib{};
        ib.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        ib.srcAccessMask = src;
        ib.dstAccessMask = dst;
        ib.oldLayout = from;
        ib.newLayout = VK_IMAGE_LAYOUT_GENERAL;
        ib.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        ib.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        ib.image = image;
        ib.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(cmd, srcStage, dstStage, 0, 0, nullptr, 0, nullptr, 1, &ib);
    };
    auto bufferBarrier = [&](VkAccessFlags src, VkAccessFlags dst, VkPipelineStageFlags srcStage, VkPipelineStageFlags dstStage) {
        VkBufferMemoryBarrier bb{};
        bb.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
        bb.srcAccessMask = src;
        bb.dstAccessMask = dst;
        bb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        bb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        bb.buffer = giStateBuf;
        bb.size = VK_WHOLE_SIZE;
        vkCmdPipelineBarrier(cmd, srcStage, dstStage, 0, 0, nullptr, 1, &bb, 0, nullptr);
    };
    if (giFresh) {   // cleared, and every slot marked unfilled (-1.0: no probe's grid index, not live)
        const VkPipelineStageFlags TX = VK_PIPELINE_STAGE_TRANSFER_BIT;
        imageBarrier(giIrrImage, VK_IMAGE_LAYOUT_UNDEFINED, 0, VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, TX);
        imageBarrier(giDistImage, VK_IMAGE_LAYOUT_UNDEFINED, 0, VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, TX);
        const VkClearColorValue zero{};
        const VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        imageBarrier(giPrevIrrImage, VK_IMAGE_LAYOUT_UNDEFINED, 0, VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, TX);
        imageBarrier(giPrevDistImage, VK_IMAGE_LAYOUT_UNDEFINED, 0, VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, TX);
        vkCmdClearColorImage(cmd, giIrrImage, VK_IMAGE_LAYOUT_GENERAL, &zero, 1, &all);
        vkCmdClearColorImage(cmd, giDistImage, VK_IMAGE_LAYOUT_GENERAL, &zero, 1, &all);
        vkCmdClearColorImage(cmd, giPrevIrrImage, VK_IMAGE_LAYOUT_GENERAL, &zero, 1, &all);
        vkCmdClearColorImage(cmd, giPrevDistImage, VK_IMAGE_LAYOUT_GENERAL, &zero, 1, &all);
        vkCmdFillBuffer(cmd, giStateBuf, 0, VK_WHOLE_SIZE, 0xBF800000u);
        const VkAccessFlags RW = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
        imageBarrier(giIrrImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_TRANSFER_WRITE_BIT, RW, TX, CS | FS);
        imageBarrier(giDistImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_TRANSFER_WRITE_BIT, RW, TX, CS | FS);
        imageBarrier(giPrevIrrImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_TRANSFER_WRITE_BIT, TX, TX);
        imageBarrier(giPrevDistImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_TRANSFER_WRITE_BIT, TX, TX);
        bufferBarrier(VK_ACCESS_TRANSFER_WRITE_BIT, RW, TX, CS | FS);
        giFresh = false;
    }
    if (!giSet.on || !rt.hasTopLevel() || !uploadRtRows(currentFrame) || !ensureGiPipeline()) return;
    // THE BOXES round the camera: each one's first probe's grid index (the camera's own, less half the box), and the
    // header gi_common reads
    GiHeader h{};
    const double cam[3] = {cpuGlobals.cameraPosition[0], cpuGlobals.cameraPosition[1], cpuGlobals.cameraPosition[2]};
    int first = 0;
    for (int c = 0; c < 2; ++c) {
        const double sp = giSet.spacing[c];
        for (int k = 0; k < 3; ++k) {
            h.origin[c][k] = static_cast<float>(giBoxFirst(c, cam[k], k));
            h.counts[c][k] = giSet.counts[c][k];
        }
        for (int k = 0; k < 4; ++k) h.ground[c][k] = giGroundInfo[c][k];
        h.origin[c][3] = static_cast<float>(sp);
        h.counts[c][3] = first;
        first += giSet.counts[c][0] * giSet.counts[c][1] * giSet.counts[c][2];
    }
    h.params[0] = giSurfacesFrame ? 1.0f : 2.0f;   // (2: gathering, the surfaces not using them -- `overlay gi off`)
    h.params[1] = static_cast<float>(giSet.fadeProbes);
    h.params[2] = static_cast<float>(giSet.normalBias);
    h.params[3] = static_cast<float>(giSet.viewBias);
    h.atlas[0] = giPerRow;
    h.atlas[1] = giRows;
    h.atlas[2] = static_cast<int32_t>(++giFrameNo);
    h.atlas[3] = giCameraProbes;
    // (the room grids let go whose light has gone: their slots written as no probe, so they are not gathered)
    const double now = giClock();
    for (std::size_t i = giRoomHeld.size(); i-- > 0;)
        if (giRoomHeld[i].leftAt >= 0.0 && giRoomHeld[i].weight(now) <= 0.0f) {
            giRoomWrite.push_back({giRoomHeld[i].grid.first, giRoomHeld[i].points, false});
            giRoomHeld.erase(giRoomHeld.begin() + static_cast<std::ptrdiff_t>(i));
        }
    giRoomTop = 0;
    for (const RoomHeld& r : giRoomHeld) giRoomTop = std::max(giRoomTop, r.grid.first + r.points);
    h.rooms[0] = giCameraProbes;
    h.rooms[1] = giSet.on ? giRoomTop : 0;
    h.rooms[2] = giRoomHeld.empty() ? 350 : static_cast<int32_t>(std::lround(giRoomHeld[0].grid.inset * 1000.0f));
    h.rooms[3] = giSet.on ? static_cast<int32_t>(giRoomHeld.size()) : 0;
    for (std::size_t i = 0; i < giRoomHeld.size(); ++i) {
        const Renderer::RoomProbeGrid& g = giRoomHeld[i].grid;
        float* o = h.roomGrids[i];
        o[0] = g.centre[0]; o[1] = g.centre[1]; o[2] = g.u[0]; o[3] = g.u[1];
        o[4] = g.halfU - g.inset; o[5] = g.halfV - g.inset; o[6] = g.floorY + g.inset; o[7] = g.ceilY - g.inset;
        int32_t iv[4] = {g.count[0], g.count[1], g.count[2], g.first};
        std::memcpy(o + 8, iv, sizeof(iv));
        o[12] = giRoomHeld[i].weight(now);
    }
    // (last frame's reads of the header -- the scene pass's -- before this write)
    bufferBarrier(VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_WRITE_BIT, CS | FS, VK_PIPELINE_STAGE_TRANSFER_BIT);
    vkCmdUpdateBuffer(cmd, giStateBuf, 0, sizeof(GiHeader), &h);
    for (int c = 0; c < 2; ++c)   // (a box's ground, when the engine handed new columns over)
        if (giGroundDirty[c] && !giGroundH[c].empty()) {
            vkCmdUpdateBuffer(cmd, giStateBuf, sizeof(GiHeader) + static_cast<VkDeviceSize>(c) * kGiGroundMax * sizeof(float),
                              giGroundH[c].size() * sizeof(float), giGroundH[c].data());
            giGroundDirty[c] = false;
        }
    // (a new grid's slots hold their positions, marked unfilled -- w -1 -- so each one's first gather is fresh; a let-go
    // grid's are all no probe -- w -2 -- and never gathered nor read again)
    if (giSet.on) {
        const VkDeviceSize base = sizeof(GiHeader) + 2 * kGiGroundMax * sizeof(float) + static_cast<VkDeviceSize>(giCameraProbes) * 16;
        std::vector<float> slots;
        for (const RoomWrite& w : giRoomWrite) {
            slots.assign(static_cast<std::size_t>(w.n) * 4, 0.0f);
            for (int k = 0; k < w.n; ++k) {
                const std::size_t i = static_cast<std::size_t>(w.first + k);
                slots[k * 4 + 0] = static_cast<float>(giRoomPos[i].x);
                slots[k * 4 + 1] = static_cast<float>(giRoomPos[i].y);
                slots[k * 4 + 2] = static_cast<float>(giRoomPos[i].z);
                slots[k * 4 + 3] = w.probes && giRoomPlaced[i] ? -1.0f : -2.0f;   // (-2: a grid point, no probe)
            }
            for (std::size_t at = 0; at < slots.size(); at += 16384)   // (vkCmdUpdateBuffer takes 64 KiB at most)
                vkCmdUpdateBuffer(cmd, giStateBuf, base + (static_cast<VkDeviceSize>(w.first) * 4 + at) * sizeof(float),
                                  std::min<std::size_t>(16384, slots.size() - at) * sizeof(float), slots.data() + at);
        }
        giRoomWrite.clear();
    }
    bufferBarrier(VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, CS | FS);
    // ...this frame's share of the probes
    const int f = currentFrame;
    VkAccelerationStructureKHR tl = rt.topLevel();
    VkWriteDescriptorSetAccelerationStructureKHR asw{};
    asw.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR;
    asw.accelerationStructureCount = 1;
    asw.pAccelerationStructures = &tl;
    VkDescriptorBufferInfo rows{rtRowBuf[f], 0, VK_WHOLE_SIZE};
    VkDescriptorImageInfo irr{VK_NULL_HANDLE, giIrrView, VK_IMAGE_LAYOUT_GENERAL}, dist{VK_NULL_HANDLE, giDistView, VK_IMAGE_LAYOUT_GENERAL};
    VkDescriptorImageInfo layer[4];
    for (int k = 0; k < 4; ++k) {   // (the terrain's layers as last drawn; the default texture before any)
        const GpuTexture* t = giTerrainTex[k].valid() ? textures.get(giTerrainTex[k]) : nullptr;
        layer[k] = {textureSampler, t && t->view ? t->view : defaultTexture.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    }
    VkDescriptorImageInfo prevIrr{brdfLutSampler, giPrevIrrView, VK_IMAGE_LAYOUT_GENERAL};   // (clamp + linear, as set 0's)
    VkDescriptorImageInfo prevDist{brdfLutSampler, giPrevDistView, VK_IMAGE_LAYOUT_GENERAL};
    VkDescriptorBufferInfo prevSlots{giPrevSlotBuf, 0, VK_WHOLE_SIZE};
    VkWriteDescriptorSet w[kGiBindings]{};
    for (int k = 0; k < kGiBindings; ++k) {
        w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[k].dstSet = giSets[f];
        w[k].dstBinding = static_cast<uint32_t>(k);
        w[k].descriptorCount = 1;
        w[k].descriptorType = kGiBindingTypes[k];
        if (k >= 4 && k < 8) w[k].pImageInfo = &layer[k - 4];
    }
    w[0].pNext = &asw;
    w[1].pBufferInfo = &rows;
    w[2].pImageInfo = &irr;
    w[3].pImageInfo = &dist;
    w[8].pImageInfo = &prevIrr;
    w[9].pImageInfo = &prevDist;
    w[10].pBufferInfo = &prevSlots;
    vkUpdateDescriptorSets(device, kGiBindings, w, 0, nullptr);
    const VkAccessFlags RW = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    // LAST FRAME'S PROBES, copied aside (ADR-0646): what this dispatch's bounce reads, so no group reads a tile another
    // is writing. (Last frame's reads of the atlases -- the scene pass's and the update's -- before the copy, and before
    // this frame's writes)
    {
        const VkPipelineStageFlags TX = VK_PIPELINE_STAGE_TRANSFER_BIT;
        imageBarrier(giIrrImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_TRANSFER_READ_BIT, CS | FS, TX);
        imageBarrier(giDistImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_TRANSFER_READ_BIT, CS | FS, TX);
        imageBarrier(giPrevIrrImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_TRANSFER_WRITE_BIT, CS, TX);
        imageBarrier(giPrevDistImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_TRANSFER_WRITE_BIT, CS, TX);
        const uint32_t pr = static_cast<uint32_t>(giPerRow), rows = static_cast<uint32_t>(giRows);
        VkImageCopy ic{};
        ic.srcSubresource = ic.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        ic.extent = {pr * 8, rows * 8, 1};
        vkCmdCopyImage(cmd, giIrrImage, VK_IMAGE_LAYOUT_GENERAL, giPrevIrrImage, VK_IMAGE_LAYOUT_GENERAL, 1, &ic);
        ic.extent = {pr * 16, rows * 16, 1};
        vkCmdCopyImage(cmd, giDistImage, VK_IMAGE_LAYOUT_GENERAL, giPrevDistImage, VK_IMAGE_LAYOUT_GENERAL, 1, &ic);
        bufferBarrier(VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT, CS | FS, TX);
        VkBufferCopy bc{sizeof(GiHeader) + 2 * kGiGroundMax * sizeof(float), 0, static_cast<VkDeviceSize>(giProbes) * 16};
        vkCmdCopyBuffer(cmd, giStateBuf, giPrevSlotBuf, 1, &bc);
        VkBufferMemoryBarrier pb{};
        pb.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
        pb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        pb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        pb.srcQueueFamilyIndex = pb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        pb.buffer = giPrevSlotBuf;
        pb.size = VK_WHOLE_SIZE;
        vkCmdPipelineBarrier(cmd, TX, CS, 0, 0, nullptr, 1, &pb, 0, nullptr);
        bufferBarrier(VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT, TX, CS);
        imageBarrier(giPrevIrrImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, TX, CS);
        imageBarrier(giPrevDistImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, TX, CS);
        imageBarrier(giIrrImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_TRANSFER_READ_BIT, RW, TX, CS);
        imageBarrier(giDistImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_TRANSFER_READ_BIT, RW, TX, CS);
    }
    const uint32_t count = static_cast<uint32_t>(std::min(giSet.probesPerFrame, giCameraProbes));
    const int debugGather = (debugViewFrame >= 14 && debugViewFrame <= 16) ? debugViewFrame : 0;
    if (debugGather != giDebugGather) {
        giDebugGather = debugGather;
        giFreshLeft = static_cast<uint32_t>(giCameraProbes);
        giRoomFreshLeft = static_cast<uint32_t>(giRoomTop);
    }
    // ...and after a skip of the clock (ADR-0644; endFrame sees it): the old hour's light is not carried into the new one
    if (clockJumpedFrame) {
        giFreshLeft = static_cast<uint32_t>(giCameraProbes);
        giRoomFreshLeft = static_cast<uint32_t>(giRoomTop);
    }
    const bool fresh = giFreshLeft > 0;
    giFreshLeft -= std::min(giFreshLeft, count);
    static const bool noGlow = std::getenv("RT_GI_NO_GLOW") && std::getenv("RT_GI_NO_GLOW")[0] == '1';   // (the A/B)
    struct { uint32_t first, total; float hysteresis, reach, glow, fresh, hitLook, rooms; } push{giCursor % static_cast<uint32_t>(giCameraProbes),
                                                                                  static_cast<uint32_t>(giCameraProbes),
                                                                                  fresh ? 0.0f : static_cast<float>(giSet.hysteresis),
                                                                                  static_cast<float>(giSet.rayReach), noGlow ? 0.0f : 1.0f,
                                                                                  fresh ? 1.0f : 0.0f, static_cast<float>(rayHitLookFrame ? rtHitLookBits() : 0u), 0.0f};   // (rooms 0: the boxes')
    const uint32_t frameSlot = 0;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, giPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, giLayout, 0, 1, &descriptorSets[currentFrame], 1, &frameSlot);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, giLayout, 1, 1, &giSets[f], 0, nullptr);
    vkCmdPushConstants(cmd, giLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
    vkCmdDispatch(cmd, count, 1, 1);
    giCursor = (giCursor + count) % static_cast<uint32_t>(giCameraProbes);
    // ...and the room probes' share (a second dispatch of the same shader, `rooms` 1: a slot's position is its own)
    const uint32_t rooms = static_cast<uint32_t>(giRoomTop);
    if (rooms > 0) {
        const uint32_t rc = std::min<uint32_t>(rooms, static_cast<uint32_t>(giSet.probesPerFrame));
        const bool roomFresh = fresh || giRoomFreshLeft > 0;
        giRoomFreshLeft -= std::min(giRoomFreshLeft, rc);
        auto rp = push;
        rp.first = giRoomCursor % rooms;
        rp.total = rooms;
        rp.hysteresis = roomFresh ? 0.0f : static_cast<float>(giSet.hysteresis);
        rp.fresh = roomFresh ? 1.0f : 0.0f;
        rp.rooms = 1.0f;
        // (the boxes' writes of this frame and the rooms' reads of them do not meet: each reads last frame's copy)
        vkCmdPushConstants(cmd, giLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(rp), &rp);
        vkCmdDispatch(cmd, rc, 1, 1);
        giRoomCursor = (giRoomCursor + rc) % rooms;
        for (RoomHeld& r : giRoomHeld)   // (a new grid's light counts once the dispatches have gone once round the pool)
            if (r.readyAt < 0.0 && r.leftAt < 0.0 && (r.gatherLeft -= static_cast<int>(rc)) <= 0) r.readyAt = now;
    }
    // THE PROBES READ BACK (`gi?`): once, on request, the slot table and the irradiance atlas into a host buffer
    if (giDumpWanted && giDumpSlot < 0) {
        const VkDeviceSize slotBytes = static_cast<VkDeviceSize>(giProbes) * 16;
        const VkDeviceSize irrBytes = static_cast<VkDeviceSize>(giPerRow) * 8 * static_cast<VkDeviceSize>(giRows) * 8 * 8;
        if (giDumpBytes < slotBytes + irrBytes) {
            if (giDumpBuf) vkDestroyBuffer(device, giDumpBuf, nullptr);
            if (giDumpMem) vkFreeMemory(device, giDumpMem, nullptr);
            giDumpBuf = VK_NULL_HANDLE;
            giDumpMem = VK_NULL_HANDLE;
            giDumpBytes = 0;
            if (createBuffer(slotBytes + irrBytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                             VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, giDumpBuf, giDumpMem))
                giDumpBytes = slotBytes + irrBytes;
        }
        if (giDumpBuf) {
            const VkPipelineStageFlags TX = VK_PIPELINE_STAGE_TRANSFER_BIT;
            imageBarrier(giIrrImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT, CS, TX);
            bufferBarrier(VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT, CS, TX);
            VkBufferCopy bc{sizeof(GiHeader) + 2 * kGiGroundMax * sizeof(float), 0, slotBytes};
            vkCmdCopyBuffer(cmd, giStateBuf, giDumpBuf, 1, &bc);
            VkBufferImageCopy ic{};
            ic.bufferOffset = slotBytes;
            ic.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            ic.imageExtent = {static_cast<uint32_t>(giPerRow * 8), static_cast<uint32_t>(giRows * 8), 1};
            vkCmdCopyImageToBuffer(cmd, giIrrImage, VK_IMAGE_LAYOUT_GENERAL, giDumpBuf, 1, &ic);
            imageBarrier(giIrrImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_SHADER_WRITE_BIT, TX, CS);
            bufferBarrier(VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_SHADER_WRITE_BIT, TX, CS);
            giDumpLast.perRow = giPerRow;
            giDumpLast.rows = giRows;
            giDumpLast.probes = giProbes;
            for (int c = 0; c < 2; ++c)
                for (int k = 0; k < 4; ++k) {
                    giDumpLast.origin[c][k] = h.origin[c][k];
                    giDumpLast.counts[c][k] = h.counts[c][k];
                }
            giDumpLast.roomFirst = h.rooms[0];
            giDumpLast.roomCount = h.rooms[1];
            giDumpLast.roomInset = static_cast<float>(h.rooms[2]) * 0.001f;
            giDumpLast.roomGrids.assign(&h.roomGrids[0][0], &h.roomGrids[0][0] + static_cast<std::size_t>(std::max(0, h.rooms[3])) * 16);
            giDumpLast.exposure = cpuGlobals.cameraPosition[3];
            giDumpLast.ambient = cpuGlobals.ambient[0];
            giDumpSlot = currentFrame;
            giDumpWanted = false;
        }
    }
    // ...read by the scene pass (and the next frame's update)
    imageBarrier(giIrrImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, CS, CS | FS);
    imageBarrier(giDistImage, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, CS, CS | FS);
    bufferBarrier(VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, CS, CS | FS);
}

// the probes' copy, once its frame's fence has passed (`gi?`)
void VulkanRenderer::Impl::readGiDump() {
    if (giDumpSlot != currentFrame || !giDumpMem) return;
    giDumpSlot = -1;
    void* p = nullptr;
    if (vkMapMemory(device, giDumpMem, 0, giDumpBytes, 0, &p) != VK_SUCCESS || !p) return;
    const std::size_t slotFloats = static_cast<std::size_t>(giDumpLast.probes) * 4;
    const std::size_t irrHalves = static_cast<std::size_t>(giDumpLast.perRow) * 8 * static_cast<std::size_t>(giDumpLast.rows) * 8 * 4;
    const float* f = static_cast<const float*>(p);
    giDumpLast.probeSlots.assign(f, f + slotFloats);
    const uint16_t* hv = reinterpret_cast<const uint16_t*>(static_cast<const char*>(p) + slotFloats * sizeof(float));
    giDumpLast.irradiance.assign(hv, hv + irrHalves);
    vkUnmapMemory(device, giDumpMem);
    giDumpLast.valid = true;
}

void VulkanRenderer::requestGiDump() { impl->giDumpWanted = true; }

double VulkanRenderer::Impl::giClock() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// A held grid's ready weight (gi_common giRoomIrradiance): 0 until gathered, up to 1 over its ramp; let go, down from
// where it was to 0 over the same
float VulkanRenderer::Impl::RoomHeld::weight(double now) const {
    const double ramp = std::max(1e-3, static_cast<double>(grid.ramp));
    if (leftAt >= 0.0) return weightLeft * static_cast<float>(1.0 - std::clamp((now - leftAt) / ramp, 0.0, 1.0));
    if (readyAt < 0.0) return 0.0f;
    return static_cast<float>(std::clamp((now - readyAt) / ramp, 0.0, 1.0));
}

// THE ROOM PROBES' POOL (room-probes plan steps 2 and 5): each grid of the new set that was in the last one too (the
// same box and counts) keeps its slots and its light -- if it was being let go, its weight turns back up from where it
// is; the rest are let go (their light goes over their ramp, recordGi frees their slots after); each new grid takes the
// first free run of slots, its points written at the next update, marked unfilled. When the pool is full the grids
// being let go give their slots up at once; a grid that still does not fit is left out whole.
void VulkanRenderer::Impl::placeRoomGrids(const std::vector<Vec3>& positions, const std::vector<uint8_t>& placed,
                                          const std::vector<Renderer::RoomProbeGrid>& grids) {
    const double now = giClock();
    auto same = [](const Renderer::RoomProbeGrid& a, const Renderer::RoomProbeGrid& b) {
        return a.centre[0] == b.centre[0] && a.centre[1] == b.centre[1] && a.u[0] == b.u[0] && a.u[1] == b.u[1] && a.halfU == b.halfU &&
               a.halfV == b.halfV && a.floorY == b.floorY && a.ceilY == b.ceilY && a.count[0] == b.count[0] && a.count[1] == b.count[1] &&
               a.count[2] == b.count[2];
    };
    std::vector<RoomHeld> kept, leaving;
    std::vector<char> taken(giRoomHeld.size(), 0);
    std::vector<const Renderer::RoomProbeGrid*> fresh;
    for (const Renderer::RoomProbeGrid& g : grids) {
        bool found = false;
        for (std::size_t i = 0; i < giRoomHeld.size() && !found; ++i)
            if (!taken[i] && same(giRoomHeld[i].grid, g)) {
                RoomHeld h = giRoomHeld[i];
                if (h.leftAt >= 0.0) {   // (coming back: up from where it fell to)
                    h.readyAt = now - static_cast<double>(h.weight(now)) * std::max(1e-3, static_cast<double>(h.grid.ramp));
                    h.leftAt = -1.0;
                }
                h.grid.ramp = g.ramp;
                kept.push_back(h);
                taken[i] = 1;
                found = true;
            }
        if (!found) fresh.push_back(&g);
    }
    for (std::size_t i = 0; i < giRoomHeld.size(); ++i)
        if (!taken[i]) {
            RoomHeld h = giRoomHeld[i];
            if (h.leftAt < 0.0) {
                h.weightLeft = h.weight(now);
                h.leftAt = now;
            }
            leaving.push_back(h);
        }
    // (a run of `n` free slots: the first gap between the held ranges, kept and leaving, sorted by their first slot)
    auto freeRun = [&](int n) {
        std::vector<std::pair<int, int>> used;
        for (const std::vector<RoomHeld>* list : {&kept, &leaving})
            for (const RoomHeld& h : *list) used.push_back({h.grid.first, h.grid.first + h.points});
        std::sort(used.begin(), used.end());
        int at = 0;
        for (const std::pair<int, int>& r : used) {
            if (r.first - at >= n) return at;
            at = std::max(at, r.second);
        }
        return kRoomPool - at >= n ? at : -1;
    };
    auto dropLeaving = [&]() {
        for (const RoomHeld& h : leaving) giRoomWrite.push_back({h.grid.first, h.points, false});
        leaving.clear();
    };
    for (const Renderer::RoomProbeGrid* g : fresh) {
        const int n = g->count[0] * g->count[1] * g->count[2];
        if (static_cast<int>(kept.size() + leaving.size()) >= kRoomGridMax) dropLeaving();
        if (n <= 0 || static_cast<std::size_t>(g->first + n) > positions.size() || static_cast<int>(kept.size()) >= kRoomGridMax) continue;
        int at = freeRun(n);
        if (at < 0 && !leaving.empty()) {
            dropLeaving();
            at = freeRun(n);
        }
        if (at < 0) continue;
        RoomHeld h;
        h.grid = *g;
        h.grid.first = at;
        h.points = n;
        for (int k = 0; k < n; ++k) {
            giRoomPos[static_cast<std::size_t>(at + k)] = positions[static_cast<std::size_t>(g->first + k)];
            giRoomPlaced[static_cast<std::size_t>(at + k)] =
                static_cast<std::size_t>(g->first + k) < placed.size() ? placed[static_cast<std::size_t>(g->first + k)] : 1;
        }
        giRoomWrite.push_back({at, n, true});
        kept.push_back(h);
    }
    giRoomHeld = kept;
    giRoomHeld.insert(giRoomHeld.end(), leaving.begin(), leaving.end());
    giRoomTop = 0;
    for (const RoomHeld& h : giRoomHeld) giRoomTop = std::max(giRoomTop, h.grid.first + h.points);
    for (RoomHeld& h : giRoomHeld)   // (a new grid is gathered once the dispatches have gone once round the pool)
        if (h.readyAt < 0.0 && h.leftAt < 0.0) h.gatherLeft = giRoomTop;
}

// THE ROOM PROBES' POSITIONS (room-probes plan steps 2 and 5): a new set (another key) is placed in the pool
// (placeRoomGrids), its new grids uploaded at the next update; the same key again changes nothing; an empty set lets
// every grid go
void VulkanRenderer::setRoomProbes(const std::vector<Vec3>& positions, const std::vector<uint8_t>& placed,
                                   const std::vector<RoomProbeGrid>& grids, uint64_t key) {
    if (key == impl->giRoomKey) return;
    impl->giRoomKey = key;
    impl->giRoomPos.resize(Impl::kRoomPool);
    impl->giRoomPlaced.resize(Impl::kRoomPool, 0);
    impl->placeRoomGrids(positions, placed, grids);
}

bool VulkanRenderer::giDump(GiProbeDump& out) const {
    if (!impl->giDumpLast.valid) return false;
    out = impl->giDumpLast;
    return true;
}

bool VulkanRenderer::giGroundColumns(int box, const Vec3& camera, double& x0, double& z0, double& spacing, int& nx, int& nz) const {
    if (!impl->giSet.on || box < 0 || box > 1) return false;
    spacing = impl->giSet.spacing[box];
    nx = impl->giSet.counts[box][0];
    nz = impl->giSet.counts[box][2];
    x0 = impl->giBoxFirst(box, camera.x, 0) * spacing;
    z0 = impl->giBoxFirst(box, camera.z, 2) * spacing;
    return nx * nz <= Impl::kGiGroundMax;
}

void VulkanRenderer::setGiGround(int box, double x0, double z0, double spacing, int nx, int nz, const std::vector<float>& heights) {
    if (box < 0 || box > 1 || nx * nz > Impl::kGiGroundMax || static_cast<int>(heights.size()) != nx * nz) return;
    impl->giGroundInfo[box][0] = static_cast<float>(x0);
    impl->giGroundInfo[box][1] = static_cast<float>(z0);
    impl->giGroundInfo[box][2] = static_cast<float>(spacing);
    impl->giGroundInfo[box][3] = static_cast<float>(nx);
    impl->giGroundH[box] = heights;
    impl->giGroundDirty[box] = true;
}

void VulkanRenderer::setGlobalIllumination(const GiSettings& settings) {
    if (!impl->device) return;
    GiSettings s = settings;
    if (!impl->rayQuery) s.on = false;   // (no ray queries: the sky's light, as before)
    vkDeviceWaitIdle(impl->device);
    impl->giSet = s;
    // (a level's settings: the last level's room grids go with it -- its ProbeSystem is gone and the new one starts at
    // key 0, so nothing would let them go; createGiResources keeps held grids only for resources made again in place)
    impl->giRoomHeld.clear();
    impl->giRoomKey = 0;
    if (!impl->createGiResources()) {
        LOG_WARN << "[gi] the light probes' resources could not be made: off";
        impl->giSet.on = false;
        impl->createGiResources();
    }
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) impl->writeGlobalGi(i);
    if (impl->giSet.on) {
        if (std::getenv("RT_GPU_TIMES"))
            for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i)
                if (!impl->giTimePool[i]) {
                    VkQueryPoolCreateInfo q{};
                    q.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
                    q.queryType = VK_QUERY_TYPE_TIMESTAMP;
                    q.queryCount = 3;
                    if (vkCreateQueryPool(impl->device, &q, nullptr, &impl->giTimePool[i]) != VK_SUCCESS) impl->giTimePool[i] = VK_NULL_HANDLE;
                }
        LOG_INFO << "[gi] light probes on: " << impl->giProbes << " probes (" << s.counts[0][0] << "x" << s.counts[0][1] << "x" << s.counts[0][2]
                 << " at " << s.spacing[0] << " m, " << s.counts[1][0] << "x" << s.counts[1][1] << "x" << s.counts[1][2] << " at "
                 << s.spacing[1] << " m), " << std::min(s.probesPerFrame, impl->giProbes) << " a frame";
    }
}

void VulkanRenderer::Impl::recordRtReflect(VkCommandBuffer cmd) {
    // (as decided at the upload; the top level gone since -- its build failed -- leaves this frame unreflected near)
    if (!raysFrame || !rt.hasTopLevel()) return;
    const int f = currentFrame;
    if (!uploadRtRows(f)) return;
    // its sets: the views of this frame (the targets are recreated on a resize), the near scene as it is now -- the
    // scene's G-buffer's, and the window glass's (ADR-0649: the glass pre-pass's targets in place of the depth and the
    // G-buffer, its own results; its binding 2 is never written, its raw result stands there)
    VkAccelerationStructureKHR tl = rt.topLevel();
    VkWriteDescriptorSetAccelerationStructureKHR asw{};
    asw.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR;
    asw.accelerationStructureCount = 1;
    asw.pAccelerationStructures = &tl;
    VkDescriptorBufferInfo rows{rtRowBuf[f], 0, VK_WHOLE_SIZE};
    auto writeSet = [&](VkDescriptorSet set, const VkDescriptorImageInfo& depth, VkImageView gbuf, VkImageView ssr, VkImageView raw,
                        VkImageView out) {
        VkDescriptorImageInfo img[9]{};
        img[0] = depth;
        img[1] = {gbufferSampler, gbuf, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        img[2] = {VK_NULL_HANDLE, ssr, VK_IMAGE_LAYOUT_GENERAL};
        img[5] = {VK_NULL_HANDLE, raw, VK_IMAGE_LAYOUT_GENERAL};
        img[6] = {VK_NULL_HANDLE, out, VK_IMAGE_LAYOUT_GENERAL};
        img[7] = {compositeSampler, out, VK_IMAGE_LAYOUT_GENERAL};
        img[8] = {VK_NULL_HANDLE, hdrView, VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet w[9]{};
        const VkDescriptorType types[9] = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                           VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR,
                                           VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
                                           VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                           VK_DESCRIPTOR_TYPE_STORAGE_IMAGE};
        for (int k = 0; k < 9; ++k) {
            w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[k].dstSet = set;
            w[k].dstBinding = static_cast<uint32_t>(k);
            w[k].descriptorCount = 1;
            w[k].descriptorType = types[k];
            if (k == 3) w[k].pNext = &asw;
            else if (k == 4) w[k].pBufferInfo = &rows;
            else w[k].pImageInfo = &img[k];
        }
        vkUpdateDescriptorSets(device, 9, w, 0, nullptr);
    };
    writeSet(rtSets[f], {gbufferSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL}, normalView, ssrView, rtRawView, rtOutView);
    const bool glass = glassRaysFrame;
    if (glass)
        writeSet(rtGlassSets[f], {gbufferSampler, glassDepthView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}, glassGbufView, rtGlassRawView,
                 rtGlassRawView, rtGlassOutView);
    auto imageBarrier = [&](VkImage image, VkImageLayout from, VkImageLayout to, VkAccessFlags src, VkAccessFlags dst,
                            VkPipelineStageFlags srcStage, VkPipelineStageFlags dstStage) {
        VkImageMemoryBarrier ib{};
        ib.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        ib.srcAccessMask = src;
        ib.dstAccessMask = dst;
        ib.oldLayout = from;
        ib.newLayout = to;
        ib.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        ib.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        ib.image = image;
        ib.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(cmd, srcStage, dstStage, 0, 0, nullptr, 0, nullptr, 1, &ib);
    };
    const VkPipelineStageFlags CS = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    const VkAccessFlags RW = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    if (!rtImagesGeneral) {
        for (VkImage i : {rtRawImage, rtOutImage, rtGlassRawImage, rtGlassOutImage})
            imageBarrier(i, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL, 0, RW, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, CS);
        rtImagesGeneral = true;
    } else {
        // last frame's reads of the results come before this frame's writes
        for (VkImage i : {rtRawImage, rtOutImage, rtGlassRawImage, rtGlassOutImage})
            imageBarrier(i, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_READ_BIT, RW, CS, CS);
    }
    const uint32_t frameSlot = 0;
    const float hitLook = static_cast<float>(rayHitLookFrame ? rtHitLookBits() : 0u);
    const float push[8] = {rtRules[0], rtRules[1], rtRules[2], hitLook, 0.0f, 0.0f, 0.0f, 0.0f};
    // (the window glass: its reach and fade, any roughness, mode 1)
    const float glassPush[8] = {glassRules[0], glassRules[1], 1.0f, hitLook, 1.0f, 0.0f, 0.0f, 0.0f};
    auto run = [&](VkPipeline p, uint32_t w0, uint32_t h0, bool forGlass) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rtLayout, 0, 1, &descriptorSets[currentFrame], 1, &frameSlot);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rtLayout, 1, 1, forGlass ? &rtGlassSets[f] : &rtSets[f], 0, nullptr);
        vkCmdPushConstants(cmd, rtLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), forGlass ? glassPush : push);
        vkCmdDispatch(cmd, (w0 + 7) / 8, (h0 + 7) / 8, 1);
    };
    // 1. the rays, raw (the window glass's beside them)
    run(rtPipe, ssrExtent.width, ssrExtent.height, false);
    if (glass) run(rtPipe, ssrExtent.width, ssrExtent.height, true);
    for (VkImage i : {rtRawImage, rtGlassRawImage})
        imageBarrier(i, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, CS, CS);
    // 2. filtered, and the screen-space reflection muted where they answer (not by the glass's: the surface behind it keeps its own)
    imageBarrier(ssrImage, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, RW,
                 VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, CS);
    run(rtDenoisePipe, ssrExtent.width, ssrExtent.height, false);
    if (glass) run(rtDenoisePipe, ssrExtent.width, ssrExtent.height, true);
    for (VkImage i : {rtOutImage, rtGlassOutImage})
        imageBarrier(i, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, CS, CS);
    imageBarrier(ssrImage, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_SHADER_WRITE_BIT,
                 VK_ACCESS_SHADER_READ_BIT, CS, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
    // 3. added into the scene's HDR target, full resolution: the surfaces' reflections, then the window glass's over them
    imageBarrier(hdrImage, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_READ_BIT, RW,
                 VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | CS, CS);
    run(rtApplyPipe, renderExtent.width, renderExtent.height, false);
    if (glass) {
        imageBarrier(hdrImage, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_WRITE_BIT, RW, CS, CS);
        run(rtApplyPipe, renderExtent.width, renderExtent.height, true);
    }
    imageBarrier(hdrImage, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_SHADER_WRITE_BIT,
                 VK_ACCESS_SHADER_READ_BIT, CS, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | CS);
}

// THE LAMPS' SHADOWS (ADR-0667), between the depth prepass and the scene pass: lamp_shadow.comp into the mask the
// scene pass's prepassed surfaces read (set 0 binding 26). The mask goes to GENERAL on its first frame whether or not
// the pass runs (set 0 names it so); mesh.frag reads it only when g.lampShadow.x says it was written this frame.
void VulkanRenderer::Impl::recordLampShadows(VkCommandBuffer cmd) {
    if (!lampMaskImage) return;
    VkImageMemoryBarrier ib{};
    ib.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    ib.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    ib.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    ib.image = lampMaskImage;
    ib.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    // (last frame's scene pass read it before this one writes; the first frame, from nothing)
    ib.srcAccessMask = lampMaskGeneral ? VK_ACCESS_SHADER_READ_BIT : 0;
    ib.dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
    ib.oldLayout = lampMaskGeneral ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_UNDEFINED;
    ib.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    vkCmdPipelineBarrier(cmd, lampMaskGeneral ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT : VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &ib);
    lampMaskGeneral = true;
    // (the mask written, read next by the scene pass's fragments)
    auto toScene = [&](VkPipelineStageFlags from, VkAccessFlags access) {
        ib.srcAccessMask = access;
        ib.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        ib.oldLayout = ib.newLayout = VK_IMAGE_LAYOUT_GENERAL;
        vkCmdPipelineBarrier(cmd, from, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &ib);
    };
    if (!lampShadowFrame) return;
    const int f = currentFrame;
    if (!rt.hasTopLevel() || !uploadRtRows(f)) {
        // (promised at the upload but not traceable now: every slot empty, every lamp unshadowed)
        VkClearColorValue clear{};
        clear.uint32[0] = clear.uint32[1] = 0xFFFFFFFFu;
        vkCmdClearColorImage(cmd, lampMaskImage, VK_IMAGE_LAYOUT_GENERAL, &clear, 1, &ib.subresourceRange);
        toScene(VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT);
        return;
    }
    VkAccelerationStructureKHR tl = rt.topLevel();
    VkWriteDescriptorSetAccelerationStructureKHR asw{};
    asw.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR;
    asw.accelerationStructureCount = 1;
    asw.pAccelerationStructures = &tl;
    const VkDescriptorBufferInfo rows{rtRowBuf[f], 0, VK_WHOLE_SIZE};
    const VkDescriptorImageInfo depthInfo{gbufferSampler, depthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
    const VkDescriptorImageInfo normalInfo{gbufferSampler, normalView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    const VkDescriptorImageInfo maskInfo{VK_NULL_HANDLE, lampMaskView, VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet w[5]{};
    const uint32_t bindings[5] = {0, 1, 3, 4, 5};
    const VkDescriptorType types[5] = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                       VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                                       VK_DESCRIPTOR_TYPE_STORAGE_IMAGE};
    for (int k = 0; k < 5; ++k) {
        w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[k].dstSet = lampSets[f];
        w[k].dstBinding = bindings[k];
        w[k].descriptorCount = 1;
        w[k].descriptorType = types[k];
    }
    w[0].pImageInfo = &depthInfo;
    w[1].pImageInfo = &normalInfo;
    w[2].pNext = &asw;
    w[3].pBufferInfo = &rows;
    w[4].pImageInfo = &maskInfo;
    vkUpdateDescriptorSets(device, 5, w, 0, nullptr);
    // the prepass's depth and normal written before they are read here
    VkMemoryBarrier mb{};
    mb.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    mb.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
    const uint32_t frameSlot = 0;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, lampPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rtLayout, 0, 1, &descriptorSets[currentFrame], 1, &frameSlot);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rtLayout, 1, 1, &lampSets[f], 0, nullptr);
    const float push[8] = {rtRules[0], rtRules[1], static_cast<float>(lampShadowCount), lampShadowShare,
                           static_cast<float>(frameCounter % 1024u), 0.0f, 0.0f, 0.0f};
    vkCmdPushConstants(cmd, rtLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push);
    vkCmdDispatch(cmd, ((renderExtent.width + 1) / 2 + 7) / 8, ((renderExtent.height + 1) / 2 + 7) / 8, 1);   // (a 2x2 block a thread)
    toScene(VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT);
}

// THE RAIN SHEETS' NEAR LIGHT PIPELINE (ADR-0668): rain_light.comp over set 0 (mesh.frag's) and a set of its own
bool VulkanRenderer::Impl::ensureRainLightPipeline() {
    if (rainLightPipe) return true;
    if (rainLightFailed) return false;
    rainLightFailed = true;
    VkDescriptorSetLayoutBinding b{};
    b.binding = 0;
    b.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    b.descriptorCount = 1;
    b.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = 1;
    li.pBindings = &b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &rainLightSetLayout) != VK_SUCCESS) return false;
    VkDescriptorPoolSize sz{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, MAX_FRAMES_IN_FLIGHT};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = MAX_FRAMES_IN_FLIGHT;
    pi.poolSizeCount = 1;
    pi.pPoolSizes = &sz;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &rainLightPool) != VK_SUCCESS) return false;
    std::array<VkDescriptorSetLayout, MAX_FRAMES_IN_FLIGHT> sls;
    sls.fill(rainLightSetLayout);
    VkDescriptorSetAllocateInfo a{};
    a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    a.descriptorPool = rainLightPool;
    a.descriptorSetCount = MAX_FRAMES_IN_FLIGHT;
    a.pSetLayouts = sls.data();
    if (vkAllocateDescriptorSets(device, &a, rainLightSets.data()) != VK_SUCCESS) return false;
    const VkDescriptorSetLayout both[2] = {descriptorSetLayout, rainLightSetLayout};
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 2;
    pl.pSetLayouts = both;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &rainLightLayout) != VK_SUCCESS) return false;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/rain_light.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = rainLightLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &rainLightPipe);
    vkDestroyShaderModule(device, mod, nullptr);
    if (r != VK_SUCCESS) {
        rainLightPipe = VK_NULL_HANDLE;
        LOG_WARN << "[vulkan] the rain sheets' light pipeline could not be built (rain_light.comp.spv): lit a pixel";
        return false;
    }
    rainLightFailed = false;
    LOG_INFO << "[vulkan] rain sheets' near light ready (rain_light.comp)";
    return true;
}

// THE RAIN SHEETS' NEAR LIGHT (ADR-0668), before the scene pass: rain_light.comp into the picture set 0 binding 27
// holds. The picture goes to GENERAL on its first frame whether or not the pass runs (set 0 names it so); mesh.frag
// reads it only when g.rainLit.x says it was written this frame.
void VulkanRenderer::Impl::recordRainLight(VkCommandBuffer cmd) {
    if (!rainLightImage) return;
    VkImageMemoryBarrier ib{};
    ib.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    ib.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    ib.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    ib.image = rainLightImage;
    ib.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    // (last frame's scene pass read it before this one writes; the first frame, from nothing)
    ib.srcAccessMask = rainLightGeneral ? VK_ACCESS_SHADER_READ_BIT : 0;
    ib.dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    ib.oldLayout = rainLightGeneral ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_UNDEFINED;
    ib.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    if (!rainLightGeneral || rainLightFrame)
        vkCmdPipelineBarrier(cmd, rainLightGeneral ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT : VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                             VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &ib);
    rainLightGeneral = true;
    if (!rainLightFrame) return;
    const std::size_t f = static_cast<std::size_t>(currentFrame);
    const VkDescriptorImageInfo out{VK_NULL_HANDLE, rainLightView, VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet w{};
    w.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    w.dstSet = rainLightSets[f];
    w.dstBinding = 0;
    w.descriptorCount = 1;
    w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    w.pImageInfo = &out;
    vkUpdateDescriptorSets(device, 1, &w, 0, nullptr);
    const uint32_t frameSlot = 0;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rainLightPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rainLightLayout, 0, 1, &descriptorSets[f], 1, &frameSlot);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rainLightLayout, 1, 1, &rainLightSets[f], 0, nullptr);
    const uint32_t w8 = 4u * std::max(1u, (renderExtent.width + 7) / 8), h8 = std::max(1u, (renderExtent.height + 7) / 8);
    vkCmdDispatch(cmd, (w8 + 7) / 8, (h8 + 7) / 8, 1);
    // (written, read next by the scene pass's fragments)
    ib.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    ib.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    ib.oldLayout = ib.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1,
                         &ib);
}

void VulkanRenderer::setReflectionProbes(const std::vector<ReflectionProbe>& probes) {
    const std::size_t n = std::min<std::size_t>(probes.size(), Impl::kMaxProbes);
    for (std::size_t i = 0; i < n; ++i) {
        const bool same = i < impl->probes.size() && (impl->probes[i].position - probes[i].position).lengthSquared() < 1e-6;
        if (!same) { impl->probeFaces[i] = 0; impl->probeLit[i] = 0; }
    }
    for (std::size_t i = n; i < Impl::kMaxProbes; ++i) { impl->probeFaces[i] = 0; impl->probeLit[i] = 0; }
    impl->probes.assign(probes.begin(), probes.begin() + static_cast<std::ptrdiff_t>(n));
    buildProbeGrid(impl->probes, impl->probeGrid);
}

// A REFLECTION PROBE'S FACE (ADR-0372): its camera (90 degrees, square, reverse-Z like the frame's) into the next free
// capture slot; the draws until endProbeFace are its
void VulkanRenderer::beginProbeFace(uint32_t probe, int face, const Vec3& eye) {
    if (impl->captureCount >= impl->captures.size() || !impl->probeCulled) { impl->captureActive = -2; return; }
    Impl::ProbeCaptureSlot& slot = impl->captures[impl->captureCount];
    slot.probe = probe;
    slot.face = face;
    slot.eye = eye;
    slot.items.clear();
    Vec3 fwd, up;
    probeFaceBasis(face, fwd, up);
    const Mat4 view = Mat4::lookAt(eye, eye + fwd, up);
    Mat4 proj = Mat4::perspective(3.14159265358979 * 0.5, 1.0, 0.1, 600.0);
    Mat4 reverseZ;
    reverseZ.m[2][2] = -1.0;
    reverseZ.m[2][3] = 1.0;
    proj = reverseZ * proj;
    packMat4(proj * view, slot.vp, /*flipY=*/true);
    packMat4(view, slot.view, /*flipY=*/false);
    impl->captureActive = static_cast<int>(impl->captureCount++);
}

void VulkanRenderer::endProbeFace() { impl->captureActive = -1; }

bool VulkanRenderer::measuredSceneLuminance(float& log2Units) const {
    if (!impl->lumValid) return false;
    log2Units = impl->lumLog2;
    return true;
}

bool VulkanRenderer::measuredSceneHighlight(float& log2Units) const {
    if (!impl->lumValid) return false;
    log2Units = impl->lumHighLog2;
    return true;
}

// THE PHYSICAL SKY's tables (ADR-0367): uploaded as RGBA16F, and the sky-view pass pointed at them
void VulkanRenderer::setSkyTables(const float* transmittance, int tw, int th, const float* multiScatter, int mw, int mh) {
    if (!impl->device || !transmittance || !multiScatter) return;
    vkDeviceWaitIdle(impl->device);   // (the old tables may be in use)
    if (impl->skyTransTex.valid()) removeTexture(impl->skyTransTex);
    if (impl->skyMsTex.valid()) removeTexture(impl->skyMsTex);
    impl->skyTransTex = uploadTextureHDR(tw, th, 3, transmittance);
    impl->skyMsTex = uploadTextureHDR(mw, mh, 3, multiScatter);
    GpuTexture* tr = impl->textures.get(impl->skyTransTex);
    GpuTexture* ms = impl->textures.get(impl->skyMsTex);
    if (!tr || !ms || !tr->view || !ms->view || !impl->ensureSkyView()) {
        LOG_WARN("[vulkan] physical sky: the tables did not upload; the procedural sky stands");
        return;
    }
    VkDescriptorImageInfo img[3]{};
    img[0].imageView = impl->skyViewView;
    img[0].imageLayout = VK_IMAGE_LAYOUT_GENERAL;
    img[1].sampler = impl->brdfLutSampler;
    img[1].imageView = tr->view;
    img[1].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    img[2] = img[1];
    img[2].imageView = ms->view;
    VkWriteDescriptorSet w[3]{};
    for (int k = 0; k < 3; ++k) {
        w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[k].dstSet = impl->skySet;
        w[k].dstBinding = static_cast<uint32_t>(k);
        w[k].descriptorCount = 1;
        w[k].descriptorType = k == 0 ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        w[k].pImageInfo = &img[k];
    }
    vkUpdateDescriptorSets(impl->device, 3, w, 0, nullptr);
    impl->updateSkyDescriptors();
    LOG_INFO("[vulkan] physical sky: tables %dx%d and %dx%d uploaded", tw, th, mw, mh);
}

void VulkanRenderer::setTerrainHorizon(TextureHandle map, float originX, float originZ,
                                       float extent, float encodeLo, float encodeHi) {
    GpuTexture* t = impl->textures.get(map);
    if (impl->device) vkDeviceWaitIdle(impl->device);   // descriptor in-use safety
    const bool on = t && t->view && extent > 0.0f;
    impl->horizonView = on ? t->view : VK_NULL_HANDLE;
    impl->cpuGlobals.terrainHorizon[0] = originX;
    impl->cpuGlobals.terrainHorizon[1] = originZ;
    impl->cpuGlobals.terrainHorizon[2] = on ? 1.0f / extent : 0.0f;
    impl->cpuGlobals.terrainHorizon[3] = on ? 1.0f : 0.0f;
    impl->cpuGlobals.terrainHorizon2[0] = encodeLo;
    impl->cpuGlobals.terrainHorizon2[1] = encodeHi - encodeLo;
    impl->cpuGlobals.terrainHorizon2[2] = 0.0f;
    impl->cpuGlobals.terrainHorizon2[3] = 0.0f;
    impl->updateGlobalHorizonDescriptor();
}

void VulkanRenderer::setCloudMap(TextureHandle map, double originX, double originZ, float extent) {
    GpuTexture* t = impl->textures.get(map);
    const bool on = t && t->view && extent > 0.0f;
    impl->cloudMapView = on ? t->view : VK_NULL_HANDLE;
    impl->cloudMapRect[0] = static_cast<float>(originX);
    impl->cloudMapRect[1] = static_cast<float>(originZ);
    impl->cloudMapRect[2] = on ? 1.0f / extent : 0.0f;
    impl->cloudMapRect[3] = on ? 1.0f : 0.0f;
    for (bool& s : impl->cloudMapStale) s = true;
    for (bool& s : impl->cloudShadowStale) s = true;
}

void VulkanRenderer::setTerrainNormalMap(TextureHandle map, float originX, float originZ, float extent,
                                         float fadeStart, float fadeEnd) {
    GpuTexture* t = impl->textures.get(map);
    const bool on = t && t->view && extent > 0.0f;
    if ((on ? t->view : VK_NULL_HANDLE) != impl->terrainNormalView) {
        if (impl->device) vkDeviceWaitIdle(impl->device);   // descriptor in-use safety
        impl->terrainNormalView = on ? t->view : VK_NULL_HANDLE;
        impl->updateGlobalTerrainNormalDescriptor();
    }
    impl->cpuGlobals.terrainNormal[0] = originX;
    impl->cpuGlobals.terrainNormal[1] = originZ;
    impl->cpuGlobals.terrainNormal[2] = on ? 1.0f / extent : 0.0f;
    impl->cpuGlobals.terrainNormal[3] = on ? 1.0f : 0.0f;
    impl->cpuGlobals.terrainNormal2[0] = fadeStart;
    impl->cpuGlobals.terrainNormal2[1] = 1.0f / std::max(1.0f, fadeEnd - fadeStart);
}

void VulkanRenderer::setTerrainSurfaceMaps(TextureHandle cover, TextureHandle macro, float originX, float originZ, float extent,
                                           float fadeStart, float fadeEnd) {
    GpuTexture* c = impl->textures.get(cover);
    GpuTexture* m = impl->textures.get(macro);
    const bool on = c && c->view && m && m->view && extent > 0.0f;
    if ((on ? c->view : VK_NULL_HANDLE) != impl->terrainCoverView || (on ? m->view : VK_NULL_HANDLE) != impl->terrainMacroView) {
        if (impl->device) vkDeviceWaitIdle(impl->device);   // descriptor in-use safety
        impl->terrainCoverView = on ? c->view : VK_NULL_HANDLE;
        impl->terrainMacroView = on ? m->view : VK_NULL_HANDLE;
        impl->updateGlobalTerrainNormalDescriptor();
    }
    impl->cpuGlobals.terrainSurface[0] = originX;
    impl->cpuGlobals.terrainSurface[1] = originZ;
    impl->cpuGlobals.terrainSurface[2] = on ? 1.0f / extent : 0.0f;
    impl->cpuGlobals.terrainSurface[3] = on ? 1.0f : 0.0f;
    impl->cpuGlobals.terrainSurface2[0] = fadeStart;
    impl->cpuGlobals.terrainSurface2[1] = 1.0f / std::max(1.0f, fadeEnd - fadeStart);
}

void VulkanRenderer::removeTexture(TextureHandle handle) {
    GpuTexture* t = impl->textures.get(handle);
    if (!t) return;
    impl->retiredTextures.push_back({*t, impl->frameCounter});
    impl->textures.erase(handle);
}

RenderStats VulkanRenderer::getRenderStats() const { return impl->stats; }
const OcclusionDepth* VulkanRenderer::occlusionDepth() const {
    // (none while a scene capture collects, ADR-0660: a building the occlusion hides is drawn as a shadow-only caster,
    // which the capture leaves out with the shadow proxies -- the reference renderer then lacked every hidden building,
    // and with them the shadows and the bounce they give)
    if (impl->sceneFramesLeft > 0) return nullptr;
    return impl->occSnapshot.valid ? &impl->occSnapshot : nullptr;
}
int VulkanRenderer::shadowCascades(CascadeFit* out) const {
    for (int c = 0; c < impl->activeCascadeCount; ++c) out[c] = impl->cascadeFits[c];
    return impl->activeCascadeCount;
}
bool VulkanRenderer::rainReach(CascadeFit& out) const {
    // (only on a frame the map is drawn: setLights has just decided it -- between, nothing extra is kept for it)
    if (!impl->rainOn || !impl->rainRedraw) return false;
    out = impl->rainFit;
    out.own = true;
    return true;
}

void VulkanRenderer::beginFrame() {
    {   // THE UPSCALER'S PRESET (ADR-0664): a new one is a new render size -- the swapchain's recreation, next frame
        const int want = impl->runnableUpscaleMode(upscaleMode);   // (DLSS's fall back where it cannot run: ADR-0665)
        if (want != impl->upscaleMode) {
            impl->upscaleMode = want;
            impl->framebufferResized = true;
        }
    }
    impl->stats = RenderStats{};
    impl->drawQueue.clear();
    impl->captureCount = 0;     // (the probe faces: ADR-0372)
    impl->captureActive = -1;
    impl->uiQuads.clear();   // (the systems submit theirs in render, after this)
    impl->instanceData.clear();
    impl->prevInstanceData.clear();
#ifdef RT_ENABLE_IMGUI
    // Backend new-frame here; the GLFW new-frame ran in Window::pollEvents, and
    // ImGui::NewFrame() must come after both (mirrors the Metal backend).
    if (impl->imguiInitialized) {
        ImGui_ImplVulkan_NewFrame();
        // Window::pollEvents normally runs ImGui_ImplGlfw_NewFrame first (it sets
        // io.DisplaySize from the window size). But beginFrame also fires via the
        // window draw callback during show/resize — before pollEvents has run this
        // frame — leaving DisplaySize at ImGui's (-1,-1) default, which asserts in
        // NewFrame(). Fall back to the swapchain extent when it's unset; a normal
        // frame's GLFW new-frame then restores the proper logical size + DPI scale.
        ImGuiIO& io = ImGui::GetIO();
        if (io.DisplaySize.x < 0.0f || io.DisplaySize.y < 0.0f)
            io.DisplaySize = ImVec2(static_cast<float>(impl->swapchainExtent.width),
                                    static_cast<float>(impl->swapchainExtent.height));
        ImGui::NewFrame();
    }
#endif
}

void VulkanRenderer::setCamera(const CameraState& camera) {
    Mat4 view = Mat4::lookAt(camera.position, camera.target, camera.up);
    float aspect = impl->renderExtent.height > 0
                       ? static_cast<float>(impl->renderExtent.width) /
                             static_cast<float>(impl->renderExtent.height)
                       : camera.aspectRatio;
    Mat4 proj;
    if (camera.projection == CameraProjection::Orthographic) {
        proj = Mat4::orthographic(camera.orthoHeight, aspect, camera.nearPlane, camera.farPlane);
    } else {
        proj = Mat4::perspective(camera.fovDegrees * 3.14159265358979 / 180.0, aspect,
                                 camera.nearPlane, camera.farPlane);
    }
    // Reverse-Z: remap clip depth so the near plane is at NDC z=1 and the far
    // plane at z=0. With a float depth buffer this puts the precision where it's
    // needed (distant geometry no longer z-fights — fixes CDLOD terrain flicker),
    // matching the Metal backend. R: clip.z' = clip.w - clip.z.
    Mat4 reverseZ;
    reverseZ.m[2][2] = -1.0;
    reverseZ.m[2][3] = 1.0;
    proj = reverseZ * proj;

    Mat4 vp = proj * view;
    packMat4(view, impl->cpuGlobals.view, /*flipY=*/false);   // for view-space depth

    // The clip transform with the Vulkan y-flip (Flip negates clip row 1; it is its own inverse).
    Mat4 flip;
    flip.m[1][1] = -1.0;
    const Mat4 flippedVP = flip * vp;

    // TEMPORAL ANTI-ALIASING (ADR-0661): the camera shifted by this frame's sub-pixel jitter, in what draws the frame
    // (viewProjection) and what reads its depth back into the world (invViewProjection, the occlusion's projection).
    // The shadow cascades, the glass map, the occlusion readback and the clouds keep the un-jittered matrices
    // (camViewProj, frameViewProj): jitter there would make shadows swim and the clouds' own history smear.
    if (impl->taaHaveCamera && taaCameraCut(impl->taaPrevCamera, camera, 25.0)) resetTemporalHistory();
    impl->taaCamera = camera;
    static const bool taaOff = [] { const char* e = std::getenv("RT_TAA"); return e && e[0] == '0'; }();
    // (debug view 19, the motion (ADR-0662), is drawn BY the resolve pass: it runs, and shows the motion target)
    // (upscaling, FSR 2 takes the resolve's place: ADR-0664; the debug views and the wireframe draw at render size)
    impl->fsrFrame = impl->fsrLive && debugView == 0 && wireframe == 0;
    impl->dlssFrame = impl->dlssLive && debugView == 0 && wireframe == 0;   // (DLSS likewise: ADR-0665)
    impl->taaFrame = !impl->fsrFrame && !impl->dlssFrame && !taaOff && temporalAAEnabled &&
                     (debugView == 0 || debugView == kMotionView || debugView == kTaaMaskView) && wireframe == 0 &&
                     impl->taaPipeline != VK_NULL_HANDLE;
    // (view 20, the guards (ADR-0663), is the resolve itself showing its mask: the history's alpha stays true, its
    //  colour is the picture -- so leaving the view starts the history afresh)
    if (impl->taaMaskView && debugView != kTaaMaskView) impl->taaHistValid = false;
    impl->taaMaskView = debugView == kTaaMaskView;
    impl->taaGuards = taaGuards;
    if (!impl->taaFrame) impl->taaHistValid = false;   // (back on later: it starts afresh, not from a stale image)
    if (debugView == kMotionView) impl->taaHistValid = false;   // (the motion view writes the history: not a frame)
    double jx = 0.0, jy = 0.0;
    if (impl->taaFrame) {
        taaJitterPixels(impl->taaPhase, jx, jy);
    }
#ifdef RT_HAVE_FSR2
    if (impl->fsrFrame) {   // (FSR 2's own sequence: longer, as more display pixels share each render pixel)
        const int32_t phases = ffxFsr2GetJitterPhaseCount(static_cast<int32_t>(impl->renderExtent.width),
                                                          static_cast<int32_t>(impl->swapchainExtent.width));
        float fx = 0.0f, fy = 0.0f;
        ffxFsr2GetJitterOffset(&fx, &fy, static_cast<int32_t>(impl->fsrPhase % static_cast<uint64_t>(std::max(phases, 1))), phases);
        impl->fsrJitterPx[0] = fx;
        impl->fsrJitterPx[1] = fy;
        jx = fx;
        jy = fy;
    }
#endif
    if (impl->dlssFrame) {   // (DLSS: a Halton sequence as long as FSR 2's rule, 8 x (display / render)^2, ADR-0665)
        const double ratio = static_cast<double>(impl->swapchainExtent.width) / std::max(1u, impl->renderExtent.width);
        const uint64_t phases = static_cast<uint64_t>(std::max(8.0, std::ceil(8.0 * ratio * ratio)));
        const uint32_t i = static_cast<uint32_t>(impl->dlssPhase % phases) + 1u;
        jx = haltonRadicalInverse(i, 2) - 0.5;
        jy = haltonRadicalInverse(i, 3) - 0.5;
        impl->fsrJitterPx[0] = static_cast<float>(jx);
        impl->fsrJitterPx[1] = static_cast<float>(jy);
    }
    const bool jittered = impl->taaFrame || impl->fsrFrame || impl->dlssFrame;
    jx *= 2.0 / std::max(1u, impl->renderExtent.width);    // pixels -> device units (2 across the screen)
    jy *= 2.0 / std::max(1u, impl->renderExtent.height);
    const Mat4 jitter = taaJitterMatrix(jx, jy);
    const Mat4 drawnVP = jittered ? jitter * flippedVP : flippedVP;
    packMat4(drawnVP, impl->cpuGlobals.viewProjection, /*flipY=*/false);
    packMat4(flippedVP, impl->cpuGlobals.viewProjectionNoJitter, /*flipY=*/false);
    const Mat4& prevVP = impl->taaHavePrev ? impl->taaPrevViewProj : flippedVP;
    packMat4(prevVP, impl->cpuGlobals.prevViewProjection, /*flipY=*/false);
    packMat4(taaReprojection(prevVP, flippedVP), impl->cpuGlobals.taaReproject, /*flipY=*/false);
    impl->cpuGlobals.taaJitter[0] = static_cast<float>(jx);
    impl->cpuGlobals.taaJitter[1] = static_cast<float>(jy);
    impl->cpuGlobals.taaJitter[2] = jittered ? 1.0f : 0.0f;
    impl->cpuGlobals.taaJitter[3] = std::exp2(impl->detailBias);   // (the procedural detail's footprint scale: ADR-0666)
    impl->taaCurViewProj = flippedVP;

    // Inverse of the drawn clip transform, so the skybox/IBL ray reconstruction is the exact inverse of what geometry
    // uses.
    Mat4 invFlippedVP = drawnVP.inverse();
    // ...and of the flipped projection alone, for the ambient occlusion's view-space positions (gtao.frag, ADR-0651)
    packMat4((jittered ? jitter * flip * proj : flip * proj).inverse(), impl->aoInvProjection, /*flipY=*/false);
    impl->aoFocal = static_cast<float>(proj.m[1][1]);
    impl->frameViewProj = flippedVP;
    impl->frameEye = camera.position;
    impl->frameForward = normalize(camera.target - camera.position);
    packMat4(invFlippedVP, impl->cpuGlobals.invViewProjection, /*flipY=*/false);
    impl->cpuGlobals.cameraPosition[0] = static_cast<float>(camera.position.x);
    impl->cpuGlobals.cameraPosition[1] = static_cast<float>(camera.position.y);
    impl->cpuGlobals.cameraPosition[2] = static_cast<float>(camera.position.z);
    impl->cpuGlobals.cameraPosition[3] = 1.0f;

    // Captured for the cascade fit in setLights (un-flipped, reverse-Z VP).
    impl->camViewProj = vp;
    impl->camView = view;
    impl->camTanHalfY = static_cast<float>(std::tan(camera.fovDegrees * 3.14159265358979 / 360.0));
    impl->camAspect = aspect;
    impl->camPos = camera.position;
    impl->camNear = camera.nearPlane;
    impl->camFar = camera.farPlane;

    // Lens effects from the active camera (applied in composite).
    impl->lensK1 = static_cast<float>(camera.lens.distortionK1);
    impl->lensK2 = static_cast<float>(camera.lens.distortionK2);
    impl->lensCA = static_cast<float>(camera.lens.chromaticAberration);
    impl->lensVignette = static_cast<float>(camera.lens.vignette);
    impl->lensAspect = aspect;

    // Depth-of-field inputs (thin-lens). cocScale is derived per-frame in recordDof
    // from the framebuffer height and sensorHeight.
    impl->dofFocusDistance = static_cast<float>(camera.lens.focusDistance);
    impl->dofFocalLength = static_cast<float>(camera.lens.focalLength / 1000.0);   // mm → m
    impl->dofAperture = static_cast<float>(camera.lens.apertureDiameter());        // meters
    impl->dofSensorHeight = static_cast<float>(camera.lens.sensorHeight);          // mm
}

// FORGET THE TEMPORAL HISTORY (ADR-0661): the next resolve starts from its own frame. The clouds' history goes too (a
// cut is a cut for both).
int VulkanRenderer::upscaleModeRunning() const { return impl->upscaleMode; }

void VulkanRenderer::resetTemporalHistory() {
    impl->fsrReset = true;           // (FSR 2's history too: ADR-0664)
    impl->dlssReset = true;          // (and DLSS's: ADR-0665)
    impl->prevWindValid = false;     // (the motion's last-frame clocks: ADR-0662)
    impl->crowdPrevValid = false;
    impl->seaClockHad = false;
    impl->taaHistValid = false;
    impl->taaHavePrev = false;
    impl->cloudHistValid = false;
}

// CLUSTERED LIGHTS (ADR-0361), on by default since ADR-0363; RT_CLUSTERED=0 is the forward A/B (the fixed 32)
static bool clusteredLights() {
    static const bool on = [] { const char* e = std::getenv("RT_CLUSTERED"); return !(e && std::string(e) == "0"); }();
    return on;
}
int VulkanRenderer::lightCapacity() const { return clusteredLights() ? static_cast<int>(Impl::kClusterMaxLights) : 31; }

void VulkanRenderer::setLights(const SceneLighting& lighting) {
    if (impl->sceneFramesLeft > 0) impl->sceneLights = lighting;   // (the scene capture's lights, ADR-0656)
    float amb = lighting.ambientMultiplier;
    impl->cpuGlobals.ambient[0] = static_cast<float>(lighting.ambientTint.x) * amb;
    impl->cpuGlobals.ambient[1] = static_cast<float>(lighting.ambientTint.y) * amb;
    impl->cpuGlobals.ambient[2] = static_cast<float>(lighting.ambientTint.z) * amb;
    // facade glass reflectance scale (mesh.frag): 2 by default, RT_GLASS_REFLECT=1 for the old glass. (3 was chosen
    // when the reflections were the sky's alone; with the probes' and the rays' sharp street in it, Glenn, 2026-11-08:
    // "a bit overpowering on the buildings that reflect/raytrace them")
    static const float glassReflect = [] { const char* e = std::getenv("RT_GLASS_REFLECT"); const float v = e ? static_cast<float>(std::atof(e)) : 2.0f; return v > 0.0f ? v : 2.0f; }();
    impl->cpuGlobals.ambient[3] = glassReflect;
    // the far trees' self-shadow (mesh.frag impostorSelfShadow): RT_IMPOSTOR_SELF_SHADOW=0 for the A/B (z = 1: off)
    static const bool impSelfOff = [] { const char* e = std::getenv("RT_IMPOSTOR_SELF_SHADOW"); return e && std::string(e) == "0"; }();
    impl->cpuGlobals.terrainHorizon2[2] = impSelfOff ? 1.0f : 0.0f;
    // the grass shaded to its ground's slope (mesh.frag): RT_GRASS_GROUND=0 for the old bend to the sky (w = 1: off)
    static const bool grassGroundOff = [] { const char* e = std::getenv("RT_GRASS_GROUND"); return e && std::string(e) == "0"; }();
    impl->cpuGlobals.terrainHorizon2[3] = grassGroundOff ? 1.0f : 0.0f;
    // the ground's surface relief (mesh.frag, ADR-0207): RT_TERRAIN_DETAIL=0 for the smooth ground (z = 1: off)
    static const bool terrainDetailOff = [] { const char* e = std::getenv("RT_TERRAIN_DETAIL"); return e && std::string(e) == "0"; }();
    impl->cpuGlobals.terrainNormal2[2] = terrainDetailOff ? 1.0f : 0.0f;
    {
        // RT_GLASS=old: the old glass; RT_GLASS=none: panes drawn as nothing (the reference a pane is measured against)
        static const float glassMode = [] {
            const char* e = std::getenv("RT_GLASS");
            return !e ? 1.0f : std::string(e) == "old" ? 0.0f : std::string(e) == "none" ? 2.0f : 1.0f;
        }();
        float* A = impl->cpuGlobals.viewerBoxA;
        float* B = impl->cpuGlobals.viewerBoxB;
        const Vec3 u = lighting.viewerBoxAxisU;
        const Real ul = std::sqrt(u.x * u.x + u.z * u.z);
        const bool box = lighting.viewerBoxValid && ul > 1e-6;
        A[0] = static_cast<float>(lighting.viewerBoxCentre.x);
        A[1] = static_cast<float>(lighting.viewerBoxCentre.y);
        A[2] = static_cast<float>(lighting.viewerBoxCentre.z);
        A[3] = box ? static_cast<float>(lighting.viewerBoxHalf.x) : 0.0f;
        B[0] = box ? static_cast<float>(u.x / ul) : 1.0f;
        B[1] = box ? static_cast<float>(u.z / ul) : 0.0f;
        B[2] = static_cast<float>(lighting.viewerBoxHalf.z);
        B[3] = static_cast<float>(lighting.viewerBoxHalf.y);
        impl->cpuGlobals.glassMode[0] = glassMode;
        impl->cpuGlobals.glassMode[1] = lighting.viewerCeilingY;   // (0: none)
        impl->cpuGlobals.glassMode[2] = impl->cpuGlobals.glassMode[3] = 0.0f;
    }

    // Procedural sky (ADR-0016) → skybox + analytic IBL. HDR equirect mode is a
    // later refinement, so envMode is always procedural (0) for now.
    const ProceduralSky& sky = lighting.sky;
    Vec3 sd = normalize(sky.sunDirection);
    auto set3 = [](float* d, const Vec3& v, float w) {
        d[0] = static_cast<float>(v.x); d[1] = static_cast<float>(v.y);
        d[2] = static_cast<float>(v.z); d[3] = w;
    };
    set3(impl->cpuGlobals.skySunDir, sd, sky.sunDiscIntensity);
    set3(impl->cpuGlobals.skyMoonDir, normalize(sky.moonDirection), sky.moonDiscIntensity);
    set3(impl->cpuGlobals.skyMoonSun, normalize(sky.sunTrueDirection), sky.moonIllumination);
    std::memcpy(impl->cpuGlobals.skyMoonLook, sky.moonLook, sizeof(sky.moonLook));
    set3(impl->cpuGlobals.skyCelX, sky.celestialX, 0.0f);
    set3(impl->cpuGlobals.skyCelY, sky.celestialY, 0.0f);
    set3(impl->cpuGlobals.skyCelZ, sky.celestialZ, 0.0f);
    impl->cpuGlobals.skyStars[0] = sky.starVisibility;
    impl->cpuGlobals.skyStars[1] = sky.milkyWay;
    impl->cpuGlobals.skyStars[2] = 0.0f;
    impl->cpuGlobals.skyStars[3] = 0.0f;
    impl->cpuGlobals.skyCity[0] = static_cast<float>(sky.cityDirection.x);
    impl->cpuGlobals.skyCity[1] = static_cast<float>(sky.cityDirection.z);
    impl->cpuGlobals.skyCity[2] = sky.lightPollution;
    impl->cpuGlobals.skyCity[3] = 0.0f;
    set3(impl->cpuGlobals.skySunColor, sky.sunColor, sky.sunGlowIntensity);   // w: wide glow
    set3(impl->cpuGlobals.skyZenith, sky.zenithColor, 0.0f);
    set3(impl->cpuGlobals.skyHorizon, sky.horizonColor, 0.0f);
    set3(impl->cpuGlobals.skyGround, sky.groundColor, 0.0f);
    impl->cpuGlobals.skyCloud[0] = sky.cloudCoverage;
    impl->cpuGlobals.skyCloud[1] = sky.cloudsEnabled ? sky.cloudDensity : 0.0f;
    impl->cpuGlobals.skyCloud[2] = sky.cloudScale;
    // Volumetric clouds (cinematic-sky): the slab retires the 2D FBM overlay
    // while active — mirrors the Metal setLights.
    static const bool noClouds = std::getenv("RT_NO_CLOUDS") != nullptr;
    impl->cloudParams = lighting.volumetricClouds;
    impl->cloudsActive = lighting.volumetricClouds.enabled && volumetricCloudsEnabled &&
                         !noClouds && impl->cloudMarchPipeline != VK_NULL_HANDLE;
    if (impl->cloudsActive) impl->cpuGlobals.skyCloud[1] = 0.0f;
    if (!impl->cloudsAnnounced) {
        impl->cloudsAnnounced = true;
        LOG_INFO("[clouds] volumetric=%d (opt-in=%d pipeline=%d) — 2D FBM overlay %s",
                 impl->cloudsActive ? 1 : 0, lighting.volumetricClouds.enabled ? 1 : 0,
                 impl->cloudMarchPipeline != VK_NULL_HANDLE ? 1 : 0,
                 impl->cloudsActive ? "off" : (sky.cloudsEnabled ? "ON" : "off"));
    }
    impl->cpuGlobals.skyCloud[3] = sky.cloudTime;
    // envMode: 1 = HDR equirect (when bound and the live toggle is on), else 0 = procedural.
    impl->cpuGlobals.counts[2] = (impl->envBound && environmentMapEnabled) ? 1 : 0;
    // THE PHYSICAL SKY (ADR-0367): envMode 2 once its view is being drawn and the sets point at it
    impl->skyFrame = lighting.physicalSky;
    impl->skyPhysicalOn = lighting.physicalSky.enabled && impl->skyPipe != VK_NULL_HANDLE && impl->cpuGlobals.counts[2] == 0;
    if (impl->skyPhysicalOn && impl->skyViewGeneral && !impl->pendingSkyDescriptors) impl->cpuGlobals.counts[2] = 2;
    {
        const PhysicalSkyFrame& f = lighting.physicalSky;
        impl->cpuGlobals.skyPhysical[0] = f.groundRadius;
        impl->cpuGlobals.skyPhysical[1] = f.cameraHeight;
        impl->cpuGlobals.skyPhysical[2] = f.lightTop;
        impl->cpuGlobals.skyPhysical[3] = std::cos(f.sunAngularRadius);
        impl->cpuGlobals.skyPhysical2[0] = f.sunDisc;
        impl->cpuGlobals.skyPhysical2[1] = f.otherTop;
        impl->cpuGlobals.skyPhysical2[2] = f.topRadius;
        impl->cpuGlobals.skyPhysical2[3] = static_cast<float>(impl->renderExtent.width);   // (the aerial volume's uv)
        impl->cpuGlobals.skyPhysical3[0] = f.lightIsSun ? 1.0f : 0.0f;
        impl->cpuGlobals.skyPhysical3[1] = f.celestialScale;
        impl->cpuGlobals.skyPhysical3[2] = f.emissionScale;
        impl->cpuGlobals.skyPhysical3[3] = f.cityGlowScale;
        impl->cpuGlobals.skyPhysical4[0] = static_cast<float>(f.rayleigh.x);
        impl->cpuGlobals.skyPhysical4[1] = static_cast<float>(f.rayleigh.y);
        impl->cpuGlobals.skyPhysical4[2] = static_cast<float>(f.rayleigh.z);
        impl->cpuGlobals.skyPhysical4[3] = f.rayleighHeight;
        impl->cpuGlobals.skyPhysical5[0] = f.mieExtinction;
        impl->cpuGlobals.skyPhysical5[1] = f.mieHeight;
        // (the real air's own haze: the level's `aerial` was a multiplier tuned for the old Metal sky -- 4x drowned every
        // range past ~20 km. RT_AERIAL=<x> scales it for an A/B.)
        static const float aerialScale = [] { const char* e = std::getenv("RT_AERIAL"); return e ? static_cast<float>(std::atof(e)) : 1.0f; }();
        impl->cpuGlobals.skyPhysical5[2] = aerialScale;
        impl->cpuGlobals.aerialRange[0] = Impl::kAerialFar;
        impl->cpuGlobals.skyPhysical5[3] = static_cast<float>(impl->renderExtent.height);
        for (int k = 0; k < 9; ++k) {
            impl->cpuGlobals.skySH[k][0] = static_cast<float>(f.irradianceSH[k].x);
            impl->cpuGlobals.skySH[k][1] = static_cast<float>(f.irradianceSH[k].y);
            impl->cpuGlobals.skySH[k][2] = static_cast<float>(f.irradianceSH[k].z);
            impl->cpuGlobals.skySH[k][3] = 0.0f;
        }
        // RT_SKYCUBE: 0 the old path (the dome sampled toward N and R), 1 the harmonics only, 2 the cube only; else both
        static const int cubeMode = [] {
            const int m = [] { const char* e = std::getenv("RT_SKYCUBE"); return e ? std::atoi(e) : 3; }();
            return (m >= 0 && m <= 2) ? m : 3;
        }();
        impl->cpuGlobals.skySH[0][3] = (cubeMode & 1) ? 1.0f : 0.0f;   // the harmonics
        impl->cpuGlobals.skySH[1][3] = (cubeMode & 2) ? 1.0f : 0.0f;   // the cube
    }
    impl->sceneExposure = lighting.exposure;

    // Aerial-perspective fog (matches Metal's lightData.fog* + the offline tracer).
    impl->cpuGlobals.fog[0] = static_cast<float>(lighting.fog.color.x);
    impl->cpuGlobals.fog[1] = static_cast<float>(lighting.fog.color.y);
    impl->cpuGlobals.fog[2] = static_cast<float>(lighting.fog.color.z);
    impl->cpuGlobals.fog[3] = lighting.fog.enabled ? lighting.fog.density : 0.0f;
    impl->underwater = lighting.underwater;

    int n = 0;
    auto setColor = [](float* dst, const Vec3& c, float w) {
        dst[0] = static_cast<float>(c.x);
        dst[1] = static_cast<float>(c.y);
        dst[2] = static_cast<float>(c.z);
        dst[3] = w;
    };

    // Directional sun (type 1): intensity in positionIntensity.w, dir normalized.
    if (n < 32) {
        GpuLight& l = impl->cpuGlobals.lights[n++];
        setColor(l.positionIntensity, Vec3(0, 0, 0), lighting.sun.intensity);
        setColor(l.directionInner, normalize(lighting.sun.direction), 0.0f);
        setColor(l.colorOuter, lighting.sun.color, 0.0f);
        l.typeRange[0] = 1.0f; l.typeRange[1] = 0.0f; l.typeRange[2] = 0.0f; l.typeRange[3] = 0.0f;
        setColor(l.shadow, Vec3(0, 0, 0), 0.0f);
    }
    // Point lights (type 0).
    // (a room's light, type 3, carries its box: directionInner = centre x, z, axis x, z; colorOuter.w its floor;
    // typeRange.zw the half extents; typeRange.x's fraction its height, roomLightType -- lighting_common.glsl lights only
    // inside it, ADR-0365, ADR-0657)
    auto roomBox = [](GpuLight& l, const PointLight& p) {
        if (!p.roomBox) return;
        l.directionInner[0] = p.boxCx; l.directionInner[1] = p.boxCz; l.directionInner[2] = p.boxUx; l.directionInner[3] = p.boxUz;
        l.colorOuter[3] = p.boxFloorY;
        l.typeRange[0] = roomLightType(p.boxFloorY, p.boxCeilY); l.typeRange[2] = p.boxHalfU; l.typeRange[3] = p.boxHalfV;
    };
    for (const PointLight& p : lighting.pointLights) {
        if (n >= 32) break;
        GpuLight& l = impl->cpuGlobals.lights[n++];
        setColor(l.positionIntensity, p.position, p.intensity);
        setColor(l.directionInner, Vec3(0, 0, 0), 0.0f);
        setColor(l.colorOuter, p.color, 0.0f);
        l.typeRange[0] = 0.0f; l.typeRange[1] = p.range; l.typeRange[2] = 0.0f; l.typeRange[3] = 0.0f;
        setColor(l.shadow, Vec3(0, 0, 0), 0.0f);
        l.shadow[0] = p.shadowSize;
        roomBox(l, p);
    }
    // Spot lights (type 2): cones stored as cosines.
    for (const SpotLight& s : lighting.spotLights) {
        if (n >= 32) break;
        GpuLight& l = impl->cpuGlobals.lights[n++];
        setColor(l.positionIntensity, s.position, s.intensity);
        setColor(l.directionInner, normalize(s.direction), std::cos(s.innerConeAngle));
        setColor(l.colorOuter, s.color, std::cos(s.outerConeAngle));
        l.typeRange[0] = 2.0f; l.typeRange[1] = s.range; l.typeRange[2] = 0.0f; l.typeRange[3] = 0.0f;
        setColor(l.shadow, Vec3(0, 0, 0), 0.0f);
        l.shadow[0] = s.shadowSize;
    }
    // CLUSTERED (the default; RT_CLUSTERED=0 the forward A/B): every point and spot, past the 32, into the light buffer;
    // the froxels pick for each point the camera sees (cluster_bin.comp bins them). The UBO's 32 stay as they were (the
    // sun first) for the loops that read them still (grass and leaf transmission, the water's glint) and for a point
    // the camera does not see (evaluateLighting's fallback: a probe texel or a ray's hit behind it).
    impl->clustered = clusteredLights();
    impl->clusterLights.clear();
    if (impl->clustered) {
        for (const PointLight& p : lighting.pointLights) {
            if (impl->clusterLights.size() >= Impl::kClusterMaxLights) break;
            GpuLight l{};
            setColor(l.positionIntensity, p.position, p.intensity);
            setColor(l.colorOuter, p.color, 0.0f);
            l.typeRange[1] = p.range;
            l.shadow[0] = p.shadowSize;
            roomBox(l, p);
            impl->clusterLights.push_back(l);
        }
        for (const SpotLight& sp : lighting.spotLights) {
            if (impl->clusterLights.size() >= Impl::kClusterMaxLights) break;
            GpuLight l{};
            setColor(l.positionIntensity, sp.position, sp.intensity);
            setColor(l.directionInner, normalize(sp.direction), std::cos(sp.innerConeAngle));
            setColor(l.colorOuter, sp.color, std::cos(sp.outerConeAngle));
            l.typeRange[0] = 2.0f; l.typeRange[1] = sp.range;
            l.shadow[0] = sp.shadowSize;
            impl->clusterLights.push_back(l);
        }
    }
    // RT_LIGHT_FILL=N (a measurement, not a look): pad the list to N lights -- faint points scattered within 25 m of
    // the camera, every one in range of what it sees -- so the scene pass's cost per light can be timed
    // (RT_GPU_TIMES) at 1 against 32 on the same view.
    static const int lightFill = [] { const char* e = std::getenv("RT_LIGHT_FILL"); return e ? std::atoi(e) : 0; }();
    for (int k = 0; impl->clustered && k < lightFill - 32 && impl->clusterLights.size() < Impl::kClusterMaxLights; ++k) {
        // (clustered: the fill past the 32 goes into the light buffer only -- a thousand faint points round the camera)
        GpuLight l{};
        const float a = static_cast<float>(k) * 2.39996f, r = 4.0f + 60.0f * std::sqrt(static_cast<float>(k % 997) / 997.0f);
        const float* c = impl->cpuGlobals.cameraPosition;
        setColor(l.positionIntensity, Vec3(c[0] + r * std::cos(a), c[1] - 1.0f + static_cast<float>(k % 5), c[2] + r * std::sin(a)), 0.02f);
        setColor(l.colorOuter, Vec3(1, 0.9, 0.8), 0.0f);
        l.typeRange[1] = 20.0f;
        impl->clusterLights.push_back(l);
    }
    for (int k = 0; n < std::min(lightFill, 32); ++k) {
        GpuLight& l = impl->cpuGlobals.lights[n++];
        const float a = static_cast<float>(k) * 2.39996f, r = 4.0f + 21.0f * static_cast<float>((k * 37) % 32) / 32.0f;
        const float* c = impl->cpuGlobals.cameraPosition;
        const Vec3 at(c[0] + r * std::cos(a), c[1] - 1.0f + static_cast<float>(k % 5), c[2] + r * std::sin(a));
        setColor(l.positionIntensity, at, 0.02f);
        setColor(l.directionInner, Vec3(0, 0, 0), 0.0f);
        setColor(l.colorOuter, Vec3(1, 0.9, 0.8), 0.0f);
        l.typeRange[0] = 0.0f; l.typeRange[1] = 34.0f; l.typeRange[2] = 0.0f; l.typeRange[3] = 0.0f;
        setColor(l.shadow, Vec3(0, 0, 0), 0.0f);
    }
    // RT_LIGHT_CAP=N (a measurement): only the first N (the sun first) -- the 1-light baseline
    static const int lightCap = [] { const char* e = std::getenv("RT_LIGHT_CAP"); return e ? std::atoi(e) : 32; }();
    n = std::min(n, std::max(0, lightCap));
    impl->cpuGlobals.counts[0] = n;

    // ---- THE RAIN MAP (ADR-0612, #377 step 2): straight down round the camera, while it rains there ----
    {
        const bool wasOn = impl->rainOn;
        impl->rainOn = rainAtCamera > 0.0f || wetAtCamera > 0.0f;   // (kept while the ground dries, ADR-0613)
        impl->cpuGlobals.rainMap[0] = impl->rainOn ? 1.0f : 0.0f;
        impl->cpuGlobals.rainMap[1] = rainAtCamera;
        impl->cpuGlobals.rainMap[3] = static_cast<float>(Impl::RAIN_LAYER);
        // the wet shading (ADR-0614): only while there is a map to say what the rain reached
        const float wetNow = impl->rainOn ? std::clamp(wetAtCamera, 0.0f, 1.0f) : 0.0f;
        const float wl[12] = {wetNow, wetLook.darken, wetLook.soakedAt, wetLook.filmFrom,
                              wetLook.filmRoughness, wetLook.wallFilm, wetLook.porousSmooth, wetLook.grass,
                              wetLook.metal, wetLook.glass, wetLook.paint, wetLook.foliage};
        std::memcpy(impl->cpuGlobals.wet, wl, 4 * sizeof(float));
        std::memcpy(impl->cpuGlobals.wetLook, wl + 4, 4 * sizeof(float));
        std::memcpy(impl->cpuGlobals.wetClass, wl + 8, 4 * sizeof(float));
        std::memcpy(impl->cpuGlobals.porosity, wetLook.porosity, sizeof(wetLook.porosity));
        std::memcpy(impl->cpuGlobals.film, wetLook.film, sizeof(wetLook.film));
        impl->cpuGlobals.wetFilm[0] = wetLook.filmGrass;
        impl->cpuGlobals.wetFilm[1] = wetLook.filmFoliage;
        const float pz[8] = {wetLook.puddleStart, wetLook.puddleCover, 1.0f / std::max(0.1f, wetLook.puddleDipM),
                             wetLook.puddleGutter, wetLook.puddleDarken, wetLook.ripple, wetLook.rippleM, wetLook.puddleReflect};
        std::memcpy(impl->cpuGlobals.puddles, pz, 4 * sizeof(float));
        std::memcpy(impl->cpuGlobals.puddles2, pz + 4, 4 * sizeof(float));
        std::memcpy(impl->cpuGlobals.puddle, wetLook.puddle, sizeof(wetLook.puddle));
        impl->cpuGlobals.puddles3[0] = wetLook.puddleEdge;
        impl->cpuGlobals.puddles3[1] = wetLook.puddleRim;
        std::memcpy(impl->cpuGlobals.rainDrops, rainDrops, sizeof(rainDrops));
        std::memcpy(impl->cpuGlobals.rainWind, rainWind, sizeof(rainWind));
        std::memcpy(impl->cpuGlobals.rainParts, rainParts, sizeof(rainParts));
        std::memcpy(impl->cpuGlobals.rainRings, rainRings, sizeof(rainRings));
        std::memcpy(impl->flashFrame, lightningFlash, sizeof(lightningFlash));   // (the cloud pass's, ADR-0635)
        impl->cpuGlobals.rainParts[2] = impl->rainOn ? std::clamp(puddleAtCamera, 0.0f, 1.0f) : 0.0f;   // (ADR-0634)
        impl->cpuGlobals.people[0] = wetLook.clothes;
        impl->cpuGlobals.people[1] = wetLook.clothesFilmRoughness;
        impl->cpuGlobals.wetFilm[2] = wetLook.porousFilmRoughness;
        impl->cpuGlobals.wetFilm[3] = wetLook.porousRelief;
        if (impl->rainOn) {
            Vec3 centre;
            const CascadeFit fit = computeRainFit(impl->camPos, Impl::kRainRadius, Impl::kRainStep, Impl::kRainAbove, Impl::kRainBelow, &centre,
                                                  Impl::SHADOW_MAP_SIZE);
            // (RT_RAIN_EVERY_FRAME=1, a measurement: redrawn every frame, so RT_GPU_TIMES' shadow stage shows the pass)
            static const bool everyFrame = std::getenv("RT_RAIN_EVERY_FRAME") != nullptr;
            // (and every 2 s while it rains: what streams in or out round a still camera -- a tile's roofs, a lot's
            //  awnings -- reaches the map; it was kept until the camera next crossed a 16 m step)
            const auto nowT = std::chrono::steady_clock::now();
            const bool stale = nowT - impl->rainDrawnAt > std::chrono::seconds(2);
            if (everyFrame || !wasOn || !impl->rainCleared || stale || (centre - impl->rainCentre).length() > 1e-6) {
                impl->rainDrawnAt = nowT;
                impl->rainFit = fit;
                impl->rainCentre = centre;
                impl->rainRedraw = true;
                packMat4(fit.viewProj, impl->cpuGlobals.rainVP, /*flipY=*/false);
                // (a point clears the map by 0.3 m of depth: the roof it is on is the first thing the rain meets)
                impl->cpuGlobals.rainMap[2] = static_cast<float>(0.3 / (Impl::kRainAbove + Impl::kRainBelow));
            }
        }
    }

    // ---- Cascaded shadow maps for the sun: the one cascade fit (cascade_fit.h, ADR-0580) ----
    impl->activeCascadeCount = 0;
    impl->cpuGlobals.counts[1] = 0;
    const DirectionalLight& sun = lighting.sun;
    if (sun.castsShadow && lighting.shadow.enabled) {
        CascadeFitInput in;
        in.camViewProj = impl->camViewProj;
        in.cameraEye = impl->camPos;
        in.sunDir = normalize(sun.direction);
        in.camNear = impl->camNear;
        in.camFar = impl->camFar;
        in.shadowDistance = (lighting.shadow.distance > 0.0f) ? lighting.shadow.distance : shadowParams.distance;
        in.splitLambda = shadowParams.splitLambda;
        in.cascadeCount = (lighting.shadow.cascadeCount > 0) ? lighting.shadow.cascadeCount : shadowParams.cascadeCount;
        in.shadowMapSize = Impl::SHADOW_MAP_SIZE;
        in.ndcNearZ = 1.0;   // reverse-Z: the near plane at z = 1, the far at z = 0
        in.ndcFarZ = 0.0;
        // the receivers' slabs (ADR-0582): a cascade's casters only where their shadows can be read; RT_NO_SHADOW_SLAB=1
        // keeps the whole box (the A/B)
        static const bool noSlab = std::getenv("RT_NO_SHADOW_SLAB") != nullptr;
        in.receiverSlabs = !noSlab;
        in.normalBias = lighting.shadow.normalBias;
        in.pcfRadius = lighting.shadow.pcfRadius;
        const int cc = computeCascadeFits(in, impl->cascadeFits);
        for (int c = 0; c < cc; ++c) {
            packMat4(impl->cascadeFits[c].viewProj, impl->cpuGlobals.cascadeVP[c], /*flipY=*/false);
            impl->cpuGlobals.cascadeSplit[c] = static_cast<float>(impl->cascadeFits[c].splitFar);
        }
        impl->cpuGlobals.counts[1] = cc;
        impl->cpuGlobals.shadowBand[0] = static_cast<float>(kCascadeBlendBand);   // the shader's blend, the slabs' value
        impl->activeCascadeCount = cc;
        impl->cpuGlobals.shadowParams[0] = lighting.shadow.normalBias;
        impl->cpuGlobals.shadowParams[1] = lighting.shadow.pcfRadius;
        impl->cpuGlobals.shadowParams[2] = static_cast<float>(Impl::SHADOW_MAP_SIZE);
        impl->cpuGlobals.shadowParams[3] = lighting.shadowArtistic.strength;
        impl->cpuGlobals.shadowTint[0] = static_cast<float>(lighting.shadowArtistic.tint.x);
        impl->cpuGlobals.shadowTint[1] = static_cast<float>(lighting.shadowArtistic.tint.y);
        impl->cpuGlobals.shadowTint[2] = static_cast<float>(lighting.shadowArtistic.tint.z);
        impl->cpuGlobals.shadowTint[3] = lighting.shadowArtistic.ambientStrength;
    }
}

void VulkanRenderer::drawMesh(MeshHandle handle, const Mat4& transform,
                              const RenderMaterial& material) {
    if (material.surface() == RenderMaterial::Surface::TerrainLayers)   // (the light probes' ground, ADR-0627)
        impl->giTerrainTex = {material.albedoMap, material.metallicRoughnessMap, material.normalMap, material.aoMap};
    DrawItem item;
    item.mesh = handle;
    item.drawClass = drawClassHint;
    item.sortPos[0] = static_cast<float>(transform.m[0][3]);
    item.sortPos[1] = static_cast<float>(transform.m[1][3]);
    item.sortPos[2] = static_cast<float>(transform.m[2][3]);
    float* f = item.push.features;
    f[0] = material.triplanarScale; f[1] = material.variation; f[2] = material.topAmount; f[3] = material.topThreshold;
    f[4] = static_cast<float>(material.topColor.x); f[5] = static_cast<float>(material.topColor.y);
    f[6] = static_cast<float>(material.topColor.z); f[7] = material.topNoiseScale;
    f[8] = material.normalStrength; f[9] = f[10] = f[11] = 0.0f;
    f[12] = f[13] = f[14] = f[15] = 0.0f;
    if (material.flags & RenderMaterial::FLAG_GRASS) {   // [3]: the grass's thinning band
        f[12] = material.thinStart; f[13] = material.thinEnd; f[14] = material.keepFar; f[15] = material.growFar;
        f[9] = material.fadeInStart; f[10] = material.fadeInEnd;   // [2].yz: the grow-in band
    } else if (material.flags & RenderMaterial::FLAG_LOD_BAND) {   // [3]: the LOD band (ADR-0129)
        f[12] = material.lodIn0; f[13] = material.lodIn1; f[14] = material.lodOut0; f[15] = material.lodOut1;
    }
    if (material.surface() == RenderMaterial::Surface::TerrainLayers) f[11] = material.seaLevelOver;   // [2].w (ADR-0631)
    if (material.flags & RenderMaterial::FLAG_CAMERA_GRID) {   // [2].yzw the rings, [3].xyz the sea map's window (ADR-0620)
        f[9] = material.gridCell; f[10] = material.gridCells; f[11] = material.gridLevels;
        f[12] = material.waterMapOrigin[0]; f[13] = material.waterMapOrigin[1]; f[14] = material.waterMapCell;
        f[15] = material.seaSurfPhase;   // (ADR-0621)
        f[8] = material.waterOuterCell;  // ([2].x: no normal map on the sea; ADR-0631)
        f[7] = material.seaWaveTime;     // ([1].w: the wave clock; ADR-0632)
        impl->seaClockNow = material.seaWaveTime;   // (its step since last frame: the waves' motion, ADR-0662)
        impl->seaClockSeen = true;
        f[4] = material.seaTint[0]; f[5] = material.seaTint[1]; f[6] = material.seaTint[2];   // ([1].xyz: no top layer on the sea; ADR-0630)
    }
    item.push.albedoMetallic[0] = static_cast<float>(material.albedo.x);
    item.push.albedoMetallic[1] = static_cast<float>(material.albedo.y);
    item.push.albedoMetallic[2] = static_cast<float>(material.albedo.z);
    item.push.albedoMetallic[3] = material.metallic;
    item.push.emissionRough[0] = static_cast<float>(material.emission.x);
    item.push.emissionRough[1] = static_cast<float>(material.emission.y);
    item.push.emissionRough[2] = static_cast<float>(material.emission.z);
    item.push.emissionRough[3] = material.roughness;
    // Material texture slots in shader order: albedo, MR, normal, AO, emissive.
    item.textures = {material.albedoMap, material.metallicRoughnessMap,
                     material.normalMap, material.aoMap, material.emissiveMap};
    uint32_t textureFlags = 0;
    for (uint32_t k = 0; k < item.textures.size(); ++k)
        if (item.textures[k].valid()) textureFlags |= (1u << k);

    item.push.surfaceFlags[0] = static_cast<uint32_t>(material.surface());
    item.push.surfaceFlags[1] = material.flags;
    item.push.surfaceFlags[2] = textureFlags;
    // Stash opacity (float bits) in the spare push slot so mesh.frag can write it
    // as the output alpha for the transparent blend pass.
    std::memcpy(&item.push.surfaceFlags[3], &material.opacity, sizeof(float));
    item.push.morphStart = 0.0f;   // terrain's morph band (drawTerrain), or a grass fade band:
    item.push.morphEnd = 0.0f;
    if (material.flags & RenderMaterial::FLAG_GRASS) {
        item.push.morphStart = material.fadeStart;
        item.push.morphEnd = material.fadeEnd;
    }
    item.opacity = material.opacity;
    item.firstInstance = impl->pushInstance(transform);
    item.instanceCount = 1;
    if (const GpuMesh* gm = impl->meshes.get(handle); gm && gm->bounds.radius > 0) {
        Vec3 c; Real r;
        sphereOf(gm->bounds, transform, c, r);
        item.worldCenter[0] = static_cast<float>(c.x); item.worldCenter[1] = static_cast<float>(c.y);
        item.worldCenter[2] = static_cast<float>(c.z);
        item.worldRadius = static_cast<float>(r);
    }
    impl->queueDraw(item);
    impl->stats.entitiesSubmitted++;
}

bool VulkanRenderer::setPresentSync(bool enabled) {
    if (impl->presentSync != enabled) {
        impl->presentSync = enabled;
        impl->framebufferResized = true;   // the swapchain is recreated with the new present mode
    }
    return true;
}

void VulkanRenderer::drawMeshInstanced(MeshHandle handle, const std::vector<Mat4>& transforms,
                                       const RenderMaterial& material) {
    // (bounds: the box round every instance's sphere, then the sphere round that box)
    if (transforms.empty()) return;
    // RT_NO_INSTANCING=1: one draw per instance, as before ADR-0097 (A/B frames and timings).
    static const bool noInstancing = [] { const char* e = std::getenv("RT_NO_INSTANCING"); return e && e[0] == '1'; }();
    if (noInstancing) { for (const Mat4& m : transforms) drawMesh(handle, m, material); return; }
    // One draw for the whole set (ADR-0097): the material and the first transform (which the
    // transparent sort reads) as drawMesh makes them, then every matrix into the instance rows.
    drawMesh(handle, transforms.front(), material);
    DrawItem* queued = impl->lastQueued();
    if (!queued) return;   // (a probe face with no slot left this frame: dropped)
    DrawItem& item = *queued;
    for (std::size_t i = 1; i < transforms.size(); ++i) impl->pushInstance(transforms[i]);
    item.instanceCount = static_cast<uint32_t>(transforms.size());
    if (const GpuMesh* gm = impl->meshes.get(handle); gm && gm->bounds.radius > 0) {
        Vec3 lo(1e30, 1e30, 1e30), hi(-1e30, -1e30, -1e30);
        for (const Mat4& t : transforms) {
            Vec3 c; Real r;
            sphereOf(gm->bounds, t, c, r);
            lo = Vec3(std::min(lo.x, c.x - r), std::min(lo.y, c.y - r), std::min(lo.z, c.z - r));
            hi = Vec3(std::max(hi.x, c.x + r), std::max(hi.y, c.y + r), std::max(hi.z, c.z + r));
        }
        const Vec3 mid = (lo + hi) * 0.5;
        item.worldCenter[0] = static_cast<float>(mid.x); item.worldCenter[1] = static_cast<float>(mid.y);
        item.worldCenter[2] = static_cast<float>(mid.z);
        item.worldRadius = static_cast<float>((hi - lo).length() * 0.5);
    } else {
        item.worldRadius = -1.0f;
    }
    impl->stats.entitiesSubmitted += transforms.size() - 1;
}

// A MOVING DRAW (ADR-0662): as drawMesh / drawMeshInstanced, and each instance's pose last frame beside it, appended to
// the previous poses; the item names them in the morph band's two floats, which only grass and terrain use otherwise:
// morphEnd's bits 1 (the instance buffer's previous poses), morphStart's bits where its first one is, counted from its
// first instance row (mesh.vert: g.motionRows.x + gl_InstanceIndex + that). Grass is never moving (its band is taken).
static void markMoving(DrawItem& item, uint32_t firstPrev) {
    if (item.push.surfaceFlags[1] & RenderMaterial::FLAG_GRASS) return;
    const int32_t delta = static_cast<int32_t>(firstPrev) - static_cast<int32_t>(item.firstInstance);
    const uint32_t source = 1;
    std::memcpy(&item.push.morphStart, &delta, sizeof(float));
    std::memcpy(&item.push.morphEnd, &source, sizeof(float));
}

void VulkanRenderer::drawMeshMoving(MeshHandle handle, const Mat4& transform, const Mat4& prevTransform,
                                    const RenderMaterial& material) {
    drawMesh(handle, transform, material);
    DrawItem* item = impl->lastQueued();
    if (!item || item->firstInstance + 1 != impl->instanceData.size() / 16) return;   // (dropped: a full probe face)
    markMoving(*item, impl->pushPrevInstance(prevTransform));
}

void VulkanRenderer::drawMeshInstancedMoving(MeshHandle handle, const std::vector<Mat4>& transforms,
                                             const std::vector<Mat4>& prevTransforms, const RenderMaterial& material) {
    if (transforms.empty()) return;
    if (prevTransforms.size() != transforms.size()) { drawMeshInstanced(handle, transforms, material); return; }
    static const bool noInstancing = [] { const char* e = std::getenv("RT_NO_INSTANCING"); return e && e[0] == '1'; }();
    if (noInstancing) {
        for (std::size_t i = 0; i < transforms.size(); ++i) drawMeshMoving(handle, transforms[i], prevTransforms[i], material);
        return;
    }
    const std::size_t rowsBefore = impl->instanceData.size() / 16;
    drawMeshInstanced(handle, transforms, material);
    DrawItem* item = impl->lastQueued();
    if (!item || item->firstInstance != rowsBefore || item->instanceCount != transforms.size()) return;
    const uint32_t firstPrev = impl->pushPrevInstance(prevTransforms[0]);
    for (std::size_t i = 1; i < prevTransforms.size(); ++i) impl->pushPrevInstance(prevTransforms[i]);
    markMoving(*item, firstPrev);
}

void VulkanRenderer::drawTerrain(MeshHandle handle, const RenderMaterial& material,
                                 float morphStart, float morphEnd) {
    // CDLOD node (ADR-0036): world-space mesh, identity model; terrain.vert morphs
    // each vertex toward its coarser-LOD position (packed in the tangent slot) over
    // [morphStart, morphEnd] camera distance. Shares the lit fragment + material.
    if (const GpuMesh* m = impl->meshes.get(handle); m && m->packed) {
        // terrain.vert reads the morph target from the full layout; a packed mesh here
        // was built without RenderMesh::tangentIsData, and nothing can draw it
        static bool warned = false;
        if (!warned) { LOG_WARN("[vulkan] drawTerrain: a mesh without tangentIsData (standard vertex) is not drawn"); warned = true; }
        return;
    }
    DrawItem item;
    item.mesh = handle;
    for (float& x : item.push.features) x = 0.0f;   // terrain uses no material features
    item.push.albedoMetallic[0] = static_cast<float>(material.albedo.x);
    item.push.albedoMetallic[1] = static_cast<float>(material.albedo.y);
    item.push.albedoMetallic[2] = static_cast<float>(material.albedo.z);
    item.push.albedoMetallic[3] = material.metallic;
    item.push.emissionRough[0] = static_cast<float>(material.emission.x);
    item.push.emissionRough[1] = static_cast<float>(material.emission.y);
    item.push.emissionRough[2] = static_cast<float>(material.emission.z);
    item.push.emissionRough[3] = material.roughness;
    item.textures = {material.albedoMap, material.metallicRoughnessMap,
                     material.normalMap, material.aoMap, material.emissiveMap};
    uint32_t textureFlags = 0;
    for (uint32_t k = 0; k < item.textures.size(); ++k)
        if (item.textures[k].valid()) textureFlags |= (1u << k);
    item.push.surfaceFlags[0] = static_cast<uint32_t>(material.surface());
    item.push.surfaceFlags[1] = material.flags | RenderMaterial::FLAG_TERRAIN;
    item.push.surfaceFlags[2] = textureFlags;
    float one = 1.0f;
    std::memcpy(&item.push.surfaceFlags[3], &one, sizeof(float));   // opaque
    item.push.morphStart = morphStart;
    item.push.morphEnd = morphEnd;
    item.terrain = true;
    item.firstInstance = impl->pushInstance(Mat4());   // identity: the shadow pass reads it
    // WHERE IT IS (ADR-0580): the node's own sphere (a world-space mesh), so each cascade takes only the ground under
    // it -- every node went into every cascade (2.6 M triangles three times over on the island)
    if (const GpuMesh* m = impl->meshes.get(handle); m && m->bounds.radius > 0) {
        item.worldCenter[0] = static_cast<float>(m->bounds.center.x);
        item.worldCenter[1] = static_cast<float>(m->bounds.center.y);
        item.worldCenter[2] = static_cast<float>(m->bounds.center.z);
        item.worldRadius = static_cast<float>(m->bounds.radius);
    }
    impl->queueDraw(item);
    impl->stats.entitiesSubmitted++;
}


// ---- THE GPU CROWD ------------------------------------------------------------------------------------------------
// THE CROWD'S SET (crowd.comp's buffers): made once, for the compute pass and the skinned shadow caster (ADR-0691),
// which reads its rows and palettes (binding 5)
constexpr uint32_t kCrowdBindings = 9;
bool VulkanRenderer::Impl::ensureCrowdSetLayout() {
    if (crowdSetLayout) return true;
    VkDescriptorSetLayoutBinding b[kCrowdBindings]{};
    for (uint32_t k = 0; k < kCrowdBindings; ++k) {
        b[k].binding = k;
        b[k].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        b[k].descriptorCount = 1;
        b[k].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT | VK_SHADER_STAGE_VERTEX_BIT;
    }
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = kCrowdBindings;
    li.pBindings = b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &crowdSetLayout) != VK_SUCCESS) {
        crowdSetLayout = VK_NULL_HANDLE;
        return false;
    }
    return true;
}

bool VulkanRenderer::Impl::ensureCrowdPipeline() {
    if (crowdPipe) return true;
    if (crowdFailed) return false;
    crowdFailed = true;
    if (!ensureCrowdSetLayout()) return false;
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kCrowdBindings};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = 1;
    pi.poolSizeCount = 1;
    pi.pPoolSizes = &size;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &crowdPool) != VK_SUCCESS) return false;
    VkDescriptorSetAllocateInfo a{};
    a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    a.descriptorPool = crowdPool;
    a.descriptorSetCount = 1;
    a.pSetLayouts = &crowdSetLayout;
    if (vkAllocateDescriptorSets(device, &a, &crowdSet) != VK_SUCCESS) return false;
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 128};
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 1;
    pl.pSetLayouts = &crowdSetLayout;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &crowdPipeLayout) != VK_SUCCESS) return false;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/crowd.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = crowdPipeLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &crowdPipe);
    vkDestroyShaderModule(device, mod, nullptr);
    if (r != VK_SUCCESS) { crowdPipe = VK_NULL_HANDLE; return false; }
    crowdFailed = false;
    crowdSetDirty = true;
    LOG_INFO("[vulkan] GPU crowd pipeline ready");
    return true;
}

void VulkanRenderer::Impl::recordCrowd(VkCommandBuffer cmd) {
    static const bool off = std::getenv("RT_NO_GPU_CROWD") != nullptr;
    if (off || (crowdAgentCount == 0 && crowdPosedCount == 0) || crowdKinds.empty() || crowdLive == 0) return;
    // (posed walkers with no far traveller yet: the far buffers made empty, so the set binds)
    if (!crowdLinks.buf) crowdGrow(crowdLinks, 64, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    if (!crowdRoutes.buf) crowdGrow(crowdRoutes, 64, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    if (!crowdAgents.buf) crowdGrow(crowdAgents, 64, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    // (the clips: their frames and their table, the table's header written every frame)
    const VkBufferUsageFlags clipUse = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    crowdGrow(crowdClipFrames, std::max<std::size_t>(crowdClipFramesHost.size() * sizeof(float), 64), clipUse, false);
    crowdGrow(crowdClipTable, std::max<std::size_t>(crowdClipTableHost.size() * sizeof(uint32_t), 64), clipUse, false);
    if (!crowdLinks.buf || !crowdRoutes.buf || !crowdAgents.buf || !crowdKindBuf.buf || !crowdCmds.buf || !crowdInst.buf ||
        !crowdPosed.buf || !crowdClipFrames.buf || !crowdClipTable.buf) return;
    if (!ensureCrowdPipeline()) return;
    if (crowdSetDirty) {
        CrowdBuf* bufs[kCrowdBindings] = {&crowdLinks, &crowdRoutes, &crowdAgents, &crowdKindBuf, &crowdCmds,
                                          &crowdInst, &crowdPosed, &crowdClipFrames, &crowdClipTable};
        VkDescriptorBufferInfo info[kCrowdBindings];
        VkWriteDescriptorSet w[kCrowdBindings]{};
        for (uint32_t k = 0; k < kCrowdBindings; ++k) {
            info[k] = {bufs[k]->buf, 0, VK_WHOLE_SIZE};
            w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[k].dstSet = crowdSet;
            w[k].dstBinding = static_cast<uint32_t>(k);
            w[k].descriptorCount = 1;
            w[k].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            w[k].pBufferInfo = &info[k];
        }
        vkDeviceWaitIdle(device);   // (the set may be in use by a frame in flight: rare, when a buffer grew)
        vkUpdateDescriptorSets(device, kCrowdBindings, w, 0, nullptr);
        crowdClipsDirty = true;   // (a regrown clip buffer comes empty)
        crowdSetDirty = false;
    }
    // this frame's indirect commands: every kind's count back to 0, its run's first row and its mesh's index count
    std::vector<uint32_t> cmds(crowdKinds.size() * 5, 0);
    for (std::size_t k = 0; k < crowdKinds.size(); ++k) {
        const GpuMesh* m = meshes.get(crowdKinds[k].mesh);
        cmds[k * 5 + 0] = m ? m->indexCount : 0;
        cmds[k * 5 + 4] = k < crowdKindBase.size() ? crowdKindBase[k] : 0;
    }
    // (the frame before may still be reading these: its compute, its draws -- wait for it in the stream, then write)
    {
        VkMemoryBarrier war{};
        war.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
        war.srcAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_INDIRECT_COMMAND_READ_BIT |
                            VK_ACCESS_TRANSFER_READ_BIT;
        war.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT |
                                 VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &war, 0, nullptr, 0, nullptr);
    }
    // vkCmdUpdateBuffer takes at most 64 KB a call, in whole words
    const auto updateChunked = [&](VkBuffer dst, const void* src, VkDeviceSize bytes) {
        const char* p = static_cast<const char*>(src);
        for (VkDeviceSize off = 0; off < bytes; off += 65536)
            vkCmdUpdateBuffer(cmd, dst, off, std::min<VkDeviceSize>(65536, bytes - off), p + off);
    };
    if (!crowdKindTable.empty()) updateChunked(crowdKindBuf.buf, crowdKindTable.data(), crowdKindTable.size() * sizeof(float));
    if (!crowdPosedHost.empty())
        updateChunked(crowdPosed.buf, crowdPosedHost.data(), crowdPosedHost.size() * sizeof(Renderer::CrowdPosed));
    updateChunked(crowdCmds.buf, cmds.data(), cmds.size() * sizeof(uint32_t));
    // THE CLIPS (ADR-0691), when they changed; and the table's header every frame: the first skinned row, the step
    // records' slide this frame and last (in this step's terms), the clips
    if (crowdClipsDirty && !crowdClipFramesHost.empty())
        updateChunked(crowdClipFrames.buf, crowdClipFramesHost.data(), crowdClipFramesHost.size() * sizeof(float));
    if (crowdClipTableHost.size() < 4) crowdClipTableHost.assign(4, 0u);
    crowdClipTableHost[0] = crowdSkinStart;
    std::memcpy(&crowdClipTableHost[1], &crowdStepFrac, sizeof(float));
    std::memcpy(&crowdClipTableHost[2], &crowdStepPrevFrac, sizeof(float));
    crowdClipTableHost[3] = static_cast<uint32_t>(crowdClipTableHost.size() / 4 - 1);
    updateChunked(crowdClipTable.buf, crowdClipTableHost.data(),
                  (crowdClipsDirty ? crowdClipTableHost.size() : 4) * sizeof(uint32_t));
    crowdClipsDirty = false;
    VkMemoryBarrier toCompute{};
    toCompute.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toCompute.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_HOST_WRITE_BIT | VK_ACCESS_INDIRECT_COMMAND_READ_BIT |
                              VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT;
    toCompute.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_HOST_BIT | VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT |
                             VK_PIPELINE_STAGE_VERTEX_INPUT_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 1, &toCompute, 0, nullptr, 0, nullptr);
    // the view's planes from the frame's view-projection (column-major: row r = M[r], M[4+r], M[8+r], M[12+r]):
    // left, right, bottom, top, near (Vulkan's z >= 0), far
    struct Push { float planes[6][4]; float camNow[4]; uint32_t counts[4]; } push{};
    const float* M = cpuGlobals.viewProjection;
    auto row = [&](int r, int c) { return M[c * 4 + r]; };
    const int combo[6][2] = {{0, 1}, {0, -1}, {1, 1}, {1, -1}, {2, 0}, {2, -1}};
    for (int pIdx = 0; pIdx < 6; ++pIdx) {
        const int r = combo[pIdx][0], sgn = combo[pIdx][1];
        float len = 0;
        for (int c = 0; c < 4; ++c) {
            push.planes[pIdx][c] = sgn == 0 ? row(r, c) : row(3, c) + float(sgn) * row(r, c);
            if (c < 3) len += push.planes[pIdx][c] * push.planes[pIdx][c];
        }
        len = std::sqrt(std::max(len, 1e-20f));
        for (int c = 0; c < 4; ++c) push.planes[pIdx][c] /= len;
    }
    push.camNow[0] = static_cast<float>(frameEye.x);
    push.camNow[1] = static_cast<float>(frameEye.y);
    push.camNow[2] = static_cast<float>(frameEye.z);
    push.camNow[3] = crowdNow;
    // THE FAR PLANE'S SLOT carries last frame's clocks (ADR-0662): a kind's maxDist culls long before the far plane
    // would, so it was never the test that dropped anyone. x last frame's crowd clock, y the posed walkers' tick fraction
    // then, in this tick's terms (one less when a tick has passed since), z where the previous poses start (uint bits)
    {
        const float prevNow = crowdPrevValid ? crowdPrevNow : crowdNow;
        const float prevFrac = !crowdPrevValid ? crowdPosedFrac : crowdPosedNew ? crowdPrevFrac - 1.0f : crowdPrevFrac;
        push.planes[5][0] = prevNow;
        push.planes[5][1] = prevFrac;
        std::memcpy(&push.planes[5][2], &crowdRunRows, sizeof(float));
        push.planes[5][3] = 0.0f;
        crowdPrevNow = crowdNow;
        crowdPrevFrac = crowdPosedFrac;
        crowdPrevValid = true;
        crowdPosedNew = false;
    }
    push.counts[0] = crowdAgentCount;
    static const bool debugBig = std::getenv("RT_CROWD_DEBUG") != nullptr;
    push.counts[1] = debugBig ? 1u : 0u;
    push.counts[2] = crowdPosedCount;   // (the posed walkers, after the far records: ADR-0528)
    std::memcpy(&push.counts[3], &crowdPosedFrac, sizeof(float));
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, crowdPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, crowdPipeLayout, 0, 1, &crowdSet, 0, nullptr);
    vkCmdPushConstants(cmd, crowdPipeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
    vkCmdDispatch(cmd, (crowdAgentCount + crowdPosedCount + 63) / 64, 1, 1);
    VkMemoryBarrier toDraw{};
    toDraw.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toDraw.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    toDraw.dstAccessMask = VK_ACCESS_INDIRECT_COMMAND_READ_BIT | VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT | VK_PIPELINE_STAGE_VERTEX_INPUT_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
                         0, 1, &toDraw, 0, nullptr, 0, nullptr);
    // the counts it emitted, back to the host (read when this slot's fence has passed): telemetry
    const VkDeviceSize cmdBytes = crowdKinds.size() * 20;
    crowdGrow(crowdReadback[currentFrame], cmdBytes + 20, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
    if (crowdReadback[currentFrame].buf) {
        VkMemoryBarrier toCopy{};
        toCopy.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
        toCopy.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        toCopy.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &toCopy, 0, nullptr, 0, nullptr);
        VkBufferCopy cp{0, 0, cmdBytes};
        vkCmdCopyBuffer(cmd, crowdCmds.buf, crowdReadback[currentFrame].buf, 1, &cp);
        crowdReadKinds[currentFrame] = static_cast<uint32_t>(crowdKinds.size());
    }
}

void VulkanRenderer::Impl::destroyCrowd() {
    for (CrowdBuf* b : {&crowdLinks, &crowdRoutes, &crowdAgents, &crowdKindBuf, &crowdCmds, &crowdInst, &crowdPosed,
                        &crowdClipFrames, &crowdClipTable})
        if (b->buf) { vmaDestroyBuffer(allocator, b->buf, b->alloc); *b = CrowdBuf{}; }
    for (CrowdBuf& b : crowdReadback)
        if (b.buf) { vmaDestroyBuffer(allocator, b.buf, b.alloc); b = CrowdBuf{}; }
    if (crowdPipe) vkDestroyPipeline(device, crowdPipe, nullptr);
    if (crowdPipeLayout) vkDestroyPipelineLayout(device, crowdPipeLayout, nullptr);
    if (crowdPool) vkDestroyDescriptorPool(device, crowdPool, nullptr);
    if (crowdSetLayout) vkDestroyDescriptorSetLayout(device, crowdSetLayout, nullptr);
    crowdPipe = VK_NULL_HANDLE;
    crowdPipeLayout = VK_NULL_HANDLE;
    crowdPool = VK_NULL_HANDLE;
    crowdSetLayout = VK_NULL_HANDLE;
    crowdSet = VK_NULL_HANDLE;
}

bool VulkanRenderer::supportsGpuCrowd() const { return !std::getenv("RT_NO_GPU_CROWD"); }

void VulkanRenderer::setCrowdKinds(const std::vector<CrowdKind>& kinds) {
    impl->crowdKinds = kinds;
    impl->crowdGrow(impl->crowdCmds, kinds.size() * 20 + 20,
                    VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                        VK_BUFFER_USAGE_TRANSFER_SRC_BIT, false);   // (SRC: its counts are copied back for the telemetry)
    impl->crowdGrow(impl->crowdKindBuf, kinds.size() * 16 + 16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false);
    impl->crowdGrow(impl->crowdPosed, sizeof(CrowdPosed) + 64, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false);   // (bound even when empty)
    impl->layoutCrowdRuns();   // (kinds added: the runs laid again over the counts kept)
}

void VulkanRenderer::setCrowdLinks(const std::vector<float>& sixPerLink) {
    impl->crowdGrow(impl->crowdLinks, sixPerLink.size() * sizeof(float) + 64, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    impl->crowdWrite(impl->crowdLinks, 0, sixPerLink.data(), sixPerLink.size() * sizeof(float));
}

void VulkanRenderer::setCrowdRoutes(const std::vector<uint32_t>& pairs, std::size_t firstChanged) {
    const bool remade = impl->crowdGrow(impl->crowdRoutes, pairs.size() * sizeof(uint32_t) + 64, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    const std::size_t from = remade ? 0 : std::min(firstChanged * 2, pairs.size());
    impl->crowdWrite(impl->crowdRoutes, from * sizeof(uint32_t), pairs.data() + from, (pairs.size() - from) * sizeof(uint32_t));
}

void VulkanRenderer::setCrowdAgents(const std::vector<CrowdAgent>& agents, const std::vector<uint32_t>& dirty, bool all) {
    static_assert(sizeof(CrowdAgent) == 32, "crowd.comp reads 32-byte agents");
    const bool remade = impl->crowdGrow(impl->crowdAgents, agents.size() * sizeof(CrowdAgent) + 64, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    if (remade || all) {
        impl->crowdWrite(impl->crowdAgents, 0, agents.data(), agents.size() * sizeof(CrowdAgent));
    } else {
        for (uint32_t i : dirty)
            if (i < agents.size()) impl->crowdWrite(impl->crowdAgents, VkDeviceSize(i) * sizeof(CrowdAgent), &agents[i], sizeof(CrowdAgent));
    }
    impl->crowdAgentCount = static_cast<uint32_t>(agents.size());
    const std::size_t nk = impl->crowdKinds.size();
    impl->crowdFarCount.assign(nk, 0);
    for (const CrowdAgent& a : agents)
        if (a.live && a.kind < nk) ++impl->crowdFarCount[a.kind];
    impl->layoutCrowdRuns();
}

void VulkanRenderer::setCrowdPosed(const std::vector<CrowdPosed>& posed, bool newTick) {
    static_assert(sizeof(CrowdPosed) == 80, "crowd.comp reads 80-byte posed walkers");
    impl->crowdGrow(impl->crowdPosed, std::max<std::size_t>(posed.size(), 1) * sizeof(CrowdPosed) + 64,
                    VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false);
    impl->crowdPosedHost = posed;   // (copied in by the next frame's crowd pass, not now: a frame in flight reads it)
    impl->crowdPosedCount = static_cast<uint32_t>(posed.size());
    if (newTick) impl->crowdPosedNew = true;   // (a new tick's records: last frame's fraction was the tick before's, ADR-0662)
    const std::size_t nk = impl->crowdKinds.size();
    impl->crowdPosedKindCount.assign(nk, 0);
    for (const CrowdPosed& a : posed)
        if (a.kind < nk) ++impl->crowdPosedKindCount[a.kind];
    impl->layoutCrowdRuns();
}

void VulkanRenderer::setCrowdPosedClock(float tickFraction, float stepFraction, float stepPrevFraction) {
    impl->crowdPosedFrac = tickFraction;
    impl->crowdStepFrac = stepFraction;
    impl->crowdStepPrevFrac = stepPrevFraction;
}

void VulkanRenderer::setCrowdClips(const std::vector<float>& frames, const std::vector<CrowdClip>& clips) {
    static_assert(sizeof(CrowdClip) == 16, "crowd.comp reads 16-byte clips");
    impl->crowdClipFramesHost = frames;
    impl->crowdClipTableHost.assign(4 + clips.size() * 4, 0u);   // (the header first: recordCrowd's)
    if (!clips.empty()) std::memcpy(impl->crowdClipTableHost.data() + 4, clips.data(), clips.size() * sizeof(CrowdClip));
    impl->crowdClipsDirty = true;
}

void VulkanRenderer::Impl::layoutCrowdRuns() {
    const std::size_t nk = crowdKinds.size();
    crowdFarCount.resize(nk, 0);
    crowdPosedKindCount.resize(nk, 0);
    crowdKindCount.assign(nk, 0);
    uint32_t live = 0;
    for (std::size_t k = 0; k < nk; ++k) {
        crowdKindCount[k] = crowdFarCount[k] + crowdPosedKindCount[k];
        live += crowdKindCount[k];
    }
    crowdLive = live;
    crowdKindBase.assign(nk, 0);
    // (the skinned kinds' runs last, so their rows are one span: each a joint palette, ADR-0691)
    uint32_t run = 0;
    std::vector<float> kinds(nk * 4, 0.0f);
    for (int pass = 0; pass < 2; ++pass) {
        if (pass == 1) crowdSkinStart = run;
        for (std::size_t k = 0; k < nk; ++k) {
            if (crowdKinds[k].skinned != (pass == 1)) continue;
            crowdKindBase[k] = run;
            run += crowdKindCount[k];
            std::memcpy(&kinds[k * 4], &crowdKindBase[k], sizeof(uint32_t));
            kinds[k * 4 + 1] = crowdKinds[k].yOffset;
            kinds[k * 4 + 2] = crowdKinds[k].maxDistance;
            kinds[k * 4 + 3] = crowdKinds[k].minDistance;
        }
    }
    crowdKindTable = std::move(kinds);   // (copied in by the next frame's crowd pass, with the commands it goes with)
    // (the run's rows, then each one's pose last frame: crowd.comp writes both, mesh.vert's motion reads the second,
    // ADR-0662; then the skinned rows' joint palettes, this frame's and last frame's, kCrowdJoints rows each, ADR-0691)
    crowdRunRows = std::max<uint32_t>(run, 1);
    crowdSkinRows = run - crowdSkinStart;
    const VkDeviceSize rows = VkDeviceSize(crowdRunRows) * 2 + VkDeviceSize(crowdSkinRows) * 2 * Renderer::kCrowdJoints;
    crowdGrow(crowdInst, rows * 64, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, false);
}

void VulkanRenderer::setCrowdClock(float simSeconds) { impl->crowdNow = simSeconds; }
uint32_t VulkanRenderer::crowdTravellers() const { return impl->crowdLive; }
uint32_t VulkanRenderer::crowdDrawn() const { return impl->crowdDrawnLast; }

void VulkanRenderer::endFrame() {
    impl->cpuPartT = std::chrono::steady_clock::now();   // (the parts' clock starts here)
    if (impl->sceneFramesLeft > 0) {   // THE SCENE CAPTURE (ADR-0656): this frame's draws, then after the last the read back
        impl->collectSceneTakes();
        if (--impl->sceneFramesLeft == 0) impl->finishSceneCapture();
    }
    // RT_RT_MEASURE=<frame>: from that frame, for RT_RT_WINDOW frames (600), every instance drawn within 300 m of the
    // camera is collected (turn the camera round meanwhile: reflections see behind you); then what acceleration
    // structures would cost -- every mesh on the GPU, and only those within 100 / 150 / 300 m -- the driver's sizes from
    // counts alone, nothing allocated (rt_measure.h), against the device memory still free
    static const long rtMeasureAt = std::getenv("RT_RT_MEASURE") ? std::max(60L, std::atol(std::getenv("RT_RT_MEASURE"))) : -1;
    static const long rtWindow = std::getenv("RT_RT_WINDOW") ? std::max(1L, std::atol(std::getenv("RT_RT_WINDOW"))) : 600;
    if (rtMeasureAt > 0 && impl->frameCounter >= static_cast<uint64_t>(rtMeasureAt) &&
        impl->frameCounter <= static_cast<uint64_t>(rtMeasureAt + rtWindow)) {
        // per instance (its mesh and where it stands, to 1 m): the nearest it came to the camera, less its radius
        static std::unordered_map<uint64_t, std::pair<uint32_t, float>> near;   // key -> (mesh index, distance)
        if (impl->frameCounter == static_cast<uint64_t>(rtMeasureAt)) LOG_INFO << "[rt] collecting what is near for " << rtWindow << " frames";
        const Vec3 eye(impl->cpuGlobals.cameraPosition[0], impl->cpuGlobals.cameraPosition[1], impl->cpuGlobals.cameraPosition[2]);
        for (const DrawItem& it : impl->drawQueue) {
            if (it.crowd || it.terrain) continue;
            GpuMesh* m = impl->meshes.get(it.mesh);
            if (!m) continue;
            const float rad = m->bounds.radius;
            for (uint32_t k = 0; k < it.instanceCount; ++k) {
                const std::size_t row = static_cast<std::size_t>(it.firstInstance + k) * 16;
                if (row + 15 >= impl->instanceData.size()) break;
                const float* t = impl->instanceData.data() + row + 12;
                const float d = std::max(0.0f, static_cast<float>((Vec3(t[0], t[1], t[2]) - eye).length()) - rad);
                if (d > 300.0f) continue;
                const uint64_t key = (static_cast<uint64_t>(it.mesh.index) << 40) ^
                                     (static_cast<uint64_t>(static_cast<int64_t>(std::floor(t[0])) & 0xFFFFF) << 20) ^
                                     static_cast<uint64_t>(static_cast<int64_t>(std::floor(t[2])) & 0xFFFFF) ^
                                     (static_cast<uint64_t>(static_cast<int64_t>(std::floor(t[1])) & 0xFFF) << 52);
                auto [pos, fresh] = near.emplace(key, std::make_pair(it.mesh.index, d));
                if (!fresh) pos->second.second = std::min(pos->second.second, d);
            }
        }
        if (impl->frameCounter == static_cast<uint64_t>(rtMeasureAt + rtWindow)) {
            VkPhysicalDeviceProperties pp;
            vkGetPhysicalDeviceProperties(impl->physicalDevice, &pp);
            double freeMb = -1;
            if (impl->allocator) {
                VmaBudget budgets[VK_MAX_MEMORY_HEAPS];
                vmaGetHeapBudgets(impl->allocator, budgets);
                const VkPhysicalDeviceMemoryProperties* props = nullptr;
                vmaGetMemoryProperties(impl->allocator, &props);
                for (uint32_t h = 0; props && h < props->memoryHeapCount; ++h)
                    if (props->memoryHeaps[h].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT)
                        freeMb = std::max(freeMb, (static_cast<double>(budgets[h].budget) - static_cast<double>(budgets[h].usage)) / 1048576.0);
            }
            auto report = [&](const char* what, const std::vector<RtMeshCount>& counts, uint32_t instances) {
                const RtMeasure r = measureRayTracingMemory(pp.vendorID, pp.deviceID, counts, instances);
                if (!r.ok) { LOG_INFO << "[rt] measure: " << r.why; return; }
                LOG_INFO << "[rt] " << what << ": " << r.meshes << " meshes, " << r.triangles << " triangles, " << instances
                         << " instances -> BLAS " << r.blasBytes / 1048576.0 << " MB uncompacted (largest scratch "
                         << r.blasScratchMax / 1048576.0 << " MB), TLAS " << r.tlasBytes / 1048576.0 << " MB";
            };
            std::vector<RtMeshCount> all;
            impl->meshes.forEach([&](MeshHandle, GpuMesh& m) {
                all.push_back(RtMeshCount{static_cast<uint32_t>(m.vertexCount), m.indexCount / 3, m.packed ? 32u : 56u});
            });
            report("every mesh on the GPU", all, static_cast<uint32_t>(near.size()));
            for (float within : {100.0f, 150.0f, 300.0f}) {
                std::unordered_set<uint32_t> meshIds;
                uint32_t instances = 0;
                for (const auto& [key, v] : near)
                    if (v.second <= within) { meshIds.insert(v.first); ++instances; }
                std::vector<RtMeshCount> counts;
                impl->meshes.forEach([&](MeshHandle h, GpuMesh& m) {
                    if (meshIds.count(h.index)) counts.push_back(RtMeshCount{static_cast<uint32_t>(m.vertexCount), m.indexCount / 3, m.packed ? 32u : 56u});
                });
                const std::string what = "within " + std::to_string(static_cast<int>(within)) + " m";
                report(what.c_str(), counts, instances);
            }
            LOG_INFO << "[rt] device memory free now " << freeMb << " MB (terrain and the GPU crowd not counted)";
            near.clear();
        }
    }
    // the GPU crowd's draws: one per kind with travellers, its instances and count crowd.comp's
    if (impl->crowdLive > 0 && !std::getenv("RT_NO_GPU_CROWD"))
        for (std::size_t k = 0; k < impl->crowdKinds.size(); ++k) {
            if (k >= impl->crowdKindCount.size() || impl->crowdKindCount[k] == 0) continue;
            drawMesh(impl->crowdKinds[k].mesh, Mat4(), impl->crowdKinds[k].material);
            DrawItem& it = impl->drawQueue.back();
            it.crowd = true;
            it.crowdCmd = static_cast<uint32_t>(k);
            it.crowdShadow = impl->crowdKinds[k].castsShadow;
            it.crowdSkinned = impl->crowdKinds[k].skinned;
            it.worldRadius = -1.0f;
            // (a skinned kind says so to mesh.vert whether or not the motion is on: source 3, the crowd's rows and its
            // palettes, ADR-0691)
            if (it.crowdSkinned) {
                const uint32_t source = 3, none = 0;
                std::memcpy(&it.push.morphEnd, &source, sizeof(float));
                std::memcpy(&it.push.morphStart, &none, sizeof(float));
            } else if ((motionSources & 4) != 0 && !(it.push.surfaceFlags[1] & RenderMaterial::FLAG_GRASS)) {   // its previous poses: crowd.comp's (ADR-0662)
                const uint32_t source = 2, none = 0;
                std::memcpy(&it.push.morphEnd, &source, sizeof(float));
                std::memcpy(&it.push.morphStart, &none, sizeof(float));
            }
        }
    // Mirror the live tonemap/grade/bloom knobs (Renderer base members).
    impl->tonemapOp = tonemapOperator;
    impl->gradeContrast = gradeParams.contrast;
    impl->gradeSaturation = gradeParams.saturation;
    impl->bloomEnabledFrame = bloomEnabled;
    impl->bloomThreshold = bloomParams.threshold;
    impl->bloomKnee = bloomParams.knee;
    impl->bloomIntensity = bloomParams.intensity;
    impl->ssaoEnabledFrame = ssaoEnabled;
    static const bool noPrepass = [] { const char* e = std::getenv("RT_NO_PREPASS"); return e && std::string(e) == "1"; }();
    impl->prepassFrame = depthPrepassEnabled && !noPrepass;   // (the depth prepass, ADR-0651; RT_NO_PREPASS=1 the A/B)
    impl->cpuGlobals.aoApply[0] = ssaoEnabled && impl->prepassFrame ? 1.0f : 0.0f;
    impl->cpuGlobals.aoApply[1] = static_cast<float>(impl->renderExtent.width);
    impl->cpuGlobals.aoApply[2] = static_cast<float>(impl->renderExtent.height);
    impl->ssaoRadius = ssaoParams.radius;
    impl->ssaoIntensity = ssaoParams.intensity;
    impl->ssaoSlices = ssaoParams.directions;
    impl->ssaoSteps = ssaoParams.steps;
    impl->ssrEnabledFrame = ssrEnabled;
    impl->taaSsrFrame = impl->taaFrame && ssrEnabled;   // (the resolve mixes the SSR in, before it: ADR-0661)
    impl->rtReflectFrame = rayTracedReflectionsEnabled;
    impl->ssrMaxRayDist = ssrParams.maxRayDist;
    impl->ssrThickness = ssrParams.thickness;
    impl->ssrMaxRoughness = ssrParams.maxRoughness;
    impl->ssrBlendStrength = ssrParams.blendStrength;
    impl->cloudStepsFrame = cloudStepsOverride;
    impl->lensEnabledFrame = lensEffectsEnabled;
    impl->debugViewFrame = debugView;
    impl->giSurfacesFrame = giSurfaces;   // (the light probes' light on surfaces this frame: `overlay gi`)
    impl->rayHitLookFrame = rayHitLook;   // (what a ray's hit takes of the scene pass's look: `overlay hitlook`)
    impl->showProbesFrame = showProbes;   // (the light probes shown: `overlay probes`)
    {
        float* pp = impl->probesPushFrame;
        pp[0] = 0.1f;    // (a disc 0.2 m across, whatever its box: Glenn, readable among the room's things)
        pp[1] = probesPickOnly && probesPickSet ? 1.0f : 0.0f;
        pp[2] = probesShaded ? 1.0f : 0.0f;
        pp[3] = 0.0f;
        for (int k = 0; k < 3; ++k) pp[4 + k] = probesPick[k];
        pp[7] = probesPickSet ? 1.0f : 0.0f;
    }
    impl->meterLowFrame = std::clamp(meterLow, 0.0f, 0.99f);   // (the eye's meter: ADR-0643)
    impl->meterHighFrame = std::clamp(meterHigh, impl->meterLowFrame + 0.01f, 1.0f);
    impl->meterCentreFrame = meterCentre;
    // Carry the debug-view selector into the globals UBO (the unused counts.w) so
    // the lit pass can write debug content (shadow/albedo/facing/cascades/depth)
    // into the HDR target; composite shows those raw. Buffer views (AO/SSR/
    // normals) stay composite-side. See shaders/vulkan/{mesh,composite}.frag.
    impl->cpuGlobals.counts[3] = debugView;
    impl->wireframeFrame = wireframe;
    impl->wireColor[0] = static_cast<float>(wireframeColor.x);
    impl->wireColor[1] = static_cast<float>(wireframeColor.y);
    impl->wireColor[2] = static_cast<float>(wireframeColor.z);
    // DOF runs only with a real aperture (pinhole = perfectly sharp → no pass).
    impl->dofEnabledFrame = dofEnabled && impl->dofAperture > 0.0f;
    // Wind sway (FLAG_WIND vegetation) — same constants as the Metal backend; the
    // vertex shader applies it per-instance from the model matrix base.
    float windTime = std::chrono::duration<float>(
                         std::chrono::steady_clock::now() - impl->windStart).count();
    // RT_WIND_TIME=<s> pins it (the cloud lab, tools/cloud_lab.py: every run's clouds stand in the same place)
    static const float kPinnedWind = [] { const char* e = std::getenv("RT_WIND_TIME"); return e ? static_cast<float>(std::atof(e)) : -1.0f; }();
    if (kPinnedWind >= 0.0f) windTime = kPinnedWind;
    windClock = windTime;   // (what the CPU reads the drawn whitecaps by: the spray, ADR-0619)
    // THE WEATHER'S WIND (ADR-0337; Renderer::windDir/Speed/Gust, set by DayNightSystem): wind1 xz where the air goes,
    // y how squally; wind2 xy how far the air has gone, z the sway's amplitude -- 0.12 at a moderate 6 m/s, as it
    // was, growing with the speed -- and w the speed itself (the sea's wave trains, mesh.frag; the sway's beat)
    const float wspd = std::max(windSpeed, 0.0f);
    impl->cpuGlobals.wind1[0] = windDir[0];  impl->cpuGlobals.wind1[1] = windGust;
    impl->cpuGlobals.wind1[2] = windDir[1];  impl->cpuGlobals.wind1[3] = windTime;
    // (xy the gust patches' offset, Wind::drift: the grass and trees bow to the patches a glider meets, wind.h)
    impl->cpuGlobals.wind2[0] = windDrift[0];
    impl->cpuGlobals.wind2[1] = windDrift[1];
    impl->cpuGlobals.wind2[2] = 0.12f * std::clamp(wspd / 6.0f, 0.25f, 2.6f);   // amplitude
    impl->cpuGlobals.wind2[3] = wspd;
    // THE MOTION'S CLOCKS (ADR-0662): last frame's wind (the sway worked out again at it), the crowd's previous rows'
    // offset, the sea's wave clock's step since last frame
    {
        float* pw = impl->prevWind;
        if (!impl->prevWindValid) {
            std::memcpy(pw, impl->cpuGlobals.wind1, sizeof(float) * 4);
            std::memcpy(pw + 4, impl->cpuGlobals.wind2, sizeof(float) * 4);
        }
        std::memcpy(impl->cpuGlobals.prevWind1, pw, sizeof(float) * 4);
        std::memcpy(impl->cpuGlobals.prevWind2, pw + 4, sizeof(float) * 4);
        std::memcpy(pw, impl->cpuGlobals.wind1, sizeof(float) * 4);
        std::memcpy(pw + 4, impl->cpuGlobals.wind2, sizeof(float) * 4);
        impl->prevWindValid = true;
        impl->cpuGlobals.motionRows[1] = impl->crowdRunRows;
        impl->cpuGlobals.motionRows[3] = impl->crowdSkinStart;   // (the first skinned crowd row: the palettes', ADR-0691)
        const float seaStep = impl->seaClockSeen && impl->seaClockHad ? impl->seaClockNow - impl->seaClockLast : 0.0f;
        std::memcpy(&impl->cpuGlobals.motionRows[2], &seaStep, sizeof(float));
        impl->seaClockHad = impl->seaClockSeen;
        impl->seaClockLast = impl->seaClockNow;
        impl->seaClockSeen = false;
    }
    // (the clouds' drift along the same wind is CloudMapSystem's now, ADR-0386: VolumetricCloudParams::driftX/Z)
    // A SKIP OF THE CLOCK (ADR-0644), seen once a frame: the light probes gather afresh (recordGi) and the temporal
    // history is forgotten (ADR-0661): the old hour's light is carried into neither
    impl->clockJumpedFrame = impl->lightPrevValid && lightJumped(impl->lightPrevSun, impl->cpuGlobals.skyMoonSun, impl->lightPrevMoon,
                                                                 impl->cpuGlobals.skyMoonDir, 3.0f);
    for (int k = 0; k < 3; ++k) {
        impl->lightPrevSun[k] = impl->cpuGlobals.skyMoonSun[k];
        impl->lightPrevMoon[k] = impl->cpuGlobals.skyMoonDir[k];
    }
    impl->lightPrevValid = true;
    if (impl->clockJumpedFrame) resetTemporalHistory();
#ifdef RT_ENABLE_IMGUI
    // Finalize the ImGui draw data (built by systems during render) before the
    // command buffer records it inside the composite pass.
    if (impl->imguiInitialized) ImGui::Render();
#endif
    impl->drawFrame();
    // (the temporal resolve's: this frame's camera is the next one's last, and the jitter moves on)
    impl->taaPrevViewProj = impl->taaCurViewProj;
    impl->taaHavePrev = true;
    impl->taaPrevCamera = impl->taaCamera;
    impl->taaHaveCamera = true;
    if (impl->taaFrame) ++impl->taaPhase;
    if (impl->fsrFrame) ++impl->fsrPhase;
    if (impl->dlssFrame) ++impl->dlssPhase;
    impl->cpuPart(Impl::CP_OTHER);   // (drawFrame's tail, after the present)
    static const bool dumpStats = std::getenv("RT_DUMP_STATS") != nullptr;
    static int partFrames = 0;
    if (dumpStats && ++partFrames == 120) {
        double* p = impl->cpuPartMs;
        double sum = 0;
        for (int k = 0; k < Impl::CP_COUNT; ++k) sum += p[k];
        const double n = partFrames;
        LOG_INFO("[cpu] endFrame ms per frame: fence wait %.2f | read-backs %.2f | uploads + retire %.2f | shadow lists %.2f | "
                 "instances + acquire %.2f | globals, lights, probes %.2f | waiting for the swapchain image (the GPU behind) %.2f "
                 "| record %.2f | submit + present %.2f | the rest %.2f | total %.2f",
                 p[Impl::CP_FENCE] / n, p[Impl::CP_READBACK] / n, p[Impl::CP_UPLOADS] / n, p[Impl::CP_SHADOW_LISTS] / n,
                 p[Impl::CP_INSTANCES_ACQUIRE] / n, p[Impl::CP_PREP] / n, p[Impl::CP_IMAGE_WAIT] / n, p[Impl::CP_RECORD] / n,
                 p[Impl::CP_SUBMIT] / n, p[Impl::CP_OTHER] / n, sum / n);
        for (int k = 0; k < Impl::CP_COUNT; ++k) p[k] = 0;
        partFrames = 0;
    }
}

// Defined unconditionally (the header declares the overrides); the body is a
// no-op unless RT_ENABLE_IMGUI is set, so the default build links cleanly.
void VulkanRenderer::initDebugUi(void* windowHandle) {
    (void)windowHandle;
#ifdef RT_ENABLE_IMGUI
    // Create the ImGui context here (the non-Apple path never did, which crashed
    // at the first NewFrame). Window::initDebugUi attaches the GLFW backend after.
    if (!impl->device) return;
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();

    // A generously-sized descriptor pool for ImGui's font/texture descriptors.
    // ImGui 1.92's imgui_impl_vulkan splits the combined image+sampler into
    // separate VK_DESCRIPTOR_TYPE_SAMPLER + VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE
    // descriptors, so the pool must offer all three types it may allocate.
    VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 64},
        {VK_DESCRIPTOR_TYPE_SAMPLER, 64},
        {VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 64},
    };
    VkDescriptorPoolCreateInfo poolInfo{};
    poolInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    poolInfo.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
    poolInfo.maxSets = 64;
    poolInfo.poolSizeCount = 3;
    poolInfo.pPoolSizes = sizes;
    if (vkCreateDescriptorPool(impl->device, &poolInfo, nullptr, &impl->imguiPool) != VK_SUCCESS) {
        LOG_ERROR("[vulkan] ImGui descriptor pool creation failed");
        return;
    }

    ImGui_ImplVulkan_InitInfo init{};
    init.Instance = impl->instance;
    init.PhysicalDevice = impl->physicalDevice;
    init.Device = impl->device;
    init.QueueFamily = impl->graphicsFamily;
    init.Queue = impl->graphicsQueue;
    init.DescriptorPool = impl->imguiPool;
    init.MinImageCount = 2;
    init.ImageCount = static_cast<uint32_t>(impl->swapchainImages.size());
    // ImGui draws into the composite (swapchain) render pass. Where the render
    // pass + MSAA fields live in ImGui_ImplVulkan_InitInfo has shifted twice, so
    // this is version-guarded:
    //   < 1.90    : RenderPass is the 2nd arg to Init; fonts via a command buffer.
    //   1.90–1.91 : RenderPass/MSAASamples flat in InitInfo; CreateFontsTexture().
    //   >= 1.92   : both moved into init.PipelineInfoMain, and the explicit
    //               CreateFontsTexture() was removed (fonts built lazily on first
    //               use). IMGUI_VERSION_NUM 19200 == 1.92.0.
#if defined(IMGUI_VERSION_NUM) && IMGUI_VERSION_NUM >= 19200
    init.PipelineInfoMain.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
    init.PipelineInfoMain.RenderPass = impl->compositeRenderPass;
    ImGui_ImplVulkan_Init(&init);            // fonts auto-managed in 1.92+
#elif defined(IMGUI_VERSION_NUM) && IMGUI_VERSION_NUM >= 19000
    init.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
    init.RenderPass = impl->compositeRenderPass;
    ImGui_ImplVulkan_Init(&init);
    ImGui_ImplVulkan_CreateFontsTexture();   // 1.90+: no command buffer needed
#else
    init.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
    ImGui_ImplVulkan_Init(&init, impl->compositeRenderPass);
    // Older ImGui: upload fonts via a one-time command buffer.
    VkCommandBufferAllocateInfo cba{};
    cba.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cba.commandPool = impl->commandPool;
    cba.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cba.commandBufferCount = 1;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    vkAllocateCommandBuffers(impl->device, &cba, &cmd);
    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &begin);
    ImGui_ImplVulkan_CreateFontsTexture(cmd);
    vkEndCommandBuffer(cmd);
    VkSubmitInfo submit{};
    submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &cmd;
    vkQueueSubmit(impl->graphicsQueue, 1, &submit, VK_NULL_HANDLE);
    vkQueueWaitIdle(impl->graphicsQueue);
    vkFreeCommandBuffers(impl->device, impl->commandPool, 1, &cmd);
    ImGui_ImplVulkan_DestroyFontUploadObjects();
#endif
    impl->imguiInitialized = true;
    LOG_INFO("[vulkan] ImGui backend initialized");
#endif
}

void VulkanRenderer::shutdownDebugUi() {
#ifdef RT_ENABLE_IMGUI
    if (!impl->imguiInitialized) return;
    vkDeviceWaitIdle(impl->device);
    ImGui_ImplVulkan_Shutdown();
    if (impl->imguiPool) vkDestroyDescriptorPool(impl->device, impl->imguiPool, nullptr);
    impl->imguiPool = VK_NULL_HANDLE;
    ImGui::DestroyContext();   // Window::shutdownDebugUi (GLFW) ran first
    impl->imguiInitialized = false;
#endif
}

// The non-Apple factory. Exactly one Renderer::create() is linked per target.
std::unique_ptr<Renderer> Renderer::create() {
    return std::make_unique<VulkanRenderer>();
}

// ---- WHO IS UNDER COVER (ADR-0616) ----
void VulkanRenderer::queryRainCover(const std::vector<RainQuery>& nearestFirst) {
    impl->rcPending.assign(nearestFirst.begin(),
                           nearestFirst.begin() + std::min<std::size_t>(nearestFirst.size(), static_cast<std::size_t>(kRainQueriesMax)));
}

std::vector<Renderer::RainAnswer> VulkanRenderer::rainCoverAnswers() {
    std::vector<RainAnswer> out;
    out.swap(impl->rcReady);
    return out;
}

bool VulkanRenderer::Impl::ensureRainCover() {
    if (rcTried) return rcOk;
    rcTried = true;
    const VkDeviceSize qBytes = Renderer::kRainQueriesMax * sizeof(Renderer::RainQuery), aBytes = Renderer::kRainQueriesMax * sizeof(float);
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (!createBuffer(qBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                          rcQueryBuf[i], rcQueryMem[i]) ||
            !createBuffer(aBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                          rcAnswerBuf[i], rcAnswerMem[i]))
            return false;
        vkMapMemory(device, rcQueryMem[i], 0, qBytes, 0, &rcQueryMapped[i]);
        vkMapMemory(device, rcAnswerMem[i], 0, aBytes, 0, &rcAnswerMapped[i]);
    }
    VkDescriptorSetLayoutBinding b[3]{};
    for (int k = 0; k < 3; ++k) {
        b[k].binding = static_cast<uint32_t>(k);
        b[k].descriptorType = k == 0 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        b[k].descriptorCount = 1;
        b[k].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.bindingCount = 3;
    li.pBindings = b;
    if (vkCreateDescriptorSetLayout(device, &li, nullptr, &rcSetLayout) != VK_SUCCESS) return false;
    const VkDescriptorPoolSize sizes[2] = {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, MAX_FRAMES_IN_FLIGHT},
                                           {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2 * MAX_FRAMES_IN_FLIGHT}};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = MAX_FRAMES_IN_FLIGHT;
    pi.poolSizeCount = 2;
    pi.pPoolSizes = sizes;
    if (vkCreateDescriptorPool(device, &pi, nullptr, &rcPool) != VK_SUCCESS) return false;
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        VkDescriptorSetAllocateInfo a{};
        a.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        a.descriptorPool = rcPool;
        a.descriptorSetCount = 1;
        a.pSetLayouts = &rcSetLayout;
        if (vkAllocateDescriptorSets(device, &a, &rcSets[i]) != VK_SUCCESS) return false;
        VkDescriptorImageInfo img{shadowSampler, shadowArrayView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
        VkDescriptorBufferInfo bq{rcQueryBuf[i], 0, VK_WHOLE_SIZE}, ba{rcAnswerBuf[i], 0, VK_WHOLE_SIZE};
        VkWriteDescriptorSet w[3]{};
        for (int k = 0; k < 3; ++k) {
            w[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[k].dstSet = rcSets[i];
            w[k].dstBinding = static_cast<uint32_t>(k);
            w[k].descriptorCount = 1;
            w[k].descriptorType = b[k].descriptorType;
        }
        w[0].pImageInfo = &img;
        w[1].pBufferInfo = &bq;
        w[2].pBufferInfo = &ba;
        vkUpdateDescriptorSets(device, 3, w, 0, nullptr);
    }
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 96};
    VkPipelineLayoutCreateInfo pl{};
    pl.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pl.setLayoutCount = 1;
    pl.pSetLayouts = &rcSetLayout;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(device, &pl, nullptr, &rcLayout) != VK_SUCCESS) return false;
    VkShaderModule mod = loadShaderModule(std::string(RT_VULKAN_SHADER_DIR) + "/rain_cover.comp.spv");
    if (!mod) return false;
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = mod;
    ci.stage.pName = "main";
    ci.layout = rcLayout;
    const VkResult r = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &ci, nullptr, &rcPipe);
    vkDestroyShaderModule(device, mod, nullptr);
    rcOk = r == VK_SUCCESS;
    if (!rcOk) rcPipe = VK_NULL_HANDLE;
    LOG_INFO("[vulkan] who is under cover: %s", rcOk ? "rain_cover.comp" : "unavailable (the pipeline failed)");
    return rcOk;
}

void VulkanRenderer::Impl::readRainCover() {
    std::vector<Renderer::RainQuery>& sent = rcSent[currentFrame];
    if (sent.empty() || !rcAnswerMapped[currentFrame]) return;
    const float* open = static_cast<const float*>(rcAnswerMapped[currentFrame]);
    for (std::size_t k = 0; k < sent.size(); ++k)
        rcReady.push_back(Renderer::RainAnswer{sent[k].x, sent[k].y, sent[k].z, sent[k].id, open[k]});
    if (rcReady.size() > 4u * Renderer::kRainQueriesMax)   // (nobody reading: keep the newest)
        rcReady.erase(rcReady.begin(), rcReady.end() - 4 * Renderer::kRainQueriesMax);
    sent.clear();
}

void VulkanRenderer::Impl::recordRainCover(VkCommandBuffer cmd) {
    rcSent[currentFrame].clear();
    if (!rainOn || rcPending.empty() || !ensureRainCover()) { rcPending.clear(); return; }
    const uint32_t n = static_cast<uint32_t>(rcPending.size());
    std::memcpy(rcQueryMapped[currentFrame], rcPending.data(), n * sizeof(Renderer::RainQuery));
    VkMemoryBarrier toRead{};
    toRead.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toRead.srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_HOST_WRITE_BIT;
    toRead.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_HOST_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         0, 1, &toRead, 0, nullptr, 0, nullptr);
    struct Push { float vp[16]; float map[4]; uint32_t counts[4]; } push{};
    std::memcpy(push.vp, cpuGlobals.rainVP, sizeof(push.vp));
    std::memcpy(push.map, cpuGlobals.rainMap, sizeof(push.map));
    push.counts[0] = n;
    static_assert(sizeof(Push) == 96, "rain_cover.comp's push constants");
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rcPipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rcLayout, 0, 1, &rcSets[currentFrame], 0, nullptr);
    vkCmdPushConstants(cmd, rcLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
    vkCmdDispatch(cmd, (n + 63u) / 64u, 1, 1);
    VkMemoryBarrier toHost{};
    toHost.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    toHost.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    toHost.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &toHost, 0, nullptr, 0, nullptr);
    rcSent[currentFrame] = std::move(rcPending);
    rcPending.clear();
}

void VulkanRenderer::Impl::destroyRainCover() {
    if (rcPipe) vkDestroyPipeline(device, rcPipe, nullptr);
    if (rcLayout) vkDestroyPipelineLayout(device, rcLayout, nullptr);
    if (rcPool) vkDestroyDescriptorPool(device, rcPool, nullptr);
    if (rcSetLayout) vkDestroyDescriptorSetLayout(device, rcSetLayout, nullptr);
    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (rcQueryBuf[i]) vkDestroyBuffer(device, rcQueryBuf[i], nullptr);
        if (rcQueryMem[i]) vkFreeMemory(device, rcQueryMem[i], nullptr);
        if (rcAnswerBuf[i]) vkDestroyBuffer(device, rcAnswerBuf[i], nullptr);
        if (rcAnswerMem[i]) vkFreeMemory(device, rcAnswerMem[i], nullptr);
        rcQueryBuf[i] = rcAnswerBuf[i] = VK_NULL_HANDLE;
        rcQueryMem[i] = rcAnswerMem[i] = VK_NULL_HANDLE;
        rcSent[i].clear();
    }
    rcPipe = VK_NULL_HANDLE;
    rcLayout = VK_NULL_HANDLE;
    rcPool = VK_NULL_HANDLE;
    rcSetLayout = VK_NULL_HANDLE;
    rcTried = rcOk = false;
}

}  // namespace engine
