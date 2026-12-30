// GPU-shared uniform/struct layouts, included by BOTH C++ (metal_renderer.mm)
// and MSL (prepended first by the shader loader — see loadShaderSource). One
// definition replaces the hand-mirrored copies that previously had to agree on
// padding by careful comments (ADR-0017 Phase 0).
//
// Layout rules both languages agree on: a 3-component vector is 16 bytes with
// 16-byte alignment (simd_float3 in C++, float3 in MSL), so a float3 followed
// by a scalar occupies 32 bytes, and explicit _pad fields exist only where a
// struct's total size must round up to a 16-byte multiple.
#ifndef RAYTRACER_SHADER_TYPES_H
#define RAYTRACER_SHADER_TYPES_H

#ifdef __METAL_VERSION__
#include <metal_stdlib>
using namespace metal;
typedef float2   simd_float2;
typedef float3   simd_float3;
typedef float4   simd_float4;
typedef float4x4 simd_float4x4;
typedef int      int32_t;
typedef uint     uint32_t;
#else
#include <simd/simd.h>
#include <cstdint>
namespace engine {
#endif

#define RT_MAX_LIGHTS 32
#define RT_MAX_CASCADES 4

struct CameraUniforms {
    simd_float4x4 viewProjection;
    simd_float4x4 view;
    simd_float3   cameraPosition;
    float         _camPad0;
    simd_float4x4 invViewProjection;
    simd_float4x4 projection;
    simd_float4x4 invProjection;
    simd_float2   screenSize;
    float         nearPlane;
    float         farPlane;
    // The weather's wind (ADR-0337), for the sway (windSway): the globals' wind1 and wind2 on Vulkan.
    simd_float3   windDir;        // xz where the air goes, unit
    float         windTime;       // seconds
    simd_float2   windDrift;      // how far the air has gone (m): the gust patches' offset
    float         windAmplitude;  // the sway at this speed
    float         windSpeed;      // m/s
    float         windGust;       // how squally
    float         _windPad[3];
    // Wireframe line colour override: rgb is the line colour, w>0.5 enables it (the
    // lit fragment then returns this flat colour instead of shading). Set per pass.
    simd_float4   wireColor;
    // The temporal jitter (temporal_aa.h): every matrix above that ends in clip space has it in, so the picture and its
    // depth agree. Where a thing IS on the screen, from frame to frame, is asked of this one, which has not.
    simd_float4x4 viewProjectionNoJitter;
    simd_float2   jitter;         // what it moved the picture by, in clip units (x right, y up); 0 when off
    float         _jitterPad[2];
    simd_float4   rays;           // the traced reflections (ray_reflect.metal): x how far from the camera (m), y over how
                                  // much of that they fade, z the roughest surface that has them, w 1 this frame
    simd_float4   window;         // ...and the viewer's own panes' (window.metal): x how far, y over how much; 0 none
};

// What the prepass's motion target holds where nothing was drawn (a real motion is under 1 on the screen)
#define RT_NO_MOTION 30000.0

// The upscaler's inputs (upscaleInputs, post_upscale.metal)
struct UpscaleInputUniforms {
    simd_float4x4 reproject;      // this frame's un-jittered clip -> last frame's, device y DOWN the screen as Vulkan's
    simd_float2   jitter;         // CameraUniforms::jitter, y down likewise
    float         reactivePull;   // how far glass, water and particles pull a pixel to the new frame (taaGuardPulls)
    float         skyPull;        // ...and the open sky
    float         ssrStrength;    // the screen-space reflection's share, mixed in here (0: none)
    int32_t       view;           // 19 the motion or 20 the mask, in the colour's place (debug views)
    float         _pad[2];
};

// The material flags the shaders read: RenderMaterial::FLAG_* (renderer.h), which owns them; metal_renderer.mm asserts
// that each one here is the same bit.
enum MaterialFlag : uint32_t {
    MaterialFlag_Checkerboard       = 1u << 0,
    MaterialFlag_AlphaTest          = 1u << 1,
    MaterialFlag_Wind               = 1u << 2,
    MaterialFlag_EmissiveVertexTint = 1u << 5,
    MaterialFlag_AlphaFromMap       = 1u << 6,
    MaterialFlag_FrontOnly          = 1u << 7,
    MaterialFlag_InteriorMap        = 1u << 16,
    MaterialFlag_Grass              = 1u << 17,
    MaterialFlag_LodBand            = 1u << 19,
    MaterialFlag_SignalState        = 1u << 20,
    MaterialFlag_EmissionFollowsPaint = 1u << 21,
    MaterialFlag_Foliage            = 1u << 22,
    MaterialFlag_UvBlend            = 1u << 23,
    MaterialFlag_ImpostorViews      = 1u << 24,
    MaterialFlag_Terrain            = 1u << 25,
    MaterialFlag_Clutter            = 1u << 26,
    MaterialFlag_LampState          = 1u << 27,
    MaterialFlag_Indoor             = 1u << 28,
};
// RenderMaterial::Surface: the road, the sea, the layered ground, the rivers and lakes, the rain (asserted likewise)
#define RT_SURFACE_ROAD_MARKINGS 11
#define RT_SURFACE_WATER 12
#define RT_SURFACE_TERRAIN_LAYERS 19
#define RT_SURFACE_RIVER 20
#define RT_SURFACE_RAIN_DROP 23
#define RT_SURFACE_RAIN_SHEET 24

struct ModelUniforms {
    simd_float4x4 model;
    simd_float4x4 normalMatrix;
};

// Planetary atmosphere pass (procedural-planet-plan P3). Filled each frame from the
// camera + sun + Renderer::AtmosphereParams; consumed by fragmentAtmosphereGlow.
struct AtmosphereUniforms {
    simd_float4x4 invViewProjection;
    simd_float4   cameraPosition;   // xyz
    simd_float4   sunDirection;     // xyz toward the sun
    simd_float4   planetCenter;     // xyz
    simd_float4   sunColor;         // rgb, w = intensity
    simd_float4   rayleighCoeff;    // rgb per length
    simd_float4   radii;            // x planetRadius, y atmosphereRadius, z rayleighH, w mieH
    simd_float4   mie;              // x mieCoeff, y mieG, z viewSamples, w lightSamples
};

struct MaterialUniforms {
    simd_float3 albedo;
    float       metallic;
    float       roughness;
    float       opacity;
    uint32_t    flags;          // MaterialFlag bits; 8..15 the surface id
    uint32_t    textureFlags;
    simd_float3 emission;
};

// What one batch's material says beyond its colours: its distance bands (metres from the camera), its features
// (material_features.metal), and the sea's own numbers (surface_water.metal). Draws are batched only where these are
// equal, so they are bound once a batch, not carried by every instance.
struct DrawUniforms {
    simd_float4 lodBand;     // FLAG_LOD_BAND: in over x..y, out over z..w (an equal pair is open)
    simd_float4 grassFade;   // FLAG_GRASS: xy shrinks away over, zw grows in over
    simd_float4 grassThin;   // FLAG_GRASS: xy the thinning band, z the share kept past it, w how much those grow
    simd_float4 featureMap;       // x triplanarScale (m), y variation, z topAmount, w topThreshold; each off at 0
    simd_float4 featureTop;       // rgb topColor, w topNoiseScale (m)
    simd_float4 featureStrength;  // x normalStrength; y the layered ground's: the sea's level over it (-1e30: no sea)
    // The sea's rings (FLAG_CAMERA_GRID; all zero for anything else). Its maps ride the material's texture slots: the
    // sea map in the occlusion's, the open ocean's in the metallic-roughness', the sea's state in the emissive.
    simd_float4 seaRings;    // x ring 0's cell (m), y its half-width in cells, z how many rings, w 1: the state map is in
    simd_float4 seaMap;      // xy the sea map's corner, z its cell (m; 0: no map), w the open ocean map's cell (0: none)
    simd_float4 seaTint;     // rgb the weather's colour over the water's own
    simd_float4 seaClock;    // x the waves' clock (s), y the surf's phase (breaker cycles)
    simd_float4 kerbMap;     // a street's kerb map in the occlusion's slot: xy its corner, z its cell (m; 0: no map)
};

// The leaf casters' cut (fragmentShadowCut): the band a card casts in, by its distance from the camera.
struct ShadowCutUniforms {
    simd_float4 cameraPosition;   // xyz
    simd_float4 lodBand;          // DrawUniforms::lodBand (all zero: no band)
};

// Per-instance variant of ModelUniforms + MaterialUniforms for batched draws.
struct GPUInstanceData {
    simd_float4x4 model;
    simd_float4x4 normalMatrix;
    simd_float4   albedo;      // w unused
    float         metallic;
    float         roughness;
    float         opacity;
    uint32_t      flags;       // MaterialFlag bits; 8..15 the surface id
    simd_float4   emission;    // w unused
    uint32_t      textureFlags;
    // What rides the engine transform's bottom row (never a projective row): a vehicle's lit-lamp mask, a signal's
    // state, a grass clump's rank and its ground's normal. `model` carries (0, 0, 0, 1) there.
    float         rowData[3];
    uint32_t      lastModel;   // the prepass's: 1 + where its last frame's model is in their buffer; 0: it has not moved
    uint32_t      _instPad[3];
};

// THE CROWD ON THE GPU (crowd.metal). Its rows, a matrix each: one a person this frame, kind after kind with the skinned
// kinds last; then one each for where they stood last frame; then the skinned ones' joints now, and last frame's.
struct CrowdUniforms {
    simd_float4 planes[5];   // the view's sides and the plane at its far end or near one, inward (xyz, d)
    simd_float4 eye;         // xyz; w the sim's clock (s)
    float    clockBefore;    // ...last frame
    float    tick, tickBefore;   // how far along the sim's tick the frame is drawn, and last frame's in this tick's terms
    float    step, stepBefore;   // ...and along the engine's step
    float    scale;              // 1 (RT_CROWD_DEBUG: 8, to be seen from anywhere)
    uint32_t agents, walkers;    // far travellers, near walkers
    uint32_t runRows;            // rows a person's own
    uint32_t skinStart;          // the first of a skinned kind
};

// What the crowd's vertex stages need to find a body's pose.
struct CrowdBody {
    uint32_t runRows, skinStart;   // CrowdUniforms'
    uint32_t skinned;              // 1: this kind's bodies are posed by their joints
    uint32_t _pad;
};

enum GPULightType : int {
    LightType_Point       = 0,
    LightType_Directional = 1,
    LightType_Spot        = 2,
    LightType_Room        = 3,   // a point that lights only inside its room's box (ADR-0365)
};

// A lamp as the light loops read it: a point, a spot or a room's light, laid out as Vulkan's (globals_block.glsl's Light)
struct GPUClusterLight {
    simd_float4 positionIntensity;   // w the intensity
    simd_float4 directionInner;      // a spot's direction and inner cosine; a room's box: its centre xz, then its axis xz
    simd_float4 colorOuter;          // w a spot's outer cosine, or the room's floor
    simd_float4 typeRange;           // x the type (a room's height is in its fraction, roomLightType); y the range;
                                     // zw the room's half extents
    simd_float4 shadow;              // x how big its glow is (m), which softens its shadow; 0: it casts none (ADR-0667)
};

// CLUSTERED LIGHTS (ADR-0361): the view cut into tiles by depth slices, and the lamps that reach each (cluster_bin.metal).
// `on` 0: there are no lists for what is being drawn, and it is lit by the 32 in LightUniforms.
struct ClusterUniforms {
    simd_float4x4 view;       // world -> view (it looks down -Z)
    int32_t tilesX, tilesY, slices, lightCount;
    float   zNear, zFar;      // the depths the slices span (m)
    float   tanHalfX, tanHalfY;
    float   slicesPerLog;     // slices / log(zFar / zNear)
    int32_t on;
    float   _clusterPad[2];
    // The world boxes round the camera (ADR-0640), whose lists follow the froxels', for points it may not see
    simd_float4 boxes;        // xyz their low corner, w a box's side (m)
    simd_int4   boxCount;     // xyz along each axis, w 1: made this frame
};

// THE LAMPS' SHADOWS (ADR-0667; lamp_shadow.metal)
struct LampShadowUniforms {
    float    near, fade;   // how far from the camera they reach, and over how much of that they fade out (m)
    int32_t  lamps;        // a pixel traces to this many, at most
    float    share;        // ...the first's light times this, at the least
    uint32_t frame;
    float    history;      // how much of last frame's answer is kept; 0: there is none to read
    simd_float4x4 lastViewProjection;   // last frame's camera, un-jittered
    simd_float3   lastEye;
};

// Where every vertex stage finds how long its mesh's vertices are, in floats (common.metal's vertexAt)
#define RT_VERTEX_FLOATS_SLOT 30

// What a ray's hit is shaded from (ray_hit.metal), one an instance of the near scene (ray_scene.h)
// THE LIGHT PROBES' STATE (ADR-0627; gi_probes.metal says what they are), as gi_common.glsl's GiState has it but for the
// probes' slots, which are a buffer of their own
#define RT_GI_BOXES 2
#define RT_GI_GROUND 4096      // a box's ground columns, at most
#define RT_GI_ROOM_GRIDS 128
struct GiRoomGrid {
    simd_float4 place;    // its centre's x and z, then its long axis u's
    simd_float4 span;     // the probes' half span along u and across it, their lowest y and highest
    simd_int4   counts;   // points along u, up, across, and its first in the pool
    float       ready;    // 0..1 how far its light counts: up as it is gathered, down as it is let go
    float       _pad[3];
};
struct GiState {
    simd_float4 origin[RT_GI_BOXES];   // xyz the grid index of the box's first probe, w metres between probes
    simd_int4   counts[RT_GI_BOXES];   // xyz probes along each axis, w the box's first slot
    simd_float4 params;                // x 0 off, 1 on, 2 gathering but not on surfaces; y the coarse box's fade (probes),
                                       // z and w a surface point's step off it and toward the eye (m)
    simd_int4   atlas;                 // x probes along a row, y rows, z the frame, w the boxes' probes
    simd_float4 ground[RT_GI_BOXES];   // xy the first column's x and z, z metres between them, w how many along x (0: none)
    simd_int4   rooms;                 // x the rooms' first slot, y how many in use, z the grids' inset (mm), w how many grids
    struct GiRoomGrid roomGrid[RT_GI_ROOM_GRIDS];
    float       groundH[RT_GI_BOXES * RT_GI_GROUND];
};
struct ProbesShown {       // `overlay probes` (probes_shown.metal)
    simd_float4 pick;          // a point whose probes are ringed in white; w 1: set
    float       radius;        // a disc's (m)
    int32_t     shaded;        // 1: by the light it holds, 0: its kind's colour
    int32_t     pickOnly;      // 1: the point's probes alone
    int32_t     _shownPad;
};
struct GiRound {           // one dispatch of gi_update.metal
    uint32_t first, total;     // its first probe, in the round of all of them
    float    hysteresis;       // how much of what a tile held stays
    float    reach;            // how far a ray goes (m)
    int32_t  fresh;            // 1: none of the old light is read
    int32_t  rooms;            // 1: the room probes
    int32_t  view;             // the debug view (14 to 16 change what is gathered)
};

struct RaySurface {
    simd_float4 albedoRough;     // rgb, w the roughness
    simd_float4 emissionMetal;   // rgb, w the metalness
#ifdef __METAL_VERSION__
    device const float* vertices;   // its mesh's (common.metal's vertexAt)
    device const uint* indices;
#else
    uint64_t vertices, indices;
#endif
    uint32_t flags;              // MaterialFlag bits; 8..15 the surface id
    float opacity;
    uint32_t vertexFloats;       // the length of one of its mesh's vertices
    uint32_t _surfacePad;
};

struct GPULight {
    simd_float3   position;            // point/spot
    float         intensity;
    simd_float3   direction;           // directional/spot
    float         innerCosAngle;       // spot (cos of inner cone)
    simd_float3   color;
    float         outerCosAngle;       // spot (cos of outer cone)
    GPUClusterLight lamp;              // a point or a spot again, as the lamps' loops read it
    int32_t       type;                // GPULightType
    int32_t       shadowMapIndex;      // -1 = no shadow
    float         range;               // point/spot falloff window radius
    float         _pad[1];
};

struct LightUniforms {
    GPULight lights[RT_MAX_LIGHTS];
    int32_t  lightCount;
    float    exposure;
    float    ambientMultiplier;
    float    preExposure;    // the exposure already in what the scene passes draw (ADR-0366); `exposure` is what is left
    // Procedural sky (ADR-0016, day/night). Written from `SceneLighting::sky`
    // in setLights(); the skybox, composite, and IBL-fallback paths read it.
    simd_float3 skySunDir;   float skySunIntensity;  // disc brightness, 0 at night
    simd_float3 skySunColor; float skySunGlow;   // w: the WIDE aureole (softened behind a ridge)
    simd_float3 skyZenith;   float _skp1;
    simd_float3 skyHorizon;  float _skp2;
    simd_float3 skyGround;   float _skp3;
    // Procedural clouds (ADR-0016 step 3). time = drift phase in seconds.
    float skyCloudCoverage; float skyCloudDensity;
    float skyCloudScale;    float skyCloudTime;
    // Grading (ADR-0017 Phase 3): tints the ambient/irradiance term only.
    simd_float3 ambientTint; float _grad0;
    // Aerial-perspective fog: lit color lerps toward fogColor with
    // 1-exp(-fogDensity*dist). Mirrors the offline tracer's Scene::fog so both
    // paths fade distant terrain into atmosphere and hide the far clip / LOD
    // seams. fogDensity 0 = off.
    simd_float3 fogColor; float fogDensity;
    // Exponential HEIGHT fog: when fogHeightFalloff > 0 the density decays with
    // altitude (density(y) = fogDensity * exp(-falloff * y)), integrated in
    // closed form along the view ray — ground vistas keep their haze while a
    // camera high above looks down through thin air instead of a white wash.
    // 0 = the old uniform fog.
    float fogHeightFalloff;
    // --- Scattering sky (cinematic-sky phase). skyModel 1 = the Hillaire-style
    // LUT sky is active: the skybox samples the sky-view LUT, the lit pass
    // replaces the exp fog with physically-based aerial perspective (per-channel
    // Rayleigh+Mie transmittance fading toward the sky radiance in the view
    // direction), and IBL rides the sky-baked environment cubes. 0 = legacy
    // gradient sky; every field below is then ignored. 2 = the physical sky
    // (sky_physical.metal), which reads skyPhysical* below instead.
    float skyModel;
    float skyMieG;             // Mie phase asymmetry (sun-ward haze glow)
    float skyAerial;           // aerial-perspective density multiplier (1 = physical)
    simd_float3 skyRayleighBeta; float skyRayleighH;   // scatter /m, scale height m
    simd_float3 skyMieBeta;      float skyMieH;        // EXTINCTION /m, scale height m
    float skyPlanetRadius;     // ground radius (m) — sky-view LUT uv mapping
    float skyAtmosRadius;      // atmosphere top radius (m)
    float skyCamHeight;        // camera height above ground the LUT was built at (m)
    float skySunDiscCos;       // cos of the sun's angular radius (disc cutoff)
    // The moon (the month): a phase-lit sphere disc. skyMoonSun is the TRUE
    // sun direction the disc is lit from (skySunDir carries the active light
    // — the moon itself at night); skyMoonIntensity 0 = below the horizon.
    simd_float3 skyMoonDir;    float skyMoonIntensity;
    simd_float3 skyMoonSun;    float skyMoonIllum;
    // The stars: the celestial frame in local space (see DayNightState),
    // the field's visibility (0 by day) and the Milky Way strength.
    simd_float3 skyCelX;       float skyStarGate;
    simd_float3 skyCelY;       float skyMilkyWay;
    simd_float3 skyCelZ;       float _skp4;
    simd_float4 skyCity;       // xy unit XZ toward the city, z light pollution (0..1)
    // Glass (GlassLook, renderer/glass_look.h, which fills these)
    simd_float4 viewerBoxA;    // the viewer's building or cabin: xyz its centre, w half along its axis u (0: none)
    simd_float4 viewerBoxB;    // xy the axis u (x, z), z half across it, w half up
    simd_float4 glass;         // x 1 a filter, 0 the old pane, 2 none; y the ceiling over the viewer (0: none);
                               // z how many times its tint a facade's glass reflects; w what a ray's hit takes of the
                               // scene pass's look, bits: 1 its surface's pattern, 2 the wet, 4 the lamps round the camera
    // The physical sky (ADR-0367; PhysicalSkyFrame, renderer.h): read where skyModel is 2, but for the three scales,
    // which are 1 under any other sky
    simd_float4 skyPhysical;   // x the ground's radius, y the camera's height over it (m), z the active light's
                               // illuminance above the air (units), w the cosine of its disc's radius
    simd_float4 skyPhysical2;  // x how much of the sun's disc shows, y the stars' and the moon's scale, z the air's top
                               // radius, w how far the aerial volume reaches (m; 0: none, as in a probe's bake)
    simd_float4 skyPhysical3;  // x 1 the active light is the sun, y the emission scale, z the city glow's scale
    simd_float4 skyMoonLook;   // the moon's: x radius, y halo width (radians), z halo strength, w its brightest white
    simd_float4 skySH[9];      // rgb the dome's light on a surface over pi, as spherical harmonics (ADR-0371)
    // The clouds' shadow on the ground (ADR-0387): CloudShadowParams (src/renderer/cloud_march_params.h), which fills
    // these four in this order
    simd_float4 cloudShadow;      // xy the weather map's corner in the air, z 1/extent, w its strength (0: off)
    simd_float4 cloudShadow2;     // xy the clouds' drift, z the deck's middle height
    simd_float4 cloudTypeBase;    // each cloud type's base height, and its middle
    simd_float4 cloudTypeMid;
};

// What the physical sky's passes are given: SkyViewParams and AerialVolumeParams (src/renderer/physical_sky_params.h),
// which own the fields' meanings and fill them; metal_renderer.mm asserts that the sizes agree.
struct SkyViewUniforms {
    simd_float4 planet, rayleigh, mie, sun, moon, ground, ozone;
};
struct AerialVolumeUniforms {
    simd_float4 planet, rayleigh, mie, sun, ozone, camRight, camUp, camForward;
};

// The frame's brightness, counted (luminanceHistogram): LuminanceMeter's numbers (src/renderer/luminance_meter.h)
#define RT_LUMINANCE_BINS 64
struct LuminanceUniforms {
    float   log2Min;
    float   binsPerStop;
    int32_t stride;
    int32_t centreWeight;   // the middle pixels' extra weight, in 16ths
};

// Sky LUT bake (cinematic-sky phase): parameters for the transmittance +
// sky-view compute kernels in atmosphere.metal. Filled from
// SkyScatteringParams + the scene sun whenever the cache key changes.
struct SkyLUTUniforms {
    simd_float4 sunDirection;   // xyz toward the sun (world), w = camera height (m)
    simd_float4 sunColor;       // rgb, w = intensity (sun illuminance scale)
    simd_float4 rayleigh;       // xyz scatter /m, w = scale height (m)
    simd_float4 mie;            // x scatter /m, y extinction /m, z scale height, w = phase g
    simd_float4 planet;         // x ground radius, y atmosphere top radius, z brightness, w = multiScatter
    simd_float4 ground;         // rgb ground albedo, w unused
};

// The volumetric clouds' march and their history: CloudMarchParams (src/renderer/cloud_march_params.h), which owns the
// fields' meanings and fills them; metal_renderer.mm asserts that the sizes agree. The names are the ones the shared
// march (shaders/vulkan/clouds_march.glsl) reads.
struct CloudUniforms {
    simd_float4x4 invViewProjection;    // about the camera: clip -> the offset from it
    simd_float4   cameraPosition, sunDirection, sunColor, skyAmbient, planetCenter;
    simd_float4   layer, params, march, detail;
    simd_float4x4 prevViewProjection;   // the offset from this camera -> last frame's clip
    simd_float4   frame;
    simd_float4   typeProfile[4];
    simd_float4   typeParams[4];
    simd_float4   typeRange, windOffset;
    simd_float4   typeHeights[4];
    simd_float4   mapRect, shape, high, flash;
    simd_float4   raySun, rayDir, rayAir, rayHaze;
    simd_float4   overRect, overDrift, overBase, overMid;
    simd_float4x4 sunMaps[4];
    simd_float4   sunMapCount;
};

// THE RAIN (rain_open.metal, rain.metal): the rain map's camera, how wet the ground is, and the falling rain's look. The
// names are Vulkan's globals' (shaders/vulkan/globals_block.glsl, which says what each part means), because rain.glsl
// reads them by name.
struct RainUniforms {
    simd_float4x4 rainVP;
    simd_float4 rainMap;        // x 1: there is a map (it rains, or the ground is still wet), y mm an hour, z the depth bias
    simd_float4 wet, wetLook, wetClass;
    simd_float4 porosity[6], film[6];
    simd_float4 wetFilm, puddles, puddles2;
    simd_float4 puddle[6];
    simd_float4 puddles3, people;
    simd_float4 rainDrops, rainWind, rainParts;
    simd_float4 rainLit;        // x 1: the far rain's near light was made this frame (rainLightKernel)
    simd_float4 rainRings;
    // ...and what rain.glsl reads of the frame's
    simd_float4 cameraPosition; // w the exposure already in what the scene passes draw
    simd_float4 wind1;          // w the wind's clock (s)
    simd_float4 aoApply;        // yz the picture's size
    simd_float4 skySunDir, skySunColor;
};

// Per-frame shadow sampling parameters. The rasterization depth bias is NOT
// here — it is applied on the shadow encoder (setDepthBias) from
// ShadowConfig::bias; these are the lookup-side and artistic controls.
struct ShadowUniforms {
    float   normalBias;      // world-space offset along the surface normal
    float   pcfRadius;       // PCF tap spread, in shadow-map texels
    int32_t shadowMapSize;
    int32_t debugShadow;     // 5 = lit shaders output the sun shadow factor as grayscale
    // Artistic response (ADR-0017 Phase 2): occluded regions lerp toward tint.
    simd_float3 shadowTint;
    float   shadowStrength;  // 0 = shadows off, 1 = full occlusion of direct light
    float   ambientStrength; // how much shadow also occludes the ambient/IBL terms
    float   _pad[2];
    // Cascaded shadow maps (sun): per-cascade light view-projection (into the
    // matching slice of the shadow-map array) and the view-space far distance of
    // each cascade for selection. cascadeCount active cascades, 0..RT_MAX_CASCADES.
    simd_float4x4 cascadeViewProjection[RT_MAX_CASCADES];
    simd_float4   cascadeSplit;   // view-space far depth of cascades 0..3 in x..w
    int32_t       cascadeCount;
    float         _pad2[3];
};

// Environment selection (ADR-0016). mode 0 = procedural sky, 1 = HDR cube.
// cloudsEnabled gates the procedural cloud overlay so the reflection-probe bake
// (which reuses the skybox shader) can render a clouds-free sky — animated
// clouds are a screen/SSR visual only, never baked into probes. envMaxMip is
// the top mip of the GGX-prefiltered environment cube (ADR-0017 Phase 3).
struct EnvUniforms {
    int32_t mode;
    int32_t cloudsEnabled;
    int32_t envMaxMip;
    // Scattering sky (cinematic-sky): 1 = mode-0 sky pixels sample the sky-view
    // LUT (+ analytic sun disc) instead of the gradient. 2 = the physical sky, whose light on surfaces is its harmonics
    // and its own cubemap (envMaxMip its mips). Ignored when mode == 1.
    int32_t skyModel;
};

struct GPUReflectionProbe {
    simd_float3 position;
    float       influenceRadius;
    simd_float3 boxMin;
    float       _pad0;
    simd_float3 boxMax;
    int32_t     probeIndex;   // index into cubemap array
};

// THE REFLECTION PROBES ALONG THE STREETS AND IN THE CAMERA'S STOREY (ADR-0373, 0374; reflect_probes.metal)
#define RT_REFLECT_PROBES 64
#define RT_REFLECT_GRID 64   // cells a side of the plan that says which probes a place may read
struct ReflectProbe {
    simd_float4 position;    // w 1: it has been lit
    simd_float4 boxMin, boxMax;
};
struct ReflectProbes {
    simd_float4 grid;        // x how many probes, yz the plan's corner, w a cell's side (m)
    ReflectProbe probes[RT_REFLECT_PROBES];
    uint32_t cells[RT_REFLECT_GRID * RT_REFLECT_GRID];   // the ProbeGrid's: 1 + a probe in each of the low three bytes
};

struct ProbeUniforms {
    int32_t probeCount;
    int32_t maxMipLevel;   // number of roughness mip levels in cubemap
    float   _pad[2];
};

struct SSRUniforms {
    float maxRayDist;
    float thickness;
    float maxRoughness;   // it fades to nothing by this
    float _pad;
};

// CDLOD terrain (ADR-0036): the per-node morph band. The terrain vertex shader
// lerps a vertex toward its baked morph target (in Vertex::tangent) by morphK,
// which ramps 0->1 as the camera distance crosses [morphStart, morphEnd].
struct TerrainUniforms {
    float morphStart;
    float morphEnd;
    float snowRises;   // 1: snow raises the drawn ground (snowRise); 0 where it is not the layered ground
    float _pad;
};

// The level's baked ground maps (Renderer::setTerrainNormalMap, setTerrainSurfaceMaps), for every lit draw.
struct GroundUniforms {
    simd_float4 normalMap;     // xy the map's corner in the world, z 1 / its side, w 1: there is one
    simd_float4 surfaceMaps;   // the cover and macro maps', likewise
    simd_float4 fades;         // the distance each takes over from the vertices at: x and 1/length y the normals, zw cover
    simd_float4 horizon;       // the mountains' shadow map, likewise (Renderer::setTerrainHorizon)
    float       detail;        // 1: surface relief (0: RT_TERRAIN_DETAIL=0)
    float       horizonLow;    // what its texels hold, sin(the ridge's height in the sky toward the light): at 0 ...
    float       horizonSpan;   // ... and how much more at 1
    float       _pad;
};

struct SSAOUniforms {
    float   radius;              // how far a surface looks for what hides its sky (m)
    float   intensity;           // the share of the occlusion applied
    int32_t directions, steps;   // the slices round each pixel, and the samples along each side of one
    float   frameTurn;           // this frame's turn of the pattern, 0..63
    float   fadeNear, fadeFar;   // SSAOParams::FADE_NEAR, FADE_FAR
    float   _pad;
};

// Temporal AO reprojection (kills foliage flicker from G-buffer aliasing).
// prevViewProjection (un-jittered) reprojects this frame's world position into last frame's
// screen to fetch the history AO; alpha is the history blend weight (0 on the
// first frame / after a resize, when no valid history exists yet).
struct AOTemporalUniforms {
    simd_float4x4 prevViewProjection;
    float         alpha;
    float         _pad[3];
};

struct BloomUniforms {
    float threshold, knee;   // in the picture's own (pre-exposed) units
};

// Which of the clouds' rays are marched this frame (cloud_march_params.h cloudTurn), and how the rest are carried along
struct CloudTurnUniforms {
    simd_uint2  block;   // one pixel of each block this size...
    simd_uint2  pixel;   // ...this one (in a block of 2 x 1, the other one in every other row)
    simd_uint2  size;    // the clouds' picture, whole
    simd_float2 blown;   // how far the wind took the clouds since last frame, x and z, as the drift counts it: against its way (m)
    float       keep;    // how much of the history a marched pixel keeps, once it has had enough rays
    float       young;   // a pixel that has had fewer rays than this is softened by its neighbours (0: none is)
    float       _pad[2];
};

// The cloud dome's turn this frame (clouds.metal cloudDome)
struct CloudDomeUniforms {
    simd_uint2 block;   // one texel of each block this size...
    simd_uint2 texel;   // ...this one
    float      keep;    // how much of what it held stays (0: made afresh)
    int32_t    viewOnly;   // 1: only what is on the screen
    float      _pad[2];
};

// The shafts of light's gather (sun_shafts.metal)
struct SunShaftUniforms {
    simd_float2 sunUv;   // where the sun is in the picture (0..1, y down; or a little outside it)
    float       white;   // the light that shows white
    float       _pad;
};

struct CompositeUniforms {
    // Does the render target apply the sRGB transfer function in HARDWARE on
    // write? Set from the presentation surface's pixel format, so the display
    // encode happens exactly once: in-shader for a linear-storage target
    // (macOS BGRA8Unorm, Vulkan's preferred UNORM swapchain), in hardware for
    // an sRGB one (visionOS — CompositorServices allows nothing else).
    int32_t targetEncodesSRGB;
    int32_t ssrEnabled;     // mix the reflection in here (0 too where the upscaler's inputs already have)
    int32_t debugView;      // 0=normal, 1=AO only, 2=SSR only, 3=depth, 4=normals,
                            // 5=shadow factor, 6=albedo (5/6 written by the lit pass)
    float   ssrBlendStrength;
    int32_t bloomEnabled;
    float   bloomIntensity;
    float   flare;          // the lens flare's strength (ADR-0799): 0 none
    float   shafts;         // the shafts of light's (ADR-0814, src/renderer/sun_shafts.h): 0 none
    int32_t tonemapOp;      // 0=ACES, 1=AgX (the "view transform" / film curve)
    float   gradeContrast;  // log-space contrast around middle grey (1 = neutral)
    float   gradeSaturation;// saturation around luma (1 = neutral)
    simd_float4 underwater;       // x 1: the eye is under water, y the surface over it, z how far one sees (m), w the wind's clock (s)
    simd_float3 underwaterColor;  // the water's own colour
    simd_float4 localExposure;    // Renderer::LocalExposure: x the bright parts, y the dark, z the most (stops); w 1: on (ADR-0812)
    // (No cloudMode. The volumetric overlay is composited onto the SCENE target
    // by fragmentCloudComposite, a fullscreen pass — so sky pixels carry it too,
    // and this pass just passes them through. It only needed a flag back when
    // the composite re-derived the sky itself.)
};

// One quad of the game's UI (Renderer::UiQuad): its corners from the top left clockwise, xy pixels and zw the texture's.
struct UiQuadData {
    simd_float4 corners[4];
    simd_float4 tint;
};

// Final lens-warp pass (virtual-camera plan Phase 4): Brown radial distortion,
// lateral chromatic aberration, and vignette in one resample of the composited
// image. All zero = exact passthrough, in which case the pass is skipped.
struct LensPostUniforms {
    float k1;                   // Brown radial terms (LensParams::distortionK1/K2)
    float k2;
    float chromaticAberration;  // ~0.01 = clearly visible fringe
    float vignette;             // fraction of darkening reached at the corners
    float aspect;               // width / height — keeps the warp radius circular
    float _pad[3];
};

// Depth-of-field gather (virtual-camera plan Phase 4). Distances in meters;
// cocScale converts sensor-plane CoC (meters) to pixels, maxCocPixels clamps
// the gather radius to the tap budget.
struct DOFUniforms {
    float focusDistance;
    float focalLength;      // meters (LensParams stores mm)
    float aperture;         // diameter, meters; 0 = pinhole (pass skipped)
    float cocScale;
    float maxCocPixels;
    float _pad[3];
};

#ifndef __METAL_VERSION__
}  // namespace engine
#endif

#endif  // RAYTRACER_SHADER_TYPES_H
