#version 450
#extension GL_GOOGLE_include_directive : require
// Volumetric clouds: one ray a pixel through the cloud layer (clMarch, clouds_march.glsl, which Metal runs too). Renders
// at HALF resolution into an RGBA16F target as a premultiplied overlay — rgb = in-scattered radiance, a =
// transmittance — reading only the scene depth (reverse-Z) for occlusion; clouds_resolve.frag blends it with last
// frame's and clouds_composite.frag upsamples it bilaterally onto the full-res HDR scene.
//
// Fullscreen triangle from composite.vert; ndc reconstruction uses the same
// FLIPPED invViewProjection convention as ssao.frag (uv*2-1, no negation).

// CloudMarchParams (src/renderer/cloud_march_params.h), which fills it
layout(set = 0, binding = 0) uniform CloudUniforms {
    mat4 invViewProjection;   // CAMERA-RELATIVE: clip -> the offset from the camera (ADR-0335)
    vec4 cameraPosition;
    vec4 sunDirection;
    vec4 sunColor;        // rgb, w intensity
    vec4 skyAmbient;      // rgb ambient, w time
    vec4 planetCenter;
    vec4 layer;           // x bottom, y top, z planetRadius, w domainMode
    vec4 params;          // x coverage, y densityScale, z noiseScale, w windSpeed
    vec4 march;           // x viewSteps, y lightSteps, z phaseG, w farDistance
    vec4 detail;          // x detailStrength (edge-erosion depth), y 1: the old coherent march offset (the A/B), z 1: the resolve reprojects by cloud depth, w 1: no cloud types (the A/B)
    mat4 prevViewProjection;   // last frame's (clouds_resolve.frag: the history's reprojection)
    vec4 frame;                // x this frame's dither offset in [0,1), y history weight (0: reset), z wisps (0: the old
                               // solid edges, RT_CLOUD_WISPS=0; ADR-0384), w unused
    // THE CLOUD TYPES (ADR-0336): along the axis 0 stratus, 1/3 stratocumulus, 2/3 cumulus, 1 cumulonimbus
    vec4 typeProfile[4];       // the height fractions: rise from x, full by y, full to z, gone by w
    vec4 typeParams[4];        // x density, y erosion, z anvil
    vec4 typeRange;            // x lo, y hi: the live weather's types
    vec4 windOffset;           // xy: the clouds' drift so far along the weather's wind (x, z m: ADR-0337)
    // THE WEATHER MAP (ADR-0386): each type's heights, the map's square in the air, the shape noise's scale
    vec4 typeHeights[4];       // x base, y top (m; top <= base: the deck's span)
    vec4 mapRect;              // x originX, y originZ, z 1 / extent, w 1: the map places the clouds
    vec4 shape;                // x the shape noise's frequency against noiseScale, yz the cirrus's sweep (x, z)
    vec4 high;                 // THE HIGH CLOUDS' cover (ADR-0797): x cirrus, y veil, z ripples
    vec4 flash;                // A LIGHTNING FLASH (ADR-0635): xyz where in the cloud its light is (m), w its light
                               //   (pre-exposed engine units; 0: none) -- the cloud lit from inside, round the channel
    vec4 raySun;               // THE SUN'S RAYS (ADR-0798, clSunRays): rgb the sun at the ground, w how far they are walked (0: off)
    vec4 rayDir;               // xyz toward the sun, w the haze's Mie g
    vec4 rayAir;               // rgb Rayleigh /m, w its scale height
    vec4 rayHaze;              // x Mie scattering, y extinction /m, z its scale height, w the ground's height
    vec4 overRect, overDrift, overBase, overMid;   // the clouds' shadow (CloudShadowParams, sky_common.glsl)
    mat4 sunMaps[4];           // the sun's shadow maps' views
    vec4 sunMapCount;          // x how many, y the share of the sun still a sharp beam
} u;

layout(set = 0, binding = 1) uniform sampler2D sceneDepth;
layout(set = 0, binding = 2) uniform sampler3D baseNoise;    // repeat, linear
layout(set = 0, binding = 3) uniform sampler3D detailNoise;  // repeat, linear
layout(set = 0, binding = 4) uniform sampler2D highClouds;   // R hairs, G ripples, B veil; tiling (high_cloud_noise.h)
layout(set = 0, binding = 5) uniform sampler2D weatherMap;   // R coverage, G cloud type, B wetness (ADR-0336)

layout(set = 0, binding = 6) uniform sampler2DArrayShadow sunMapPicture;   // the sun's shadow maps

#include "sky_common.glsl"

// How much of the sun gets past the clouds to a place in the air, and past everything solid (1: outside the maps)
float clPastClouds(vec3 p) {
    return cloudShadowOn(weatherMap, u.overRect, u.overDrift, u.overBase, u.overMid, p, u.rayDir.xyz);
}
float clPastSolid(vec3 p) {
    for (int c = 0; c < int(u.sunMapCount.x); ++c) {   // (the finest map that holds it)
        const vec4 clip = u.sunMaps[c] * vec4(p, 1.0);
        const vec3 at = vec3(clip.xy / clip.w * 0.5 + 0.5, clip.z / clip.w);
        if (all(greaterThan(at, vec3(0.0))) && all(lessThan(at, vec3(1.0)))) return texture(sunMapPicture, vec4(at.xy, float(c), at.z));
    }
    return 1.0;
}

#include "clouds_march.glsl"

layout(location = 0) in vec2 inUV;
layout(location = 0) out vec4 outColor;
layout(location = 1) out float outCloudDepth;   // each pixel's cloud depth (CloudSample, ADR-0334)

void main() {
    vec2 ndc = inUV * 2.0 - 1.0;   // flipped invVP: no manual y negation
    // THE RAY, from a point ~100 m out (reverse-Z depth 0.002, a few hundred near planes), not the near plane itself: there
    // the point minus the camera is a ~10 cm vector made of two ~10 km world positions in float32, and with the island's
    // 35 km far plane the inverse projection's own rounding on top -- every pixel's direction snapped to a coarse grid, and
    // far clouds came out as cubes (ADR-0332 addendum; Glenn: "the clouds look blocky"). The lab's 8 km far plane hid it.
    vec4 world = u.invViewProjection * vec4(ndc, 0.002, 1.0);
    vec3 dir = normalize(world.xyz / world.w);   // (already relative to the camera)

    // Scene depth occlusion (reverse-Z: background depth == 0 -> far).
    float depth = texture(sceneDepth, inUV).r;
    float tScene = u.march.w;
    if (depth > 0.0) {
        vec4 w = u.invViewProjection * vec4(ndc, depth, 1.0);
        tScene = length(w.xyz / w.w);
    }
    CloudSample s = clSkyAndAir(gl_FragCoord.xy, u.cameraPosition.xyz, dir, depth <= 0.0, tScene);
    outColor = s.overlay;
    outCloudDepth = s.depth;
}
