#version 450
#extension GL_GOOGLE_include_directive : require
#include "sky_common.glsl"
#include "gbuffer.glsl"
// Phase 2 forward fragment stage (ADR-0057). Faithful port of the Metal
// evaluateLighting + the procedural surface library (shaders/metal/lighting.metal
// + common.metal): multi-light Cook-Torrance (GGX + height-correlated Smith,
// windowed inverse-square falloff, spot cones) for directional/point/spot lights,
// plus the analytic city-surface library. Still missing vs Metal (later phases):
// shadows (Phase 3), IBL/probes (Phase 4 — ambient is a flat stand-in here),
// texture maps (Phase 2b), tone mapping (Phase 5). Output is scene-linear; the
// sRGB swapchain encodes on store.

#include "globals.glsl"

const float ENV_PI = 3.14159265359;
vec3 sampleEquirect(vec3 dir) {
    float u = atan(dir.z, dir.x) * (0.5 / ENV_PI) + 0.5;
    float v = acos(clamp(dir.y, -1.0, 1.0)) * (1.0 / ENV_PI);
    return texture(envEquirect, vec2(u, v)).rgb;
}

layout(push_constant) uniform Push {
    vec4  features[4];     // the material features (ADR-0098); the model is per instance
    vec4  albedoMetallic;     // rgb albedo, a metallic
    vec4  emissionRough;      // rgb emission, a roughness
    uvec4 surfaceFlags;       // x surfaceId, y rawFlags, z textureFlags
} pc;

// Material textures (set 1). textureFlags bits: 0 albedo, 1 metallic-roughness,
// 2 normal (sampled in a later phase — needs TBN), 3 AO, 4 emissive. Absent maps
// are bound to a 1x1 white default, so an unflagged sample is harmless.
layout(set = 1, binding = 0) uniform sampler2D albedoMap;
layout(set = 1, binding = 1) uniform sampler2D metallicRoughnessMap;
layout(set = 1, binding = 2) uniform sampler2D normalMap;
layout(set = 1, binding = 3) uniform sampler2D aoMap;
layout(set = 1, binding = 4) uniform sampler2D emissiveMap;

// THE LAMPS' SHADOWS (ADR-0667): lamp_shadow.comp's mask (lamp_shadows.glsl's slots), one texel a 2x2 block, written this
// frame when g.lampShadow.x is 1 -- read only by the scene pass over what the prepass drew (kPrepassed, the depth-equal
// pipelines' constant): only there is the pixel's surface the one the rays started from
layout(set = 0, binding = 26) uniform usampler2D lampShadowMask;
layout(constant_id = 0) const bool kPrepassed = false;

layout(location = 0) in vec3 inWorldPos;
layout(location = 1) in vec3 inWorldNormal;
layout(location = 2) in vec2 inTexcoord;
layout(location = 3) in vec3 inColor;
layout(location = 4) in vec3 inWorldTangent;
layout(location = 5) flat in vec3 inInstanceOrigin;   // per-instance variation (ADR-0098)
layout(location = 6) in vec3 inUvBlend;   // FLAG_UV_BLEND (bit 23): a second UV and its weight
layout(location = 7) flat in vec4 inImpA;   // FLAG_IMPOSTOR_VIEWS (bit 24): the tree's centre and yaw; FLAG_GRASS: its ground's normal xz
layout(location = 8) flat in vec4 inImpB;   // ...its window half extents Rb, Hh and its block's corner in the atlas
layout(location = 9) flat in float inWet;   // how wet a person is (ADR-0616): mesh.vert, from the instance's bottom row
#ifdef DEPTH_PREPASS
layout(location = 10) in vec4 inCurClip;    // THE MOTION (ADR-0662): this frame's clip position (not jittered) and last
layout(location = 11) in vec4 inPrevClip;   // frame's, from mesh.vert's kMotion
#endif

layout(location = 0) out vec4 outColor;
#ifdef PROBE_CAPTURE
// A REFLECTION PROBE'S CAPTURE (ADR-0372; mesh_probe.frag.spv, this file with PROBE_CAPTURE): what the surface IS, not
// how it is lit -- albedo and metallic (location 0), the world normal and roughness (1, as the scene pass writes it),
// emission and the distance from the probe (2) -- so the probe can be relit as the day and the lamps change
layout(location = 2) out vec4 outEmit;
#endif
layout(location = 1) out vec4 outNormal;   // the G-buffer: gbuffer.glsl (in the depth prepass: the motion target, ADR-0662)

// ---- BRDF (ported from lighting.metal) ------------------------------------
#include "lighting_common.glsl"
#include "gi_common.glsl"   // the light probes (ADR-0627)
// Procedural-sky environment (no clouds — they are never baked into IBL),
// ported from environment.metal sampleEnvironment. Used as an analytic stand-in
// for Metal's baked irradiance/prefiltered cubes; Vulkan bakes no cubemap (an HDR
// level samples its equirect map directly, below).
vec3 sampleEnvironment(vec3 dir) {
    float skyBlend = clamp(dir.y, 0.0, 1.0);
    const vec3 hor = skyHorizonToward(dir, g.skyHorizon.rgb, g.skyZenith.rgb, g.skySunDir.xyz);   // (by direction: ADR-0339)
    vec3 sky = mix(hor, g.skyZenith.rgb, pow(skyBlend, 0.5));
    vec3 lowerHaze = mix(hor, g.skyGround.rgb, smoothstep(0.0, -0.4, dir.y));
    float horizonBlend = smoothstep(-0.05, 0.05, dir.y);
    vec3 col = mix(lowerHaze, sky, horizonBlend);
    float disc = g.skySunDir.w;
    vec3 sc = g.skySunColor.rgb;
    float sunDot = max(dot(dir, g.skySunDir.xyz), 0.0);
    col += sc * pow(sunDot, 256.0) * 8.0 * disc;
    col += sc * pow(sunDot, 32.0) * 1.0 * disc;
    col += sc * pow(sunDot, 4.0) * 0.15 * disc;
    return col;
}

// THE SKY AS AMBIENT LIGHT: the dome and the broad brightening round the sun -- NOT the disc and its tight glow. The sun
// is lit directly (evaluateLighting); taking it again through the irradiance gave a surface facing the sun ~9x the
// sky's light, ~3.6x the direct sun, and a white sheen: sunlit leaf cards, bent sky-ward and facing every way, blew
// out (Glenn: "when they get light cast on them the lighting seems to blow out the leaves").
vec3 sampleSkyDome(vec3 dir) {
    float skyBlend = clamp(dir.y, 0.0, 1.0);
    const vec3 hor = skyHorizonToward(dir, g.skyHorizon.rgb, g.skyZenith.rgb, g.skySunDir.xyz);   // (by direction: ADR-0339)
    vec3 sky = mix(hor, g.skyZenith.rgb, pow(skyBlend, 0.5));
    vec3 lowerHaze = mix(hor, g.skyGround.rgb, smoothstep(0.0, -0.4, dir.y));
    vec3 col = mix(lowerHaze, sky, smoothstep(-0.05, 0.05, dir.y));
    float sunDot = max(dot(dir, g.skySunDir.xyz), 0.0);
    col += g.skySunColor.rgb * pow(sunDot, 4.0) * 0.15 * g.skySunDir.w;
    return col;
}

// ---- Procedural surface library (ported byte-for-byte from common.metal) ---
const float SURF_PI = 3.14159265;
// Lattice hash. The classic fract(sin(x)*43758) collapses once |x| outgrows
// float phase precision (~1e5) — routine here, where world-planar coords feed
// octaves like worldPos*37 before the *12.9898 — turning road grain and brick
// shading into BLOCKS on device. Hash the raw float BITS instead (xxhash-style
// avalanche): exact at any magnitude, and bit-identical across CPU / Metal /
// Vulkan (IEEE-754), so every backend now agrees per-brick. Pattern layouts
// reshuffle once relative to the old sin hash; statistics are unchanged.
// (the noise helpers and the ground's layers live in terrain_albedo.glsl, shared with the light probes' rays, ADR-0627)
#include "terrain_albedo.glsl"
// THE SHEETS' NEAR LIGHT (ADR-0668): rain_light.comp's small picture, a ring's after another (rain.glsl
// rainSheetNearLight), written this frame when g.rainLit.x is 1
layout(set = 0, binding = 27) uniform sampler2D rainLightTex;
#include "rain_light.glsl"   // the probes' and lamps' light on a raindrop (ADR-0668)
#include "rain.glsl"   // the far rain's sheets (ADR-0618) and the rings on standing water (ADR-0619)
#include "sea_caps.glsl"   // the sea's wave trains' phases and its whitecaps: shared text the CPU runs too (ADR-0619)
// (the procedural surfaces -- brick, asphalt, paving and the rest, by surface id -- live in surfaces.glsl, shared with
// the rays' hits, ADR-0640)
#include "surfaces.glsl"
// Natural ground (Surface::TerrainGround, id 13): the biome colour is baked in
// the vertex colour (grass/rock/sand/snow/sea floor); add fine albedo GRAIN so
// it isn't a flat wash. Normal micro-relief + roughness live in
// surfaceReliefTerrain below, like the road. Ported from surface_terrain.metal.
vec3 surfTerrain(vec3 base, vec3 worldPos) {
    float gr = fbm2(worldPos.x * 0.5, worldPos.z * 0.5) * 0.6 +
               fbm2(worldPos.x * 2.1, worldPos.z * 2.1) * 0.4;   // ~[0,1]
    return base * (0.90 + 0.18 * gr);
}

// Water (Surface::Water, id 12): depth-graded ocean colour + shoreline foam.
// meshUV.x = baked water depth (m), meshUV.y = baked distance to land (m).
// Colour only — the animated wave normals live in surfaceReliefWater below.
// Ported from surface_water.metal; `time` is g.wind1.w (seconds).
float gSeaFoam = 0.0;   // surfWater's foam (0..1), for the water composite: foam is opaque and matte
// THE SEA STATE HERE (ADR-0621; the sea's state map, main sets them): the wind over this water (m/s), how developed
// the sea is (0..1: the fetch's share of a fully developed sea), the breakers' spacing (m), and the surf's phase in
// cycles (the island's rhythm, SeaStateSystem). Without a map: the one wind, a developed sea, 24 m, 8 s a breaker.
float gSeaWind = -1.0, gSeaDev = 1.0, gSurfSpacing = 24.0, gSurfPhase = -1.0;
float gSeaOffshore = -1.0;   // the distance out from the waterline, uncapped (the sea map's a; ADR-0631); < 0: the shore's
float seaWind() { return gSeaWind >= 0.0 ? gSeaWind : g.wind2.w; }
// how rough: as authored at a moderate 6 m/s over an open sea; a calm's a third, a gale's over twice; a young sea
// (short fetch: a bay, the lee of the island) down to a third of that
float seaRoughness() { return clamp(seaWind() / 6.0, 0.35, 2.3) * mix(0.3, 1.0, sqrt(clamp(gSeaDev, 0.0, 1.0))); }
// THE SEA'S WAVE TRAINS (the normals' four; surfaceReliefWater): their headings, wavelengths, speeds, groups and
// phases are shared text the CPU runs too (sea_caps.glsl, ADR-0619: the whitecaps ride the same crests, and the
// spray rises from them); their slope amplitudes are the normals' alone. seaTrain gives train i's phase at P, turned
// to the island's wind, its heading and wavenumber, and its wave-group patch (0.45..1).
const float kSeaTrainAmp[4] = float[4](0.115, 0.100, 0.075, 0.080);
float seaTrain(int i, vec2 P, float t, out vec2 d, out float k, out float ampPatch) {
    const vec2 wd = normalize(g.wind1.xz + vec2(1e-5, 0.0));
    d = seaTrainDir(i, wd);
    k = 6.2831853 / seaTrainDirLen(i).z;
    ampPatch = seaTrainGroup(i, P);
    return seaTrainPhase(i, P, t, wd);
}
vec3 surfWater(vec3 base, float depth, float shore, vec3 worldPos, float time) {
    depth = max(depth, 0.0);   // (signed in the mesh: negative on a land corner)
    vec3 deep    = base;
    vec3 mid     = base * 2.0 + vec3(0.010, 0.045, 0.050);   // green-blue
    vec3 shallow = base * 3.0 + vec3(0.030, 0.130, 0.120);   // teal shallows
    float t = clamp(depth / 30.0, 0.0, 1.0);
    vec3 c = t < 0.5 ? mix(shallow, mid, t * 2.0) : mix(mid, deep, (t - 0.5) * 2.0);
    // Two-scale mottling, each drifting at its own rate (slow macro banding +
    // finer chop shading — a fixed single octave read as repetitive texture).
    // FAR OFF (ADR-0620: the sea now reaches the horizon, so most of a wide view is far water) the fine terms are
    // smaller than a pixel: the chop shading and the whitecaps fade out by 4 km and are not computed past it, where
    // they were already averaging to their mean
    const float farOff = smoothstep(2500.0, 4000.0, distance(worldPos, g.cameraPosition.xyz));
    float m1 = fbm2(worldPos.x * 0.011 + time * 0.006, worldPos.z * 0.011 - time * 0.002);
    float m2 = farOff < 1.0 ? mix(fbm2(worldPos.x * 0.055 - time * 0.010, worldPos.z * 0.055 + time * 0.004), 0.47, farOff) : 0.47;
    c *= 0.88 + 0.12 * m1 + 0.07 * m2;
    // THE SKY'S COLOUR IN IT (ADR-0630): the weather's tint over the whole palette, grey-green overcast, near black in a
    // storm (SeaStateSystem: features[1].xyz with the sea's rings, which have no top layer)
    if ((pc.surfaceFlags.y & (1u << 31)) != 0u) c *= pc.features[1].xyz;
    const float U = seaWind(), dev = clamp(gSeaDev, 0.0, 1.0);
    const vec2 wd = normalize(g.wind1.xz + vec2(1e-5, 0.0));   // (the island's heading: a heading varying by place shears
                                                              //  any pattern laid along it, far from the origin)
    // WHITECAPS THAT LIVE (ADR-0621): the crests of the long trains breaking white, by the wind over a developed sea --
    // shared text the CPU runs too (sea_caps.glsl seaWhitecap, ADR-0619: the spray rises where they break)
    if (farOff < 1.0) {
        float capF = seaWhitecap(worldPos.xz, time, wd, U, dev);
        if (capF > 0.0) {
            capF *= clamp(depth / 8.0, 0.0, 1.0) * 0.75 * (1.0 - farOff);
            c = mix(c, vec3(0.85, 0.92, 0.95), capF);
            gSeaFoam = max(gSeaFoam, capF * 0.6);
        }
        // FOAM STREAKS (ADR-0621): in a strong wind (past ~8 m/s, Beaufort 5, clear by 14) the foam is drawn out into
        // lanes along the wind -- nearly straight, roughly parallel, a few metres to tens apart, each broken into dashes
        // and patchy -- out where the water is open (not in the surf, which has its own foam)
        // (the lanes are a metre or two wide: past ~600 m they are thinner than a pixel and only alias into a
        // crosshatch of lines receding to the horizon, so they are gone by 1 km)
        const float streakW = smoothstep(8.0, 14.0, U) * dev * (1.0 - smoothstep(350.0, 1000.0, distance(worldPos, g.cameraPosition.xyz))) *
                              smoothstep(1.5, 4.0, depth) * smoothstep(20.0, 60.0, shore);
        if (streakW > 0.0) {
            const float a = dot(worldPos.xz, wd), x = dot(worldPos.xz, vec2(-wd.y, wd.x));
            // across the wind: lanes from two octaves of noise varying fast across and slowly along (so their spacing is
            // irregular), bent by a slow warp (so they wander and no two run parallel for long), widened to the pixel
            const float bend = 22.0 * vnoise2(a * 0.0028 + 1.3, x * 0.004 - 0.7) + 7.0 * vnoise2(a * 0.009 + 5.0, x * 0.012 + 3.1);
            const float xb = x + bend;
            const float sn = 0.65 * vnoise2(xb * 0.09, a * 0.002 - 0.3) + 0.35 * vnoise2(xb * 0.23 + 11.0, a * 0.005 + 2.0);
            const float ridge = 1.0 - abs(2.0 * sn - 1.0);
            const float lane = smoothstep(0.90 - fwidth(ridge), 0.985, ridge);
            // along it: dashes of every length, carried downwind -- an fbm on a sheared domain, so its lattice never lines
            // up into rows across the lanes -- and whole stretches without
            const float dash = smoothstep(0.40, 0.62, fbm2(a * 0.035 - time * 0.25 + xb * 0.023, xb * 0.19 + a * 0.006));
            const float patches = smoothstep(0.35, 0.75, fbm2(a * 0.003 + 4.1, x * 0.009 - 2.7));
            const float streak = lane * dash * patches * streakW * 0.35;
            c = mix(c, vec3(0.86, 0.92, 0.95), streak);
            gSeaFoam = max(gSeaFoam, streak * 0.6);
        }
    }
    // Lapping shoreline foam: a narrow washing edge plus patchy streaks (the band is never wider than 13 m: worked
    // out only where it can reach).
    float band = shore > 0.001 && shore < 13.0 ? 6.0 + 4.5 * fbm2(worldPos.x * 0.05, worldPos.z * 0.05) +
                 2.5 * sin(time * 0.8 + 6.2831853 * fbm2(worldPos.x * 0.02, worldPos.z * 0.02)) : 0.0;
    if (shore > 0.001 && shore < band) {
        float u = 1.0 - shore / band;
        float pattern = fbm2(worldPos.x * 0.35 + time * 0.22, worldPos.z * 0.35 - time * 0.13);
        pattern *= pattern;                      // patchy streaks, not a wash
        float f = u * u * (0.20 + 0.60 * pattern);
        f += smoothstep(0.85, 1.0, u) * 0.30;    // bright washing edge
        c = mix(c, vec3(0.92, 0.96, 0.98), clamp(f, 0.0, 1.0));
        gSeaFoam = max(gSeaFoam, clamp(f, 0.0, 1.0));
    }
    // THE SURF (ADR-0330; #187, the reference's white lines along the beach): breakers rolling in to the waterline
    // on the shore distance, each a sharp white front with foam behind it. They break only where the water is shallow
    // enough, so a steep shore gets one line at its foot and a long shelf several; each crest is broken along the
    // shore by its own noise (a wave's id seeds it), so no two sets match and no line runs unbroken. A pool's band is 0.
    // FROM THE SEA STATE (ADR-0621): the rhythm is the island's (the period its wind sets, gSurfPhase); the spacing,
    // the height (how deep they break: ~4 m of water at the authored 6 m/s, deeper in a gale) and the whiteness are
    // the sea's here -- a windward beach the open ocean feeds rolls big, a lee shore or a bay barely laps.
    // THE FOAM LINGERS (ADR-0621): after a crest passes, the foam it broke into stays, spreading into coarser lace and
    // thinning, through most of the time to the next.
    const float rough = seaRoughness();
    const float breakDepth = clamp(4.0 * sqrt(rough), 1.0, 7.0);
    // OVER THE BARS AND REEFS (ADR-0631): the waves break wherever the water is shallow enough, not only at the shore --
    // a sandbar or a reef far out gets its own lines of white water, their crests laid along the distance offshore
    // (the uncapped one: the shore distance stops at the surf's band)
    const float outward = gSeaOffshore >= 0.0 && shore > 100.0 ? max(shore, gSeaOffshore) : shore;
    // (far out, only a sea rough enough breaks on a bar or a reef: a calm laps the beach and leaves the reefs be)
    const float offshoreBreak = smoothstep(0.6, 1.0, rough);
    if (shore > 1.0 && outward < 3500.0 && depth < breakDepth && (shore < 110.0 || offshoreBreak > 0.0)) {
        float warp = 9.0 * fbm2(worldPos.x * 0.004 + 3.1, worldPos.z * 0.004 - 1.7);   // crests not quite the contours
        const float cyc = gSurfPhase >= 0.0 ? gSurfPhase : time / 8.0;
        float ph = (outward + warp) / max(gSurfSpacing, 4.0) + cyc + 0.5;
        float id = floor(ph), w = fract(ph) - 0.5;   // w: 0 at the crest, < 0 shoreward of it, > 0 the trail behind
        // (the front widens to the pixel's footprint: far off it neither aliases nor thins to nothing)
        float fw = fwidth(ph);
        float front = smoothstep(-0.05 - fw, 0.0, w) * exp(-max(w, 0.0) * 6.0 / (1.0 + 6.0 * fw));
        float along = fbm2(worldPos.x * 0.018 + id * 7.13, worldPos.z * 0.018 - id * 3.71) *
                      (0.6 + 0.6 * fbm2(worldPos.x * 0.003 - 4.2, worldPos.z * 0.003 + 2.6));   // (and calmer stretches)
        float zone = (1.0 - smoothstep(0.5 * breakDepth, breakDepth, depth)) * smoothstep(1.0, 3.0, shore);
        float lace = fbm2(worldPos.x * 0.45 + cyc * 0.4, worldPos.z * 0.45 - id * 1.3);
        float surf = front * smoothstep(0.38, 0.62, along) * (0.45 + 0.75 * lace) * zone;
        // ...the foam the last crest left: `age` its cycles since it passed (0 just behind it), seeded by that crest
        const float age = fract(ph - 0.5), last = floor(ph - 0.5);
        const float alongLast = last == id ? along : fbm2(worldPos.x * 0.018 + last * 7.13, worldPos.z * 0.018 - last * 3.71) *
                                                     (0.6 + 0.6 * fbm2(worldPos.x * 0.003 - 4.2, worldPos.z * 0.003 + 2.6));
        const float sc = 0.45 / (1.0 + 2.0 * age);   // the lace coarsens as the bubbles spread
        const float old = fbm2(worldPos.x * sc + last * 2.9, worldPos.z * sc - last * 1.7);
        const float linger = exp(-2.5 * age) * smoothstep(0.40 + 0.30 * age, 0.60 + 0.30 * age, old) *
                             smoothstep(0.30, 0.55, alongLast) * zone * 0.75;
        surf = max(surf, linger);
        // the broken water left behind: a faint wash over the whole surf zone, thicker nearer the beach (the beach's
        // own: a reef a kilometre out under 1.5 m of water is not awash)
        surf = max(surf, zone * (1.0 - smoothstep(0.0, 1.5, depth)) * 0.35 * smoothstep(0.5, 0.8, lace) * (1.0 - smoothstep(60.0, 110.0, shore)));
        if (shore >= 110.0) surf *= offshoreBreak;
        surf = clamp(surf * clamp(0.35 + 0.65 * rough, 0.2, 1.3), 0.0, 1.0);
        c = mix(c, vec3(0.90, 0.94, 0.96), surf);
        gSeaFoam = max(gSeaFoam, surf);
    }
    return c;
}

float gNormalVariance = 0.0;   // a normal map's averaged-away bumps (Toksvig, ADR-0377)
// ---- MATERIAL FEATURES (ADR-0098): generic, any surface, each off at 0 --------------------
// pc.features[0] = (triplanarScale, variation, topAmount, topThreshold)
// pc.features[1] = (topColor.rgb, topNoiseScale),  pc.features[2].x = normalStrength
float featHash(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.zyx + 31.32);
    return fract((p.x + p.y) * p.z);
}
vec4 triplanarSample(sampler2D t, vec3 p, vec3 w) {
    return texture(t, p.zy) * w.x + texture(t, p.xz) * w.y + texture(t, p.xy) * w.z;
}
// Triplanar normal mapping, whiteout-style: each projection's tangent normal applied in its plane.
vec3 triplanarNormal(sampler2D t, vec3 p, vec3 n, vec3 w, float strength) {
    vec2 tx = (texture(t, p.zy).xy * 2.0 - 1.0) * strength;
    vec2 ty = (texture(t, p.xz).xy * 2.0 - 1.0) * strength;
    vec2 tz = (texture(t, p.xy).xy * 2.0 - 1.0) * strength;
    return normalize(n + vec3(0.0, tx.y, tx.x) * w.x + vec3(ty.x, 0.0, ty.y) * w.y + vec3(tz.x, tz.y, 0.0) * w.z);
}

vec3 applySurface(uint id, vec3 base, vec3 worldPos, vec3 n, vec2 meshUV, float time) {
    if (id >= 1u && id <= 11u) return surfaceAlbedo(id, base, worldPos, n, meshUV);   // (surfaces.glsl)
    vec3 c;
    switch (id) {
        case 12u: c = surfWater(base, meshUV.x, meshUV.y, worldPos, time); break;
        case 13u: c = surfTerrain(base, worldPos); break;
        default:  return base;
    }
    return clamp(c, 0.0, 1.0);
}
vec3 applyCheckerboard(vec3 albedo, vec3 worldPos) {
    int cx = int(floor(worldPos.x));
    int cz = int(floor(worldPos.z));
    bool dark = ((cx + cz) & 1) != 0;
    return dark ? albedo * 0.3 : albedo;
}

// ---- procedural surface relief (ported from surfaces.metal) ----------------
// Normal/roughness perturbation for the surfaces that carry no baked normal or
// roughness map (road, terrain, water). Runs AFTER the normal-map sample, so it
// perturbs whatever normal that produced — road and terrain add to it, water
// replaces it outright.

// Road micro-relief. The 0.35 tilt (not 0.6) is deliberate: the harder tilt was
// tuned under the SUN, but street lamps are close, low lights whose direction
// rakes the surface — the old tilt turned their pools into blotchy patches.
// Ported from surface_road.metal (metal c5fe504).
void surfaceReliefRoad(vec3 worldPos, inout vec3 normal, inout float rough) {
    float rx = worldPos.x, rz = worldPos.z;
    float b0 = vnoise2(rx * 2.6, rz * 2.6) + 0.5 * vnoise2(rx * 11.0, rz * 11.0)
             + 0.3 * vnoise2(rx * 37.0, rz * 37.0);
    float bx = vnoise2(rx * 2.6 + 0.4, rz * 2.6) + 0.5 * vnoise2(rx * 11.0 + 1.7, rz * 11.0)
             + 0.3 * vnoise2(rx * 37.0 + 2.3, rz * 37.0) - b0;
    float bz = vnoise2(rx * 2.6, rz * 2.6 + 0.4) + 0.5 * vnoise2(rx * 11.0, rz * 11.0 + 1.7)
             + 0.3 * vnoise2(rx * 37.0, rz * 37.0 + 2.3) - b0;
    normal = normalize(normal + vec3(-bx, 0.0, -bz) * 0.35);
    float spk = vnoise2(rx * 23.0, rz * 23.0);
    rough = clamp(rough + (spk - 0.5) * 0.25, 0.8, 1.0);   // (dry asphalt stays rough: never a mirror fleck)
}

// Natural ground micro-relief: slope-scaled normal perturbation (steep rock
// tilts hard, flat sand/grass stays gentle) + roughness variation (rock rough,
// high flat snow a touch glossier). Ported from surface_terrain.metal.
void surfaceReliefTerrain(vec3 worldPos, inout vec3 normal, inout float rough) {
    float wx = worldPos.x, wz = worldPos.z;
    float slope = clamp(1.0 - normal.y, 0.0, 1.0);
    // Steeper => more relief. Gentle ground stays soft (the stylized look: the fine octave on
    // flat grass read as white glitter), rock keeps its grain.
    float amp = 0.14 + 0.8 * slope;
    float fineW = 0.08 + 0.3 * slope;
    float g0 = vnoise2(wx * 1.7, wz * 1.7) + 0.5 * vnoise2(wx * 5.3, wz * 5.3)
             + fineW * vnoise2(wx * 15.0, wz * 15.0);
    float gx = vnoise2(wx * 1.7 + 0.4, wz * 1.7) + 0.5 * vnoise2(wx * 5.3 + 1.7, wz * 5.3)
             + fineW * vnoise2(wx * 15.0 + 2.3, wz * 15.0) - g0;
    float gz = vnoise2(wx * 1.7, wz * 1.7 + 0.4) + 0.5 * vnoise2(wx * 5.3, wz * 5.3 + 1.7)
             + fineW * vnoise2(wx * 15.0, wz * 15.0 + 2.3) - g0;
    normal = normalize(normal + vec3(-gx, 0.0, -gz) * amp);
    float snowy = clamp((worldPos.y - 80.0) / 30.0, 0.0, 1.0) * (1.0 - slope);
    rough = clamp(mix(0.93, 0.72, snowy) + (vnoise2(wx * 11.0, wz * 11.0) - 0.5) * 0.14,
                  0.55, 1.0);
}

// Ocean waves: an animated multi-scale wave normal — two swells at offset
// headings + two chop trains, analytic slopes, amplitude-modulated by slow
// noise patches, plus a distance-faded micro-ripple. Crest sharpening + a
// roughness lift near crests structure the sun glint. Ported from
// surface_water.metal.
void surfaceReliefWater(vec3 worldPos, vec2 meshUV, float time, vec3 cameraPos,
                        inout vec3 normal, inout float rough) {
    float wx = worldPos.x, wz = worldPos.z;
    float wt = time;
    vec2 P = vec2(wx, wz);
    // Shallows damp the swell so the waterline doesn't wobble the beach.
    float depthFade = 0.15 + 0.85 * clamp(meshUV.x / 6.0, 0.0, 1.0);
    float slopeX = 0.0, slopeZ = 0.0, crest = 0.0;
    // THE SEA STATE (ADR-0337, ADR-0621): the trains' heading the wind's (seaTrain), their height the sea's roughness
    // here (as authored at a moderate 6 m/s over an open sea; a calm's a third, a gale's over twice)
    const float seaState = seaRoughness();
    // Each train fades once its wavelength drops toward the pixel footprint —
    // otherwise the short chop aliases into a corduroy grating at distance.
    float dist = length(cameraPos - worldPos);
    const float trainFade[4] = float[4](0.00035, 0.00045, 0.0012, 0.0035);
    for (int i = 0; i < 4; ++i) {
        float fade = exp(-dist * trainFade[i]);
        if (fade < 0.02) continue;
        vec2 d;
        float k, ampPatch;
        float ph = seaTrain(i, P, wt, d, k, ampPatch);
        float s = sin(ph), cph = cos(ph);
        float w = kSeaTrainAmp[i] * ampPatch * fade * seaState;
        float slope = w * cph * (0.55 + 0.45 * (s * 0.5 + 0.5));  // sharpened crests
        slopeX += d.x * slope;
        slopeZ += d.y * slope;
        crest += w * (s * 0.5 + 0.5);
    }
    // Micro-ripple: two advected octaves, faded by camera distance so the
    // horizon stays calm instead of shimmering with sub-pixel noise.
    float lodFade = exp(-dist * 0.004);
    if (lodFade > 0.02) {
        float g0 = vnoise2(wx * 1.6 + wt * 0.50, wz * 1.6 + wt * 0.23) +
                   0.5 * vnoise2(wx * 4.7 - wt * 0.40, wz * 4.7 + wt * 0.31);
        float gx = vnoise2(wx * 1.6 + 0.30 + wt * 0.50, wz * 1.6 + wt * 0.23) +
                   0.5 * vnoise2(wx * 4.7 + 0.30 - wt * 0.40, wz * 4.7 + wt * 0.31) - g0;
        float gz = vnoise2(wx * 1.6 + wt * 0.50, wz * 1.6 + 0.30 + wt * 0.23) +
                   0.5 * vnoise2(wx * 4.7 - wt * 0.40, wz * 4.7 + 0.30 + wt * 0.31) - g0;
        slopeX += gx * 0.45 * lodFade;
        slopeZ += gz * 0.45 * lodFade;
    }
    normal = normalize(vec3(-slopeX * depthFade, 1.0, -slopeZ * depthFade));
    // Sea-state roughness: glassy troughs, scuffed crests.
    rough = clamp(rough + smoothstep(0.10, 0.30, crest) * 0.10, 0.02, 0.30);
}

// The three ids are mutually exclusive; mirrors the applySurfaceRelief
// dispatcher in surfaces.metal.
void applySurfaceRelief(uint id, vec3 worldPos, vec2 meshUV, float time,
                        vec3 cameraPos, inout vec3 normal, inout float rough) {
    if (id == 11u || id == 7u) surfaceReliefRoad(worldPos, normal, rough);   // (asphalt too: ADR-0378)
    else if (id == 13u) surfaceReliefTerrain(worldPos, normal, rough);
    else if (id == 12u) surfaceReliefWater(worldPos, meshUV, time, cameraPos,
                                           normal, rough);
}

// THE ROOM A WINDOW REFLECTS (the viewer's own glass, at night a dark mirror of the lit room): the light the
// point lights near it throw (a floor's ceiling panels, staged as interiorPoints), as the radiance of the room's
// surfaces they light -- irradiance times a room's average reflectance (0.6) over pi, half of it facing the glass.
// (is p inside the viewer's box: the building they stand in, the cabin they ride; SceneLighting::viewerBox)
bool inViewerBox(vec3 p) {
    if (g.viewerBoxA.w <= 0.0) return false;
    vec3 d = p - g.viewerBoxA.xyz;
    vec2 u = g.viewerBoxB.xy;
    return abs(dot(d.xz, u)) <= g.viewerBoxA.w && abs(dot(d.xz, vec2(-u.y, u.x))) <= g.viewerBoxB.z &&
           abs(d.y) <= g.viewerBoxB.w;
}

vec3 roomRadiance(vec3 worldPos) {
    // (the lights in the viewer's own box only -- a street lamp past a bus window is not the saloon; and from the
    // pixel's cluster when the lights are clustered, where the 32 hold only the sun -- Glenn, 2026-11-08: "the bus
    // windows should probably reflect the interior")
    vec3 e = vec3(0.0);
    uint off, n;
    if (clusterCellAt(worldPos, off, n)) {
        for (uint k = 0u; k < n; ++k) {
            Light light = clusterLights[clusterIndices[off + k]];
            const int lt = int(light.typeRange.x);
            if ((lt != 0 && lt != 3) || !inViewerBox(light.positionIntensity.xyz)) continue;
            float dist = length(light.positionIntensity.xyz - worldPos);
            e += light.colorOuter.rgb * light.positionIntensity.w * distanceAttenuation(dist, light.typeRange.y);
        }
        return e * (0.6 / PI) * 0.5;
    }
    int count = min(g.counts.x, 32);
    for (int i = 0; i < count; ++i) {
        Light light = g.lights[i];
        const int lt = int(light.typeRange.x);
        if ((lt != 0 && lt != 3) || !inViewerBox(light.positionIntensity.xyz)) continue;   // point and room lights only
        float dist = length(light.positionIntensity.xyz - worldPos);
        e += light.colorOuter.rgb * light.positionIntensity.w * distanceAttenuation(dist, light.typeRange.y);
    }
    return e * (0.6 / PI) * 0.5;
}

// THE CEILING'S PANELS IN A WINDOW (the viewer's own glass): the reflected ray out to the ceiling over them, and a
// lit 600 x 1200 panel wherever it lands on the office grid -- every 2.4 m, square to the building (the viewer box's
// axis), as furniture.cpp hangs them. A cheap interior map of the room behind the viewer: at night the panels shine
// in the black glass, by day they are lost in the light coming through.
vec3 ceilingPanels(vec3 P, vec3 R) {
    float ceilY = g.glassMode.y;
    if (ceilY <= 0.0 || R.y < 0.02) return vec3(0.0);
    float t = (ceilY - 0.02 - P.y) / R.y;
    if (t <= 0.0 || t > 40.0) return vec3(0.0);
    vec3 H = P + R * t;
    vec2 u = g.viewerBoxB.xy, w = vec2(-u.y, u.x);
    vec2 d = H.xz - g.viewerBoxA.xz;
    vec2 q = vec2(dot(d, u), dot(d, w));
    if (abs(q.x) > g.viewerBoxA.w || abs(q.y) > g.viewerBoxB.z) return vec3(0.0);   // past the building's walls
    vec2 c = abs(fract(q / 2.4) - 0.5) * 2.4;                                         // from the cell's centre
    vec2 fw = max(fwidth(q), vec2(1e-3));
    float on = (1.0 - smoothstep(0.6 - fw.x, 0.6 + fw.x, c.x)) * (1.0 - smoothstep(0.3 - fw.y, 0.3 + fw.y, c.y));
    return vec3(2.2, 2.1, 1.9) * on;   // the panel's own emission (furniture_draw.cpp)
}

// FLAG_UV_BLEND: a normal map's tangent frame from the screen-space derivatives of position and `uv` (the cotangent
// frame: the mesh's tangent slot carries the second UV, not a tangent) -- T along u, B = N x T as the tangent path's
// A TYRE'S TREAD (vehicle_lamps.h kTreadTagBase, ADR-0763): how high the rubber stands, 0 a groove's floor .. 1 the
// tread's face. a = 0..1 across, p = pitches round. Four grooves run round; the ribs between are cut into blocks by
// slanted slots, each rib's half a pitch on from the last. soft = a pixel's own size in each, so an edge is never sharper.
float treadHeight(float a, float p, vec2 soft) {
    const float rib = floor(a * 5.0);
    const float g = abs(fract(a * 5.0 + 0.5) - 0.5) / 5.0;                    // from the nearest groove (or the edge)
    const float inside = step(0.1, a) * step(a, 0.9);
    const float ring = mix(1.0, smoothstep(0.012, 0.024 + soft.x, g), inside);
    const float slant = (rib - 2.0) * (a * 5.0 - rib - 0.5) * 0.35;
    const float s = abs(fract(p + rib * 0.5 + slant + 0.5) - 0.5);            // from the nearest slot
    return min(ring, smoothstep(0.05, 0.11 + soft.y, s));
}

vec3 derivedNormal(vec3 N, vec2 uv, vec3 tsN) {
    vec3 dp1 = dFdx(inWorldPos), dp2 = dFdy(inWorldPos);
    vec2 duv1 = dFdx(uv), duv2 = dFdy(uv);
    vec3 T = cross(dp2, N) * duv1.x + cross(N, dp1) * duv2.x;
    T = T - N * dot(N, T);
    if (dot(T, T) < 1e-20) return N;
    T = normalize(T);
    vec3 B = cross(N, T);
    return normalize(T * tsN.x + B * tsN.y + N * tsN.z);
}

// MANY-VIEW IMPOSTOR (FLAG_IMPOSTOR_VIEWS, bit 24; forest.h, real_tree.h renderImpostorView): the camera's direction
// in the tree's own frame picks the baked views about it -- 8 azimuths x 3 elevations 35 deg apart -- and the four
// nearest are blended (bilinearly in azimuth and elevation, weighted by their coverage). Each is read where THIS
// fragment's point falls in that view's window (its offset from the centre on the view's r and u axes), so the
// silhouettes line up as the views change. Returns colour and coverage; `nWorld` the blended normal, `front` the
// tree's nearest part under this fragment (in the tree's frame, from its centre: the normal map's alpha is each view's
// depth, real_tree.h renderImpostorView).
const int kImpAz = 8, kImpEl = 3;
const float kImpElStep = 0.6108652;   // 35 deg
const float kImpDepthLod = 2.0;
vec4 impostorSample(out vec3 nWorld, out float lod, out vec3 front) {
    const vec3 c = inImpA.xyz;
    const float yaw = inImpA.w, rb = inImpB.x, hh = inImpB.y;
    const vec2 base = inImpB.zw, cell = inUvBlend.xy;
    // world -> the tree's frame (forest.h: local x -> (cos, 0, sin), local z -> (-sin, 0, cos))
    const float cy = cos(yaw), sy = sin(yaw);
    const vec3 wv = g.cameraPosition.xyz - c, wp = inWorldPos - c;
    const vec3 v = normalize(vec3(wv.x * cy + wv.z * sy, wv.y, -wv.x * sy + wv.z * cy));
    const vec3 p = vec3(wp.x * cy + wp.z * sy, wp.y, -wp.x * sy + wp.z * cy);
    float fa = atan(v.x, v.z) / 6.2831853 * float(kImpAz);
    fa = fa < 0.0 ? fa + float(kImpAz) : fa;
    const int a0 = int(floor(fa)) % kImpAz, a1 = (a0 + 1) % kImpAz;
    const float wa = fract(fa);
    const float fe = clamp(asin(clamp(v.y, -1.0, 1.0)) / kImpElStep, 0.0, float(kImpEl - 1));
    const int e0 = min(int(floor(fe)), kImpEl - 1), e1 = min(e0 + 1, kImpEl - 1);
    const float we = fe - float(e0);
    vec3 rgb = vec3(0.0), n = vec3(0.0);
    float cover = 0.0;
    lod = 0.0;
    front = vec3(0.0);
    for (int k = 0; k < 4; ++k) {
        const int ai = (k & 1) == 0 ? a0 : a1, ei = (k & 2) == 0 ? e0 : e1;
        const float w = ((k & 1) == 0 ? 1.0 - wa : wa) * ((k & 2) == 0 ? 1.0 - we : we);
        const float az = float(ai) * 6.2831853 / float(kImpAz), el = float(ei) * kImpElStep;
        const vec3 d = vec3(sin(az) * cos(el), sin(el), cos(az) * cos(el));
        const vec3 r = vec3(cos(az), 0.0, -sin(az));
        const vec3 u = cross(d, r);
        const vec2 xy = vec2(dot(p, r) / rb, dot(p, u) / hh);
        const vec2 uv = base + (vec2(float(ai), float(ei)) + vec2(xy.x * 0.5 + 0.5, 0.5 - xy.y * 0.5)) * cell;
        const bool inside = all(lessThan(abs(xy), vec2(1.0)));
        if (k == 0) lod = textureQueryLod(albedoMap, uv).x;
        // (a view's window is its cell: outside it, nothing -- not the next cell's tree)
        const vec4 t = inside ? textureGrad(albedoMap, uv, dFdx(uv), dFdy(uv)) : vec4(0.0);
        const vec4 tm = textureGrad(normalMap, uv, dFdx(uv), dFdy(uv));
        const vec3 tn = tm.xyz * 2.0 - 1.0;
        const float wc = w * t.a;
        rgb += t.rgb * wc;
        cover += wc;
        n += (r * tn.x + u * tn.y + d * tn.z) * wc;
        // (the depth from a mip no coarser than 20 x 40 a view: further down a cell blurs into its neighbours and the
        // crown's depth averages away -- every far tree read as lit through)
        const float z = textureLod(normalMap, uv, min(textureQueryLod(normalMap, uv).x, kImpDepthLod)).a;
        front += (r * dot(p, r) + u * dot(p, u) + d * ((z * 2.0 - 1.0) * (rb + hh))) * wc;
    }
    rgb /= max(cover, 1e-4);
    front /= max(cover, 1e-4);
    n = dot(n, n) > 1e-8 ? normalize(n) : v;
    nWorld = vec3(n.x * cy - n.z * sy, n.y, n.x * sy + n.z * cy);   // the tree's frame -> world
    return vec4(rgb, cover);
}

// ...and the crown's shadow on itself (Glenn, 2026-10-19: far trees against the sun "look entirely bright and it makes
// them flat"): a near crown is shaded by its own leaves in the shadow map -- seen against the sun, only its rim glows --
// but a billboard is one plane and the map sees nothing of that. So the views nearest the SUN are its shadow map:
// `front` (impostorSample's, the tree's frame) is projected into them, and the deeper it lies under the leaves the
// sun sees first, the less sun (soft: light runs a metre or two into a crown). 1 lit .. 0 under the whole crown.
float impostorSelfShadow(vec3 front, vec3 Lw, float lod) {
    const float yaw = inImpA.w, rb = inImpB.x, hh = inImpB.y;
    const vec2 base = inImpB.zw, cell = inUvBlend.xy;
    const float cy = cos(yaw), sy = sin(yaw);
    const vec3 L = vec3(Lw.x * cy + Lw.z * sy, Lw.y, -Lw.x * sy + Lw.z * cy);
    float fa = atan(L.x, L.z) / 6.2831853 * float(kImpAz);
    fa = fa < 0.0 ? fa + float(kImpAz) : fa;
    const int a0 = int(floor(fa)) % kImpAz, a1 = (a0 + 1) % kImpAz;
    const float wa = fract(fa);
    const float fe = clamp(asin(clamp(L.y, -1.0, 1.0)) / kImpElStep, 0.0, float(kImpEl - 1));
    const int e0 = min(int(floor(fe)), kImpEl - 1), e1 = min(e0 + 1, kImpEl - 1);
    const float we = fe - float(e0);
    const float fall = 0.15 * rb + 0.5, bias = 0.25 + 0.05 * rb;
    float lit = 0.0;
    for (int k = 0; k < 4; ++k) {
        const int ai = (k & 1) == 0 ? a0 : a1, ei = (k & 2) == 0 ? e0 : e1;
        const float w = ((k & 1) == 0 ? 1.0 - wa : wa) * ((k & 2) == 0 ? 1.0 - we : we);
        const float az = float(ai) * 6.2831853 / float(kImpAz), el = float(ei) * kImpElStep;
        const vec3 d = vec3(sin(az) * cos(el), sin(el), cos(az) * cos(el));
        const vec3 r = vec3(cos(az), 0.0, -sin(az));
        const vec3 u = cross(d, r);
        const vec2 xy = vec2(dot(front, r) / rb, dot(front, u) / hh);
        float l = 1.0;
        if (all(lessThan(abs(xy), vec2(1.0)))) {
            const vec2 uv = base + (vec2(float(ai), float(ei)) + vec2(xy.x * 0.5 + 0.5, 0.5 - xy.y * 0.5)) * cell;
            const float sl = min(lod + 1.0, kImpDepthLod);   // (a mip softer than the picture, but not past the crown's depth)
            const float a = textureLod(albedoMap, uv, sl).a;
            const float under = (textureLod(normalMap, uv, sl).a * 2.0 - 1.0) * (rb + hh) - dot(front, d);
            l = mix(1.0, exp(-max(under - bias, 0.0) / fall), clamp(a * 2.0, 0.0, 1.0));
        }
        lit += l * w;
    }
    return lit;
}

const float SEA_ABSORB = 0.6;                          // the sea's absorption (/m): its opacity by depth
const float SEA_HIDDEN = log(255.0) / SEA_ABSORB + 3.0;  // ground deeper than this under the sea is out of sight

// THE AMBIENT OCCLUSION AT THIS PIXEL (ADR-0651): gtao.frag's, computed before this pass from the depth prepass, at half
// resolution. Read as a bilinear upsample that keeps only the occlusion texels found at this surface's own depth: a
// pane of glass in front of a wall, water, a thing past the prepass's reach -- surfaces the occlusion never saw --
// match none and take none (1). Only the scene pass's own lit surfaces read it. matched: how much of the bilinear
// footprint was this surface's (0 none: the 1 is the no-match fallback; debug view 17 shows it).
float sceneOcclusion(vec3 P, out float matched) {
    matched = 0.0;
#if defined(PROBE_CAPTURE) || defined(GLASS_GBUF) || defined(DEPTH_PREPASS)
    return 1.0;
#else
    if (g.aoApply.x < 0.5) return 1.0;
    const ivec2 size = textureSize(sceneOcclusionMap, 0);
    const vec2 p = gl_FragCoord.xy / g.aoApply.yz * vec2(size) - 0.5;
    const ivec2 base = ivec2(floor(p));
    const vec2 f = p - vec2(base);
    const float depth = -(g.view * vec4(P, 1.0)).z;
    float sum = 0.0, wsum = 0.0;
    for (int k = 0; k < 4; ++k) {
        const ivec2 o = ivec2(k & 1, k >> 1);
        const vec2 t = texelFetch(sceneOcclusionMap, clamp(base + o, ivec2(0), size - 1), 0).rg;
        const float bilinear = (o.x == 1 ? f.x : 1.0 - f.x) * (o.y == 1 ? f.y : 1.0 - f.y);
        // (the same surface: within 3% of the distance, and 5 cm up close)
        const float same = t.y > 0.0 ? max(0.0, 1.0 - abs(t.y - depth) / (0.03 * depth + 0.05)) : 0.0;
        sum += t.x * bilinear * same;
        wsum += bilinear * same;
    }
    matched = wsum;
    return wsum > 1e-4 ? sum / wsum : 1.0;
#endif
}

// MULTI-BOUNCE (Jimenez et al. 2016): a corner's walls send some light back into it, more when they are bright -- the
// occlusion a surface of this albedo really sees, fitted to ray-traced references (a white corner darkens far less than
// a black one)
vec3 occlusionMultiBounce(float visibility, vec3 albedo) {
    const vec3 a = 2.0404 * albedo - 0.3324;
    const vec3 b = -4.7951 * albedo + 0.6417;
    const vec3 c = 2.7552 * albedo + 0.6903;
    return max(vec3(visibility), ((visibility * a + b) * visibility + c) * visibility);
}

// SPECULAR OCCLUSION (Lagarde & de Rousiers, "Moving Frostbite to PBR", 2014): what an occluded point loses of its
// reflection -- the same visibility, but a glossy lobe seen head-on looks out past a crevice's walls more than a matte
// one does, so the loss grows with the roughness and the grazing view
float specularOcclusion(float NdotV, float visibility, float roughness) {
    const float alpha = roughness * roughness;   // (the paper's roughness is the GGX alpha)
    return clamp(pow(NdotV + visibility, exp2(-16.0 * alpha - 1.0)) - 1.0 + visibility, 0.0, 1.0);
}

void main() {
#ifdef GLASS_GBUF
    // THE GLASS PRE-PASS (mesh_glass.frag.spv, this file with GLASS_GBUF; ADR-0649): only a pane of the viewer's own
    // building or cabin within the glass rays' reach (g.glassMode.z, lights.lua raytrace.glass_near) is kept; every
    // other transparent surface leaves the glass targets empty
    if (uintBitsToFloat(pc.surfaceFlags.w) >= 0.999 || (pc.surfaceFlags.y & 64u) != 0u || pc.surfaceFlags.x == 12u ||
        pc.surfaceFlags.x == 24u || g.glassMode.x < 0.5 || g.glassMode.x > 1.5 ||
        distance(inWorldPos, g.cameraPosition.xyz) > g.glassMode.z || !inViewerBox(inWorldPos))
        discard;
#endif
    // THE RAIN SHEET (surface 24, ADR-0618): the far rain's streaks (rain.glsl) take a path of their own, before any
    // lighting: where no streak falls (most of a sheet) nothing; where one does, the light on a falling drop
    // (rain.glsl rainLight, ADR-0668: the probes or the sky round it, the lamps near it) -- no surface shading, shadows
    // or reflections. Four sheets cover the screen; lit the scene's way they cost 2.2 ms of GPU
    if (pc.surfaceFlags.x == 24u) {
#ifdef PROBE_CAPTURE
        discard;   // (no probe sees the rain)
#else
        // (its origin: the ring's centre, RainSystem; under the open sky only, each streak ending at its own height)
        float a = rainSheet(inWorldPos, inInstanceOrigin);
        if (a <= 0.004) discard;
        a *= uintBitsToFloat(pc.surfaceFlags.w);
        const vec3 toEye = normalize(g.cameraPosition.xyz - inWorldPos);
        const vec4 near = rainSheetNearLight(inWorldPos, toEye, length(inWorldPos.xz - inInstanceOrigin.xz), gl_FragCoord.xy);
        const vec3 shade = rainLightWith(near, toEye, pc.albedoMetallic.rgb) * g.cameraPosition.w;
        outColor = vec4(shade * a, a);   // (premultiplied, as the transparent pass blends)
        outNormal = gbufEncode(vec3(0.0, 1.0, 0.0), 1.0, 0.0);
        return;
#endif
    }
    // FLAG_LOD_BAND (bit 19, ADR-0129): drawn only inside a distance band, dithered at its edges, so a
    // near model and its far impostor crossfade per pixel (features[3] = in0, in1, out0, out1)
    if ((pc.surfaceFlags.y & (1u << 19)) != 0u) {
        const vec4 b = pc.features[3];
        const float d = distance(inWorldPos, g.cameraPosition.xyz);
        // a 4x4 Bayer threshold: the band reads as a fine screen-door, not noise
        const float bayer[16] = float[16](0.0, 8.0, 2.0, 10.0, 12.0, 4.0, 14.0, 6.0, 3.0, 11.0, 1.0, 9.0, 15.0, 7.0, 13.0, 5.0);
        const ivec2 q = ivec2(gl_FragCoord.xy) & 3;
        const float thr = (bayer[q.y * 4 + q.x] + 0.5) / 16.0;
        // COMPLEMENTARY edges: a fade-OUT keeps the pixels under its threshold, a fade-IN those above
        // (1 - thr), so a model fading out and its impostor fading in over the same band split every
        // pixel between them. Both testing the same threshold kept the same pixels and dropped the rest:
        // mid-band half the pixels showed neither -- a see-through ring of trees (review, #rendering).
        if (b.y > b.x && smoothstep(b.x, b.y, d) <= 1.0 - thr) discard;
        if (b.w > b.z && 1.0 - smoothstep(b.z, b.w, d) <= thr) discard;
    }
#if !defined(PROBE_CAPTURE) && !defined(DEPTH_PREPASS)
    // THE GROUND UNDER THE SEA (ADR-0631 follow-up): the sea absorbs SEA_ABSORB a metre, so under SEA_HIDDEN of water
    // (ln 255 / 0.6 = 9.2 m, and 3 m for a storm's trough) it passes under 1/255 of the floor: the floor there is
    // drawn dark instead of shaded layer by layer. Shading the whole seabed under an opaque sea cost ~4 ms of a sea
    // view. A camera at or under the water (a swimmer) sees it all.
    if (pc.surfaceFlags.x == 19u && inWorldPos.y < pc.features[2].w - SEA_HIDDEN && g.cameraPosition.y > pc.features[2].w + 5.0) {
        outColor = vec4(0.0, 0.0, 0.0, 1.0);
        outNormal = gbufEncode(normalize(inWorldNormal), 1.0, 0.0);
        return;
    }
#endif
    // FLAG_EMISSIVE_VERTEX_TINT (32): the vertex colour tints the emission, not the albedo.
    const bool emissiveTint = (pc.surfaceFlags.y & 32u) != 0u;
    vec3 albedo = pc.albedoMetallic.rgb * (emissiveTint ? vec3(1.0) : inColor);
    // FLAG_SIGNAL_STATE (bit 20) / FLAG_LAMP_STATE (bit 27): mesh.vert marks the lit lamp by pushing its colour past
    // 1 -- it glows
    const bool signalLamp = (pc.surfaceFlags.y & ((1u << 20) | (1u << 27))) != 0u && max(inColor.r, max(inColor.g, inColor.b)) > 1.5;
    if (signalLamp) albedo = pc.albedoMetallic.rgb * inColor / 8.0;
    float metallic = clamp(pc.albedoMetallic.a, 0.0, 1.0);
    float roughness = clamp(pc.emissionRough.a, 0.04, 1.0);
    // A VEHICLE PART'S OWN FINISH (vehicle_lamps.h kFinishTagBase, ADR-0762): rubber, chrome, black trim in the one body
    // mesh -- u = -1010 (not metal) or -1011 (metal), v the roughness
    if ((pc.surfaceFlags.y & (1u << 27)) != 0u && inTexcoord.x < -1009.5) {
        const bool tread = inTexcoord.x < -1015.0;
        metallic = !tread && inTexcoord.x < -1010.5 ? 1.0 : 0.0;
        roughness = tread ? 0.92 : clamp(inTexcoord.y, 0.04, 1.0);
        if (tread) {
            // (once a slot is under about two pixels the pattern gives way to its average, before it can crawl)
            const vec2 px = fwidth(inTexcoord);
            const float seen = 1.0 - smoothstep(0.2, 0.5, px.y);
            albedo *= mix(0.80, mix(0.30, 1.0, treadHeight(-1020.0 - inTexcoord.x, inTexcoord.y, px)), seen);
        }
    }
    // FLAG_EMISSION_FOLLOWS_PAINT (bit 21): the self-light scales with the paint, as the albedo does
    const bool emissionPaint = (pc.surfaceFlags.y & (1u << 21)) != 0u;
    vec3 emission = pc.emissionRough.rgb * (emissiveTint || emissionPaint ? inColor : vec3(1.0));
    if (signalLamp) emission = inColor / 8.0 * 6.0;
    // ...a lit vehicle lamp's colour came as colour x (2 + emission), its brightest channel 1 (mesh.vert)
    if (signalLamp && (pc.surfaceFlags.y & (1u << 27)) != 0u) {
        const float k = max(inColor.r, max(inColor.g, inColor.b));
        albedo = pc.albedoMetallic.rgb * inColor / k * 0.12;
        emission = inColor / k * (k - 2.0);
    }
    // A LIT PANE (the interior-mapped, emissive-tinted part) PACKS its glass and its lit tint in the vertex
    // colour (shape_grammar litPaneColour): the glass in the top 7 bits of each channel is the day albedo,
    // the low bits (r bit 0, g bit 1, b bit 2) index the lit palette (litTintOf -- keep in step). Index 0 is
    // a legacy pane: the tint as it was, the material's grey by day.
    vec3 paneTint = inColor;
    if (emissiveTint && (pc.surfaceFlags.y & 65536u) != 0u) {
        ivec3 by = ivec3(round(clamp(inColor, 0.0, 1.0) * 255.0));
        int li = (by.r & 1) | ((by.g & 1) << 1) | ((by.b & 1) << 2);
        if (li > 0) {
            const vec3 kLit[7] = vec3[7](vec3(1.00, 0.96, 0.88), vec3(0.82, 0.90, 1.00), vec3(1.00, 0.82, 0.58),
                                         vec3(1.00, 0.72, 0.42), vec3(1.00, 0.86, 0.64), vec3(0.80, 0.88, 1.00),
                                         vec3(0.72, 1.00, 0.78));
            paneTint = kLit[li - 1];
            albedo = vec3(by & ivec3(~1)) / 255.0;
            emission = pc.emissionRough.rgb * paneTint;
        }
    }
    uint texFlags = pc.surfaceFlags.z;
    // THE SEA MAP (ADR-0620): the sea's rings (FLAG_CAMERA_GRID, bit 31) carry no depth of their own -- they move with
    // the camera -- so a Water material with them reads its depth and shore distance (r, g) per pixel from the map in
    // its AO slot, by world position (features[3].xy the corner (0,0) texel's centre less half a cell, .z the cell),
    // bilinear over the corners; and b, whether this cell is water at all, by cell: a land cell is not drawn, exactly
    // the cells the sea's old grid skipped. Past the map's edge, the edge runs on (the open sea stays sea, a dry
    // edge stays dry).
    vec2 meshUV = inTexcoord;
    if (pc.surfaceFlags.x == 12u && (pc.surfaceFlags.y & (1u << 31)) != 0u && (texFlags & 8u) != 0u) {
        const vec2 size = vec2(textureSize(aoMap, 0));
        const vec2 tRaw = (inWorldPos.xz - pc.features[3].xy) / pc.features[3].z;
        const vec2 t = clamp(tRaw, vec2(0.5), size - 0.5);
        // THE OPEN OCEAN BEYOND (ADR-0631): past the map's edge, its coarse twin over a wider square (the
        // metallic-roughness slot, features[2].x its cell), centred on it -- the deep floor's depth, not the edge's
        const bool beyond = (texFlags & 2u) != 0u && pc.features[2].x > 0.0 && (any(lessThan(tRaw, vec2(0.5))) || any(greaterThan(tRaw, size - 0.5)));
        if (beyond) {
            const vec2 osize = vec2(textureSize(metallicRoughnessMap, 0));
            const vec2 oorigin = pc.features[3].xy + size * pc.features[3].z * 0.5 - osize * pc.features[2].x * 0.5;
            const vec2 to = clamp((inWorldPos.xz - oorigin) / pc.features[2].x, vec2(0.5), osize - 0.5);
            const vec4 om = textureLod(metallicRoughnessMap, to / osize, 0.0);
            meshUV = om.rg;
            gSeaOffshore = om.a;
        } else {
            const vec4 cell = texelFetch(aoMap, ivec2(clamp(floor(t - 0.5), vec2(0.0), size - 1.0)), 0);
            const vec4 fm = textureLod(aoMap, t / size, 0.0);
            // A CELL THE MAP CALLS DRY is left out only where the ground is clearly above the water (the depth,
            // bilinear, under -0.5 m) or clearly below it (over 1 m: a river's channel cut near its mouth, the river's
            // own water). Between, the sea is drawn and the terrain's depth test cuts the waterline where the ground
            // really meets it -- cutting by the 20 m cell drew the shore as a staircase wherever the drawn ground dips
            // under the sea inside a cell whose corners stand above it (ADR-0631)
            if (cell.b < 0.5 && (fm.r < -0.5 || fm.r > 1.0)) discard;
            meshUV = fm.rg;
            gSeaOffshore = fm.a;
        }
        texFlags &= ~10u;   // (the slots are the maps, not an occlusion or a metallic-roughness)
        // ...and THE SEA STATE (ADR-0621) in the emissive slot, over the same square: the wind here, how developed the
        // sea is, the breakers' spacing; the surf's phase in features[3].w
        if ((texFlags & 16u) != 0u) {
            const vec4 st = textureLod(emissiveMap, t / size, 0.0);
            gSeaWind = st.r;
            gSeaDev = st.g;
            gSurfSpacing = st.a;
            texFlags &= ~16u;
        }
        gSurfPhase = pc.features[3].w;
    }
    float ao = 1.0;
    // the surface's normal: the vertices', or on the CDLOD ground (FLAG_TERRAIN, bit 25) far off, its normal map's
    const vec3 geomN = (pc.surfaceFlags.y & (1u << 25)) != 0u ? terrainMapNormal(inWorldPos, normalize(inWorldNormal))
                                                               : normalize(inWorldNormal);
    // TERRAIN LAYERS: the texture slots are the ground's layers, not the usual maps.
    const bool layered = pc.surfaceFlags.x == 19u;
    if (layered) {
        // THE COVER MAP (ADR-0208): far off, where a vertex's weights spread over a triangle tens of metres wide, the
        // weights per texel instead (blended in over the band where the mesh grows coarser than a texel)
        vec3 cover = inColor;
        float snowW = inTexcoord.x;
        vec4 macro = vec4(0.5, 0.0, 0.5, 0.0);
        if (g.terrainSurface.w > 0.5 && (pc.surfaceFlags.y & (1u << 25)) != 0u) {
            const vec2 suv = (inWorldPos.xz - g.terrainSurface.xy) * g.terrainSurface.z;
            const vec4 cm = texture(terrainCoverMap, suv);
            const vec4 mm = texture(terrainMacroMap, suv);
            if (suv.x >= 0.0 && suv.y >= 0.0 && suv.x <= 1.0 && suv.y <= 1.0) {
                const float w = clamp((distance(inWorldPos, g.cameraPosition.xyz) - g.terrainSurface2.x) * g.terrainSurface2.y, 0.0, 1.0);
                cover = mix(cover, cm.rgb, w);
                snowW = mix(snowW, cm.a, w);
                macro = mm;
            }
        }
        gRockTone = macro.z;
        gMacro = macro;
        albedo = terrainMacroShade(terrainLayers(albedoMap, metallicRoughnessMap, normalMap, aoMap, cover, snowW, inWorldPos, geomN), macro);
        roughness = 0.95 - 0.3 * macro.y * (1.0 - gTerrainSnow);   // (wet ground is less rough)
        texFlags = 0u;   // nothing below reads the slots as albedo / MR / normal / AO
    }
    // WATER (Surface::River, id 20; ADR-0099): one polygon for rivers and lakes. Per vertex: the
    // tangent is the flow direction, colour r the speed (0 still .. 1 rapids), g the fade (0 at a
    // mouth, into the sea), u the distance from the bank (0 at the shore .. 0.5 open water).
    // The detail is a FLOW MAP (Vlachos, Portal 2): world-space noise advected along the flow in
    // two phases half a cycle apart, crossfaded so neither is seen stretching.
    const bool river = pc.surfaceFlags.x == 20u;
    // WATER, both kinds (rivers/lakes id 20, the sea id 12): depth drives how much of the bed shows,
    // and the composite below adds the Fresnel sky reflection and the sun's sparkle.
    const bool isWater = river || pc.surfaceFlags.x == 12u;
    float waterDepth = 0.0, waterFoam = 0.0, waterAbsorb = SEA_ABSORB;
    if (pc.surfaceFlags.x == 12u) waterDepth = max(meshUV.x, 0.0);   // the sea's depth (m): baked, or its map's
    float riverSpeed = 0.0, riverFade = 1.0, flowBlend = 0.0;
    vec2 flowA = vec2(0.0), flowB = vec2(0.0);
    if (river) {
        riverSpeed = clamp(inColor.r, 0.0, 1.0);
        riverFade = clamp(inColor.g, 0.0, 1.0);
        vec2 dir = inWorldTangent.xz;
        dir = dot(dir, dir) > 1e-8 ? normalize(dir) : vec2(1.0, 0.0);
        vec2 vel = dir * (0.25 + 3.0 * riverSpeed);          // m/s; still water still drifts
        const float cycle = 2.0;                              // s per phase
        float ph0 = fract(g.wind1.w / cycle), ph1 = fract(g.wind1.w / cycle + 0.5);
        flowA = vel * cycle * ph0;                            // how far each phase has advected
        flowB = vel * cycle * ph1 + vec2(17.3, 9.1);          // (offset: two different patterns)
        flowBlend = abs(1.0 - 2.0 * ph0);                     // 1 = all B while A resets
        vec2 xz = inWorldPos.xz;
        float edge = clamp(inTexcoord.x, 0.0, 0.5);           // 0 at a bank, 0.5 open water
        waterDepth = clamp(inColor.b, 0.0, 1.0) * 8.0;        // metres (baked / 8)
        // still water (lakes) is murky and hides its bed within a couple of metres; a running river
        // stays clear enough to show stones in its shallows
        waterAbsorb = mix(1.1, 0.5, smoothstep(0.05, 0.3, riverSpeed));
        vec3 deep = pc.albedoMetallic.rgb;
        vec3 shallow = deep * 2.4 + vec3(0.02, 0.07, 0.06);
        albedo = mix(shallow, deep, smoothstep(0.2, 2.5, waterDepth));
        vec2 pa = (xz - flowA) * 0.12, pb = (xz - flowB) * 0.12;
        float n1 = mix(fbm2(pa.x, pa.y), fbm2(pb.x, pb.y), flowBlend);
        float n2 = mix(vnoise2(pa.x * 7.0, pa.y * 7.0), vnoise2(pb.x * 7.0, pb.y * 7.0), flowBlend);
        // foam: a thin lace at the banks, and white water in PATCHES only where it really runs fast --
        // most of a rapid's surface stays clear (the references' rivers are glassy teal with white
        // breaking over the steps, not a white sheet)
        float foam = (1.0 - smoothstep(0.0, 0.035, edge)) * (0.15 + 0.5 * n2) * (0.3 + 0.7 * riverSpeed) +
                     smoothstep(0.55, 1.0, riverSpeed) * smoothstep(0.72, 0.92, n1 + 0.35 * n2) * 0.85;
        // stylized SHORE FOAM where still water meets the land: a band that laps in and out
        float lap = 0.28 + 0.14 * sin(g.wind1.w * 1.3 + n1 * 6.2831853);
        float shoreFoam = (1.0 - smoothstep(0.03, lap, waterDepth)) * smoothstep(0.35, 0.65, n2 + 0.25) *
                          (1.0 - smoothstep(0.1, 0.4, riverSpeed)) *
                          (1.0 - smoothstep(0.02, 0.12, edge));   // at the bank, not over a whole shallow pond
        foam = clamp(max(foam, shoreFoam * 0.9), 0.0, 1.0) * riverFade;
        albedo = mix(albedo, vec3(0.82, 0.88, 0.9), foam);
        roughness = mix(0.05, 0.45, foam);
        waterFoam = foam;
        texFlags = 0u;
    }
    // MATERIAL FEATURES (ADR-0098): triplanar maps, per-instance variation (the top layer is
    // applied after the normal, below).
    const vec4 feat0 = pc.features[0], feat1 = pc.features[1], feat2 = pc.features[2];
    const float instA = featHash(inInstanceOrigin + vec3(0.17, 0.0, 0.0));
    const float instB = featHash(inInstanceOrigin * 1.37 + vec3(5.3));
    float featHeight = 0.5;             // the albedo map's alpha (a height) where it has one
    vec3 featN = vec3(0.0);
    bool featNormal = false;
    if (!layered && feat0.x > 0.0) {
        vec3 n0 = normalize(inWorldNormal);
        vec3 w = pow(abs(n0), vec3(4.0));
        w /= (w.x + w.y + w.z);
        // each instance samples its own patch of the texture
        vec3 shift = feat0.y > 0.0 ? vec3(instA, instB, fract(instA * 7.13)) * 37.0 : vec3(0.0);
        vec3 p = (inWorldPos + shift) / feat0.x;
        if ((texFlags & 1u) != 0u) {
            vec4 a = triplanarSample(albedoMap, p, w);
            albedo *= pow(a.rgb, vec3(2.2));   // feature albedo maps are sRGB
            featHeight = a.a;
        }
        if ((texFlags & 4u) != 0u) {
            featN = triplanarNormal(normalMap, p, n0, w, feat2.x > 0.0 ? feat2.x : 1.0);
            featNormal = true;
        }
        texFlags &= ~5u;   // albedo and normal handled here, not by mesh UV below
    }
    if (feat0.y > 0.0) {   // variation: brightness and a warm/cool shift per instance
        vec3 warmCool = mix(vec3(1.06, 1.0, 0.93), vec3(0.94, 1.0, 1.07), instB);
        albedo *= (1.0 + feat0.y * (instA - 0.5) * 0.7) * mix(vec3(1.0), warmCool, min(feat0.y, 1.0));
    }

    // FLAG_INTERIOR_MAP (bit 16): a virtual room behind the pane. The pane's UV
    // (0..1 across, 0..1 up) is the room's front face; the view ray in the
    // pane's tangent frame is intersected with the box's far faces and the
    // hit samples the room atlas (albedo slot): 2x2 rooms, each a 2x2 of
    // faces — back wall (0,0), ceiling (.25,0), floor (0,.25), side (.25,.25).
    const bool interiorMap = (pc.surfaceFlags.y & 65536u) != 0u;   // bit 16: bits 8-15 are the surface id
    vec3 roomLight = vec3(1.0);
    if (interiorMap) {
        vec3 Ng = normalize(inWorldNormal);
        vec3 Tg = inWorldTangent - Ng * dot(inWorldTangent, Ng);
        Tg = dot(Tg, Tg) > 1e-8 ? normalize(Tg) : vec3(1.0, 0.0, 0.0);
        vec3 Bg = cross(Tg, Ng);   // up the pane
        vec3 vIn = normalize(inWorldPos - g.cameraPosition.xyz);   // into the pane
        // The room in METRES: 3 m wide (u counts rooms along the face), a
        // storey tall (the grammar's roomUV: v is the storey fraction, the
        // storey height rides in the tangent's length), 4 m deep. A
        // floor-to-ceiling pane on the ground floor then shows a room the
        // height of its storey instead of one stretched to the pane.
        float storeyH = clamp(length(inWorldTangent), 1.0, 8.0);
        vec3 d = vec3(dot(vIn, Tg) / 3.0, dot(vIn, Bg) / storeyH, dot(vIn, Ng));
        d.z = min(d.z, -1e-3);   // always into the room (the back is front-only anyway)
        const float depth = 4.0;
        vec3 o = vec3(fract(inTexcoord.x), inTexcoord.y, 0.0);
        vec3 bound = vec3(d.x > 0.0 ? 1.0 : 0.0, d.y > 0.0 ? 1.0 : 0.0, -depth);
        vec3 tt = (bound - o) / d;
        float t = min(tt.x, min(tt.y, tt.z));
        vec3 p = o + d * t;
        // The room: a 4x4 grid of tiles — offices in rows 0-1, flats in rows
        // 2-3 — picked by the room's own corner (its left edge at the storey
        // floor, a point every fragment of the room agrees on), offices
        // behind a cool tint (the curtain-wall palette), flats behind a warm one.
        vec3 roomCorner = inWorldPos - Tg * (o.x * 3.0) - Bg * (o.y * storeyH);
        vec3 cellv = floor(roomCorner * 2.0 + 0.5);
        float rnd = fract(sin(dot(cellv, vec3(12.9898, 78.233, 37.719))) * 43758.5453);
        float rnd2 = fract(sin(dot(cellv, vec3(39.3467, 11.135, 83.155))) * 24634.6345);
        bool office = paneTint.b >= paneTint.r;
        float roomIdx = floor(rnd * 8.0) + (office ? 0.0 : 8.0);
        vec2 tileO = vec2(mod(roomIdx, 4.0), floor(roomIdx / 4.0)) * 0.25;
        vec2 faceUV;
        vec2 faceO;
        if (t == tt.z) { faceUV = vec2(p.x, 1.0 - p.y); faceO = vec2(0.0, 0.0); }
        else if (t == tt.y) { faceUV = vec2(p.x, -p.z / depth); faceO = d.y > 0.0 ? vec2(0.125, 0.0) : vec2(0.0, 0.125); }
        else { faceUV = vec2(-p.z / depth, 1.0 - p.y); faceO = vec2(0.125, 0.125); }
        vec2 uvA = tileO + faceO + clamp(faceUV, 0.012, 0.988) * 0.125;   // 1.5 px in from the tile seam
        roomLight = texture(albedoMap, uvA).rgb;
        // BLINDS on three rooms in ten: horizontal slats across the pane,
        // two thirds open — a procedural mask on the pane's own UV.
        if (rnd2 < 0.3) {
            float slat = fract(inTexcoord.y * 12.0);
            roomLight *= 0.30 + 0.70 * smoothstep(0.30, 0.40, slat);
        }
        // EACH ROOM ITS OWN LIGHT (ADR-0378; Glenn: the towers' lit windows "bright white and too harsh"): a tower at
        // night is not every room at full -- about a fifth show only a desk lamp's warm pool, half are part-lit, a
        // third full. And the room's tint counts twice, so a warm room and a fluorescent one keep their colour through
        // the tone curve instead of all reading as the same white.
        float rnd3 = fract(sin(dot(cellv, vec3(71.113, 23.917, 5.331))) * 15731.743);
        float level = rnd3 < 0.18 ? 0.15 : rnd3 < 0.70 ? mix(0.45, 0.8, (rnd3 - 0.18) / 0.52) : 1.0;
        roomLight *= level * (rnd3 < 0.18 ? vec3(1.0, 0.62, 0.32) : paneTint);
    }
    emission *= roomLight;

    // Texture maps (glTF convention: MR = (_, roughness=g, metallic=b)).
    // Alpha-cut foliage (FLAG_ALPHA_TEST = bit 1): drop fragments under the leaf
    // mask (the albedo map's alpha) before any shading. Ports lighting.metal.
    float mapAlpha = 1.0;   // FLAG_ALPHA_FROM_MAP (64): the albedo map's alpha shapes the fragment
    const bool impViews = (pc.surfaceFlags.y & (1u << 24)) != 0u;   // FLAG_IMPOSTOR_VIEWS: its own sampling
    vec3 impN = vec3(0.0, 1.0, 0.0), impFront = vec3(0.0);
    float impLod = 0.0;
    // (the triangle's own face, from the screen derivatives -- taken here, in uniform control flow: a tree card's
    // normals are bent out of the crown and cannot say when the card itself is edge-on)
    const vec3 faceN = cross(dFdx(inWorldPos), dFdy(inWorldPos));
    if (!interiorMap && ((texFlags & 1u) != 0u || (pc.surfaceFlags.y & 2u) != 0u)) {
        vec4 albedoTex = impViews ? impostorSample(impN, impLod, impFront) : texture(albedoMap, inTexcoord);
        if ((pc.surfaceFlags.y & (1u << 23)) != 0u)   // FLAG_UV_BLEND: the second mapping's, mixed in by its weight
            albedoTex = mix(albedoTex, texture(albedoMap, inUvBlend.xy), clamp(inUvBlend.z, 0.0, 1.0));
        if ((texFlags & 1u) != 0u) albedo *= albedoTex.rgb;
        float cut = albedoTex.a;
        // grass cards: keep the cut-out's coverage down the mips (Golus) -- a thin blade's alpha
        // averages toward nothing, and a far card would vanish
        // (and tree cards, FLAG_LOD_BAND: a far crown's needles average away the same way)
        if ((pc.surfaceFlags.y & ((1u << 17) | (1u << 19) | (1u << 22))) != 0u)
            cut *= 1.0 + max(impViews ? impLod : textureQueryLod(albedoMap, inTexcoord).x, 0.0) * 0.3;
        // an impostor's TOP card seen edge-on is a bright dash through the crown (Glenn: "the tree cards in the
        // distance are still pretty visibly tree cards" -- a far forest striped with them): it thins away as
        // the view grazes it, gone under ~7 deg, whole from ~25 deg up; the side cards carry the crown there
        if (impViews) {
        } else if ((pc.surfaceFlags.y & (1u << 19)) != 0u && (texFlags & 4u) != 0u && abs(inWorldNormal.y) > 0.9) {
            const float s = abs(normalize(g.cameraPosition.xyz - inWorldPos).y);
            cut *= smoothstep(0.12, 0.42, s);
        }
        // A TREE CARD EDGE-ON (Glenn, 2026-10-18: "when I get close to the tree branches disappear"): a card seen
        // edge-on is a sliver -- a blade across the crown, or nothing -- so it thins away as the view grazes it (gone
        // under ~5 deg, whole from ~17 deg), and its partner in the V, turned off it, carries the clump there.
        // (Not the impostors' top card, above, nor grass; the shadow pass keeps every card.)
        else if ((pc.surfaceFlags.y & ((1u << 19) | (1u << 22))) != 0u && dot(faceN, faceN) > 1e-20) {
            const float s = abs(dot(normalize(faceN), normalize(g.cameraPosition.xyz - inWorldPos)));
            cut *= smoothstep(0.08, 0.3, s);
        }
        if ((pc.surfaceFlags.y & 2u) != 0u && cut < 0.5) discard;
        if ((pc.surfaceFlags.y & 64u) != 0u) mapAlpha = albedoTex.a;
    }
    if ((texFlags & 2u) != 0u) {
        vec2 mr = texture(metallicRoughnessMap, inTexcoord).gb;
        // an INDOOR finish (polished tile, marble, a wood floor: FLAG_INDOOR) takes the bake's roughness variation at
        // a quarter: the outdoor bakes' pores dropped scattered pixels of a 0.35 tile to ~0.1, each a mirror for a
        // ceiling lamp -- the glitter Glenn saw on office floors at night (ADR-0377)
        const bool indoorFinish = (pc.surfaceFlags.y & (1u << 28)) != 0u;
        roughness = clamp(roughness * mix(1.0, mr.x, indoorFinish ? 0.25 : 1.0), 0.04, 1.0);
        metallic = clamp(metallic * mr.y, 0.0, 1.0);
    }
    if ((texFlags & 8u) != 0u) ao = texture(aoMap, inTexcoord).r;
    if ((texFlags & 16u) != 0u) emission *= texture(emissiveMap, inTexcoord).rgb;

    vec3 N = geomN;
    if (featNormal) N = featN;
    // FOLIAGE CARDS (Glenn, 2026-10-02: "grass and tree cards are noticeable as cards ... the lighting on them is
    // off"): a card lit by its own flat normal shows its orientation -- each blade or leaf plane a different shade,
    // its back face dark. Face the normal at the viewer, then BEND it: grass mostly to the sky (a meadow shades as
    // one soft surface, like the ground it grows on), tree cards part way (a crown keeps some shape).
    // A tree card WITH a normal picture (the far impostors) is not flipped here: its picture is decoded in the card's
    // own frame below, then mirrored through the card when seen from behind (the old flip-first frame turned the
    // picture's "up" DOWN on every back face -- half the cards on screen lit upside down).
    bool impostorCard = false, cardBack = false;
    vec3 cardN = N;
    {
        // (clutter, FLAG_CLUTTER bit 26, is planted as grass but lit as the solid it is)
        const bool grassCard = (pc.surfaceFlags.y & (1u << 17)) != 0u && (pc.surfaceFlags.y & (1u << 26)) == 0u;
        // (a tree card: alpha-cut, and banded (the forest) or foliage (FLAG_FOLIAGE, a crown with no band))
        const bool leafCard = (pc.surfaceFlags.y & 2u) != 0u && (pc.surfaceFlags.y & ((1u << 19) | (1u << 22))) != 0u;
        if (leafCard && (texFlags & 4u) != 0u) {
            impostorCard = true;
            cardBack = dot(N, g.cameraPosition.xyz - inWorldPos) < 0.0;
        } else if (grassCard || leafCard) {
            // (a grass blade faces the viewer by its HORIZONTAL facing only: with the vertical in the test, the leaning
            // blades at the camera's own height flipped from up to down as the eye passed them, and a meadow at eye
            // level split along a straight line across the screen; Glenn, 2026-10-19: "a straight line ... some kind
            // of overlying filter over part of the image")
            const vec3 toEye = g.cameraPosition.xyz - inWorldPos;
            if (grassCard ? dot(N.xz, toEye.xz) < 0.0 : dot(N, toEye) < 0.0) N = -N;
            // (grass to its GROUND's normal, GrassSystem's: on a slope turned from the sun the field shades with the
            // ground under it -- Glenn, 2026-10-19: the far grass "appear bright and don't blend with the landscape"
            // when it bent to the sky, lit as a flat field while the hillside darkened)
            const vec3 up = grassCard && g.terrainHorizon2.w < 0.5 ? vec3(inImpA.x, sqrt(max(1.0 - dot(inImpA.xy, inImpA.xy), 0.0)), inImpA.y) : vec3(0.0, 1.0, 0.0);
            N = normalize(mix(N, up, grassCard ? 0.7 : 0.45));
        }
    }
    // SURFACE RELIEF (ADR-0207; Glenn, 2026-10-19: the ground "doesn't look high resolution" -- every layer lit as a
    // smooth sheet). Two scales the mesh can't carry: (1) each layer's own texture height -- grass clumps, pebbles,
    // ripples, a slab's cracks -- bumped through the screen-space derivatives of the blended height (Mikkelsen's
    // surface gradient: no tangent frame, so the triplanar rock bumps too, and the mips fade it with distance); and
    // (2) on the soft ground a hummock field at ~5 m and ~1.6 m, the turf and soil a slope is never planed flat by,
    // each octave faded once a pixel covers too much of it (as the crags below).
    if (layered && g.terrainNormal2.z < 0.5) {
        const vec3 dpx = dFdx(inWorldPos), dpy = dFdy(inWorldPos);
        const vec3 r1 = cross(dpy, N), r2 = cross(N, dpx);
        const float det = dot(dpx, r1);
        // (faded as a pixel grows past a few centimetres: at a grazing angle the derivatives of a sharp height
        // stair-stepped across the screen)
        const float bumpFade = 1.0 - smoothstep(0.04, 0.2, TERRAIN_PIXEL(inWorldPos));
        const vec3 surfGrad = sign(det) * (dFdx(gTerrainH) * r1 + dFdy(gTerrainH) * r2) * bumpFade;
        if (abs(det) > 1e-12) N = normalize(abs(det) * N - surfGrad);
        const float soft = clamp(1.0 - gTerrainRock - gTerrainSnow, 0.0, 1.0);
        if (soft > 0.01) {
            const float pix = TERRAIN_PIXEL(inWorldPos);
            vec2 grad = vec2(0.0);
            for (int o = 0; o < 2; ++o) {
                const float L = o == 0 ? 5.0 : 1.6, amp = o == 0 ? 0.22 : 0.06;
                const float fade = clamp(1.0 - pix * 6.0 / L, 0.0, 1.0);
                if (fade <= 0.0) continue;
                const float f = 1.0 / L, e = 0.15 * L, sx = o == 0 ? 7.3 : -2.9;
                const float a = fbm2(inWorldPos.x * f + sx, inWorldPos.z * f);
                grad += vec2(fbm2((inWorldPos.x + e) * f + sx, inWorldPos.z * f) - a,
                             fbm2(inWorldPos.x * f + sx, (inWorldPos.z + e) * f) - a) / e * amp * fade;
            }
            N = normalize(N - vec3(grad.x, 0.0, grad.y) * soft);
        }
    }
    // CRAGS (ADR-0120): the mesh's triangles are the only relief a distant mountain had ("the mountains
    // look lowpoly"). Rock gets a per-pixel normal from two octaves of noise (~22 m and ~6 m), projected
    // on the plane the face mostly lies in, each octave faded out once a pixel covers too much of it
    // (no shimmer at range); snow gets a soft wind ripple.
    if (layered && gTerrainRock + gTerrainSnow > 0.01) {
        vec3 wp = inWorldPos;
        float pix = TERRAIN_PIXEL(wp);
        vec3 aw = pow(abs(N), vec3(3.0)); aw /= (aw.x + aw.y + aw.z);
        vec3 bump = vec3(0.0);
        for (int o = 0; o < 3; ++o) {   // ~80 m breaks a peak's big flat facets; 22 m and 6 m are crags
            float L = o == 0 ? 80.0 : (o == 1 ? 22.0 : 6.0), amp = o == 0 ? 0.7 : (o == 1 ? 0.55 : 0.35);
            float fade = clamp(1.0 - pix * 6.0 / L, 0.0, 1.0);
            if (fade <= 0.0) continue;
            float f = 1.0 / L, e = 0.15 * L;
            // gradients on the three planes (x: zy, y: xz, z: xy)
            float a = fbm2(wp.z * f, wp.y * f), ax = fbm2((wp.z + e) * f, wp.y * f), ay = fbm2(wp.z * f, (wp.y + e) * f);
            float b = fbm2(wp.x * f + 3.1, wp.z * f), bx = fbm2((wp.x + e) * f + 3.1, wp.z * f), bz = fbm2(wp.x * f + 3.1, (wp.z + e) * f);
            float c0 = fbm2(wp.x * f - 5.2, wp.y * f), cx = fbm2((wp.x + e) * f - 5.2, wp.y * f), cy = fbm2(wp.x * f - 5.2, (wp.y + e) * f);
            vec3 gX = vec3(0.0, ay - a, ax - a) / e, gY = vec3(bx - b, 0.0, bz - b) / e, gZ = vec3(cx - c0, cy - c0, 0.0) / e;
            bump += (gX * aw.x + gY * aw.y + gZ * aw.z) * amp * L * fade;
        }
        vec3 rockN = normalize(N - (bump - N * dot(bump, N)) * 0.35);
        // snow: a shallow ripple across the slope
        float rip = fbm2(inWorldPos.x * 0.45 + 1.7, inWorldPos.z * 0.45 - 0.9);
        float ripx = fbm2((inWorldPos.x + 0.3) * 0.45 + 1.7, inWorldPos.z * 0.45 - 0.9) - rip;
        float ripz = fbm2(inWorldPos.x * 0.45 + 1.7, (inWorldPos.z + 0.3) * 0.45 - 0.9) - rip;
        vec3 snowN = normalize(N - vec3(ripx, 0.0, ripz) * 0.35 * clamp(1.0 - pix * 4.0, 0.0, 1.0));
        float tot = gTerrainRock + gTerrainSnow;
        N = normalize(mix(N, normalize(rockN * gTerrainRock + snowN * gTerrainSnow), clamp(tot, 0.0, 1.0)));
        roughness = mix(roughness, 0.62, gTerrainSnow);   // settled snow is smoother than stone
    }
    if (river) {   // ripples: the two flow phases' noise gradients in world xz, crossfaded
        const float e = 0.04;
        vec2 pa = (inWorldPos.xz - flowA) * 0.2, pb = (inWorldPos.xz - flowB) * 0.2;   // metre-scale swell, not grain
        float a0 = fbm2(pa.x, pa.y), b0 = fbm2(pb.x, pb.y);
        vec2 ga = vec2(fbm2(pa.x + e, pa.y) - a0, fbm2(pa.x, pa.y + e) - a0);
        vec2 gb = vec2(fbm2(pb.x + e, pb.y) - b0, fbm2(pb.x, pb.y + e) - b0);
        vec2 grad = mix(ga, gb, flowBlend) / e;
        float amp = (0.035 + 0.25 * riverSpeed) * 0.1;
        N = normalize(N - vec3(grad.x, 0.0, grad.y) * amp);
    }
    // FLAG_FRONT_ONLY (128): the back of this surface does not exist.
    if ((pc.surfaceFlags.y & 128u) != 0u && dot(N, g.cameraPosition.xyz - inWorldPos) < 0.0) discard;
#ifdef DEPTH_PREPASS
    // THE DEPTH PREPASS (mesh_prepass.frag.spv, this file with DEPTH_PREPASS; ADR-0651): every cut above has been
    // made -- alpha, the LOD bands' dither, the sea map's dry cells, the front-only backs -- exactly as the scene pass
    // will make it, so the depth written here is the depth the scene pass then draws at (depth-equal, no write). What
    // the ambient occlusion reads (gbuffer.glsl prepassEncode): the surface's own normal turned to the viewer, whether
    // its material has a baked occlusion map, and which object it is. Nothing below (the lighting) runs.
    {
        const vec3 nv = dot(geomN, g.cameraPosition.xyz - inWorldPos) < 0.0 ? -geomN : geomN;
        outColor = prepassEncode(nv, (texFlags & 8u) != 0u, inInstanceOrigin);
        // THE MOTION (ADR-0662): how far this surface point moved on the screen since last frame, in uv (this frame's
        // less last frame's; the camera's motion and its own). Still camera, still thing: the two clip positions are
        // worked from bit-equal matrices and the same point, so it is exactly zero
        const vec2 curNdc = inCurClip.xy / inCurClip.w;
        const vec2 prevNdc = inPrevClip.w > 1e-6 ? inPrevClip.xy / inPrevClip.w : curNdc;
        outNormal = vec4((curNdc - prevNdc) * 0.5, 0.0, 0.0);
        return;
    }
#endif
    // the tread's grooves in the light (treadHeight): the height's slope along the screen, turned to the surface's
    if ((pc.surfaceFlags.y & (1u << 27)) != 0u && inTexcoord.x < -1015.0) {
        const vec2 dx = dFdx(inTexcoord), dy = dFdy(inTexcoord), px = abs(dx) + abs(dy);
        const float a = -1020.0 - inTexcoord.x, p = inTexcoord.y, e = 0.004, f = 0.02;
        const float ha = (treadHeight(a + e, p, px) - treadHeight(a - e, p, px)) / (2.0 * e);
        const float hp = (treadHeight(a, p + f, px) - treadHeight(a, p - f, px)) / (2.0 * f);
        const vec3 dpx = dFdx(inWorldPos), dpy = dFdy(inWorldPos);
        const vec3 r1 = cross(dpy, N), r2 = cross(N, dpx);
        const float det = dot(dpx, r1);
        const float deep = 0.006 * (1.0 - smoothstep(0.2, 0.5, px.y));        // metres
        const vec3 slope = sign(det) * deep * ((-ha * dx.x + hp * dx.y) * r1 + (-ha * dy.x + hp * dy.y) * r2);
        if (abs(det) > 1e-12) N = normalize(abs(det) * N - slope);
    }
    // Normal map (bit 2): perturb N in tangent space. Gram-Schmidt the tangent
    // against N, then T,B,N form the TBN basis (ported from lighting.metal).
    if ((texFlags & 4u) != 0u && (pc.surfaceFlags.y & (1u << 23)) != 0u) {
        // FLAG_UV_BLEND: each mapping's relief in its own derived frame, mixed by the second's weight
        vec3 n1 = derivedNormal(N, inTexcoord, texture(normalMap, inTexcoord).xyz * 2.0 - 1.0);
        vec3 n2 = derivedNormal(N, inUvBlend.xy, texture(normalMap, inUvBlend.xy).xyz * 2.0 - 1.0);
        N = normalize(mix(n1, n2, clamp(inUvBlend.z, 0.0, 1.0)));
    } else if (impViews) {
        N = normalize(mix(impN, vec3(0.0, 1.0, 0.0), 0.2));   // (the views' own normals; a little sky, as the crowns get)
    } else if ((texFlags & 4u) != 0u) {
        vec3 T = normalize(inWorldTangent - N * dot(N, inWorldTangent));
        vec3 B = cross(N, T);
        vec3 tsN = texture(normalMap, inTexcoord).xyz * 2.0 - 1.0;
        // an INDOOR finish is polished: the outdoor bake's relief at a twelfth (its bumps broke every ceiling lamp's
        // highlight into specks on an office floor; ADR-0377)
        if ((pc.surfaceFlags.y & (1u << 28)) != 0u) tsN = vec3(tsN.xy * 0.08, tsN.z);
        // TOKSVIG (ADR-0377): the map's mips average its bumps, and an averaged normal is SHORT -- the bumps the pixel
        // covers. That shortness is the spread specular anti-aliasing widens the lobe by (below)
        float len = clamp(length(tsN), 1e-3, 1.0);
        gNormalVariance = (1.0 - len) / len;
        N = normalize(T * tsN.x + B * tsN.y + N * tsN.z);
        if (impostorCard) {
            if (cardBack) N -= 2.0 * dot(N, cardN) * cardN;   // the crown from behind: sides still out, top still up
            N = normalize(mix(N, vec3(0.0, 1.0, 0.0), 0.2));   // a little sky, as the near crowns get
        }
    }

    // TOP LAYER (material feature): moss / snow / dust on faces that look up, broken by noise and
    // settling first into the albedo map's low spots.
    if (feat0.z > 0.0) {
        float scale = max(feat1.w, 0.05);
        float nz = fbm2(inWorldPos.x / scale + inWorldPos.y * 0.13, inWorldPos.z / scale - inWorldPos.y * 0.11);
        float up = N.y + (nz - 0.5) * 0.55 + (0.5 - featHeight) * 0.4;
        float t = clamp(smoothstep(feat0.w - 0.2, feat0.w + 0.2, up) * feat0.z, 0.0, 1.0);
        // mottled, not a flat cap: a fine clumpy breakup, lighter tufts and darker hollows
        float fine = vnoise2(inWorldPos.x * 9.0 + inWorldPos.y * 3.1, inWorldPos.z * 9.0 - inWorldPos.y * 2.7);
        t *= smoothstep(0.15, 0.55, fine + t * 0.6);
        albedo = mix(albedo, feat1.rgb * (0.65 + 0.35 * nz + 0.45 * fine), t);
        roughness = mix(roughness, 1.0, t);
    }

    uint rawFlags = pc.surfaceFlags.y;
    // Both the checkerboard and the procedural surface yield to a BAKED albedo
    // map (texFlags bit 0): a textured material keeps its surface id only as
    // save/load provenance, and the texture drives the look. The port had
    // dropped Metal's !(tf & 1u) gate, so baked-facade buildings (brick from
    // surface_maps.cpp) got the ANALYTIC brick multiplied on top — the wormy
    // contour interference seen on device. Mirrors lighting_surface.metal.
    if ((texFlags & 1u) == 0u) {
        if ((rawFlags & 1u) != 0u) albedo = applyCheckerboard(albedo, inWorldPos);
        uint surfaceId = pc.surfaceFlags.x;
        if (surfaceId != 0u)
            albedo = applySurface(surfaceId, albedo, inWorldPos, N, meshUV, g.wind1.w);
    }
    if (pc.surfaceFlags.x == 12u) waterFoam = gSeaFoam;   // (the sea's foam and surf: opaque, matte, unglinting)
    // Procedural relief for surfaces with no baked normal/roughness map (road,
    // terrain, water); mirrors the applySurfaceRelief seam in surfaces.metal.
    // (Runs regardless of the albedo gate above, exactly like Metal — the
    // relief ids never carry baked maps.)
    const vec3 nBeforeRelief = N;   // (the material's own normal, its baked bevels and joints: a film keeps them, ADR-0614)
    applySurfaceRelief(pc.surfaceFlags.x, inWorldPos, meshUV, g.wind1.w,
                       g.cameraPosition.xyz, N, roughness);
    if (pc.surfaceFlags.x == 12u) roughness = mix(roughness, 0.6, gSeaFoam);
    // RAIN ON OPEN WATER (ADR-0619): the sea, a river and a lake take the puddles' rings (rain.glsl) while it rains --
    // within 60 m (past it a ring is under a pixel), under the open sky only (none under a pier), none on the foam
    if (isWater && g.rainMap.y > 0.0) {
        const float near = 1.0 - smoothstep(30.0, 60.0, distance(inWorldPos, g.cameraPosition.xyz));
        if (near > 0.0) {
            const vec2 tilt = rainRings(inWorldPos.xz) * near * (1.0 - gSeaFoam);
            if (tilt != vec2(0.0)) {
                const float open = rainOpen(inWorldPos, vec3(0.0, 1.0, 0.0));
                N = normalize(vec3(N.x - tilt.x * open, N.y, N.z - tilt.y * open));
            }
        }
    }
    // SURFACES WET (ADR-0613/0614, #377 steps 3-4): the ground's wetness where the camera is (the weather's), where the
    // rain map says the rain reached this point (a roof, an awning, a canopy keeps it dry), read with the material's
    // POROSITY (wetness.lua): water fills a porous surface's pores first -- it darkens and smooths -- then a film
    // forms on top, smooth enough for the reflections to show the wet street. A surface that takes no water in
    // (glass, metal, paint) gets the film from the start, a sheen, and no darkening. A wall keeps less of the film
    // (it runs off), and soil and grass little (it soaks in, the blades break it). Not the sea or a river (water
    // already), not indoors. Dry (g.wet.x 0): none of this runs.
    float wetFilm = 0.0, wetPuddle = 0.0;   // (the film's and a puddle's share here: their reflectance is water's, below)
    // A PERSON GETTING WET (ADR-0616): their clothes and hair darken as the water soaks in and take a sheen once
    // soaked through -- their one wetness (the sim's), the clothes' porosity and the film's roughness on them
    // (wetness.lua `people`). Indoors or dry: 0, nothing runs.
    if (inWet > 0.001) {
        // (darkening from the first drops: cloth shows them at once -- it took ~0.35 before any showed, #377 review 6)
        const float soak = (1.0 - pow(1.0 - clamp(inWet / 0.6, 0.0, 1.0), 2.0)) * g.people.x;
        albedo *= mix(1.0, g.wet.y, soak);
        const float film = smoothstep(0.5, 1.0, inWet);
        roughness = clamp(mix(roughness, min(roughness, g.people.y), film), 0.04, 1.0);
    }
    if (g.wet.x > 0.0 && (pc.surfaceFlags.y & (1u << 28)) == 0u && pc.surfaceFlags.x != 12u && pc.surfaceFlags.x != 20u) {
        float wet = g.wet.x * rainOpen(inWorldPos, geomN);
        // THE FIRST DROPS IN SPOTS (ADR-0634; Glenn: the wet should come in over time, not pop): a shower's first drops
        // darken flat ground mark by mark (a drop's ~5 cm mark, each wet once the wetness passes its own threshold),
        // the marks joining into an even wet by 0.6; walls and the far ground wet evenly.
        // (#377 review 10) Each mark ROUND, at its own place in its cell, its edge as wide as the pixel's footprint
        // (fwidth, worked out here in uniform flow); once a mark is under ~half a pixel the even wet instead, and the
        // even wet from 10-25 m -- the hard 5.5 cm squares shimmered at driving distances
        const vec2 dropQ = inWorldPos.xz * 18.0;
        const float dropFw = max(length(fwidth(dropQ)), 1e-4);
        // (the puddles' dip noise and the gutter's across-coordinate, with their footprints, worked out here in uniform
        //  flow too -- fwidth inside the puddle test below, which varies by pixel, was undefined on a quad split by it:
        //  speckled shores. Only while the weather has puddles at all, g.rainParts.z)
        float pool = 0.0, poolFw = 0.0, gutterFw = 0.0;
        if (g.rainParts.z > 0.0) {
            pool = fbm2(inWorldPos.x * g.puddles.z + 17.3, inWorldPos.z * g.puddles.z - 4.1);
            poolFw = fwidth(pool);
            gutterFw = fwidth(meshUV.x);
        }
        if (wet > 0.001 && wet < 0.6 && geomN.y > 0.5) {
            const float dd = distance(inWorldPos, g.cameraPosition.xyz);
            const float even = max(smoothstep(10.0, 25.0, dd), smoothstep(0.35, 0.8, dropFw));
            if (even < 1.0) {
                // (two layers of cells, the second offset half a cell, each mark its own size and place: no grid --
                //  the first shots read as polka dots in rows)
                float spot = 0.0;
                for (int layer = 0; layer < 2; ++layer) {
                    const vec2 q = dropQ * (layer == 0 ? 1.0 : 0.77) + float(layer) * vec2(0.5, 0.37);
                    const vec2 mc = floor(q);
                    const float th = 0.55 * hash21(mc.x + 31.0 * float(layer), mc.y);
                    const vec2 c = 0.2 + 0.6 * vec2(hash21(mc.y + 3.1, mc.x + float(layer)), hash21(mc.x + 1.7, mc.y - float(layer)));
                    const float r = 0.1 + 0.22 * hash21(mc.x - 7.3, mc.y + 2.9 * float(layer));
                    const float fw = dropFw * (layer == 0 ? 1.0 : 0.77);
                    const float disc = 1.0 - smoothstep(r - fw, r + fw, length(fract(q) - c));
                    spot = max(spot, disc * smoothstep(th, th + 0.06, wet));
                }
                wet = mix(mix(spot, wet, smoothstep(0.1, 0.6, wet)), wet, even);
            }
        }
        if (wet > 0.001) {
            const uint sid = pc.surfaceFlags.x;
            float por, keep;   // the porosity, and the share of the film it keeps on top (lighting_common: the one rule)
            wetPorosity(sid, pc.surfaceFlags.y, metallic, roughness, por, keep);
            const float soak = wetSoak(wet, por);
            albedo *= mix(1.0, g.wet.y, soak);
            roughness *= 1.0 - g.wetLook.z * soak;
            const float film = smoothstep(g.wet.w * por, 1.0, wet) * mix(g.wetLook.y, 1.0, smoothstep(0.3, 0.9, geomN.y)) * keep;
            // (the film's roughness: smooth water on a sealed surface, rougher on a porous one -- thin and broken by the
            //  grain, so a wet street's reflections blur and streak and only standing water is a mirror)
            const float filmRough = mix(g.wetLook.x, g.wetFilm.z, por);
            roughness = clamp(mix(roughness, min(roughness, filmRough), film), 0.04, 1.0);
            // ...and the film fills the surface's fine relief: its normal goes back toward the material's own, before
            // the procedural micro-relief (else a bumpy asphalt under a mirror-smooth film glitters like sequins) --
            // but not toward the face's: a paving's bevels and joints stay, the grout darker and holding water
            N = normalize(mix(N, nBeforeRelief, film * (1.0 - g.wetFilm.w * por)));   // (a porous one keeps part of it)
            wetFilm = film;
            // SPLASH MARKS (ADR-0633): where the rain strikes any wet ground out under the open sky (the film is there
            // only where the rain map lets the rain reach), each drop leaves a tiny ring -- the puddles' rings, smaller
            // and fainter -- within 25 m while it rains (past that, under a pixel)
            if (film > 0.05 && geomN.y > 0.7 && g.rainMap.y > 0.0 && g.rainParts.x > 0.0) {
                const float near = 1.0 - smoothstep(15.0, 25.0, distance(inWorldPos, g.cameraPosition.xyz));
                if (near > 0.0) {
                    const vec2 tilt = rainRingsSized(inWorldPos.xz, 0.07) * (0.6 * film * near);
                    if (tilt != vec2(0.0)) N = normalize(vec3(N.x - tilt.x, N.y, N.z - tilt.y));
                }
            }
            // PUDDLES (ADR-0615, #377 step 5): standing water, once the ground is soaked past `puddles.x`, where it pools
            // -- a paving's dips (slow noise, `dip_m` across, growing to `cover` of the flat ground as the wetness rises)
            // and a carriageway's gutters (the camber's share beside each kerb, mu 1 and 3) -- on the surfaces that hold
            // it (`puddle`, by id), only flat ground. A puddle is a flat mirror of water: the floor darkened under it,
            // the roughness water's, the normal the face's (the reflections show the street in it); rings while it
            // rains (the rain at the camera). As the ground dries they shrink back into the dips and the gutters.
            if (wet > g.puddles.x && sid < 24u && geomN.y > 0.96) {
                const float share = g.puddle[sid >> 2u][sid & 3u];
                if (share > 0.0) {
                    // (how full: the weather's own puddle fill, later and slower than the film -- ADR-0634)
                    const float level = g.rainParts.z * share;
                    // (the dips past t: about `cover` of the ground at the most -- the noise is ~0.5 +- 0.1, so 0.30 of it
                    //  lies past 0.55 and 0.07 past 0.65; none at all before the level rises)
                    const float lc = level * g.puddles.y;
                    const float t = lc > 0.0 ? 0.70 - 0.5 * lc : 2.0;
                    // (a crisp shore, and the wet RIM just outside it: darker, where the water has just been)
                    const float edge = max(1e-4, poolFw + g.puddles3.x);
                    float p = smoothstep(t, t + edge, pool);
                    float rim = smoothstep(t - 6.0 * edge, t, pool) * (1.0 - p);
                    if (sid == 11u && meshUV.x >= 1.0 && meshUV.x <= 3.0) {
                        const float e = min(meshUV.x - 1.0, 3.0 - meshUV.x);   // 0 at a kerb, 1 at the crown
                        const float along = vnoise2(inWorldPos.x * 0.35 + 3.0, inWorldPos.z * 0.35 - 7.0);
                        const float w = g.puddles.w * level * (0.4 + 0.8 * along), ew = max(1e-4, gutterFw) * 1.5;   // (|d e| = |d meshUV.x| either side of the crown)
                        const float pg = w > 0.0 ? 1.0 - smoothstep(w - ew, w, e) : 0.0;
                        rim = max(rim * (1.0 - pg), (1.0 - pg) * (w > 0.0 ? 1.0 - smoothstep(w, w + 0.04, e) : 0.0));
                        p = max(p, pg);
                    }
                    const float onFlat = smoothstep(0.96, 0.99, geomN.y);   // (flat ground only)
                    p *= onFlat;
                    rim *= onFlat;
                    albedo *= 1.0 - g.puddles3.y * rim;
                    roughness = mix(roughness, min(roughness, g.wetLook.x), rim);
                    if (p > 0.0) {
                        vec3 np = geomN;
                        // rings while it rains (rain.glsl: the puddles' and the sea's one function, ADR-0619)
                        const vec2 tilt = rainRings(inWorldPos.xz);
                        if (tilt != vec2(0.0)) np = normalize(vec3(np.x - tilt.x, np.y, np.z - tilt.y));
                        albedo *= mix(1.0, g.puddles2.x, p);
                        roughness = mix(roughness, 0.03, p);
                        N = normalize(mix(N, np, p));
                        wetFilm = max(wetFilm, p);
                        wetPuddle = p;
                    }
                }
            }
        }
    }
    // SPECULAR ANTI-ALIASING (Kaplanyan & Hoffman, "Stable Specular Highlights", 2016; ADR-0377): a bumpy surface's
    // normal turns within one pixel, so a narrow highlight lands on this pixel and misses the next -- the glitter
    // Glenn saw on office floors under their ceiling lamps at night. The normal's spread across the pixel widens the
    // lobe to what the pixel covers. A flat face (glass, a wall) has no spread and keeps its roughness.
    {
        vec3 dndx = dFdx(N), dndy = dFdy(N);
        float variance = 0.25 * (dot(dndx, dndx) + dot(dndy, dndy));
        float kernel = min(2.0 * variance + gNormalVariance, 0.25);
        float a = roughness * roughness;
        roughness = clamp(sqrt(sqrt(a * a + kernel)), roughness, 1.0);
    }

    vec3 V = normalize(g.cameraPosition.xyz - inWorldPos);
    vec3 f0 = mix(vec3(0.04), albedo, metallic);
    // a film of water reflects as water does: 2% head-on, not a dielectric's 4% (ADR-0614) -- at a steep look the wet
    // street shows its darkening, the sky in it mostly at grazing angles
    f0 = mix(f0, vec3(0.02), wetFilm * (1.0 - metallic));
    f0 = mix(f0, vec3(g.puddles2.w), wetPuddle * (1.0 - metallic));   // (a puddle: water over its floor's own sheen)
    // FACADE GLASS REFLECTS LIKE COATED CURTAIN-WALL GLASS (Glenn, 2026-10-16: the towers read dark and "a little
    // more matte rather than shiny"; he chose the 3x look from an A/B). The glass tints (curtainGlassColour,
    // glassGrey) are reflectances of 3-12% for the default pane; real office glass is 15-40%. Scaled here, not in
    // the baked tints, so it rolls back without regrowing a city: RT_GLASS_REFLECT rides g.ambient.w (default 2 since
    // the probes and rays put the sharp street in it, ADR-0383; 1 = the old glass). Only PartId::Glass/GlassLit are
    // metallic 0.9 at roughness 0.08 (shape_grammar materialFor); car, train, water and interior glass are not
    // metallic.
    if (metallic > 0.85 && roughness < 0.1) f0 = clamp(f0 * g.ambient.w, 0.0, 0.9);
#ifdef GLASS_GBUF
    {
        // ...the pane in the glass targets: its normal turned to the viewer, its roughness, and the glass branch's own
        // double-glazed reflectance (below; the rays' pass fades it by distance as that branch fades the room's
        // stand-in out); its depth beside them, as the rays' passes read a depth
        const vec2 brdfG = texture(brdfLut, vec2(max(dot(N, V), 1e-4), roughness)).rg;
        outColor = gbufEncode(dot(N, V) < 0.0 ? -N : N, roughness, clamp(0.15 * brdfG.x + brdfG.y, 0.0, 1.0), true);
        outNormal = vec4(gl_FragCoord.z, 0.0, 0.0, 0.0);
        return;
    }
#endif

    // Sun shadow (cascaded). viewDepth is the positive view-space depth; camera
    // looks down -z, so -(view * worldPos).z.
    float sunVis = 1.0;
    if (g.counts.y > 0) {
        float viewDepth = -(g.view * vec4(inWorldPos, 1.0)).z;
        sunVis = computeShadow(inWorldPos, N, viewDepth);
    }
    // The mountains' shadow rides the same visibility (light 0 = the sun by
    // day, the moon by night; the horizon map was marched toward it).
    if (g.counts.x > 0)
        sunVis *= terrainShadow(inWorldPos, normalize(g.lights[0].directionInner.xyz));
    if (impViews && g.counts.x > 0 && g.terrainHorizon2.z < 0.5)   // (a far tree's own crown: its sun-side views, above)
        sunVis *= impostorSelfShadow(impFront, normalize(g.lights[0].directionInner.xyz), impLod);
    // ...and the clouds' (ADR-0387): on the sun's light only, not the sky's -- a cloud's shadow is daylight still
    float cloudVis = g.counts.x > 0 ? cloudShadow(inWorldPos, normalize(g.lights[0].directionInner.xyz)) : 1.0;
    // A SHADOW IS WHERE THE SUN IS NOT (ADR-0653). Under the physical sky a shadowed point takes none of the sun and
    // nothing is taken off its sky: what lights it is the sky's light, the probes' and the room's, darkened only by
    // the occlusion (ADR-0651). The old sky keeps ADR-0017's artistic tint: occluded direct light + ambient lerp
    // toward the tint, ambientStrength (shadowTint.w) trimming the IBL in shadow -- it let ~15% of the sun into
    // every shadow as direct light, through walls and ceilings, which the occlusion could not darken.
    const bool tintedShadow = !skyIsPhysical();
    float strength = tintedShadow ? g.shadowParams.w : 1.0;
    // ...and the panes' (ADR-0658): a sun patch behind glass is the sun times what the pane lets through
    const vec3 glassVis = g.counts.y > 0 ? glassSunShadow(inWorldPos, N, -(g.view * vec4(inWorldPos, 1.0)).z) : vec3(1.0);
    const float glassMean = (glassVis.r + glassVis.g + glassVis.b) / 3.0;
    float sunShadow = mix(1.0, sunVis, strength) * cloudVis * glassMean;   // scalar form for the shadow debug view (5)
    vec3 directShadow  = tintedShadow ? mix(vec3(1.0), g.shadowTint.rgb, (1.0 - sunVis) * strength) * cloudVis * glassVis
                                      : vec3(mix(1.0, sunVis, strength) * cloudVis) * glassVis;
    vec3 ambientShadow = tintedShadow ? mix(vec3(1.0), g.shadowTint.rgb, (1.0 - sunVis) * g.shadowTint.w)
                                      : vec3(1.0);

    // THE LIGHT PROBES' light here (ADR-0627), looked up before the lights. A room's surface reads ITS OWN ROOM's probes
    // (room-probes plan step 3: the rooms round the camera have them) and never the camera's boxes -- no street light
    // indoors but through the windows the probes' rays look out of; where its room has none (another storey, another
    // building) it keeps the cheap fill below. Probes that reach a surface take its lights' guessed bounce's place
    // (roomBounce, ADR-0628): a room's probes gather its lamps. Only with the physical sky, as below.
    const bool indoorSurface = (pc.surfaceFlags.y & (1u << 28)) != 0u;   // RenderMaterial::FLAG_INDOOR (ADR-0377)
    float giCoverage = 0.0;
    vec3 giE = vec3(0.0);
    if (g.counts.z != 1 && skyIsPhysical() && giSurfacesUse()) {
        if (indoorSurface) {
            giE = giRoomIrradiance(inWorldPos, N, giCoverage);
        } else {
            giE = giIrradiance(inWorldPos, N, V, giCoverage);
        }
    }
    // THE OCCLUSION OF THE INDIRECT LIGHT (ADR-0651): the material's own baked map and the scene's (gtao.frag), on the
    // light from all round only -- the sky's, the probes', the reflections, a room's guessed lamp bounce -- never the
    // sun's, the moon's or a lamp's own beam: a crevice is dark because the sky can't see into it, not because the sun
    // is dimmer there. Diffuse through multi-bounce, reflections through specular occlusion (below).
    float aoMatched;
    const float sceneAo = sceneOcclusion(inWorldPos, aoMatched);
    const float occlusion = ao * sceneAo;
    const vec3 diffuseVisibility = occlusionMultiBounce(occlusion, albedo);
    const float bounceVisibility = dot(diffuseVisibility, vec3(0.2126, 0.7152, 0.0722));
    if (kPrepassed && g.lampShadow.x > 0.5) lampShadowWords = texelFetch(lampShadowMask, ivec2(gl_FragCoord.xy) >> 1, 0).xy;   // (a 2x2 block a texel)
    vec3 direct = evaluateLighting(inWorldPos, N, V, albedo, metallic, roughness, f0, directShadow,
                                   indoorSurface ? (1.0 - giCoverage) * bounceVisibility : 0.0);

    // GRASS TRANSMISSION (FLAG_GRASS), the cheap stand-in for subsurface scattering: sunlight
    // through thin blades. Strongest looking toward the sun (the backlit glow of a field at
    // dawn and dusk), a little from any angle, more at the thin tips (inTexcoord.y runs 0 root
    // .. 1 tip, procgen/grass.cpp), warmer than the blade, and only where the sun reaches.
    if ((pc.surfaceFlags.y & (1u << 17)) != 0u && (pc.surfaceFlags.y & (1u << 26)) == 0u) {
        for (int i = 0; i < min(g.counts.x, 32); ++i) {
            if (int(g.lights[i].typeRange.x) != 1) continue;   // the sun
            vec3 L = normalize(g.lights[i].directionInner.xyz);
            float toward = pow(max(dot(-V, L), 0.0), 5.0);
            float tip = smoothstep(0.1, 1.0, inTexcoord.y);
            // (halved, #51 -- Glenn: "the sunlight grass... it's really bright": against a low sun the field
            // washed out pale; a meadow backlit reads as a warm rim on the blades, not a milky sheet)
            vec3 transColor = albedo * vec3(1.7, 1.9, 0.8);
            direct += transColor * g.lights[i].colorOuter.rgb * g.lights[i].positionIntensity.w
                    * (0.05 + 0.42 * toward) * tip * sunVis / PI;
            break;
        }
    }

    // LEAF TRANSMISSION (ADR-0129): tree foliage -- alpha-cut cards in a LOD band -- lets the sun through
    // as grass does, so a crown seen against the sun glows at its sunlit rim instead of going black.
    // The shadow map already keeps it to the leaves the sun reaches (the crown's outside).
    if ((pc.surfaceFlags.y & 2u) != 0u && (pc.surfaceFlags.y & ((1u << 19) | (1u << 22))) != 0u) {
        for (int i = 0; i < min(g.counts.x, 32); ++i) {
            if (int(g.lights[i].typeRange.x) != 1) continue;   // the sun
            vec3 L = normalize(g.lights[i].directionInner.xyz);
            float toward = pow(max(dot(-V, L), 0.0), 4.0);
            // (green leaves glow yellow-green; any other colour -- a blossom, a red maple -- glows its own hue)
            float greenness = clamp((albedo.g - max(albedo.r, albedo.b)) * 10.0, 0.0, 1.0);
            vec3 transColor = albedo * mix(vec3(1.8), vec3(1.7, 2.1, 0.9), greenness);
            direct += transColor * g.lights[i].colorOuter.rgb * g.lights[i].positionIntensity.w
                    * (0.06 + 0.75 * toward) * sunVis / PI;
            break;
        }
    }

    // Image-based lighting: an analytic stand-in for Metal's baked irradiance +
    // GGX-prefiltered cubes -- the procedural sky, or the HDR equirect sampled
    // directly; no cubemap bake. The BRDF LUT (baked at init) gives the split-sum
    // specular. g.ambient carries the ambient tint * multiplier as the IBL strength.
    float NdotV = max(dot(N, V), 1e-4);
    // THE DOMINANT DIRECTION of the reflection (Lagarde & de Rousiers, "Moving Frostbite to PBR", 2014): a rough lobe's
    // light comes from nearer the normal than the mirror direction, so the lookup bends toward N as the roughness
    // rises. Without it a rough road at a grazing view read the buildings and palms beside it, a mirror's image
    // smeared (Glenn, 2026-11-08: "It's got a reflection in it right?"); now it reads the sky above. Glass (0.03)
    // keeps the mirror direction.
    float smoothness = 1.0 - roughness;
    vec3 R = normalize(mix(N, reflect(-V, N), smoothness * (sqrt(smoothness) + roughness)));
    // IBL source: HDR equirect when bound (counts.z==1), else the procedural sky.
    vec3 irradiance, prefiltered;
    vec3 giSeen = vec3(0.0);   // (the light probes' light here and their coverage: debug views 12, 13)
    float giSeenCoverage = 0.0;
    if (g.counts.z == 1) {
        irradiance = sampleEquirect(N);
        prefiltered = mix(sampleEquirect(R), irradiance, roughness);
    } else if (skyIsPhysical()) {
        // THE PHYSICAL SKY's light (ADR-0371): its irradiance / pi from the nine harmonics (the whole sky, cosine
        // weighted: no second sun, the disc is lit directly), and the reflection from the sky cube's GGX mip for this
        // roughness
        irradiance = g.skySH[0].w < 0.5 ? skyViewRadiance(N) : skyIrradianceSH(N);
        // THE LIGHT PROBES' (ADR-0627, gi_common.glsl): where a box of probes holds this point, the light that reaches
        // it from round about -- the sunlit wall opposite, the lamp's pool, the room's floor -- in place of the open
        // sky's; fading to the sky's at the coarse box's edge
        // (looked up above, before the lights)
        giSeen = giE;
        giSeenCoverage = giCoverage;
        prefiltered = g.skySH[1].w < 0.5 ? mix(skyViewRadiance(R), irradiance, roughness)
                                         : textureLod(skyCubeTex, R, roughness * 5.0).rgb;
        // ...or the street's, where a reflection probe holds this surface (ADR-0373)
        if (indoorSurface) {
            // INDOORS the walls stand between a room and the street: no street probe, no open sky. The sky reaches
            // a room only through its windows -- a dim, neutral share of the day's light (the room's own glow and
            // its lamps do the rest), and the same for what its surfaces reflect, until a floor's own probes do
            irradiance = indoorSkyFill();
            irradiance = mix(irradiance, giE, giCoverage);   // (the probes in the room, where they reach: ADR-0627)
            // ...and what it reflects is the storey's own probe, where the camera's floor has them (ADR-0380)
            prefiltered = probeReflection(inWorldPos, R, roughness, irradiance, true);
        } else {
            irradiance = mix(irradiance, giE, giCoverage);
            prefiltered = probeReflection(inWorldPos, R, roughness, prefiltered, false);
        }
        // ...but near the camera the rays answer (ADR-0376, rt_reflect.comp): the probe's part fades out exactly as
        // theirs fades in, so the blurry reflection does not ghost under the sharp one. Not on see-through glass: the
        // transparent pass writes no G-buffer (only water's twin does), so the rays never see the pane -- they reflect
        // for the surface behind it -- and a lobby's or a bus's window near the camera lost its reflection outright.
        const bool seeThrough = uintBitsToFloat(pc.surfaceFlags.w) < 0.999 && !isWater;
        if (probeGridSize.w > 0.0 && roughness <= probeGridSize.w && !seeThrough) {
            float camDist = distance(inWorldPos, g.cameraPosition.xyz);
            float nearFade = 1.0 - smoothstep(probeGridSize.y - probeGridSize.z, probeGridSize.y, camDist);
            prefiltered *= 1.0 - nearFade * (1.0 - smoothstep(0.0, probeGridSize.w, roughness));
        }
    } else {
        irradiance = sampleSkyDome(N);   // (no second sun: see sampleSkyDome)
        prefiltered = mix(sampleEnvironment(R), irradiance, roughness);  // crude roughness blur; a mirror keeps the sun
    }
    vec3 Famb = fresnelSchlickRoughness(NdotV, f0, roughness);
    vec3 kd = (1.0 - Famb) * (1.0 - metallic);
    vec3 envDiffuse = kd * albedo * irradiance * diffuseVisibility;
    // Split-sum specular (ADR-0017): the baked BRDF LUT gives (scale, bias) so
    // envSpecular = prefiltered * (F0 * scale + bias) — matches Metal's IBL. Occluded as a reflection is (ADR-0651).
    vec2 brdf = texture(brdfLut, vec2(NdotV, roughness)).rg;
    const float specOcclusion = specularOcclusion(NdotV, occlusion, roughness);
    vec3 envSpecular = prefiltered * (f0 * brdf.x + brdf.y) * specOcclusion;
    // ...that weight, for the G-buffer: the reflection rays replace exactly this much of the probe's (ADR-0376)
    float specWeight = dot((f0 * brdf.x + brdf.y) * ambientShadow, vec3(0.2126, 0.7152, 0.0722)) * specOcclusion;
    // The ambient strength scales the sky's LIGHT (the diffuse fill), not its REFLECTION: a mirror shows the sky at
    // the sky's own brightness, as Metal's lighting_surface and the water composite do. Scaling both made every glass
    // tower reflect the sky at ~a quarter of it -- dark and matte (Glenn, 2026-10-16: "a little more matte rather
    // than shiny").
    vec3 ambient = (envDiffuse * g.ambient.rgb + envSpecular) * ambientShadow;

    // Debug views that need lit-pass data write display-ready values into the HDR
    // target; the composite shows them raw (counts.w carries the selector — see
    // Renderer::debugView). Buffer views (AO=1, SSR=2, normals=4) stay
    // composite-side. Parity with post.metal's debug modes.
    int dbg = g.counts.w;
    if (dbg == 3) {
        // Linearized view depth (white = near, black = far). Normalized by the
        // furthest cascade split when shadows exist, else a scene-scale fallback.
        float vd = -(g.view * vec4(inWorldPos, 1.0)).z;
        float farDist = (g.counts.y > 0) ? g.cascadeSplit[g.counts.y - 1] : 200.0;
        float lin = clamp(1.0 - vd / max(farDist, 1e-3), 0.0, 1.0);
        outColor = vec4(vec3(lin), 1.0);
    } else if (dbg == 5) {
        outColor = vec4(vec3(sunShadow), 1.0);              // white = lit, black = shadowed
    } else if (dbg == 6) {
        outColor = vec4(pow(albedo, vec3(1.0 / 2.2)), 1.0); // raw albedo (gamma only)
    } else if (dbg == 7) {
        float ndv = dot(N, V);                              // green = front, red = back
        outColor = ndv >= 0.0 ? vec4(0.0, ndv, 0.0, 1.0) : vec4(-ndv, 0.0, 0.0, 1.0);
    } else if (dbg == 8) {
        // Shadow cascades: red/green/blue/yellow = cascade 0..3.
        vec3 tint = vec3(0.0);
        if (g.counts.y > 0) {
            float vd = -(g.view * vec4(inWorldPos, 1.0)).z;
            int cc = g.counts.y, ci = cc - 1;
            for (int i = 0; i < cc; ++i) if (vd < g.cascadeSplit[i]) { ci = i; break; }
            vec3 tints[4] = vec3[4](vec3(1.0, 0.0, 0.0), vec3(0.0, 1.0, 0.0),
                                    vec3(0.0, 0.0, 1.0), vec3(1.0, 1.0, 0.0));
            tint = tints[clamp(ci, 0, 3)];
        }
        outColor = vec4(tint, 1.0);
    } else if (dbg == 11) {
        // THE RAIN MAP (ADR-0612): blue where the rain reaches, orange under cover; grey while it is dry (no map). Read with
        // the surface's own normal (geomN), not the normal-mapped one: a brick's relief would scatter a wall's push outward
        if (g.rainMap.x < 0.5) outColor = vec4(vec3(0.5), 1.0);
        else outColor = vec4(mix(vec3(1.0, 0.45, 0.05), vec3(0.1, 0.35, 1.0), rainOpen(inWorldPos, geomN)), 1.0);
    } else if (dbg == 12 || dbg == 15 || dbg == 16) {
        // THE LIGHT PROBES' LIGHT (ADR-0627): what the probes give this surface (albedo 1), pre-exposed; black past them
        outColor = vec4(giSeen * giSeenCoverage * g.ambient.rgb * g.cameraPosition.w, 1.0);
    } else if (dbg == 13) {
        // ...and where they reach. Outdoors: green inside the camera's boxes, fading to red at the coarse one's edge,
        // black past it. A room's surface (room-probes plan): the grid it reads, one colour per grid, dimmed by how
        // ready that grid's light is (its ramp, step 5); grey where it reads none (the cheap fill)
        if (indoorSurface) {
            const int grid = giRoomGridAt(inWorldPos, N);
            const vec3 hue = fract(vec3(0.13, 0.57, 0.91) * float(grid + 1) * 7.31) * 0.8 + 0.2;
            outColor = vec4(grid >= 0 ? hue * (0.15 + 0.85 * giSeenCoverage) : vec3(0.3), 1.0);
        } else {
            outColor = vec4(giSeenCoverage > 0.0 ? mix(vec3(1.0, 0.1, 0.1), vec3(0.1, 1.0, 0.2), giSeenCoverage) : vec3(0.0), 1.0);
        }
    } else if (dbg == 14) {
        // ...and what their rays met (gi_update.comp, ADR-0628): blue surfaces, red the open sky above, green the open
        // sky sideways, unexposed -- the colour is the shares; black past the probes
        outColor = vec4(giSeen * giSeenCoverage, 1.0);
    } else if (dbg == 17) {
        // THE AMBIENT OCCLUSION AS APPLIED (ADR-0651): the visibility the indirect light is multiplied by here (the
        // material's baked map times the scene's), grey; magenta where the scene's found no texel at this surface's depth
        // and so gave none -- view 1 is what gtao.frag computed, this is what the lighting got
        outColor = vec4(mix(vec3(0.8, 0.0, 0.8), vec3(occlusion), clamp(aoMatched, 0.0, 1.0)), 1.0);
    } else if (dbg == 18) {
        // THE LIGHT BY SOURCE: each source's share of this surface's lit brightness (luminance, emission left out) --
        // red the light from all round (sky, probes, reflections, a room's guessed lamp bounce: what the ambient
        // occlusion darkens), green the lamps' beams, blue the sun's and moon's, INCLUDING the share of it a shadow's
        // tint lets through (ADR-0017), which no occlusion touches. Where AO "doesn't show", this says why.
        const vec3 w3 = vec3(0.2126, 0.7152, 0.0722);
        const float rbs = indoorSurface ? (1.0 - giCoverage) * bounceVisibility : 0.0;
        const float lampsBounce = dot(evaluateLighting(inWorldPos, N, V, albedo, metallic, roughness, f0, vec3(0.0), rbs), w3);
        const float lamps = dot(evaluateLighting(inWorldPos, N, V, albedo, metallic, roughness, f0, vec3(0.0), 0.0), w3);
        const float tot = max(dot(direct + ambient, w3), 1e-6);
        const float ind = dot(ambient, w3) + (lampsBounce - lamps);
        const float sun = dot(direct, w3) - lampsBounce;
        outColor = vec4(ind / tot, lamps / tot, sun / tot, 1.0);
    } else if (dbg == 21) {
        // THE LAMPS' SHADOWS (ADR-0667): the share of the lamps' light that reaches this surface past their shadow rays,
        // grey (white: all of it, black: none); dark blue where no lamp lights it. (The sun's and moon's left out.)
        const vec3 w3 = vec3(0.2126, 0.7152, 0.0722);
        const float reached = dot(evaluateLighting(inWorldPos, N, V, albedo, metallic, roughness, f0, vec3(0.0), 0.0), w3);
        const uvec2 words = lampShadowWords;
        lampShadowWords = uvec2(0xFFFFFFFFu);
        const float unshadowed = dot(evaluateLighting(inWorldPos, N, V, albedo, metallic, roughness, f0, vec3(0.0), 0.0), w3);
        lampShadowWords = words;
        outColor = unshadowed > 1e-6 ? vec4(vec3(reached / unshadowed), 1.0) : vec4(0.0, 0.0, 0.15, 1.0);
    } else if (dbg == 10) {
        // the environment reflection alone (the probe's, or the sky's): what every surface takes from its surroundings
        outColor = vec4(envSpecular * ambientShadow * g.cameraPosition.w, 1.0);
    } else {
        // (under the physical sky every glow's emission comes into engine units: ADR-0369)
        vec3 color = direct + ambient + emission * (skyIsPhysical() ? g.skyPhysical3.z : 1.0);
        // WATER COMPOSITE. Over the bed the right result is
        //   F * sky + (1 - F) * (a_w * body + (1 - a_w) * bed)
        // with a_w the body's opacity from its depth (Beer-Lambert) and F the Fresnel reflectance:
        // the blend's alpha is 1 - (1 - F)(1 - a_w) and the colour the first two terms over it.
        // Foam is opaque and matte. The reflection is the sky itself, as the sky pass draws it.
        float waterA = 1.0;
        if (isWater) {
            float aw = max(1.0 - exp(-waterAbsorb * waterDepth), 0.18);
            aw = max(aw, waterFoam);
            vec3 fs = f0 * brdf.x + brdf.y;
            float F = clamp(max(fs.r, max(fs.g, fs.b)), 0.0, 1.0) * (1.0 - waterFoam);
            waterA = 1.0 - (1.0 - F) * (1.0 - aw);
            color = (F * prefiltered + (1.0 - F) * aw * color) / max(waterA, 1e-4);
            // SPARKLE: the sun caught by facets smaller than the ripple normal -- a jittered normal
            // per ~30 cm cell, re-rolled a few times a second, with a very tight highlight.
            // (a 30 cm cell is far below a pixel past a few km: faded out over 1.5-3 km and not worked out past it)
            const float glintNear = 1.0 - smoothstep(1500.0, 3000.0, distance(inWorldPos, g.cameraPosition.xyz));
            for (int i = 0; i < min(g.counts.x, 32) && glintNear > 0.0; ++i) {
                if (int(g.lights[i].typeRange.x) != 1) continue;   // the sun
                vec3 L = normalize(g.lights[i].directionInner.xyz);
                vec2 cell = floor(inWorldPos.xz * 3.3);
                float tick = floor(g.wind1.w * 8.0 + featHash(vec3(cell, 1.0)) * 8.0);
                float h1 = featHash(vec3(cell, tick)), h2 = featHash(vec3(cell.yx, tick + 3.1));
                vec3 Nj = normalize(N + vec3(h1 - 0.5, 0.0, h2 - 0.5) * 0.35);
                // a point, not the cell: only a small disc about a random spot in it catches the sun
                vec2 local = fract(inWorldPos.xz * 3.3) - vec2(featHash(vec3(cell, 7.0)), featHash(vec3(cell, 9.0)));
                float dot2 = 1.0 - smoothstep(0.06, 0.14, length(local - round(local)));
                float glint = pow(max(dot(reflect(-L, Nj), V), 0.0), 900.0) * dot2 * (1.0 - waterFoam);
                color += g.lights[i].colorOuter.rgb * g.lights[i].positionIntensity.w * glint * 4.0 * sunVis * glintNear;
                break;
            }
        }
        // A RAINDROP or a splash (surface 23, ADR-0668) is lit as a drop is (rain.glsl rainLight), not as a card facing
        // the camera: a lamp BEHIND it lights it most, as it does the far rain, and nothing of its own -- no glow
        if (pc.surfaceFlags.x == 23u) color = rainLight(inWorldPos, V, albedo);
        // Aerial-perspective fog. The fade target is the SKY the surface
        // occludes, not the authored fog colour — the P5 fog-restoration
        // semantics (metal 6d20e85): on Metal the metro runs the scattering
        // sky, whose aerial path uses fog.rgb only as optical depth and
        // inscatters the live sky, so haze stays colour-correct at sunset and
        // under the moon. Vulkan faded toward the fixed fog.rgb, which turned
        // night distances WHITE. fog.rgb keeps its density-only role here.
        if (skyIsPhysical()) {
            // AERIAL PERSPECTIVE (ADR-0370): the air between the camera and this surface, from the volume aerial_volume.comp
            // marched along this pixel's tile -- its light added, the surface's thinned (blue first) -- so a far range
            // gets exactly the haze in front of it: a hazy silhouette, blue by day, purple at dusk, never the
            // horizon's whole glow
            float dist = length(inWorldPos - g.cameraPosition.xyz);
            vec2 uvA = gl_FragCoord.xy / vec2(max(g.skyPhysical2.w, 1.0), max(g.skyPhysical5.w, 1.0));
            const float S = float(textureSize(aerialInscatter, 0).z), FAR = g.aerialRange.x;   // (the volume's own)
            float f = sqrt(clamp(dist / FAR, 0.0, 1.0));
            vec3 aL, aT;
            if (f * S < 1.0) {   // nearer than the first slice: from nothing to it
                float a = f * S;
                vec3 z0 = vec3(uvA, 0.5 / S);
                aL = texture(aerialInscatter, z0).rgb * a;
                aT = mix(vec3(1.0), texture(aerialTransmit, z0).rgb, a);
            } else {
                vec3 z = vec3(uvA, f - 0.5 / S);
                aL = texture(aerialInscatter, z).rgb;
                aT = texture(aerialTransmit, z).rgb;
            }
            color = color * aT + aL;
        } else if (g.fog.w > 0.0) {
            vec3 rd = (inWorldPos - g.cameraPosition.xyz);
            float dist = length(rd);
            float f = 1.0 - exp(-g.fog.w * dist);
            color = mix(color, sampleEnvironment(rd / max(dist, 1e-4)), f);
        }
        // Opacity (float bits in the spare push slot) → output alpha for the
        // transparent blend pass; ignored by the opaque pipeline (blend off).
        float opacity = uintBitsToFloat(pc.surfaceFlags.w) * mapAlpha;
        // (the transparent pass blends PREMULTIPLIED: colour * alpha out, the destination times 1 - alpha)
        if (isWater) {
            outColor = vec4(color * waterA, waterA);   // composited above
        } else if ((pc.surfaceFlags.y & 64u) != 0u) {
            // A SPRITE (FLAG_ALPHA_FROM_MAP: a particle's puff, a beacon's glow) is not glass: its own lit colour,
            // shaped by its map. Through the glass path below it kept only a reflection and a darkening -- a puff
            // of steam came out a smoky pane (ADR-0239)
            // A RAINDROP (surface 23, ADR-0618) shows only under the open sky: none falls under an awning or a roof,
            // and the line where one starts is the rain map's, exact at the eave
            if (pc.surfaceFlags.x == 23u) opacity *= rainOpen(inWorldPos, vec3(0.0, 1.0, 0.0));
            outColor = vec4(color * opacity, opacity);
        } else if (opacity < 0.999 && g.glassMode.x > 1.5 && !isWater) {
            outColor = vec4(0.0);   // RT_GLASS=none: the pane is not there (the A/B's reference)
        } else if (opacity < 0.999 && g.glassMode.x > 0.5) {
            // GLASS AS A FILTER (Glenn, 2026-10-16: "glass on trains and buildings makes the outside color appear
            // duller and less saturated"). Clear glass has no colour of its own to lay over the view: it lets
            // through all but a little (the pane's opacity read as absorption, 0.4 of it: a 0.24 pane passes 90%)
            // less what it reflects, and ADDS that reflection. Before, a quarter of the view was the pane's own lit
            // blue-grey and the sky's reflection laid over the rest -- a grey veil. And a window of the viewer's
            // own (the building they stand in, the train they ride: SceneLighting::viewerBox) reflects the dim
            // room behind them at clear glass's 4 %, not the bright sky outside.
            bool own = inViewerBox(inWorldPos);
            // (an office window is DOUBLE GLAZED: four faces at 4 % each reflect about 15 % head-on -- what makes a
            // window read as glass from inside: the bright room and its lights faint in it; Glenn: "it just seems
            // like there's no glass there" at one face's 4 %)
            vec3 fs = own ? vec3(0.15) * brdf.x + brdf.y : f0 * brdf.x + brdf.y;   // the split-sum reflectance
            vec3 Rv = reflect(-V, dot(N, V) < 0.0 ? -N : N);
            // (the room: by day its walls lit by the daylight through these windows -- the indoor share of the sky's
            // light on a 0.7 wall, as the room's own surfaces take it above; at night its lamps, the ceiling's panels
            // in it. Under the physical sky both come in its units: the old unitless 0.35 of the ambient strength,
            // pre-exposed for a night room, turned every window white -- Glenn, 2026-11-08)
            float glowScale = skyIsPhysical() ? g.skyPhysical3.z : 1.0;
            vec3 roomDay = skyIsPhysical() ? indoorSkyFill() * 0.7   // (the rooms' sky: the one rule, sky_physical.glsl)
                                           : g.ambient.rgb * 0.35;
            // ...but near the camera THE ROOM ITSELF (ADR-0649): the glass pre-pass put this pane in the glass targets and
            // the reflection rays trace the real room from it, added after this pass (rt_apply.comp); the stand-in
            // fades out exactly as they fade in (g.glassMode.z the reach, w its fade: 0 when the rays do not run)
            float rayShare = own && g.glassMode.z > 0.0
                                 ? 1.0 - smoothstep(g.glassMode.z - g.glassMode.w, g.glassMode.z, distance(inWorldPos, g.cameraPosition.xyz))
                                 : 0.0;
            vec3 reflected = own ? fs * (roomDay + roomRadiance(inWorldPos) + ceilingPanels(inWorldPos, Rv) * glowScale) * (1.0 - rayShare)
                                 : prefiltered * fs * g.ambient.rgb * ambientShadow;
            float F = clamp(max(fs.r, max(fs.g, fs.b)), 0.0, 1.0);
            float T = 1.0 - 0.4 * opacity;
            float a = 1.0 - T * (1.0 - F);
            outColor = vec4(reflected, a);
        } else if (opacity < 0.999) {
            // THE OLD GLASS (RT_GLASS=old; Glenn's walk, 2026-09-14: "the glass has no reflectivity"):
            // a plain alpha blend scales the reflection by the opacity, so an
            // 18 % pane showed 18 % of its sky. Real glass ADDS its Fresnel
            // reflection over what comes through: the blend's alpha becomes
            // opacity + the transmitted share the pane reflects, and the
            // colour carries that reflection at full strength.
            vec3 fs = f0 * brdf.x + brdf.y;                       // the split-sum reflectance
            float F = clamp(max(fs.r, max(fs.g, fs.b)), 0.0, 1.0);
            vec3 reflected = prefiltered * fs * g.ambient.rgb * ambientShadow;
            float a = opacity + (1.0 - opacity) * F;
            vec3 c = (color * opacity + reflected * (1.0 - opacity)) / max(a, 1e-4);
            outColor = vec4(c * a, a);
        } else {
            outColor = vec4(color * opacity, opacity);
        }
        outColor.rgb *= g.cameraPosition.w;   // PRE-EXPOSED (ADR-0366): the camera's exposure, applied as it is drawn
#ifdef PROBE_CAPTURE
        outColor = vec4(albedo, metallic);
        // (an indoor surface's distance is written negative: the relight lights it as a room, not the open sky; ADR-0380)
        outEmit = vec4(emission * (skyIsPhysical() ? g.skyPhysical3.z : 1.0),
                       length(inWorldPos - g.cameraPosition.xyz) * ((pc.surfaceFlags.y & (1u << 28)) != 0u ? -1.0 : 1.0));
#endif
    }
#ifdef PROBE_CAPTURE
    outNormal = vec4(N * 0.5 + 0.5, roughness);   // a probe's G-buffer (RGBA16F) keeps its own layout: probe_relight.comp
#else
    outNormal = gbufEncode(N, roughness, specWeight, indoorSurface);   // world normal (SSAO), roughness + room bit (SSR, rays), reflection weight
#endif
}
