#ifndef RAYTRACER_RENDERER_CLOUD_MARCH_PARAMS_H
#define RAYTRACER_RENDERER_CLOUD_MARCH_PARAMS_H

// WHAT THE CLOUDS' PASSES ARE GIVEN: the march (shaders/vulkan/clouds_march.glsl, one text for Vulkan and Metal), its
// history, and the clouds' shadow on the ground (sky_common.glsl), filled in from the level's and the weather's
// VolumetricCloudParams. One copy for every backend: each says where its camera and its sun are, and nothing else.
// Header-only, so Objective-C++ (metal_renderer.mm) can include it as it is.

#include "renderer.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>

namespace engine {

// THE CLOUDS' SHADOW (ADR-0387), as sky_common.glsl's cloudShadowOn reads it: the weather map's square and the drift, and
// where the sun's line crosses each type; off without a map or the deck.
struct CloudShadowParams {
    float rect[4];       // xy the map's corner in the air, z 1/extent, w how much of the sun a cloud's heart takes (0: off)
    float drift[4];      // xy the drift, z the deck's middle height
    float typeBase[4];   // each type's base and middle height (middle < base: the type has no span)
    float typeMid[4];
};

// clouds.frag's CloudUniforms and shader_types.h's: every member is four floats wide, so this plain layout is the
// layout both shading languages give it.
struct CloudMarchParams {
    float invViewProjection[16];    // clip -> the offset from the camera
    float cameraPosition[4];        // w the camera's exposure, already in the picture
    float sunDirection[4];
    float sunColor[4];              // rgb, w intensity
    float skyAmbient[4];            // rgb ambient, w time
    float planetCenter[4];
    float layer[4];                 // x bottom, y top, z planetRadius, w domainMode
    float params[4];                // x coverage, y densityScale, z noiseScale, w wind
    float march[4];                 // x viewSteps, y lightSteps, z phaseG, w farDistance
    float detail[4];                // x detailStrength, y 1: the far clouds from the dome (ADR-0815; Metal), z 1: reproject by cloud
                                    // depth, w 1: no cloud types
    float prevViewProjection[16];   // the offset from this camera -> last frame's clip (the history's reprojection)
    float frame[4];                 // x dither offset in [0,1), y history weight (0: reset), z wisps, w unused
    // THE CLOUD TYPES (ADR-0336): each type's height profile, and its density, erosion and anvil; the live type range
    float typeProfile[4][4];
    float typeParams[4][4];         // x density, y erosion, z anvil, w unused
    float typeRange[4];             // x lo, y hi along the type axis (0 stratus .. 1 cumulonimbus), zw unused
    float wind[4];                  // xy the clouds' drift so far (x, z m: ADR-0337), zw unused
    // THE WEATHER MAP (ADR-0386): each type's heights, the map's square in the air, the shape noise's scale
    float typeHeights[4][4];        // x base, y top (m; top <= base: the deck's span)
    float mapRect[4];               // x originX, y originZ, z 1 / extent, w 1: the map places the clouds
    float shape[4];                 // x the shape noise's frequency against noiseScale, yz the cirrus's sweep
    float high[4];                  // THE HIGH CLOUDS' cover (ADR-0797): x cirrus, y veil, z ripples, w unused
    float flash[4];                 // a lightning flash in the cloud (ADR-0635): xyz where, w its light, pre-exposed
    // THE SUN'S RAYS (ADR-0798; clouds_march.glsl clSunRays): the sunlight in the air that a cloud or a building keeps off
    float raySun[4];                // rgb the sun's light at the ground, pre-exposed, w how far the air is walked (m; 0: off)
    float rayDir[4];                // xyz toward the sun, w the haze's forwardness (Mie g)
    float rayAir[4];                // rgb Rayleigh scattering /m at the ground, w its scale height
    float rayHaze[4];               // x Mie scattering, y extinction /m at the ground, z its scale height, w the ground's height
    CloudShadowParams over;         // the clouds between a place and the sun
    float sunMaps[4][16];           // the sun's shadow maps, each its view and projection
    float sunMapCount[4];           // x how many, y the share of the sun still a sharp beam
};
static_assert(sizeof(CloudMarchParams) % 16 == 0, "every member four floats wide");

// The weather map's square in the air (setCloudMap), as the shaders read it: corner x and z, 1 / extent, 1 when it is on
struct CloudMapRect {
    float v[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    bool on() const { return v[3] > 0.5f; }
};
inline CloudMapRect cloudMapRect(bool on, double originX, double originZ, float extent) {
    CloudMapRect r;
    r.v[0] = static_cast<float>(originX);
    r.v[1] = static_cast<float>(originZ);
    r.v[2] = on ? 1.0f / extent : 0.0f;
    r.v[3] = on ? 1.0f : 0.0f;
    return r;
}

// One view's frame, as its backend has it.
struct CloudView {
    // The view and projection ABOUT THE CAMERA (ADR-0335): the offset from the camera -> clip, in the backend's own clip
    // space, in double. In float the shaders subtracted kilometre-scale positions, and with a still camera every
    // pixel's history read landed a fraction of a texel off its own, a little differently in bands across the screen:
    // resampled frame after frame, that drew thin wavy lines across every close cloud (Glenn, 2026-11-05: "horizontal
    // striping going through each cloud"; without the reprojection they more than halved).
    Mat4 clipFromOffset;
    Vec3 eye;
    Vec3 sunDirection;              // toward the light on the clouds, its colour and its strength...
    Vec3 sunColor;
    double sunIntensity = 1.0;
    const PhysicalSkyFrame* physicalSky = nullptr;   // ...unless the physical sky is on: then its own for the clouds
    Vec3 skyLight;                  // the sky's colour round them (its zenith and horizon together, halved)
    float preExposure = 1.0f;       // the exposure already in the picture (ADR-0366)
    float time = 0.0f;              // the wind's clock (s)
    const float* flash = nullptr;   // Renderer::lightningFlash
    CloudMapRect map;
    // THE SUN'S RAYS (ADR-0798): its shadow maps (world -> clip, column by column), none without shadows
    const float* sunMaps[4] = {};
    int sunMapCount = 0;
    int stepsOverride = 0;          // Renderer::cloudStepsOverride (0: the level's)
    // Off where last frame's clouds cannot be blended in (a headset's two eyes, which would read each other's): then the
    // march's offsets hold still as well, since nothing would average their changes away.
    bool keepHistory = true;
    bool dome = false;              // the far clouds are read from the dome (ADR-0815)
    bool domeShown = false;         // ...and painted red, to see which they are
};

// What one view's clouds remember from frame to frame. Clear `valid` when their pictures are new or the scene was cut.
struct CloudHistory {
    Mat4 clipFromOffset;
    Vec3 eye;
    bool valid = false;
    uint64_t frames = 0;
    double driftX = 0.0, driftZ = 0.0;   // the clouds' drift then (VolumetricCloudParams)
};

// WHICH RAYS ARE MARCHED THIS FRAME (ADR-0816): one pixel of each block, a different one each frame, so that every pixel
// is marched once in `every` frames (1, 2 or 4; 3 counts as 2). With 2, every other row takes the other one: a chequerboard.
struct CloudTurn {
    uint32_t block[2] = {1, 1};
    uint32_t pixel[2] = {0, 0};
};
inline CloudTurn cloudTurn(int every, uint64_t frame) {
    CloudTurn t;
    if (every >= 4) {
        constexpr uint32_t kOrder[4][2] = {{0, 0}, {1, 1}, {1, 0}, {0, 1}};   // (corner to corner: never a row at a time)
        t.block[0] = t.block[1] = 2;
        for (int k = 0; k < 2; ++k) t.pixel[k] = kOrder[frame % 4][k];
    } else if (every >= 2) {
        t.block[0] = 2;
        t.pixel[0] = static_cast<uint32_t>(frame % 2);
    }
    return t;
}

namespace cloud_params_detail {
inline void set(float (&d)[4], const Vec3& v, double w) {
    d[0] = static_cast<float>(v.x); d[1] = static_cast<float>(v.y); d[2] = static_cast<float>(v.z);
    d[3] = static_cast<float>(w);
}
inline void columns(float (&d)[16], const Mat4& m) {   // (column by column, as both shading languages store it)
    for (int c = 0; c < 4; ++c)
        for (int r = 0; r < 4; ++r) d[c * 4 + r] = static_cast<float>(m.m[r][c]);
}
inline bool envOff(const char* name) {
    const char* e = std::getenv(name);
    return e && e[0] == '0';
}
}  // namespace cloud_params_detail

inline CloudShadowParams cloudShadowParams(const VolumetricCloudParams& cp, const CloudMapRect& map, bool cloudsOn) {
    static const bool kNoCloudShadow = cloud_params_detail::envOff("RT_CLOUD_SHADOW");   // (RT_CLOUD_SHADOW=0: the A/B)
    CloudShadowParams s{};
    std::memcpy(s.rect, map.v, sizeof(s.rect));
    s.rect[3] = map.on() && cloudsOn && !kNoCloudShadow ? cp.shadow : 0.0f;
    s.drift[0] = static_cast<float>(cp.driftX);
    s.drift[1] = static_cast<float>(cp.driftZ);
    s.drift[2] = 0.5f * (cp.bottom + cp.top);
    // (every type the book gives a span: the simulation's cells reach a little past the weather's range)
    for (std::size_t k = 0; k < 4; ++k) {
        const VolumetricCloudParams::CloudType& t = cp.types[k];
        s.typeBase[k] = t.base;
        s.typeMid[k] = t.top > t.base ? 0.5f * (t.base + t.top) : t.base - 1.0f;
    }
    return s;
}

// This frame's march, and `history` rolled on to be the next frame's.
inline CloudMarchParams cloudMarchParams(const VolumetricCloudParams& cp, const CloudView& view, CloudHistory& history) {
    using namespace cloud_params_detail;
    CloudMarchParams cu{};
    columns(cu.invViewProjection, view.clipFromOffset.inverse());
    set(cu.cameraPosition, view.eye, view.preExposure);
    if (view.physicalSky) {   // (the deck's own sun, from its height -- ADR-0369)
        const Vec3 c = view.physicalSky->cloudLightColor;
        const double peak = std::max(c.x, std::max(c.y, c.z));
        set(cu.sunDirection, normalize(view.physicalSky->cloudLightDir), 0.0);
        set(cu.sunColor, peak > 0 ? c * (1.0 / peak) : Vec3(0, 0, 0), peak * view.preExposure);
    } else {
        set(cu.sunDirection, view.sunDirection, 0.0);
        set(cu.sunColor, view.sunColor, view.sunIntensity * view.preExposure);
    }
    set(cu.skyAmbient, view.skyLight * static_cast<double>(cp.ambient * view.preExposure), view.time);
    if (view.flash) {
        std::memcpy(cu.flash, view.flash, sizeof(cu.flash));
        cu.flash[3] *= view.preExposure;   // (ADR-0635: 0 between strikes)
    }
    cu.layer[0] = cp.bottom;
    cu.layer[1] = cp.top;    // z planetRadius, w domainMode stay 0 (SLAB)
    cu.params[0] = cp.coverage;
    cu.params[1] = cp.density;
    cu.params[2] = cp.noiseScale;
    cu.params[3] = cp.wind;
    cu.march[0] = static_cast<float>(std::max(view.stepsOverride > 0 ? view.stepsOverride : cp.steps, 2));
    cu.march[1] = static_cast<float>(std::max(cp.lightSteps, 1));
    cu.march[2] = cp.phaseG;
    cu.march[3] = cp.farDistance;
    for (std::size_t k = 0; k < 4; ++k) {   // the cloud types (ADR-0336), each at its own heights (ADR-0386)
        const VolumetricCloudParams::CloudType& t = cp.types[k];
        std::memcpy(cu.typeProfile[k], t.profile, sizeof(t.profile));
        cu.typeParams[k][0] = t.density;
        cu.typeParams[k][1] = t.erosion;
        cu.typeParams[k][2] = t.anvil;
        cu.typeHeights[k][0] = t.base;
        cu.typeHeights[k][1] = t.top;
    }
    cu.typeRange[0] = cp.typeLo;
    cu.typeRange[1] = cp.typeHi;
    cu.wind[0] = static_cast<float>(cp.driftX);   // (CloudMapSystem's, ADR-0386)
    cu.wind[1] = static_cast<float>(cp.driftZ);
    std::memcpy(cu.mapRect, view.map.v, sizeof(cu.mapRect));
    cu.shape[0] = cp.shapeScale;
    cu.shape[1] = cp.cirrusSweepX;
    cu.shape[2] = cp.cirrusSweepZ;

    cu.detail[0] = cp.detailStrength;
    cu.detail[1] = view.dome ? (view.domeShown ? 2.0f : 1.0f) : 0.0f;
    // the history reprojects by each pixel's cloud depth (ADR-0334); RT_CLOUD_DEPTH=0 by the deck's middle height, as
    // before (the A/B: clouds slid flying near or over the deck)
    static const bool kCloudDepth = !envOff("RT_CLOUD_DEPTH");
    cu.detail[2] = kCloudDepth ? 1.0f : 0.0f;
    // RT_CLOUD_TYPES=0: the base volume's slice and one profile, as before (the A/B)
    static const bool kNoTypes = envOff("RT_CLOUD_TYPES");
    cu.detail[3] = kNoTypes ? 1.0f : 0.0f;

    // THE HISTORY'S INPUTS: last frame's camera, and how much of the history to keep -- none on the first frame after new
    // pictures or a jump (a teleport, a cut: over 50 m in a frame); RT_CLOUD_HISTORY=0 turns it off (the A/B), any
    // other number sets the weight (0.95: about twenty frames' memory)
    static const float kHistory = [] {
        const char* e = std::getenv("RT_CLOUD_HISTORY");
        return e ? std::clamp(static_cast<float>(std::atof(e)), 0.0f, 0.97f) : 0.95f;
    }();
    const Vec3 moved = history.valid ? view.eye - history.eye : Vec3(0, 0, 0);
    const bool jumped = moved.length() > 50.0;
    columns(cu.prevViewProjection, (history.valid ? history.clipFromOffset : view.clipFromOffset) *
                                       Mat4::translate(moved.x, moved.y, moved.z));
    const float weight = view.keepHistory ? kHistory : 0.0f;
    cu.frame[0] = weight > 0.0f ? static_cast<float>(std::fmod(static_cast<double>(history.frames) * 0.6180339887, 1.0)) : 0.0f;
    cu.frame[1] = history.valid && !jumped ? weight : 0.0f;
    // the wisps (ADR-0384) and the high clouds; RT_CLOUD_WISPS=0 the old solid clouds, no high ones (the A/B)
    static const bool kNoWisps = envOff("RT_CLOUD_WISPS");
    cu.frame[2] = kNoWisps ? 0.0f : std::max(0.0f, cp.wisps);
    const float kinds[3] = {cp.cirrus, cp.veil, cp.ripples};
    for (int k = 0; k < 3; ++k) cu.high[k] = kNoWisps ? 0.0f : std::clamp(kinds[k], 0.0f, 1.0f);
    // THE SUN'S RAYS, in the physical sky's own air (the haze volume lights it all as if nothing stood in the way); gone
    // as the sun sets, its light then skimming a ground that is not flat. RT_SUN_RAYS=0: none (the A/B)
    static const bool kNoRays = envOff("RT_SUN_RAYS");
    if (view.physicalSky && !kNoRays && view.sunDirection.y > 0.0) {
        constexpr float kReach = 15000.0f;
        constexpr double kLowSun = 0.05;   // the sine of the height it is whole from
        const PhysicalSkyFrame& f = *view.physicalSky;
        set(cu.raySun, f.lightGround, kReach);
        const double strength = view.preExposure * std::min(1.0, view.sunDirection.y / kLowSun);
        for (int k = 0; k < 3; ++k) cu.raySun[k] *= static_cast<float>(strength);
        set(cu.rayDir, view.sunDirection, f.mieG);
        set(cu.rayAir, f.rayleigh, f.rayleighHeight);
        cu.rayHaze[0] = f.mieScatter;
        cu.rayHaze[1] = f.mieExtinction;
        cu.rayHaze[2] = f.mieHeight;
        cu.rayHaze[3] = static_cast<float>(view.eye.y) - f.cameraHeight;
        cu.over = cloudShadowParams(cp, view.map, true);
        for (int c = 0; c < view.sunMapCount; ++c) std::memcpy(cu.sunMaps[c], view.sunMaps[c], sizeof(cu.sunMaps[c]));
        cu.sunMapCount[0] = static_cast<float>(view.sunMapCount);
        cu.sunMapCount[1] = f.lightSharp;
    }
    history.clipFromOffset = view.clipFromOffset;
    history.eye = view.eye;
    history.driftX = cp.driftX;
    history.driftZ = cp.driftZ;
    history.valid = true;
    ++history.frames;
    return cu;
}

}  // namespace engine

#endif  // RAYTRACER_RENDERER_CLOUD_MARCH_PARAMS_H
