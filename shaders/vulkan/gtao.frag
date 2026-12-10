#version 450
#extension GL_GOOGLE_include_directive : require
#include "gbuffer.glsl"
// AMBIENT OCCLUSION, GROUND-TRUTH STYLE (GTAO: Jimenez, Wu, Pesce, Jarabo, "Practical Realtime Strategies for Accurate
// Indirect Occlusion", 2016; ADR-0651). How much of the sky a surface point can see, from the depth prepass's depth and
// normals, before the lighting -- mesh.frag applies it to the indirect light only.
//
// For a few directions round the pixel (the slices), each a plane through the eye ray: walk the depth image out on both
// sides and keep the highest point seen on each (the horizon), then integrate, in that plane, how much of the
// half-circle between the two horizons the surface faces, weighted by the cosine a matte surface receives light by. The
// average over the slices is the visibility: 1 open sky, 0 nothing. Half resolution, few samples, a different turn per
// pixel; gtao_blur.frag smooths the speckle across depth edges (a temporal filter, when there is one, takes its place).
//
// A surface whose material carries a BAKED OCCLUSION MAP (prepassBaked) already has its own crevices darkened, so its
// own geometry does not darken it again here: a sample on the same object (prepassObject) is no horizon. Another object
// still is -- a crate's contact shadow on a baked floor stays.
//
// Out: r the visibility, g the view depth (m) it was found at -- so the blur and mesh.frag's upsample can tell a surface
// of another depth (a pane of glass in front of the wall, a thing too far for the prepass) and leave it unoccluded.

#include "globals_block.glsl"   // (the one globals block: never a copy)

layout(set = 1, binding = 0) uniform sampler2D depthTex;    // the prepass's, full resolution, reverse-Z
layout(set = 1, binding = 1) uniform sampler2D normalTex;   // the prepass's encoding (gbuffer.glsl prepassEncode)

layout(push_constant) uniform Push {
    mat4 invProjection;   // clip (Vulkan's, y down) to view space
    vec4 params;          // x radius (m), y intensity (share applied), z pixels per metre at 1 m depth (AO texels), w slices
    vec4 params2;         // x steps per side, y z the far fade (m), w 1: on
    vec4 params3;         // x this frame's turn of the pattern (0..63)
} pc;

layout(location = 0) in vec2 inUV;
layout(location = 0) out vec2 outAO;

const float PI = 3.14159265359;
const float HALF_PI = 1.57079632679;

vec3 viewPosAt(ivec2 texel, ivec2 size, float depth) {
    const vec2 uv = (vec2(texel) + 0.5) / vec2(size);
    const vec4 v = pc.invProjection * vec4(uv * 2.0 - 1.0, depth, 1.0);
    return v.xyz / v.w;
}

// interleaved gradient noise (Jimenez 2014): a fine, even dither per pixel
float ign(vec2 p) { return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715)))); }

void main() {
    const ivec2 full = textureSize(depthTex, 0);
    const ivec2 centre = clamp(ivec2(inUV * vec2(full)), ivec2(0), full - 1);
    const float depth = texelFetch(depthTex, centre, 0).r;
    if (depth <= 0.0 || pc.params2.w < 0.5) {   // the sky (reverse-Z far = 0), or the occlusion off
        outAO = vec2(1.0, 0.0);
        return;
    }
    const vec3 P = viewPosAt(centre, full, depth);
    const float viewDepth = -P.z;
    const float radius = pc.params.x;
    const float radiusPx = radius * pc.params.z / viewDepth;
    const float farFade = smoothstep(pc.params2.y, pc.params2.z, viewDepth);
    if (radiusPx < 1.0 || farFade >= 1.0) {   // the radius under a texel (or past the fade): nothing to find
        outAO = vec2(1.0, viewDepth);
        return;
    }
    const vec4 centreTag = texelFetch(normalTex, centre, 0);
    const vec3 N = normalize(mat3(g.view) * gbufNormal(centreTag));
    const bool baked = prepassBaked(centreTag);
    const float self = prepassObject(centreTag);
    const vec3 V = normalize(-P);

    const int slices = max(int(pc.params.w), 1);
    const int steps = max(int(pc.params2.x), 1);
    const float falloffRange = 0.615 * radius;
    const float falloffMul = -1.0 / falloffRange;
    const float falloffAdd = (radius - falloffRange) / falloffRange + 1.0;
    // the pattern's turn: per pixel, and moved on every frame (Jimenez's temporal step of the same noise, 5.588238 px a
    // frame), so a temporal filter's history -- none yet -- would see every turn; the blur smooths each frame's alone
    const vec2 frameShift = vec2(5.588238) * pc.params3.x;
    const float noiseSlice = ign(gl_FragCoord.xy + frameShift);
    // (the steps' noise from the same dither on the transposed pixel: a shift of the same one would only add a constant
    // to the slices' and turn both together)
    const float noiseStep = ign(gl_FragCoord.yx + frameShift);
    // (a sample nearer than ~1.3 texels reads the centre's own texel)
    const float minS = 1.3 / min(radiusPx, 256.0);

    float visibility = 0.0;
    for (int i = 0; i < slices; ++i) {
        const float phi = (float(i) + noiseSlice) * PI / float(slices);
        const vec2 dirPx = vec2(cos(phi), -sin(phi));                 // on screen (y down) ...
        const vec3 dir = vec3(dirPx.x, -dirPx.y, 0.0);                // ... and in view space (y up)
        const vec3 orthoDir = dir - dot(dir, V) * V;
        const vec3 axis = normalize(cross(orthoDir, V));
        const vec3 projN = N - axis * dot(N, axis);
        const float projLen = length(projN);
        if (projLen < 1e-4) continue;
        const float cosN = clamp(dot(projN, V) / projLen, 0.0, 1.0);
        const float n = sign(dot(orthoDir, projN)) * acos(cosN);
        const float low0 = cos(n + HALF_PI), low1 = cos(n - HALF_PI);
        float hc0 = low0, hc1 = low1;
        for (int j = 0; j < steps; ++j) {
            float s = (float(j) + noiseStep) / float(steps);
            s = s * s + minS;   // (denser near the centre, where the occluders that matter most are)
            const vec2 off = dirPx * (s * min(radiusPx, 256.0)) * 2.0;   // in full-resolution texels
            for (int side = 0; side < 2; ++side) {
                const ivec2 t = centre + ivec2(round(side == 0 ? off : -off));
                if (any(lessThan(t, ivec2(0))) || any(greaterThanEqual(t, full))) continue;
                const float sd = texelFetch(depthTex, t, 0).r;
                if (sd <= 0.0) continue;
                if (baked && abs(prepassObject(texelFetch(normalTex, t, 0)) - self) < 0.5 / 255.0) continue;
                const vec3 d = viewPosAt(t, full, sd) - P;
                const float dist = length(d);
                const float w = clamp(dist * falloffMul + falloffAdd, 0.0, 1.0);
                if (side == 0) hc0 = max(hc0, mix(low0, dot(d / dist, V), w));
                else hc1 = max(hc1, mix(low1, dot(d / dist, V), w));
            }
        }
        // the two horizons as angles from the eye ray, each kept within the half-circle the surface faces
        float h0 = -acos(clamp(hc1, -1.0, 1.0));
        float h1 = acos(clamp(hc0, -1.0, 1.0));
        h0 = n + clamp(h0 - n, -HALF_PI, HALF_PI);
        h1 = n + clamp(h1 - n, -HALF_PI, HALF_PI);
        const float sinN = sin(n);
        const float arc0 = (cosN + 2.0 * h0 * sinN - cos(2.0 * h0 - n)) * 0.25;
        const float arc1 = (cosN + 2.0 * h1 * sinN - cos(2.0 * h1 - n)) * 0.25;
        visibility += projLen * (arc0 + arc1);
    }
    visibility = clamp(visibility / float(slices), 0.0, 1.0);
    float ao = mix(1.0, visibility, pc.params.y);
    ao = mix(ao, 1.0, farFade);   // (ADR-0128: contact shadow means nothing past a few hundred metres)
    outAO = vec2(ao, viewDepth);
}
