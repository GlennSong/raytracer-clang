#version 450
#extension GL_GOOGLE_include_directive : require
// THE TEMPORAL RESOLVE (temporal anti-aliasing, ADR-0661). The frame was drawn with the camera shifted by a fraction of a
// pixel (the jitter, a different one each frame); this blends it into the HISTORY -- last frame's resolved image -- so
// each pixel becomes the average of the scene over its area across about ten frames: smooth edges, no shimmer.
//
// For each pixel:
//  1. The new colour, with the screen-space reflection mixed in as the composite would (so it is anti-aliased too).
//  2. Where its point was last frame: the MOTION the depth prepass wrote (ADR-0662: the camera's motion and the thing's
//     own -- a car, a walker, a swaying branch), read at the nearest of its 3x3 (so an edge follows the thing in front).
//     Where the prepass drew nothing (the sky, past its reach, grass) the depth there is turned back into last frame's
//     screen by the camera's motion alone (g.taaReproject: this frame's un-jittered clip to last frame's).
//  3. The history read there (a Catmull-Rom filter: a sharp resample, so moving does not blur it a little each frame).
//  4. The history clipped toward the box of colours the new frame shows round the pixel (the mean of its 3x3, plus and
//     minus 1.25 of their spread, in YCoCg: a luma and two colour-difference axes, where the box fits colours tightly):
//     stale history -- a thing that moved off, a light that changed -- cannot linger outside what the pixel now sees.
//  5. A tenth of the new, nine tenths of the clipped history. Colours are compressed (c / (1 + luma)) for steps 4 and 5,
//     so one blazing sample (a glint, a lamp) does not outweigh its neighbours and flicker.
// With the camera still, the motion is exactly zero (g.taaReproject is exactly the identity) and the history is read at
// its own texel: nothing drifts and no blur creeps in.
#include "globals_block.glsl"   // (the one globals block: never a copy)

layout(set = 1, binding = 0) uniform sampler2D hdrTex;       // this frame, jittered
layout(set = 1, binding = 1) uniform sampler2D historyTex;   // last frame's result
layout(set = 1, binding = 2) uniform sampler2D depthTex;     // reverse-Z: 0 = sky
layout(set = 1, binding = 3) uniform sampler2D ssrTex;       // half size: rgb the reflection, a its weight
layout(set = 1, binding = 4) uniform sampler2D motionTex;    // uv this frame less last frame (ADR-0662); x > 1000: none

layout(push_constant) uniform Push {
    vec4 p;   // x the new frame's weight, y 1: the history is valid, z 1: mix the SSR in, w the history's rescale
} pc;

layout(location = 0) in vec2 inUV;
layout(location = 0) out vec4 outColor;

const vec3 kLuma = vec3(0.2126, 0.7152, 0.0722);

vec3 toYCoCg(vec3 c) {
    return vec3(dot(c, vec3(0.25, 0.5, 0.25)), dot(c, vec3(0.5, 0.0, -0.5)), dot(c, vec3(-0.25, 0.5, -0.25)));
}
vec3 fromYCoCg(vec3 c) {
    return vec3(c.x + c.y - c.z, c.x + c.z, c.x - c.y - c.z);
}
// compress a colour by its brightness (and back): a firefly counts as about one, not a thousand
vec3 compress(vec3 c) { return c / (1.0 + dot(c, kLuma)); }
vec3 expand(vec3 c) { return c / max(1.0 - dot(c, kLuma), 1e-4); }

ivec2 gSize;

vec3 fetchNew(ivec2 q) {
    q = clamp(q, ivec2(0), gSize - 1);
    vec3 c = texelFetch(hdrTex, q, 0).rgb;
    if (pc.p.z > 0.5) {
        vec4 s = texture(ssrTex, (vec2(q) + 0.5) / vec2(gSize));
        c = mix(c, s.rgb, clamp(s.a, 0.0, 1.0));
    }
    return c;
}

// The history by a Catmull-Rom spline through 4x4 texels, folded into five bilinear reads (the corners dropped: their
// weight is tiny). At a texel's centre it is exactly that texel.
vec3 historyCatmullRom(vec2 uv) {
    vec2 size = vec2(gSize);
    vec2 pos = uv * size;
    vec2 c1 = floor(pos - 0.5) + 0.5;
    vec2 f = pos - c1;
    vec2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f));
    vec2 w1 = 1.0 + f * f * (-2.5 + 1.5 * f);
    vec2 w2 = f * (0.5 + f * (2.0 - 1.5 * f));
    vec2 w3 = f * f * (-0.5 + 0.5 * f);
    vec2 w12 = w1 + w2;
    vec2 off12 = w2 / max(w12, 1e-6);
    vec2 t0 = (c1 - 1.0) / size;
    vec2 t3 = (c1 + 2.0) / size;
    vec2 t12 = (c1 + off12) / size;
    vec3 r = texture(historyTex, vec2(t12.x, t0.y)).rgb * (w12.x * w0.y) +
             texture(historyTex, vec2(t0.x, t12.y)).rgb * (w0.x * w12.y) +
             texture(historyTex, vec2(t12.x, t12.y)).rgb * (w12.x * w12.y) +
             texture(historyTex, vec2(t3.x, t12.y)).rgb * (w3.x * w12.y) +
             texture(historyTex, vec2(t12.x, t3.y)).rgb * (w12.x * w3.y);
    float wsum = w12.x * w0.y + w0.x * w12.y + w12.x * w12.y + w3.x * w12.y + w12.x * w3.y;
    return max(r / max(wsum, 1e-6), vec3(0.0));   // (the spline's negative lobes can undershoot)
}

// Pull `h` toward the box's centre until it lies inside the box (clip, not clamp: the hue is kept)
vec3 clipToBox(vec3 h, vec3 lo, vec3 hi) {
    vec3 centre = 0.5 * (hi + lo);
    vec3 half_ = 0.5 * (hi - lo) + 1e-5;
    vec3 v = h - centre;
    vec3 a = abs(v / half_);
    float m = max(a.x, max(a.y, a.z));
    return m > 1.0 ? centre + v / m : h;
}

void main() {
    gSize = textureSize(hdrTex, 0);
    ivec2 p = ivec2(gl_FragCoord.xy);
    // DEBUG VIEW 19, THE MOTION (ADR-0662): red right/left and green down/up by how far the pixel moved (8 px: full),
    // in place of the frame; blue where the prepass drew nothing (the camera's motion alone is used there)
    if (g.counts.w == 19) {
        const vec2 mo = texelFetch(motionTex, p, 0).rg;
        outColor = mo.x > 1000.0 ? vec4(0.0, 0.0, 0.15, 1.0)
                                 : vec4(clamp(abs(mo * vec2(gSize)) / 8.0, 0.0, 1.0), mo.x < 0.0 || mo.y < 0.0 ? 0.3 : 0.0, 1.0);
        return;
    }
    vec3 centre = fetchNew(p);
    float alpha = texelFetch(hdrTex, p, 0).a;
    if (pc.p.y < 0.5) { outColor = vec4(centre, alpha); return; }   // no history: the frame as it is

    // the neighbourhood's box (compressed, YCoCg), and the nearest depth round the pixel (reverse-Z: the largest)
    vec3 m1 = vec3(0.0), m2 = vec3(0.0);
    float nearest = -1.0;
    ivec2 nearestAt = p;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x) {
            ivec2 q = p + ivec2(x, y);
            vec3 c = toYCoCg(compress(x == 0 && y == 0 ? centre : fetchNew(q)));
            m1 += c;
            m2 += c * c;
            float d = texelFetch(depthTex, clamp(q, ivec2(0), gSize - 1), 0).r;
            if (d > nearest) { nearest = d; nearestAt = clamp(q, ivec2(0), gSize - 1); }
        }
    m1 /= 9.0;
    vec3 sigma = sqrt(max(m2 / 9.0 - m1 * m1, vec3(0.0)));
    const float kGamma = 1.25;
    vec3 lo = m1 - kGamma * sigma, hi = m1 + kGamma * sigma;

    // where it was: the motion the prepass wrote at the nearest texel; or, where it drew nothing, this pixel's
    // un-jittered device position and the nearest depth, into last frame's clip
    vec2 uv = (vec2(p) + 0.5) / vec2(gSize);
    const vec2 motion = texelFetch(motionTex, nearestAt, 0).rg;
    vec2 prevUv;
    bool behind = false;
    if (motion.x < 1000.0) {
        prevUv = uv - motion;
    } else {
        vec2 ndc = uv * 2.0 - 1.0 - g.taaJitter.xy;
        vec4 prevClip = g.taaReproject * vec4(ndc, nearest, 1.0);
        vec2 prevNdc = prevClip.xy / prevClip.w;
        prevUv = uv - (ndc - prevNdc) * 0.5;
        behind = prevClip.w <= 0.0;
    }
    if (behind || any(lessThan(prevUv, vec2(0.0))) || any(greaterThan(prevUv, vec2(1.0)))) {
        outColor = vec4(centre, alpha);   // (it was off the screen: nothing to remember)
        return;
    }
    vec3 hist = historyCatmullRom(prevUv) * pc.p.w;
    hist = fromYCoCg(clipToBox(toYCoCg(compress(hist)), lo, hi));
    vec3 result = expand(mix(hist, compress(centre), pc.p.x));
    if (any(isnan(result)) || any(isinf(result))) result = centre;
    outColor = vec4(result, alpha);
}
