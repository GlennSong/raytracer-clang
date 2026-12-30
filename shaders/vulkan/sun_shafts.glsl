#ifndef SUN_SHAFTS_GLSL
#define SUN_SHAFTS_GLSL
// THE SHAFTS OF LIGHT (ADR-0814): the sun's light in the mist, cut into beams by the clouds and the towers before it. Taken
// from the picture itself: each pixel looks along the line from it to the sun and adds up the bright sky it crosses, so
// every gap throws its beam. The walk through the air (clSunRays, ADR-0798) knows the clouds by their map only, too
// coarsely for a beam. One text for both renderers (Metal reads it through glsl_shared.metal).

// The bright sky between a pixel and the sun, in whites: smooth, so it may be worked out at a part of the picture's size.
// `sunUv` where the sun is in the picture (0..1, or a little outside it), `jitter` 0..1 how far along its step this pixel
// starts (neighbours apart, to hide the steps), `aspect` the picture's width over its height, `white` the light that shows white
vec3 sunShaftsGather(sampler2D scene, vec2 uv, vec2 sunUv, float jitter, float aspect, float white) {
    const int kTaps = 40;
    const float kOutside = 0.4;       // (gone when the sun is this far outside the picture: sun_shafts.h kShaftsOutside)
    const float kBright = 0.9;        // in whites: only what is brighter sends a beam
    const float kTapMost = 1.2;       // ...and none counts for more, or the sun's own disc would be all there is
    const float kAbout = 3.5;         // how close about the sun the light comes from (per picture height)
    const float kEven = 0.12;         // the glow all round the sun, held down so that the beams stand out of it
    const float kFade = 1.2;          // how a beam thins away from the sun (per picture height)
    const vec2 past = max(max(-sunUv, sunUv - 1.0), vec2(0.0));
    const float inside = 1.0 - smoothstep(0.0, kOutside, max(past.x, past.y));
    if (inside <= 0.0) return vec3(0.0);
    const vec2 stretch = vec2(aspect, 1.0), to = sunUv - uv;
    vec3 sum = vec3(0.0);
    for (int i = 0; i < kTaps; ++i) {
        const vec2 at = uv + to * ((float(i) + jitter) / float(kTaps));
        if (at.x < 0.0 || at.y < 0.0 || at.x > 1.0 || at.y > 1.0) break;   // (the line has left the picture for good)
        const vec3 c = textureLod(scene, at, 0.0).rgb / white;
        const float most = max(c.r, max(c.g, c.b));
        if (most > kBright) sum += c / most * (min(most - kBright, kTapMost) * exp(-kAbout * length((sunUv - at) * stretch)));
    }
    sum /= float(kTaps);
    const float all = max(sum.r, max(sum.g, sum.b));
    return sum * (2.5 * all / (all + kEven) * exp(-kFade * length(to * stretch)) * inside);
}

// What it adds to a pixel, in whites: `far` how far off what is drawn there is (m), `strength` the weather's
// (src/renderer/sun_shafts.h). Added after the local exposure (ADR-0812): the light is in the air, and a dark tower
// turned up must not turn up the beam before it
vec3 sunShaftsShown(vec3 gathered, float far, float strength) {
    const float kMost = 0.5;          // what a beam nears and never passes: the city stays readable
    const float kAir = 500.0;         // m of air before a thing for most of a beam to stand in front of it
    const vec3 beam = gathered * (strength * (1.0 - exp(-far / kAir)));
    return beam / (1.0 + max(beam.r, max(beam.g, beam.b)) / kMost);
}
#endif
