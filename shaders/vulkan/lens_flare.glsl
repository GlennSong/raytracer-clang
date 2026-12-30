#ifndef LENS_FLARE_GLSL
#define LENS_FLARE_GLSL
// THE LENS FLARE (ADR-0799): what a camera's glass makes of the sun in the picture -- a veil and thin streaks about it,
// a string of pale discs through the picture's middle, a faint coloured ring -- lit by the sun AS THE PICTURE HAS IT:
// the bright picture (the bloom's) read where the sun is, so a tower's edge cuts it off, a thin cloud dims it and a low
// sun reddens it with no test of their own. One text for both renderers (Metal reads it through glsl_shared.metal).

// One disc: the lens's opening seen at `at`, `size` across (picture heights), six-sided, brighter toward its rim
float flareDisc(vec2 p, vec2 at, float size) {
    const vec2 d = abs(p - at) / size;
    const float edge = max(d.x * 0.866025 + d.y * 0.5, d.y);   // (1 on the hexagon's sides)
    return (1.0 - smoothstep(0.82, 1.0, edge)) * (0.45 + 0.55 * edge * edge);
}

// `sunUv` where the sun is in the picture (0..1), `aspect` its width over its height, `white` the light that shows white
vec3 lensFlare(sampler2D bright, vec2 uv, vec2 sunUv, float aspect, float white) {
    const float kEdge = 0.04;         // (how far inside the picture's edge it is whole from)
    const float kFull = 60.0;         // the sun, in whites, at which half of the flare is there: it cannot grow for ever
    const vec2 in01 = min(sunUv, 1.0 - sunUv);
    const float inside = smoothstep(0.0, kEdge, min(in01.x, in01.y));
    if (inside <= 0.0) return vec3(0.0);
    const vec2 wide = vec2(1.0 / aspect, 1.0);
    vec3 sun = textureLod(bright, sunUv, 0.0).rgb;
    for (int i = 0; i < 8; ++i) {   // (over a little more than its disc, so that an edge crosses it smoothly)
        const float a = float(i) * 0.785398;
        sun += textureLod(bright, sunUv + vec2(cos(a), sin(a)) * wide * 0.005, 0.0).rgb;
    }
    sun /= 9.0 * white;
    const float power = max(sun.r, max(sun.g, sun.b));
    if (power <= 1e-3) return vec3(0.0);
    const vec3 light = sun / power * (power / (power + kFull)) * inside * white;

    const vec2 stretch = vec2(aspect, 1.0);
    const vec2 p = (uv - 0.5) * stretch, s = (sunUv - 0.5) * stretch;   // (picture heights from its middle)
    const vec2 d = p - s;
    const float r = length(d), angle = atan(d.y, d.x);
    // the veil: light scattered inside the glass, over everything near the sun
    vec3 flare = vec3(0.10 * exp(-r * 5.0) + 0.015 * exp(-r * 1.5));
    // the streaks: twelve, from the opening's six straight edges, uneven as a real one's. Broad and soft, each with a
    // brighter line down its middle (Glenn, 2026-12-29: "the sunbeams could be wider"; as hairlines they looked drawn on)
    const float one = abs(cos(angle * 3.0 + 0.3)), two = abs(cos(angle * 3.0 + 1.75));
    const float ray = 0.7 * pow(one, 14.0) + 0.3 * pow(one, 70.0) + 0.5 * (0.7 * pow(two, 22.0) + 0.3 * pow(two, 110.0));
    flare += vec3(1.0, 0.96, 0.90) * (ray * 0.13 * exp(-r * 7.0) * smoothstep(0.0, 0.03, r));
    // the discs: reflections between the lenses, through the middle and out the other side, each its coating's colour
    flare += vec3(0.30, 0.60, 1.00) * (0.020 * flareDisc(p, s * 0.45, 0.035));
    flare += vec3(1.00, 0.65, 0.30) * (0.016 * flareDisc(p, s * -0.25, 0.060));
    flare += vec3(0.40, 1.00, 0.70) * (0.012 * flareDisc(p, s * -0.55, 0.030));
    flare += vec3(0.75, 0.50, 1.00) * (0.010 * flareDisc(p, s * -0.90, 0.110));
    flare += vec3(1.00, 0.80, 0.55) * (0.008 * flareDisc(p, s * -1.35, 0.180));
    // the ring about the sun, red outermost
    const vec3 ring = (vec3(r) - vec3(0.430, 0.420, 0.410)) / 0.012;
    flare += 0.006 * exp(-ring * ring);
    return light * flare;
}
#endif
