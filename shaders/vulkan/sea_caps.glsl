// THE SEA'S WHITECAPS AND ITS WAVE TRAINS' PHASES (ADR-0621; shared text since ADR-0619): moved whole from mesh.frag's
// seaTrain and surfWater, so the GPU draws the whitecaps from this text and the CPU reads the very same crests -- the
// spray thrown off a breaking cap (SeaSpraySystem) rises where a cap is drawn breaking, with no second copy of the
// crest logic. The CPU includes it through engine/glsl_shared.h (and noise2.glsl before it), and Metal loads
// this same file (shaders/metal/glsl_shared.metal). Written in the subset the three languages share: floats, ints,
// vec2/vec3 construction, dot, sin, cos, exp, floor, fract, min, max, clamp, smoothstep, the ternary; no swizzles but
// .x .y .z, no out parameters, no arrays.
#ifndef SHARED_INLINE
#define SHARED_INLINE
#endif

// The sea's four wave trains (the normals' four; surfaceReliefWater), as authored about the first's heading: x, y the
// heading, z the wavelength (m). Their slope amplitudes are mesh.frag's kSeaTrainAmp (the normals' only).
SHARED_INLINE vec3 seaTrainDirLen(int i) {
    return i == 0 ? vec3(0.980, 0.199, 58.0) : i == 1 ? vec3(0.845, 0.535, 47.0) : i == 2 ? vec3(0.827, -0.562, 21.0)
                                                                                         : vec3(0.399, 0.917, 8.5);
}
SHARED_INLINE float seaTrainSpeed(int i) { return i == 0 ? 6.5 : i == 1 ? 5.8 : i == 2 ? 3.8 : 2.1; }
// train i's heading, turned to the island's wind `wd` (unit)
SHARED_INLINE vec2 seaTrainDir(int i, vec2 wd) {
    const vec3 dl = seaTrainDirLen(i);
    const float c = wd.x * 0.980 + wd.y * 0.199, s = 0.980 * wd.y - 0.199 * wd.x;   // cos, sin of the turn from it
    return vec2(dl.x * c - dl.y * s, dl.x * s + dl.y * c);
}
// slow amplitude patches: wave GROUPS, not an infinite even train (0.45..1)
SHARED_INLINE float seaTrainGroup(int i, vec2 p) {
    return 0.45 + 0.55 * vnoise2(p.x * 0.013 + float(i) * 7.31, p.y * 0.013 - float(i) * 3.17);
}
// train i's phase at p at time t, with its low-frequency phase warp (the crest lines bent, so no train reads as a ruled
// grating to the horizon)
SHARED_INLINE float seaTrainPhase(int i, vec2 p, float t, vec2 wd) {
    const vec2 d = seaTrainDir(i, wd);
    const float k = 6.2831853 / seaTrainDirLen(i).z;
    const float warpF = 0.008 + 0.014 * float(i);
    const float warp = (2.8 + 1.6 * float(i)) * vnoise2(p.x * warpF - float(i) * 5.7, p.y * warpF + float(i) * 2.9);
    return dot(p, d) * k - t * seaTrainSpeed(i) * k + warp;
}

// WHITECAPS THAT LIVE (ADR-0621): they break on the crests of the two long wave trains -- most on the big crests of a
// wave group -- and the foam each leaves behind spreads and thins until the next crest comes: `age`, the share of a
// wave period since this point's last crest. Their shape is noise stretched downwind and carried with the water, so
// they come out ragged and streaky, never round; how much of a crest breaks grows with the wind `windMs` (none below
// 2.5 m/s, ADR-0337's few at a moderate breeze, many in a gale) over a developed sea (`dev`, 0..1). Returns how white
// the water is at p (0..1), before the depth's and the distance's fades (the caller's). `t`: the wave clock (wind1.w).
SHARED_INLINE float seaWhitecap(vec2 p, float t, vec2 wd, float windMs, float dev) {
    const float capWind = clamp((windMs - 2.5) / 3.5, 0.0, 2.5) * smoothstep(0.15, 0.6, dev);
    if (capWind <= 0.0) return 0.0;
    const float a = dot(p, wd) - t * 1.2, x = dot(p, vec2(-wd.y, wd.x));
    // (warped, and sheared against the wind's frame, so no row of the noise's lattice lines up)
    const float wa = a + 6.0 * (vnoise2(a * 0.02 + 3.0, x * 0.05) - 0.5), wx = x + 4.0 * (vnoise2(a * 0.03, x * 0.03 + 7.0) - 0.5);
    const float rag = fbm2(wa * 0.06 + wx * 0.017, wx * 0.13 - wa * 0.011);
    const float fine = vnoise2(wa * 0.35 + wx * 0.11, wx * 0.5 - wa * 0.07);
    float capF = 0.0;
    for (int i = 0; i < 2; ++i) {
        const float ph = seaTrainPhase(i, p, t, wd);
        const float grp = seaTrainGroup(i, p);
        const float age = fract((1.5707963 - ph) / 6.2831853);   // (the phase falls with time: crests pass)
        // the foam rises just before the crest and thins behind it; `spread` 0 at the crest from either side, so
        // nothing jumps where the cycle wraps
        const float fall = 1.0 - smoothstep(0.80, 1.0, age);
        const float life = max(exp(-3.5 * age) * fall, smoothstep(0.88, 1.0, age));
        const float spread = age * fall;
        const float thr = 0.74 - 0.12 * capWind * grp + 0.22 * spread;   // breaks easier in a gale and a big group
        const float lace = smoothstep(thr, thr + 0.22 + 0.1 * spread, rag + 0.18 * (grp - 0.7) + 0.12 * (fine - 0.5));
        capF = max(capF, lace * life);
    }
    return capF;
}
