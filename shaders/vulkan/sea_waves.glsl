// THE SEA'S HEIGHT (ADR-0632): ONE wave function, this text, run by the GPU (mesh.vert lifts the sea's rings by it)
// and by the CPU (engine/sea_waves.h includes this file through a few C++ stand-ins for GLSL's vec2/vec3), so a
// swimmer, a boat and the camera's "am I under the water" ride exactly the surface that is drawn. Metal loads this same
// file (shaders/metal/glsl_shared.metal), so it must stay in the words all three languages have.
// Written in the subset they share: floats, vec2/vec3 construction and + - *, dot, sin, cos, sqrt, pow,
// min, max, clamp. No swizzles but .x .y .z, no out parameters, no overloads the stand-ins lack.
//
// The waves: the three long trains of the sea's normals (surfaceReliefWater), as plain sines -- a height at a point,
// read straight off, no inverse of a horizontal (Gerstner) shift -- turned to the island's wind. At amp 1 they stand
// about a metre from trough to crest (the trains' heights 0.24, 0.18, 0.08 m). Returns (height above the still sea,
// d height / dx, d height / dz).

SEA_INLINE vec3 seaWaveTrain(vec2 p, float t, vec2 d, float lengthM, float speed, float height, float phase0) {
    const float k = 6.2831853 / lengthM;
    const float ph = k * dot(p, d) - k * speed * t + phase0;
    const float s = sin(ph), c = cos(ph);
    return vec3(height * s, height * k * c * d.x, height * k * c * d.y);
}

// A train's share on a grid of `stepM` metres (mesh.vert: a sea ring vertex's snap step): whole while the grid has four
// or more points a wave, none by two -- under two a wave aliases into a slow false swell that moves the wrong way and
// jumps at the ring edges, while the fragments' normals show the true one. 1 for stepM 0 (the CPU: the true sea)
SEA_INLINE float seaTrainOnGrid(float lengthM, float stepM) {
    const float x = clamp((stepM - 0.25 * lengthM) / (0.25 * lengthM), 0.0, 1.0);
    return 1.0 - x * x * (3.0 - 2.0 * x);
}

// ...the waves as a grid of `stepM` carries them (seaWaves below: stepM 0, every train whole)
SEA_INLINE vec3 seaWavesOnGrid(vec2 p, float t, vec2 wd, float amp, float stepM) {
    const vec2 a0 = vec2(0.980, 0.199);
    const vec2 r = vec2(wd.x * a0.x + wd.y * a0.y, a0.x * wd.y - a0.y * wd.x);
    const vec2 d0 = vec2(0.980 * r.x - 0.199 * r.y, 0.980 * r.y + 0.199 * r.x);
    const vec2 d1 = vec2(0.845 * r.x - 0.535 * r.y, 0.845 * r.y + 0.535 * r.x);
    const vec2 d2 = vec2(0.827 * r.x + 0.562 * r.y, 0.827 * r.y - 0.562 * r.x);
    vec3 h = seaWaveTrain(p, t, d0, 58.0, 6.5, 0.24 * amp * seaTrainOnGrid(58.0, stepM), 0.0);
    h = h + seaWaveTrain(p, t, d1, 47.0, 5.8, 0.18 * amp * seaTrainOnGrid(47.0, stepM), 1.7);
    h = h + seaWaveTrain(p, t, d2, 21.0, 3.8, 0.08 * amp * seaTrainOnGrid(21.0, stepM), 4.1);
    return h;
}

// `wd`: where the island's wind goes (unit); `t`: the sea's wave clock (s); `amp`: the heights' multiplier here
SEA_INLINE vec3 seaWaves(vec2 p, float t, vec2 wd, float amp) { return seaWavesOnGrid(p, t, wd, amp, 0.0); }

// The heights' multiplier at a point: the open sea's wave height there (`openHeight`, metres trough to crest: the sea
// state map's, from the wind and the fetch) carried into water `depth` metres deep -- SHOALING (Green's law: a wave's
// height grows as the depth to the -1/4 as it comes into shallow water, from 30 m in), then BREAKING (a wave cannot
// stand taller than 0.78 of the water under it: past that it has broken, and what is left is the surf's foam), and
// nothing on dry ground
SEA_INLINE float seaWaveAmp(float openHeight, float depth) {
    const float d = max(depth, 0.0);
    const float shoal = clamp(pow(30.0 / max(d, 0.5), 0.25), 1.0, 1.6);
    return min(openHeight * shoal, 0.78 * d);
}
