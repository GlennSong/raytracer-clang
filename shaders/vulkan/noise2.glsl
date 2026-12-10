// THE VALUE NOISE (ADR-0619; moved whole from terrain_albedo.glsl): a hash, 2D value noise and four octaves of it.
// Shared text, like sea_waves.glsl: the GPU's shaders include it (terrain_albedo.glsl), and the CPU includes the same
// file through a few C++ stand-ins for GLSL (engine/glsl_shared.h) -- so a test or a system on the CPU reads exactly
// the noise the GPU drew with (the sea's whitecaps: sea_caps.glsl). Written in the subset the two languages share:
// float, uint, floor, floatBitsToUint, + - * >> ^, float(uint); no swizzles, no out parameters.
#ifndef SHARED_INLINE
#define SHARED_INLINE
#endif

SHARED_INLINE float hash21(float a, float b) {
    uint h = floatBitsToUint(a) * 0x85EBCA6Bu ^ floatBitsToUint(b) * 0xC2B2AE35u;
    h = (h ^ (h >> 13)) * 0x27D4EB2Du;
    h ^= h >> 15;
    return float(h >> 8) * (1.0 / 16777216.0);
}
SHARED_INLINE float vnoise2(float x, float y) {
    float xi = floor(x), yi = floor(y), xf = x - xi, yf = y - yi;
    float a = hash21(xi, yi), b = hash21(xi + 1.0, yi);
    float c = hash21(xi, yi + 1.0), d = hash21(xi + 1.0, yi + 1.0);
    float ux = xf * xf * (3.0 - 2.0 * xf), uy = yf * yf * (3.0 - 2.0 * yf);
    return a * (1.0 - ux) * (1.0 - uy) + b * ux * (1.0 - uy) +
           c * (1.0 - ux) * uy + d * ux * uy;
}
SHARED_INLINE float fbm2(float x, float y) {
    float v = 0.0, amp = 0.5, f = 1.0;
    for (int i = 0; i < 4; ++i) { v += amp * vnoise2(x * f, y * f); f *= 2.0; amp *= 0.5; }
    return v;
}
