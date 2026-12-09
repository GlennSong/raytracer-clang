// LAMP SHADOWS (ADR-0667), the parts shared by lamp_shadow.comp (which picks and traces), mesh.frag (which applies) and
// the CPU's tests (through engine/glsl_shared.h): a lamp's falloff, how strongly a lamp lights a point (the pick's
// ranking), and the mask's slots. Written in the subset GLSL and C++ share: floats, uints, min, max, clamp, floor; no
// vectors, no swizzles, no out parameters, no arrays.
#ifndef SHARED_INLINE
#define SHARED_INLINE
#endif

// A LAMP'S FALLOFF (ADR-0017): inverse-square from no nearer than `minDist`, windowed smoothly to nothing at `range` --
// lighting_common.glsl's distanceAttenuation, which every lamp's light goes through
SHARED_INLINE float lampFalloff(float dist, float range, float minDist) {
    const float ratio2 = (dist * dist) / max(range * range, 1e-4);
    const float window = clamp(1.0 - ratio2 * ratio2, 0.0, 1.0);
    const float d = max(dist, minDist);
    return window * window / max(d * d, 1e-4);
}

// HOW STRONGLY A LAMP LIGHTS A POINT, for the pick only: its brightness (intensity times its colour's luminance), its
// falloff, the surface's cosine toward it, and `gate` (0..1: a spot's cone, a room light's box). The diffuse part of
// shadeLight; the lamps a pixel traces are its strongest few by this.
SHARED_INLINE float lampWeight(float brightness, float range, float dist, float cosSurface, float gate) {
    return brightness * lampFalloff(dist, range, 0.0) * max(cosSurface, 0.0) * gate;
}

// THE MASK'S SLOTS: per pixel two 32-bit words, each two 16-bit slots -- a lamp's index in the clustered lights (low 12
// bits; kClusterMaxLights is 4096) and how much of it the ray let through, in fifteenths (high 4 bits). An empty slot is
// 0xFFFF: lamp 4095 fully lit, which changes nothing. `dither` (0..1, a fresh one each frame) rounds the visibility up
// or down so that, averaged over frames, a fade comes out exact instead of in fifteenths' steps.
const uint LAMP_SLOT_EMPTY = 0xFFFFu;
SHARED_INLINE uint lampSlotPack(uint index, float vis, float dither) {
    const float q = clamp(floor(clamp(vis, 0.0, 1.0) * 15.0 + dither), 0.0, 15.0);
    return (index & 4095u) | (uint(q) << 12u);
}
SHARED_INLINE uint lampSlotIndex(uint slot) { return slot & 4095u; }
SHARED_INLINE float lampSlotVisibility(uint slot) { return float(slot >> 12u) / 15.0; }
// the visibility the slot at bit `shift` of `word` gives lamp `index`: its own, or 1 for another lamp's or an empty slot
SHARED_INLINE float lampSlotFor(uint word, uint shift, uint index) {
    const uint slot = (word >> shift) & 0xFFFFu;
    return lampSlotIndex(slot) == index ? lampSlotVisibility(slot) : 1.0;
}
// ...and lamp `index`'s visibility at a pixel whose mask words are `lo`, `hi`: 1 for a lamp the pixel did not trace (a
// lamp sits in one slot at most, so the product is its own slot's)
SHARED_INLINE float lampShadowLookup(uint lo, uint hi, uint index) {
    return lampSlotFor(lo, 0u, index) * lampSlotFor(lo, 16u, index) * lampSlotFor(hi, 0u, index) * lampSlotFor(hi, 16u, index);
}
