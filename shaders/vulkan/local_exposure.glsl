#ifndef LOCAL_EXPOSURE_GLSL
#define LOCAL_EXPOSURE_GLSL
#ifndef SHARED_INLINE
#define SHARED_INLINE
#endif
// LOCAL EXPOSURE (ADR-0812): one exposure for the whole picture leaves a street in shade nearly black under white clouds.
// Each pixel is turned up or down by how bright its SURROUNDINGS are: wide bright parts come down, wide dark parts
// up, and what a pixel differs from its surroundings by -- the detail -- is left alone. The surroundings come from a
// small grid of the picture with the brightness as its third side, so a tower's wall is averaged with walls and the sky
// behind it with sky: no glow along the edge between them. The rule is here, for every renderer
// and for the test on the CPU (engine/glsl_shared.h).
#define LOCAL_GRID_W 40
#define LOCAL_GRID_H 24
#define LOCAL_GRID_D 32
#define LOCAL_LOG2_MIN (-14.0)
#define LOCAL_LOG2_RANGE 22.0
#define LOCAL_MIDDLE (-2.474)      // log2 of mid grey, 0.18: what lies there is left as it is

// Where a brightness (log2, exposed) stands along the grid's third side, 0..1
SHARED_INLINE float localSlice(float log2L) { return clamp((log2L - LOCAL_LOG2_MIN) / LOCAL_LOG2_RANGE, 0.0, 1.0); }

// What a pixel is multiplied by, whose surroundings are `around` (log2, exposed). `amount`: x how much of the way bright
// surroundings are brought to the middle, y dark ones, z the most either may be moved (stops)
SHARED_INLINE float localGain(float around, vec3 amount) {
    const float off = around - LOCAL_MIDDLE;
    const float move = off > 0.0 ? off * amount.x : off * amount.y;
    return exp2(-amount.z * tanh(move / max(amount.z, 1e-3)));   // (easing to the most, no corner)
}
#endif
