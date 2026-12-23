// SHARED TEXT IN METAL: the few Vulkan shader files that are written in the words GLSL, C++ and Metal have in common
// are loaded as they are, straight after this file (metal_renderer.mm's list), so the sea Metal draws is the sea Vulkan
// draws and the sea the CPU's swimmer and spray read (engine/glsl_shared.h does the same for C++), and the air is the
// same air. What they need that Metal spells another way is here; their noise (vnoise2, fbm2) is common.metal's.
typedef float2 vec2;
typedef float3 vec3;
#define SHARED_INLINE
#define SEA_INLINE
// A GLSL sampler2D is a texture and how to read it in one: here a smooth picture read between its texels, its edges held
// (the atmosphere's tables and the sky view, atmosphere_common.glsl).
struct sampler2D { texture2d<float> picture; };
inline float4 textureLod(sampler2D s, float2 uv, float lod) {
    constexpr sampler smooth(filter::linear, mip_filter::nearest, address::clamp_to_edge);
    return s.picture.sample(smooth, uv, level(lod));
}
