// SHARED TEXT IN METAL: the few Vulkan shader files that are written in the words GLSL, C++ and Metal have in common
// are loaded as they are, straight after this file (metal_renderer.mm's list), so the sea Metal draws is the sea Vulkan
// draws and the sea the CPU's swimmer and spray read (engine/glsl_shared.h does the same for C++). What they need that
// Metal spells another way is here; their noise (vnoise2, fbm2) is common.metal's.
typedef float2 vec2;
typedef float3 vec3;
#define SHARED_INLINE
#define SEA_INLINE
