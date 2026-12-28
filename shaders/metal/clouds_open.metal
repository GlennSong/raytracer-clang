// THE CLOUDS' MARCH IN METAL is Vulkan's own text, shaders/vulkan/clouds_march.glsl, loaded between this file and
// clouds.metal. GLSL's functions reach the clouds' settings and pictures by name, as globals, which Metal has none of:
// so here they become the functions of a struct that holds those same names. This file opens the struct, clouds.metal's
// first line closes it (metal_renderer.mm loads the three in that order).
struct CloudMarch {
    constant CloudUniforms& u;
    sampler3D baseNoise;        // the billows and the finer noise that eats into them (cloud_noise.h)
    sampler3D detailNoise;
    TilingPicture highClouds;   // the high clouds' patterns (high_cloud_noise.h)
    TilingPicture weatherMap;   // where the clouds stand: the live map (ADR-0386), or the one baked with the noise
