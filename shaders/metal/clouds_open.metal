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
    depth2d_array<float> sunMapPicture;   // the sun's shadow maps

    // How much of the sun gets past the clouds to a place in the air, and past everything solid (1: outside the maps)
    float clPastClouds(float3 p) {
        return cloudShadowOn(sampler2D{weatherMap.picture}, u.overRect, u.overDrift, u.overBase, u.overMid, p, u.rayDir.xyz);
    }
    float clPastSolid(float3 p) {
        constexpr sampler compare(filter::linear, address::clamp_to_edge, compare_func::less_equal);
        for (int c = 0; c < int(u.sunMapCount.x); ++c) {   // (the finest map that holds it)
            const float4 clip = u.sunMaps[c] * float4(p, 1.0);
            const float3 at = float3(clip.xy / clip.w * float2(0.5, -0.5) + 0.5, clip.z / clip.w);   // (y down, as pictures are)
            if (all(at > 0.0) && all(at < 1.0)) return sunMapPicture.sample_compare(compare, at.xy, uint(c), at.z);
        }
        return 1.0;
    }
