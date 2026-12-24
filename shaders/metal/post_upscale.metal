// WHAT METALFX IS GIVEN (Apple's temporal upscaler and anti-aliasing), worked out at the size the scene was drawn:
// - the motion: the prepass's (lighting_prepass.metal) where it drew, the camera's alone (taa_common.glsl) elsewhere --
//   it needs a value at every pixel;
// - the reactive mask (ADR-0663), how much a pixel should trust the new frame over the old ones: one minus the scene's
//   alpha (glass, water and particles, which carry no motion of their own) and the open sky (the clouds keep a history
//   of their own), each by its pull;
// - the colour, with the screen-space reflection mixed in, so the upscaler steadies that too; the composite then does not.
// Follows shaders/vulkan/fsr2_inputs.comp at cc84070.
kernel void upscaleInputs(
    texture2d<float, access::read> sceneColor [[texture(0)]],
    texture2d<float, access::read> depthTex [[texture(1)]],
    texture2d<float, access::read> motionTex [[texture(2)]],
    texture2d<float> ssrTex [[texture(3)]],
    texture2d<float, access::write> outColor [[texture(4)]],
    texture2d<float, access::write> outMotion [[texture(5)]],
    texture2d<float, access::write> outReactive [[texture(6)]],
    constant UpscaleInputUniforms& u [[buffer(0)]],
    uint2 gid [[thread_position_in_grid]]
) {
    const int2 size = int2(outColor.get_width(), outColor.get_height()), q = int2(gid);
    if (q.x >= size.x || q.y >= size.y) return;
    const float2 uv = (float2(q) + 0.5) / float2(size);
    const float depth = depthTex.read(gid).x;
    float2 motion = motionTex.read(gid).rg;
    if (u.view == 19) {   // red across, green up and down, 8 pixels full; blue where the prepass drew nothing
        outColor.write(motion.x >= 1000.0 ? float4(0.0, 0.0, 0.15, 1.0)
                                          : float4(saturate(abs(motion * float2(size)) / 8.0), any(motion < 0.0) ? 0.3 : 0.0, 1.0), gid);
        return;
    }
    if (motion.x >= 1000.0) {
        const float3 before = cameraPrevUv(uv, depth, u.reproject, u.jitter);
        motion = before.z > 0.5 ? float2(0.0) : uv - before.xy;
    }
    float nearest = 0.0, widest = 0.0;   // (open sky: all nine at the far plane, so a silhouette against the sky keeps its history)
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x)
            nearest = max(nearest, depthTex.read(uint2(clamp(q + int2(x, y), int2(0), size - 1))).x);
    if (u.view == 20) {   // red the mask before its pull, a pixel wider as Vulkan's resolve reads it; green the open sky
        for (int y = -1; y <= 1; ++y)
            for (int x = -1; x <= 1; ++x)
                widest = max(widest, 1.0 - sceneColor.read(uint2(clamp(q + int2(x, y), int2(0), size - 1))).a);
        outColor.write(float4(widest, nearest <= 0.0 ? 0.25 : 0.0, 0.0, 1.0), gid);
        return;
    }
    float4 colour = sceneColor.read(gid);
    const float reactive = max((1.0 - colour.a) * u.reactivePull, nearest <= 0.0 ? u.skyPull : 0.0);
    if (u.ssrStrength > 0.0 && depth > 0.0) {   // (as the composite mixes it: never into the sky)
        constexpr sampler smooth(filter::linear, address::clamp_to_edge);
        const float4 mirrored = ssrTex.sample(smooth, uv, level(0.0));
        colour.rgb = mix(colour.rgb, mirrored.rgb, saturate(mirrored.a * u.ssrStrength));
    }
    outColor.write(colour, gid);
    outMotion.write(float4(motion, 0.0, 0.0), gid);
    outReactive.write(float4(saturate(reactive)), gid);
}
