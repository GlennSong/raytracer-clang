// SCREEN-SPACE REFLECTIONS (ADR-0057), half size: the mirrored ray walked through the world in even steps, each held
// against the depth picture; where it passes behind something, that pixel of the lit scene is what the surface mirrors.
// rgb it, a how much of it to show: how far to believe it, times how much the surface mirrors. The composite mixes it in by
// that (times SSRParams::blendStrength). By belief alone, a navy coat that mirrors 4 % took on a tenth of a pale floor,
// in grey patches that ended where the floor left the screen. No blur: the ray's crossing is halved down on instead. Near
// the camera the traced rays take its place (ray_reflect.metal).
// Follows shaders/vulkan/ssr.frag at 27c00472, which still goes by belief alone.

kernel void ssrRayMarch(
    texture2d<float> sceneColor [[texture(0)]],
    texture2d<float, access::read> depthTex [[texture(1)]],
    texture2d<float, access::write> ssrResult [[texture(2)]],
    texture2d<float, access::read> gbuffer [[texture(3)]],
    constant CameraUniforms& camera [[buffer(0)]],
    constant SSRUniforms& params [[buffer(1)]],
    uint2 gid [[thread_position_in_grid]]
) {
    const uint2 outSize = uint2(ssrResult.get_width(), ssrResult.get_height());
    if (any(gid >= outSize)) return;
    ssrResult.write(float4(0.0), gid);

    const float2 full = float2(depthTex.get_width(), depthTex.get_height());
    const auto depthAt = [&](float2 uv) { return depthTex.read(uint2(clamp(uv * full, float2(0.0), full - 1.0))).x; };
    const auto worldAt = [&](float2 uv, float depth) {
        const float4 w = camera.invViewProjection * float4(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, depth, 1.0);
        return w.xyz / w.w;
    };
    // where a point of the world is on the screen; false behind the eye or off it
    const auto onScreen = [&](float3 at, thread float2& uv) {
        const float4 clip = camera.viewProjection * float4(at, 1.0);
        if (clip.w <= 0.0) return false;
        uv = float2(clip.x, -clip.y) / clip.w * 0.5 + 0.5;
        return all(uv >= 0.0) && all(uv <= 1.0);
    };

    const float2 uv = (float2(gid) + 0.5) / float2(outSize);
    const float depth = depthAt(uv);
    if (depth <= 0.0) return;                         // the sky (reverse-Z)
    const float4 surface = gbuffer.read(uint2(uv * full));
    const float roughness = gbufRoughness(surface);
    if (roughness > params.maxRoughness) return;      // too rough to mirror
    const float mirrors = gbufSpecular(surface);
    if (mirrors <= 0.0) return;

    const float3 eye = camera.cameraPosition;
    const float3 P = worldAt(uv, depth);
    const float3 N = gbufNormal(surface);
    const float3 V = normalize(P - eye);
    const float3 R = reflect(V, N);

    // STILL WATER, flat and all but a perfect mirror, has to show what is kilometres away (the far bank, the mountains):
    // its steps grow (0.5 m, 1.19 times longer each: about 2 km in 48), and what counts as a hit with them.
    const bool mirror = roughness < 0.08 && N.y > 0.9;
    const int steps = mirror ? 48 : 32;
    float stepLength = mirror ? 0.5 : params.maxRayDist / 32.0;
    float3 ray = P + N * 0.02;                        // (off the surface)
    for (int i = 0; i < steps; ++i) {
        const float3 last = ray;                      // the last place in front of everything
        if (mirror && i > 0) stepLength *= 1.19;
        ray += R * stepLength;
        float2 at;
        if (!onScreen(ray, at)) return;
        const float there = depthAt(at);
        if (there <= 0.0) continue;                   // the sky: go on
        const float behind = distance(eye, ray) - distance(eye, worldAt(at, there));
        if (behind <= 0.0 || behind >= params.thickness + stepLength) continue;

        // The crossing is somewhere in this step: halve down on it, or a tall thing's reflection comes out as a ladder.
        float3 front = last, back = ray;
        float2 hit = at;
        for (int j = 0; j < 5; ++j) {
            const float3 middle = 0.5 * (front + back);
            float2 m;
            if (!onScreen(middle, m)) break;
            const float d = depthAt(m);
            if (d > 0.0 && distance(eye, middle) > distance(eye, worldAt(m, d))) {
                back = middle;
                hit = m;
            } else {
                front = middle;
            }
        }
        // Believed less by the screen's edges, looked at face on, and the rougher the surface
        const float2 edge = smoothstep(0.0, 0.15, hit) * (1.0 - smoothstep(0.85, 1.0, hit));
        const float grazing = pow(saturate(1.0 - max(dot(N, -V), 0.0)), 3.0);
        const float belief = edge.x * edge.y * mix(0.2, 1.0, grazing) * (1.0 - smoothstep(0.0, params.maxRoughness, roughness));
        constexpr sampler smooth(filter::linear, address::clamp_to_edge);
        ssrResult.write(float4(sceneColor.sample(smooth, hit, level(0.0)).rgb * gbufTint(surface), saturate(belief) * mirrors), gid);
        return;
    }
}
