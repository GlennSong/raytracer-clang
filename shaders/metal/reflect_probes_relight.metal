// A REFLECTION PROBE, LIT (ADR-0373). Its six faces hold what stands round it (lighting_entry.metal's
// fragmentProbeCapture), not how it is lit, so a few probes a frame are lit again as the hour and the lamps change:
// each texel as the lit pass lights a surface, or the sky where nothing stands. Then its rougher levels are blurred.

// Follows shaders/vulkan/probe_relight.comp at bda3be99.
kernel void probeRelight(
    constant float4& probe [[buffer(0)]],   // xyz where it is, w its index
    device const LightUniforms& lightData [[buffer(1)]],
    constant ClusterUniforms& clusters [[buffer(2)]],
    device const GPUClusterLight* lampData [[buffer(3)]],
    device const uint* lampCells [[buffer(4)]],
    device const uint* lampIndices [[buffer(5)]],
    constant ShadowUniforms& shadowData [[buffer(6)]],
    constant CameraUniforms& camera [[buffer(7)]],
    constant GroundUniforms& ground [[buffer(8)]],
    texture2d_array<float, access::read> paint [[texture(0)]],
    texture2d_array<float, access::read> facing [[texture(1)]],
    texture2d_array<float, access::read> glow [[texture(2)]],
    texture2d_array<float, access::write> lit [[texture(3)]],
    texturecube<float> sky [[texture(4)]],
    depth2d_array<float> shadowMap [[texture(5)]],
    texture2d<float> horizonMap [[texture(6)]],
    texture2d<float> cloudMap [[texture(7)]],
    sampler shadowSampler [[sampler(0)]],
    sampler envSampler [[sampler(1)]],
    uint3 at [[thread_position_in_grid]]
) {
    const uint size = lit.get_width();
    if (at.x >= size || at.y >= size || at.z >= 6u) return;
    const uint layer = uint(probe.w) * 6u + at.z;
    const float4 albedoMetal = paint.read(at.xy, layer), normalRough = facing.read(at.xy, layer), glowFar = glow.read(at.xy, layer);
    const float3 dir = normalize(cubeFaceDir(int(at.z), (float2(at.xy) + 0.5) / float(size) * 2.0 - 1.0));
    if (glowFar.a > 9000.0) {   // (nothing there)
        lit.write(float4(sky.sample(envSampler, dir, level(0.0)).rgb, 1.0), at.xy, layer);
        return;
    }
    const bool indoor = glowFar.a < 0.0;   // (a room's surface: ADR-0380)
    const float3 P = probe.xyz + dir * abs(glowFar.a), N = normalize(normalRough.rgb * 2.0 - 1.0), V = -dir;
    const float3 albedo = albedoMetal.rgb;
    const float metallic = saturate(albedoMetal.a), rough = clamp(normalRough.a, 0.04, 1.0);
    const float3 f0 = mix(float3(0.04), albedo, metallic);
    // the sun's shadow as far as the camera's cascades reach, the mountains' and the clouds' everywhere
    float sun = computeShadow(shadowMap, shadowSampler, P, N, -(camera.view * float4(P, 1.0)).z, shadowData);
    if (lightData.lightCount > 0) {
        const float3 toSun = normalize(lightData.lights[0].direction);
        sun *= terrainShadow(horizonMap, ground, P, toSun) *
               cloudShadowOn(sampler2D{cloudMap}, lightData.cloudShadow, lightData.cloudShadow2, lightData.cloudTypeBase,
                             lightData.cloudTypeMid, P, toSun);
    }
    LampLists lamps = {&clusters, lampData, lampCells, lampIndices};
    lamps.matte = true;   // (a highlight is where the eye stands, and the probe's eye is not the viewer's: ADR-0374)
    const float3 direct = evaluateLighting(P, N, V, albedo, metallic, rough, f0, lightData, lamps, float3(sun), indoor ? 1.0 : 0.0);
    const float3 F = fresnelSchlickRoughness(max(dot(N, V), 1e-4), f0, rough);
    float3 around = skyIrradianceSH(lightData, N), mirrored = sky.sample(envSampler, reflect(-V, N), level(rough * 5.0)).rgb;
    if (indoor) around = mirrored = indoorSkyFill(lightData);
    const float3 color = direct + (1.0 - F) * (1.0 - metallic) * albedo * around * lightData.ambientTint * lightData.ambientMultiplier +
                         mirrored * F + glowFar.rgb;
    lit.write(float4(max(color, float3(0.0)), 1.0), at.xy, layer);
}

// One rougher level, from the sharpest. Follows shaders/vulkan/probe_prefilter.comp at bda3be99.
kernel void probePrefilter(
    constant float2& rule [[buffer(0)]],   // x the level's roughness, y the probe's index
    texture2d_array<float, access::write> blurred [[texture(0)]],
    texturecube_array<float> sharp [[texture(1)]],
    uint3 at [[thread_position_in_grid]]
) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const uint size = blurred.get_width();
    if (at.x >= size || at.y >= size || at.z >= 6u) return;
    const float3 N = normalize(cubeFaceDir(int(at.z), (float2(at.xy) + 0.5) / float(size) * 2.0 - 1.0));
    const float rough = max(rule.x, 0.02);
    const uint COUNT = 48u, index = uint(rule.y);
    float3 sum = float3(0.0);
    float weight = 0.0;
    for (uint i = 0u; i < COUNT; ++i) {
        const float3 H = importanceSampleGGX(hammersley(i, COUNT), N, rough);
        const float3 L = normalize(2.0 * dot(N, H) * H - N);
        const float NdotL = dot(N, L);
        if (NdotL <= 0.0) continue;
        sum += sharp.sample(smooth, L, index, level(0.0)).rgb * NdotL;
        weight += NdotL;
    }
    const float3 c = sum / max(weight, 1e-4);
    blurred.write(float4(all(isfinite(c)) ? c : float3(0.0), 1.0), at.xy, index * 6u + at.z);
}
