// THE SHAFTS OF LIGHT, GATHERED (ADR-0814; the rule is shaders/vulkan/sun_shafts.glsl) at a quarter of the finished picture's
// width and height: the picture made small first, since forty far-apart reads of the whole one cost 7 ms on an M3.
kernel void sunShaftsSmall(texture2d<float> scene [[texture(0)]],
                           texture2d<float, access::write> out [[texture(1)]],
                           uint2 gid [[thread_position_in_grid]]) {
    const float2 size = float2(out.get_width(), out.get_height());
    if (any(float2(gid) >= size)) return;
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    float3 sum = float3(0.0);   // (four reads between texels: the sixteen under this one)
    for (int k = 0; k < 4; ++k)
        sum += scene.sample(smooth, (float2(gid) + 0.25 + 0.5 * float2(k & 1, k >> 1)) / size, level(0.0)).rgb;
    out.write(float4(sum * 0.25, 1.0), gid);
}

kernel void sunShaftsAcross(texture2d<float> small [[texture(0)]],
                            texture2d<float, access::write> out [[texture(1)]],
                            constant SunShaftUniforms& u [[buffer(0)]],
                            uint2 gid [[thread_position_in_grid]]) {
    const float2 size = float2(out.get_width(), out.get_height());
    if (any(float2(gid) >= size)) return;
    // (an even spread of starts over each four by four, which the pass after averages away exactly)
    const uint2 c = gid & 3u;
    const uint x = c.x ^ c.y;
    const float jitter = (float(((x & 1u) << 3) | ((c.y & 1u) << 2) | (x & 2u) | ((c.y & 2u) >> 1)) + 0.5) / 16.0;
    out.write(float4(sunShaftsGather(sampler2D{small}, (float2(gid) + 0.5) / size, u.sunUv, jitter, size.x / size.y, u.white), 1.0), gid);
}

kernel void sunShaftsSmooth(texture2d<float, access::read> grainy [[texture(0)]],
                            texture2d<float, access::write> out [[texture(1)]],
                            uint2 gid [[thread_position_in_grid]]) {
    const int2 size = int2(out.get_width(), out.get_height());
    if (any(int2(gid) >= size)) return;
    float3 sum = float3(0.0);
    for (int y = -2; y < 2; ++y)
        for (int x = -2; x < 2; ++x) sum += grainy.read(uint2(clamp(int2(gid) + int2(x, y), int2(0), size - 1))).rgb;
    out.write(float4(sum / 16.0, 1.0), gid);
}

// ...and read back at the picture's size. (The four by four above lies half a texel up and to the left)
static float3 sunShaftsAt(texture2d<float> gathered, float2 uv) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    return gathered.sample(smooth, uv + 0.5 / float2(gathered.get_width(), gathered.get_height()), level(0.0)).rgb;
}
