// BLOOM (ADR-0057), at half the finished picture's size: what is brighter than a threshold, blurred across and then down,
// which the composite adds to the picture. Follows shaders/vulkan/bloom.frag at f2fcdb37.

// The bright pass, with a soft shoulder round the threshold, so that a pixel crossing it fades in and does not pop.
kernel void bloomBright(
    texture2d<float> scene [[texture(0)]],
    texture2d<float, access::write> out [[texture(1)]],
    constant BloomUniforms& params [[buffer(0)]],
    uint2 gid [[thread_position_in_grid]]
) {
    const uint2 size = uint2(out.get_width(), out.get_height());
    if (any(gid >= size)) return;
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const float3 c = scene.sample(smooth, (float2(gid) + 0.5) / float2(size), level(0.0)).rgb;
    const float bright = max(c.r, max(c.g, c.b));
    float soft = clamp(bright - params.threshold + params.knee, 0.0, 2.0 * params.knee);
    soft = soft * soft / (4.0 * params.knee + 1e-5);
    out.write(float4(c * (max(soft, bright - params.threshold) / max(bright, 1e-5)), 1.0), gid);
}

// Nine taps of a bell curve along one axis
kernel void bloomBlur(
    texture2d<float, access::read> input [[texture(0)]],
    texture2d<float, access::write> out [[texture(1)]],
    constant int2& along [[buffer(0)]],
    uint2 gid [[thread_position_in_grid]]
) {
    const int2 size = int2(out.get_width(), out.get_height());
    if (any(int2(gid) >= size)) return;
    const float weight[5] = {0.227027, 0.1945946, 0.1216216, 0.054054, 0.016216};
    float3 sum = input.read(gid).rgb * weight[0];
    for (int i = 1; i < 5; ++i) {
        sum += input.read(uint2(min(int2(gid) + along * i, size - 1))).rgb * weight[i];
        sum += input.read(uint2(max(int2(gid) - along * i, int2(0)))).rgb * weight[i];
    }
    out.write(float4(sum, 1.0), gid);
}
