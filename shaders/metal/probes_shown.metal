// THE LIGHT PROBES, SHOWN (`overlay probes on`): a small disc facing the camera at every probe, drawn straight from the
// probes' own buffers and shaded as a ball lit by what its probe holds, inside a ring of its kind's colour: cyan the fine
// box, yellow the coarse one, orange a room's; white the ring of one that the picked point reads. Magenta: a probe inside
// something, which nothing reads. One not gathered yet is not drawn.
// Follows shaders/vulkan/probes.vert and probes.frag at 6d07fb78.

struct ProbeDisc {
    float4 position [[position]];
    float2 at;                      // on the disc, -1 to 1
    float3 right [[flat]], up [[flat]];
    float3 ring [[flat]];
    int slot [[flat]];
    int inside [[flat]];            // inside something
};

vertex ProbeDisc vertexProbes(uint corner [[vertex_id]], uint slot [[instance_id]], constant CameraUniforms& camera [[buffer(1)]],
                              device const GiState& gi [[buffer(16)]], device const float4* slots [[buffer(17)]],
                              constant ProbesShown& shown [[buffer(18)]]) {
    const float2 corners[6] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
    ProbeDisc out = {};
    out.position = float4(0.0, 0.0, -2.0, 1.0);   // (not drawn)
    out.at = corners[corner];
    out.slot = int(slot);
    const float4 probe = slots[slot];
    if (gi.params.x < 0.5 || probe.w < 0.0) return out;

    const bool room = out.slot >= gi.rooms.x;
    if (room && out.slot >= gi.rooms.x + gi.rooms.y) return out;
    const int box = out.slot >= gi.counts[1].w ? 1 : 0;
    const float spacing = gi.origin[box].w;
    const float3 P = room ? probe.xyz : probe.xyz * spacing;
    if (!room && box == 1 && gi.origin[0].w > 0.0) {   // (a coarse probe inside the fine box: that box answers there)
        const float3 f = P / gi.origin[0].w - gi.origin[0].xyz;
        if (all(f >= 0.0) && all(f <= float3(gi.counts[0].xyz) - 1.0)) return out;
    }
    bool used = false;
    if (shown.pick.w > 0.5) {
        if (!room) {
            const float3 d = probe.xyz - floor(shown.pick.xyz / spacing);
            used = all(d >= -0.01) && all(d <= 1.01);
        }
        if (shown.pickOnly && !used) return out;
    }
    const float3 toCamera = normalize(camera.cameraPosition - P), side = cross(float3(0.0, 1.0, 0.0), toCamera);
    out.right = length_squared(side) > 1e-8 ? normalize(side) : float3(1.0, 0.0, 0.0);
    out.up = cross(toCamera, out.right);
    const float radius = shown.radius * (used ? 1.6 : 1.0);
    out.position = camera.viewProjection * float4(P + (out.right * out.at.x + out.up * out.at.y) * radius, 1.0);
    out.ring = used ? float3(1.0) : room ? float3(1.0, 0.5, 0.1) : box == 1 ? float3(1.0, 0.85, 0.1) : float3(0.1, 0.9, 1.0);
    out.inside = probe.w < 0.5;
    return out;
}

fragment GBufferOut fragmentProbes(ProbeDisc in [[stage_in]], device const LightUniforms& lightData [[buffer(4)]],
                                   device const GiState& state [[buffer(16)]], device const float4* slots [[buffer(17)]],
                                   constant ProbesShown& shown [[buffer(18)]], texture2d<float> light [[texture(24)]],
                                   texture2d<float> reach [[texture(25)]]) {
    const float r2 = dot(in.at, in.at);
    if (r2 > 1.0) discard_fragment();
    const float3 N = normalize(in.right * in.at.x + in.up * in.at.y + cross(in.right, in.up) * sqrt(max(0.0, 1.0 - r2)));
    float3 color = in.ring * 0.5;
    if (r2 > 0.7) color = in.ring;
    else if (in.inside) color = float3(1.0, 0.0, 1.0);
    else if (shown.shaded)
        color = GiProbes{&state, slots, light, reach}.read(light, in.slot, N, GI_LIGHT_TILE).rgb * lightData.ambientTint *
                lightData.ambientMultiplier * lightData.preExposure;   // (as view 12 shows a surface's)
    return {float4(color, 1.0), gbufEncode(N, 1.0, 0.0, false)};
}
