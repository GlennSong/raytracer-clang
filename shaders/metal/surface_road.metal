// The road's fine relief: asphalt's stones and the wear of its street. The road's colour, its paint, its crosswalks and
// this relief are all Vulkan's own text, shaders/vulkan/surfaces.glsl.
void surfaceReliefRoad(uint id, float3 worldPos, float2 meshUV, thread float3& normal, thread float& rough) {
    const float3 relief = roadRelief(id, worldPos, meshUV);
    normal = normalize(normal + float3(relief.x, 0.0, relief.y));
    rough = clamp(rough + relief.z, 0.8, 1.0);   // (dry asphalt stays rough: never a mirror fleck)
}

// --- A street's kerb map (ADR-0805) ---
// Metres from the nearest kerb at `xz`, by world position: less than 0 behind it
float kerbDistance(constant DrawUniforms& draw, texture2d<float> kerbMap, float2 xz) {
    constexpr sampler s(filter::linear, address::clamp_to_edge);
    const float2 size = float2(kerbMap.get_width(), kerbMap.get_height());
    const float2 t = clamp((xz - draw.kerbMap.xy) / draw.kerbMap.z, float2(0.5), size - 0.5);
    return mix(SURF_KERBMAP_FROM, SURF_KERBMAP_TO, kerbMap.sample(s, t / size, level(0.0)).r);
}
// What surfCarriageway asks of a point: metres from its kerb, and out from the nearest repair
float2 streetAt(constant DrawUniforms& draw, texture2d<float> kerbMap, float2 xz) {
    float2 street = float2(kerbDistance(draw, kerbMap, xz), SURF_NO_REPAIR);
    const float3 spot = streetRepairSpot(xz);
    if (spot.z < SURF_REPAIR_CHANCE) {
        const float2 e = float2(1.0, 0.0);
        const float2 inward = float2(kerbDistance(draw, kerbMap, spot.xy + e.xy) - kerbDistance(draw, kerbMap, spot.xy - e.xy),
                                     kerbDistance(draw, kerbMap, spot.xy + e.yx) - kerbDistance(draw, kerbMap, spot.xy - e.yx));
        street.y = streetRepairAway(xz, spot, kerbDistance(draw, kerbMap, spot.xy), inward);
    }
    return street;
}
