// The road's fine relief: asphalt's stones and the wear of its street. The road's colour, its paint, its crosswalks and
// this relief are all Vulkan's own text, shaders/vulkan/surfaces.glsl.
void surfaceReliefRoad(uint id, float3 worldPos, float2 meshUV, thread float3& normal, thread float& rough) {
    const float3 relief = roadRelief(id, worldPos, meshUV);
    normal = normalize(normal + float3(relief.x, 0.0, relief.y));
    rough = clamp(rough + relief.z, 0.8, 1.0);   // (dry asphalt stays rough: never a mirror fleck)
}
