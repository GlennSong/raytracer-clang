// Surface library dispatchers. Follows every surface_*.metal module.
// applySurface  -> patterned albedo (called before the normal-map sample)
// applySurfaceRelief -> normal/roughness perturbation (called after it)

// `sea` is read, and its foam written, by the sea alone (12).
float3 applySurface(uint id, float3 base, float3 worldPos, float3 n, float2 meshUV,
                    float time, thread SeaHere& sea) {
    if (id >= 1u && id <= 11u) return surfaceAlbedo(id, base, worldPos, n, meshUV);   // (Vulkan's surfaces.glsl)
    float3 c;
    switch (id) {
        case RT_SURFACE_WATER: c = surfWater(base, meshUV.x, meshUV.y, worldPos, time, sea); break;
        case 13u: c = surfTerrain(base, worldPos); break;
        default:  return base;
    }
    return saturate(c);   // keep albedo energy-conserving (see scene.cpp)
}

// Normal/roughness relief for the surfaces that carry no baked normal or
// roughness map (road, water, terrain) and must synthesize one. Called from
// shadeSurface AFTER the normal-map sample, so it perturbs whatever normal that
// produced — road and terrain add to it, water replaces it outright.
//
// The ids are mutually exclusive, so the order of this chain does not matter.
void applySurfaceRelief(uint id, float3 worldPos, float2 meshUV, float time, SeaHere sea,
                        thread float3& normal, thread float& rough) {
    if (id == 11u || id == 7u) surfaceReliefRoad(worldPos, normal, rough);   // (asphalt too: ADR-0378)
    else if (id == 13u) surfaceReliefTerrain(worldPos, normal, rough);
    else if (id == RT_SURFACE_WATER) surfaceReliefWater(worldPos, meshUV.x, time, sea, normal, rough);
}
