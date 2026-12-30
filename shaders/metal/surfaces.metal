// Surface library dispatchers. Follows every surface_*.metal module.
// applySurface  -> patterned albedo (called before the normal-map sample)
// applySurfaceRelief -> normal/roughness perturbation (called after it)

// Whether this is surface `Which`, or carries `Flag`: never, in a Plain stage (shadeSurface), for what surface_ids.glsl says needs
// the whole one, so what hangs on the answer is not compiled into it.
template <bool Plain, uint Which>
bool surfaceIs(uint id) { return (!Plain || LIT_PLAIN_SURFACE(Which)) && id == Which; }
template <bool Plain, uint Flag>
bool flagIs(uint flags) { return (!Plain || (LIT_WHOLE_FLAGS & Flag) == 0u) && (flags & Flag) != 0u; }

// `sea` is read, and its foam written, by the sea alone.
template <bool Plain>
float3 applySurface(uint id, float3 base, float3 worldPos, float3 n, float2 meshUV,
                    float time, thread SeaHere& sea) {
    if (SURF_IS_ANALYTIC(id)) return surfaceAlbedo(id, base, worldPos, n, meshUV);   // (Vulkan's surfaces.glsl)
    // (kept energy-conserving: see scene.cpp)
    if (surfaceIs<Plain, SURF_WATER>(id)) return saturate(surfWater(base, meshUV.x, meshUV.y, worldPos, time, sea));
    if (surfaceIs<Plain, SURF_TERRAINGROUND>(id)) return saturate(surfTerrain(base, worldPos));
    return base;
}

// Normal/roughness relief for the surfaces that carry no baked normal or
// roughness map (road, water, terrain) and must synthesize one. Called from
// shadeSurface AFTER the normal-map sample, so it perturbs whatever normal that
// produced — road and terrain add to it, water replaces it outright.
//
// The ids are mutually exclusive, so the order of this chain does not matter.
template <bool Plain>
void applySurfaceRelief(uint id, float3 worldPos, float2 meshUV, float time, SeaHere sea,
                        thread float3& normal, thread float& rough) {
    if (SURF_IS_ROAD(id)) surfaceReliefRoad(id, worldPos, meshUV, normal, rough);
    else if (surfaceIs<Plain, SURF_TERRAINGROUND>(id)) surfaceReliefTerrain(worldPos, normal, rough);
    else if (surfaceIs<Plain, SURF_WATER>(id)) surfaceReliefWater(worldPos, meshUV.x, time, sea, normal, rough);
}
