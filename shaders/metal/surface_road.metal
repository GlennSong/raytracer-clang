// The road's fine relief (Surface::RoadMarkings, id 11, and plain asphalt, id 7): it tilts the normal and varies the
// roughness. The road's colour, its paint and its crosswalks are Vulkan's own text, shaders/vulkan/surfaces.glsl.
// Follows mesh.frag's surfaceReliefRoad (cc84070).

    // Road micro-relief (device: roads "don't look like a PBR texture"): the road
    // carries no baked normal/roughness maps (its mesh UV is road-local paint
    // space), so perturb the normal and vary the roughness procedurally from the
    // same world-planar noise the asphalt albedo tiles by. Mirrors WGSL/Vulkan.
void surfaceReliefRoad(float3 worldPos, thread float3& normal, thread float& rough) {
        float rx = worldPos.x, rz = worldPos.z;
        // Three octaves: metre-scale undulation, decimetre patching, and a
        // near-aggregate grain — summed finite differences tilt the normal hard
        // enough to read as bumpy asphalt (device: "no sense of bumpiness").
        float b0 = vnoise2(rx * 2.6, rz * 2.6) + 0.5 * vnoise2(rx * 11.0, rz * 11.0)
                 + 0.3 * vnoise2(rx * 37.0, rz * 37.0);
        float bx = vnoise2(rx * 2.6 + 0.4, rz * 2.6) + 0.5 * vnoise2(rx * 11.0 + 1.7, rz * 11.0)
                 + 0.3 * vnoise2(rx * 37.0 + 2.3, rz * 37.0) - b0;
        float bz = vnoise2(rx * 2.6, rz * 2.6 + 0.4) + 0.5 * vnoise2(rx * 11.0, rz * 11.0 + 1.7)
                 + 0.3 * vnoise2(rx * 37.0, rz * 37.0 + 2.3) - b0;
        // 0.35, not 0.6. This tilt was tuned under the SUN — a distant light
        // whose direction barely changes across a street, where a hard tilt
        // reads as welcome grain. Street lamps are the first CLOSE, LOW lights
        // this world has had: 4 m up and metres away, their direction sweeps
        // rapidly and rakes the surface, so the same tilt turns into blotchy
        // patches under every pool (device: "weird blocky glitches... it's
        // gotta be the lights"). Softer keeps the asphalt reading bumpy by day
        // without the night mottling.
        normal = normalize(normal + float3(-bx, 0.0, -bz) * 0.35);
        float spk = vnoise2(rx * 23.0, rz * 23.0);
        rough = clamp(rough + (spk - 0.5) * 0.25, 0.8, 1.0);   // (dry asphalt stays rough: never a mirror fleck)
}
