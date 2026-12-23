// --- The physical sky, sampled (ADR-0367) ---
// The real air lit by the sun and the moon, in the engine's light units: the dome you see, its light on a surface, and
// the air between the camera and what it looks at. sky_physical_bake.metal draws the pictures read here each frame; the
// air itself (its tables, its phase functions, how a direction finds its texel) is Vulkan's own text,
// atmosphere_common.glsl, loaded just before this file. Follows shaders/vulkan/sky_physical.glsl at cc84070.

// Which sky a frame has (LightUniforms::skyModel, and EnvUniforms::skyModel for the skybox)
bool skyIsPhysical(device const LightUniforms& lights) { return lights.skyModel > 1.5; }

// THE SKY'S LIGHT ON A SURFACE facing d, over pi: from nine numbers per colour that hold the whole dome's light smoothed
// out (spherical harmonics, ADR-0371; sky_atmosphere.cpp atmosphereIrradianceSH works them out in this order, Y up)
float3 skyIrradianceSH(device const LightUniforms& lights, float3 d) {
    device const simd_float4* sh = lights.skySH;
    return max(sh[0].rgb * 0.282095 + sh[1].rgb * (0.488603 * d.y) + sh[2].rgb * (0.488603 * d.z) +
               sh[3].rgb * (0.488603 * d.x) + sh[4].rgb * (1.092548 * d.x * d.y) +
               sh[5].rgb * (1.092548 * d.y * d.z) + sh[6].rgb * (0.315392 * (3.0 * d.z * d.z - 1.0)) +
               sh[7].rgb * (1.092548 * d.x * d.z) + sh[8].rgb * (0.546274 * (d.x * d.x - d.y * d.y)), float3(0.0));
}

// THE ROOMS' SKY (ADR-0377): a surface inside a building never takes the open sky's light. The sky reaches a room only
// through its windows: a dim, neutral share of the day's light; the room's lamps and glow do the rest.
float3 indoorSkyFill(device const LightUniforms& lights) {
    return float3(dot(skyIrradianceSH(lights, float3(0.0, 1.0, 0.0)), float3(0.2126, 0.7152, 0.0722)) * 0.30);
}

// the dome's light toward `dir`, without the sun's disc
float3 skyViewRadiance(device const LightUniforms& lights, texture2d<float> skyView, float3 dir) {
    const float3 dome = atmSkyViewRadiance(sampler2D{skyView}, dir, lights.skySunDir, lights.skyPhysical.x,
                                           lights.skyPhysical.y);
    // the natural night sky's floor (airglow and starlight, about 2e-4 cd/m^2): never quite black
    return dome + float3(0.55, 0.62, 0.85) * 1.0e-8;
}

// The sun's disc, reddened and dimmed by the air on the way, with the glow close round it. The real disc is some 1.6e9
// cd/m^2 at noon, past what the picture's format can hold, so it is held to a bright that blooms. (By night the active
// light is the moon, which draws as itself: moonDisc.)
float3 skyLightDisc(device const LightUniforms& lights, texture2d<float> transmittance, float3 dir) {
    const float top = lights.skyPhysical.z;
    if (top <= 0.0 || lights.skyPhysical3.x < 0.5) return float3(0.0);
    const float ground = lights.skyPhysical.x;
    const float3 through = atmTransmittance(sampler2D{transmittance}, ground + max(lights.skyPhysical.y, 0.5), dir.y,
                                            ground, lights.skyPhysical2.z);
    const float cosL = dot(dir, lights.skySunDir);
    const float discCos = lights.skyPhysical.w;
    const float disc = smoothstep(discCos - 0.0002, discCos, cosL) * lights.skyPhysical2.x;
    // the disc's light over the patch of sky it covers, at most 2000 times the light above the air
    const float solid = max(6.2831853 * (1.0 - discCos), 1e-6);
    const float c = clamp(cosL, 0.0, 1.0);
    return through * top * (min(1.0 / solid, 2000.0) * disc +
                            (pow(c, 4000.0) * 0.5 + pow(c, 250.0) * 0.02) * lights.skyPhysical2.x);
}

// AERIAL PERSPECTIVE (ADR-0370): the air between the camera and a surface `dist` metres off, at `uv` on the screen. Its
// own light is added and the surface's thinned, blue first, so a far range gets exactly the haze in front of it.
// Follows shaders/vulkan/mesh.frag at cc84070.
float3 throughTheAir(float3 color, float2 uv, float dist, texture3d<float> airLight, texture3d<float> airThrough,
                     device const LightUniforms& lights) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const float slices = float(airLight.get_depth());
    const float f = sqrt(clamp(dist / lights.skyPhysical2.w, 0.0, 1.0));   // (the distances run as squares)
    const float near = min(f * slices, 1.0);   // nearer than the first slice: from nothing to it
    const float3 at = float3(uv, max(f - 0.5 / slices, 0.5 / slices));
    return color * mix(float3(1.0), airThrough.sample(smooth, at).rgb, near) + airLight.sample(smooth, at).rgb * near;
}
