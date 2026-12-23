// --- The physical sky's pictures, and the frame's brightness (compute, every frame) ---
// What sky_physical.metal reads: the dome as seen from the camera's height, the dome as a cubemap blurred for rough
// surfaces, and the air in front of the camera out to 120 km. And the count of how bright the finished frame came out,
// which the exposure follows. The numbers each pass is given are filled in once for both backends
// (src/renderer/physical_sky_params.h, src/renderer/luminance_meter.h).

// The air at one point: how much of the light passing it is scattered toward the eye and lost, by the metre.
struct AirAt { float3 rayleigh; float mie; float3 lost; };
AirAt airAt(float height, float4 rayleigh, float4 mie, float3 ozone, float density) {
    AirAt a;
    const float thin = exp(-height / rayleigh.w), haze = exp(-height / mie.z);
    a.rayleigh = rayleigh.rgb * thin * density;
    a.mie = mie.x * haze * density;
    a.lost = max((rayleigh.rgb * thin + float3(mie.y * haze)) * density + ozone * atmOzoneDensity(height), float3(1e-12));
    return a;
}

// The light the air at radius r sends along the view: the lamp's own, dimmed on its way there, and what has already
// bounced about in the air (the multiple-scattering table). `nu` is the cosine between the view and the lamp.
float3 airScatter(AirAt air, float r, float muLight, float nu, float4 planet, texture2d<float> transmittance,
                  texture2d<float> multiScatter) {
    const float3 direct = air.rayleigh * atmRayleighPhase(nu) + float3(air.mie) * atmMiePhase(nu, planet.w);
    return atmTransmittance(sampler2D{transmittance}, r, muLight, planet.x, planet.y) * direct +
           (air.rayleigh + float3(air.mie)) * atmMultiScatter(sampler2D{multiScatter}, r, muLight, planet.x, planet.y);
}

// THE SKY VIEW (ADR-0367). Follows shaders/vulkan/sky_view.comp at cc84070: the light toward `dir` from radius r, lit
// from `light`, for one unit of light above the air.
float3 skyMarch(float r, float3 dir, float3 light, constant SkyViewUniforms& u, texture2d<float> transmittance,
                texture2d<float> multiScatter) {
    const float ground = u.planet.x;
    const float3 eye = float3(0.0, r, 0.0);
    const float toGround = atmDistToGround(r, dir.y, ground);
    const float reach = toGround > 0.0 ? toGround : atmDistToTop(r, dir.y, u.planet.y);
    if (reach <= 0.0) return float3(0.0);
    const float nu = dot(dir, light);
    const int STEPS = 32;
    const float ds = reach / float(STEPS);
    float3 through = float3(1.0), sum = float3(0.0);
    for (int i = 0; i < STEPS; ++i) {
        const float3 p = eye + dir * ((float(i) + 0.5) * ds);
        const float rp = length(p);
        const AirAt air = airAt(max(rp - ground, 0.0), u.rayleigh, u.mie, u.ozone.rgb, 1.0);
        const float3 lit = airScatter(air, rp, dot(p / rp, light), nu, u.planet, transmittance, multiScatter);
        const float3 past = exp(-air.lost * ds);
        sum += through * (lit - lit * past) / air.lost;
        through *= past;
    }
    if (toGround > 0.0) {
        const float3 p = eye + dir * toGround;
        const float muGround = dot(p / length(p), light);
        sum += through * atmTransmittance(sampler2D{transmittance}, ground, muGround, ground, u.planet.y) * u.ground.rgb *
               (max(muGround, 0.0) / M_PI_F);
    }
    return sum;
}

kernel void physicalSkyView(
    texture2d<float, access::write> skyView [[texture(0)]],
    texture2d<float> transmittance [[texture(1)]],
    texture2d<float> multiScatter [[texture(2)]],
    constant SkyViewUniforms& u [[buffer(0)]],
    uint2 gid [[thread_position_in_grid]]
) {
    const uint2 size = uint2(skyView.get_width(), skyView.get_height());
    if (gid.x >= size.x || gid.y >= size.y) return;
    const float r = u.planet.x + max(u.planet.z, 0.5);
    float viewZenith, azim;
    skyViewUvToDir((float2(gid) + 0.5) / float2(size), r, u.planet.x, viewZenith, azim);
    const float sz = sin(viewZenith);
    // in the picture's frame the active light lies along +x at its height; the other keeps its bearing from it
    const float3 dir = float3(sz * cos(azim), cos(viewZenith), sz * sin(azim));
    const float3 sun = float3(sqrt(max(1.0 - u.sun.y * u.sun.y, 0.0)), u.sun.y, 0.0);
    float3 light = u.sun.w > 0.0 ? skyMarch(r, dir, sun, u, transmittance, multiScatter) * u.sun.w : float3(0.0);
    if (u.moon.w > 0.0) {
        const float2 s = u.sun.xz, m = u.moon.xz;
        const float bearing = length(s) > 1e-4 && length(m) > 1e-4 ? atan2(s.x * m.y - s.y * m.x, dot(s, m)) : 0.0;
        const float mh = sqrt(max(1.0 - u.moon.y * u.moon.y, 0.0));
        const float3 moon = float3(mh * cos(bearing), u.moon.y, mh * sin(bearing));
        light += skyMarch(r, dir, moon, u, transmittance, multiScatter) * u.moon.w;
    }
    skyView.write(float4(light, 1.0), gid);
}

// THE SKY AS A CUBEMAP (ADR-0371), its sharpest level. No sun in it: the sun lights surfaces directly, and taking it
// again through their reflections doubled it. Follows shaders/vulkan/sky_cube.comp at cc84070.
kernel void physicalSkyCube(
    texturecube<float, access::write> cube [[texture(0)]],
    texture2d<float> skyView [[texture(1)]],
    constant SkyViewUniforms& u [[buffer(0)]],
    uint3 gid [[thread_position_in_grid]]
) {
    const uint size = cube.get_width();
    if (gid.x >= size || gid.y >= size || gid.z >= 6u) return;
    const float3 dir = normalize(cubeFaceDir(int(gid.z), (float2(gid.xy) + 0.5) / float(size) * 2.0 - 1.0));
    cube.write(float4(atmSkyViewRadiance(sampler2D{skyView}, dir, u.sun.xyz, u.planet.x, u.planet.z), 1.0), gid.xy, gid.z);
}

// ...and its blurred levels, one a dispatch: what a surface of each roughness reflects. Each sample reads the source at
// the level whose texels are about its own share of the sky, so 48 of them come out smooth.
// Follows shaders/vulkan/sky_prefilter.comp at cc84070.
kernel void physicalSkyPrefilter(
    texturecube<float, access::write> blurred [[texture(0)]],
    texturecube<float> source [[texture(1)]],
    constant float& roughness [[buffer(0)]],
    uint3 gid [[thread_position_in_grid]]
) {
    constexpr sampler smooth(filter::linear, mip_filter::linear, address::clamp_to_edge);
    const uint size = blurred.get_width();
    if (gid.x >= size || gid.y >= size || gid.z >= 6u) return;
    const float3 N = normalize(cubeFaceDir(int(gid.z), (float2(gid.xy) + 0.5) / float(size) * 2.0 - 1.0));
    const float rough = max(roughness, 0.02);
    const float a2 = rough * rough * rough * rough;
    const float levels = float(source.get_num_mip_levels()), side = float(source.get_width());
    const float texelSolid = 4.0 * M_PI_F / (6.0 * side * side);
    const uint COUNT = 48u;
    float3 sum = float3(0.0);
    float weight = 0.0;
    for (uint i = 0u; i < COUNT; ++i) {
        const float3 H = importanceSampleGGX(hammersley(i, COUNT), N, rough);
        const float3 L = normalize(2.0 * dot(N, H) * H - N);
        const float NdotL = dot(N, L);
        if (NdotL <= 0.0) continue;
        const float NdotH = max(dot(N, H), 0.0);
        const float d = NdotH * NdotH * (a2 - 1.0) + 1.0;
        const float sampleSolid = 1.0 / (float(COUNT) * (a2 / (M_PI_F * d * d)) * 0.25 + 1e-6);
        const float mip = clamp(0.5 * log2(sampleSolid / texelSolid) + 1.0, 0.0, levels - 1.0);
        sum += source.sample(smooth, L, level(mip)).rgb * NdotL;
        weight += NdotL;
    }
    const float3 c = sum / max(weight, 1e-4);
    blurred.write(float4(any(isnan(c)) || any(isinf(c)) ? float3(0.0) : c, 1.0), gid.xy, gid.z);
}

// THE AIR IN FRONT OF THE CAMERA (ADR-0370): along the middle of each of 32 x 32 screen tiles, the light the air has
// added and the share of light it lets through, kept at 32 distances. Follows shaders/vulkan/aerial_volume.comp at cc84070.
kernel void physicalAerialVolume(
    texture3d<float, access::write> airLight [[texture(0)]],
    texture3d<float, access::write> airThrough [[texture(1)]],
    texture2d<float> transmittance [[texture(2)]],
    texture2d<float> multiScatter [[texture(3)]],
    constant AerialVolumeUniforms& u [[buffer(0)]],
    uint2 gid [[thread_position_in_grid]]
) {
    const uint3 size = uint3(airLight.get_width(), airLight.get_height(), airLight.get_depth());
    if (gid.x >= size.x || gid.y >= size.y) return;
    const float2 ndc = (float2(gid) + 0.5) / float2(size.xy) * 2.0 - 1.0;   // x right, y down: the screen's rows
    const float3 dir = normalize(u.camForward.xyz + u.camRight.xyz * ndc.x - u.camUp.xyz * ndc.y);
    const float3 eye = float3(0.0, u.planet.x + max(u.planet.z, 0.5), 0.0);
    const float3 light = normalize(u.sun.xyz);
    const float nu = dot(dir, light);
    float3 through = float3(1.0), sum = float3(0.0);
    float t0 = 0.0;
    const int SUB = 3;
    for (uint s = 0u; s < size.z; ++s) {
        const float f = (float(s) + 1.0) / float(size.z);
        const float t1 = u.mie.w * f * f;   // as squares: fine near, coarse far
        const float ds = (t1 - t0) / float(SUB);
        for (int k = 0; k < SUB; ++k) {
            const float3 p = eye + dir * (t0 + (float(k) + 0.5) * ds);
            const float rp = length(p);
            const AirAt air = airAt(max(rp - u.planet.x, 0.0), u.rayleigh, u.mie, u.ozone.rgb, u.ozone.w);
            const float3 lit = airScatter(air, rp, dot(p / rp, light), nu, u.planet, transmittance, multiScatter) * u.sun.w;
            const float3 past = exp(-air.lost * ds);
            sum += through * (lit - lit * past) / air.lost;
            through *= past;
        }
        t0 = t1;
        airLight.write(float4(sum, 1.0), uint3(gid, s));
        airThrough.write(float4(through, 1.0), uint3(gid, s));
    }
}

// HOW BRIGHT THE FRAME CAME OUT (ADR-0368): its pixels counted by log2 luminance, every few each way. The CPU reads the
// count a frame or two later (readLuminance) and the exposure eases toward it. A pixel counts 16, and up to 16 times
// `centreWeight` more at the middle of the frame. Follows shaders/vulkan/lum_histogram.comp at cc84070.
kernel void luminanceHistogram(
    texture2d<float, access::read> scene [[texture(0)]],
    device atomic_uint* bins [[buffer(0)]],
    constant LuminanceUniforms& u [[buffer(1)]],
    uint2 gid [[thread_position_in_grid]],
    uint tid [[thread_index_in_threadgroup]]
) {
    threadgroup atomic_uint counted[RT_LUMINANCE_BINS];
    if (tid < uint(RT_LUMINANCE_BINS)) atomic_store_explicit(&counted[tid], 0u, memory_order_relaxed);
    threadgroup_barrier(mem_flags::mem_threadgroup);
    const uint2 size = uint2(scene.get_width(), scene.get_height());
    const uint2 px = gid * uint(u.stride);
    if (px.x < size.x && px.y < size.y) {
        const float l = dot(scene.read(px).rgb, float3(0.2126, 0.7152, 0.0722));
        const int b = l > 1e-12 ? clamp(int((log2(l) - u.log2Min) * u.binsPerStop), 0, RT_LUMINANCE_BINS - 1) : 0;
        const float2 d = (float2(px) + 0.5) / float2(size) - 0.5;
        const float fall = 1.0 - smoothstep(0.0, 0.7071, length(d));
        atomic_fetch_add_explicit(&counted[b], 16u + uint(float(u.centreWeight) * fall + 0.5), memory_order_relaxed);
    }
    threadgroup_barrier(mem_flags::mem_threadgroup);
    if (tid >= uint(RT_LUMINANCE_BINS)) return;
    const uint n = atomic_load_explicit(&counted[tid], memory_order_relaxed);
    if (n > 0u) atomic_fetch_add_explicit(&bins[tid], n, memory_order_relaxed);
}
