// REFLECTIONS NEAR THE CAMERA, BY RAYS (ADR-0376: close up traced, further away faked), after the screen-space ones and at
// half the picture's size. Each smooth pixel within `rays.x` metres sends its reflection into the near scene and shades
// what it meets, or takes the sky where it leaves. The lit pass took exactly that share of the sky's reflection out
// (lighting_surface.metal) and wrote its weight in the G-buffer; this puts it back, sharp. Then rayReflectSmooth filters
// it, and fragmentRayReflect adds it to the scene.
// All three then run again for the viewer's own near panes (ADR-0649): on window.metal's G-buffer and depth, `rays` holding
// the panes' rules and its w 2.
// Follows shaders/vulkan/rt_reflect.comp, rt_denoise.comp and rt_apply.comp at bda3be99.

float3 worldAt(constant CameraUniforms& camera, float2 uv, float depth) {
    const float4 w = camera.invViewProjection * float4(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, depth, 1.0);
    return w.xyz / w.w;
}

kernel void rayReflect(
    constant CameraUniforms& camera [[buffer(0)]],
    device const LightUniforms& lightData [[buffer(1)]],
    constant ClusterUniforms& clusters [[buffer(2)]],
    device const GPUClusterLight* lampData [[buffer(3)]],
    device const uint* lampCells [[buffer(4)]],
    device const uint* lampIndices [[buffer(5)]],
    raytracing::instance_acceleration_structure nearScene [[buffer(6)]],
    device const RaySurface* surfaces [[buffer(7)]],
    constant RainUniforms& rainState [[buffer(8)]],
    constant EnvUniforms& env [[buffer(9)]],
    device const ReflectProbes& reflectProbes [[buffer(10)]],
    texture2d<float, access::read> depthTex [[texture(0)]],
    texture2d<float, access::read> gbuffer [[texture(1)]],
    texture2d<float, access::write> raw [[texture(2)]],
    texture2d<float> cloudMap [[texture(3)]],
    depth2d<float> rainMap [[texture(4)]],
    texture2d<float> none [[texture(5)]],
    texturecube<float> sky [[texture(6)]],
    texturecube_array<float> reflectLight [[texture(7)]],
    sampler compare [[sampler(0)]],
    sampler envSampler [[sampler(1)]],
    uint2 at [[thread_position_in_grid]]
) {
    const uint2 size = uint2(raw.get_width(), raw.get_height());
    if (any(at >= size)) return;
    raw.write(float4(0.0), at);   // (nothing to add, unless the ray says otherwise)
    const uint2 full = uint2(depthTex.get_width(), depthTex.get_height());
    const float2 uv = (float2(at) + 0.5) / float2(size);
    const uint2 px = min(uint2(uv * float2(full)), full - 1u);
    const float depth = depthTex.read(px).x;
    const float4 g = gbuffer.read(px);
    const float roughness = gbufRoughness(g);
    if (depth <= 0.0 || gbufSpecular(g) <= 0.0 || roughness > camera.rays.z) return;
    const float3 P = worldAt(camera, uv, depth);
    const float camDist = distance(P, camera.cameraPosition);
    if (camDist > camera.rays.x) return;
    const float3 N = gbufNormal(g), R = reflect(normalize(P - camera.cameraPosition), N);

    LampLists lamps = {&clusters, lampData, lampCells, lampIndices};
    lamps.aroundCamera = (uint(lightData.glass.w) & 4u) != 0u;   // (`overlay hitlook`)
    lamps.nearest = 0.3;   // (a lamp head's size: a hit is lit from no nearer)
    Rain rain = {rainState, rainMap, compare, sampler2D{none}, lightData, lamps, GiProbes{}};
    const RayWorld world = {nearScene, surfaces, lightData, lamps, rain, cloudMap};
    // (it leaves from a little off the surface, so as not to meet that again: 3 cm from 10 m away, where the depth is no
    // finer, and close up a few mm, or a badge on a cap's peak would be skipped)
    const float off = max(0.03 * saturate(camDist / 10.0), 0.001);
    const SceneHit hit = sceneTracer(false, raytracing::triangle_cull_mode::back)
                             .intersect(raytracing::ray(P + N * off, R, off * 0.7, camera.rays.x * 2.0), nearScene, RAY_OPAQUE);
    // What is further than the near scene, by the probes' picture of it, or the sky
    const StreetProbes street = {reflectProbes, reflectLight};
    const auto far = [&](float3 from, float3 dir, float3 n, float rough, bool indoor) {
        return street.reflection(from, dir, rough, envPrefilteredRadiance(dir, n, rough, env, sky, envSampler, lightData), indoor);
    };
    float3 light;
    if (hit.type != raytracing::intersection_type::none) {
        const HitSurface h = world.surfaceAt(hit, R, 0.002 + roughness * roughness);   // (about a pixel, and the blur of the mirror)
        light = world.shade(h, R, world.skyFill(h) * lightData.ambientTint * lightData.ambientMultiplier);
        // A metal has no light of its own but what it mirrors: without that, gold seen in a mirror is black
        if (h.metallic > 0.0) light += h.albedo * h.metallic * far(h.P, reflect(R, h.N), h.N, h.rough, h.indoor);
        light *= exp(-0.00002 * hit.distance);   // the air between
    } else {
        light = far(P, R, N, roughness, gbufIndoor(g));
    }
    const float share = rayShare(camera, camDist, roughness);
    raw.write(float4(light * gbufTint(g) * (gbufSpecular(g) * share * lightData.preExposure), share), at);
}

// ONE RAY A PIXEL catches a bright window's edge here and misses it there, so each takes the 5 x 5 round it: by distance,
// by how alike the surfaces are, and down by brightness, so a lone very bright one cannot flash. Where the rays answer,
// the screen-space reflection stands back by the same share.
kernel void rayReflectSmooth(
    constant CameraUniforms& camera [[buffer(0)]],
    texture2d<float, access::read> depthTex [[texture(0)]],
    texture2d<float, access::read> gbuffer [[texture(1)]],
    texture2d<float, access::read> raw [[texture(2)]],
    texture2d<float, access::write> out [[texture(3)]],
    texture2d<float, access::read_write> screenSpace [[texture(4)]],
    uint2 at [[thread_position_in_grid]]
) {
    const int2 size = int2(out.get_width(), out.get_height()), px = int2(at);
    if (any(px >= size)) return;
    const float4 c = raw.read(at);
    if (c.a <= 0.0) { out.write(float4(0.0), at); return; }
    const uint2 full = uint2(depthTex.get_width(), depthTex.get_height());
    const float2 uv = (float2(px) + 0.5) / float2(size);
    const uint2 own = min(uint2(uv * float2(full)), full - 1u);
    const float3 N = gbufNormal(gbuffer.read(own));
    const float dC = distance(worldAt(camera, uv, depthTex.read(own).x), camera.cameraPosition);
    float3 sum = float3(0.0);
    float weight = 0.0;
    for (int y = -2; y <= 2; ++y) {
        for (int x = -2; x <= 2; ++x) {
            const int2 q = px + int2(x, y);
            if (any(q < 0) || any(q >= size)) continue;
            const float4 s = raw.read(uint2(q));
            if (s.a <= 0.0) continue;
            const float2 there = (float2(q) + 0.5) / float2(size);
            const uint2 texel = min(uint2(there * float2(full)), full - 1u);
            const float dS = distance(worldAt(camera, there, depthTex.read(texel).x), camera.cameraPosition);
            const float3 light = s.rgb / max(s.a, 1e-3);
            float w = exp(-float(x * x + y * y) / 4.5) * pow(max(dot(N, gbufNormal(gbuffer.read(texel))), 0.0), 16.0) *
                      exp(-abs(dS - dC) / max(0.03 * dC, 0.05));
            w /= 1.0 + dot(light, float3(0.2126, 0.7152, 0.0722));
            sum += w * light;
            weight += w;
        }
    }
    const float3 light = weight > 0.0 ? sum / weight : c.rgb / max(c.a, 1e-3);
    out.write(float4(light * c.a, c.a), at);
    if (camera.rays.w > 1.5) return;   // (a pane's: the surface behind it keeps its own)
    const float4 ssr = screenSpace.read(at);
    screenSpace.write(float4(ssr.rgb, ssr.a * (1.0 - c.a)), at);
}

// Added to the scene at its full size (the pipeline's blend adds): the four half-size texels round a pixel, each by how
// near its distance is to the pixel's own, so a window bar does not take the pane's beside it.
fragment float4 fragmentRayReflect(
    CompositeOut in [[stage_in]],
    constant CameraUniforms& camera [[buffer(0)]],
    texture2d<float, access::read> depthTex [[texture(0)]],
    texture2d<float, access::read> rays [[texture(1)]]
) {
    const uint2 full = uint2(depthTex.get_width(), depthTex.get_height());
    const int2 size = int2(rays.get_width(), rays.get_height());
    const float2 p = in.uv * float2(size) - 0.5, f = fract(p);
    const int2 base = int2(floor(p));
    float4 texel[4];
    float any = 0.0;
    for (int k = 0; k < 4; ++k) {
        texel[k] = rays.read(uint2(clamp(base + int2(k & 1, k >> 1), int2(0), size - 1)));
        any += texel[k].a;
    }
    const float depth = depthTex.read(uint2(in.position.xy)).x;
    if (any <= 0.0 || depth <= 0.0) discard_fragment();
    const float dist = distance(worldAt(camera, in.uv, depth), camera.cameraPosition);
    float3 sum = float3(0.0);
    float weight = 0.0;
    for (int k = 0; k < 4; ++k) {
        const int2 o = int2(k & 1, k >> 1);
        const float2 there = (float2(clamp(base + o, int2(0), size - 1)) + 0.5) / float2(size);
        const float d = depthTex.read(min(uint2(there * float2(full)), full - 1u)).x;
        const float dS = d > 0.0 ? distance(worldAt(camera, there, d), camera.cameraPosition) : 1e6;
        const float w = (o.x == 1 ? f.x : 1.0 - f.x) * (o.y == 1 ? f.y : 1.0 - f.y) * exp(-abs(dS - dist) / max(0.03 * dist, 0.05));
        sum += w * texel[k].rgb;
        weight += w;
    }
    return float4(weight > 1e-5 ? sum / weight : float3(0.0), 0.0);
}
