// --- Material features ---
// What any surface can switch on (RenderMaterial, ADR-0098): textures laid in the world from three sides, each copy a
// little its own, a layer settled on top. And the two-mapping bark blend (FLAG_UV_BLEND, ADR-0183).
// Follows shaders/vulkan/mesh.frag at cc84070.

float featureHash(float3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.zyx + 31.32);
    return fract((p.x + p.y) * p.z);
}
float4 triplanarSample(texture2d<float> t, sampler s, float3 p, float3 w) {
    return t.sample(s, p.zy) * w.x + t.sample(s, p.xz) * w.y + t.sample(s, p.xy) * w.z;
}
// Each side's relief applied in its own plane.
float3 triplanarNormal(texture2d<float> t, sampler s, float3 p, float3 n, float3 w, float strength) {
    const float2 tx = (t.sample(s, p.zy).xy * 2.0 - 1.0) * strength;
    const float2 ty = (t.sample(s, p.xz).xy * 2.0 - 1.0) * strength;
    const float2 tz = (t.sample(s, p.xy).xy * 2.0 - 1.0) * strength;
    return normalize(n + float3(0.0, tx.y, tx.x) * w.x + float3(ty.x, 0.0, ty.y) * w.y + float3(tz.x, tz.y, 0.0) * w.z);
}

// The albedo and normal maps laid in WORLD space, a tile every triplanarScale metres, from three sides by the normal:
// nothing stretches and no UVs are needed. Clears the bits of the maps it read from `tf`. Returns the albedo map's
// alpha, a height (0.5 without one), for the top layer.
float featureTriplanar(constant DrawUniforms& draw, texture2d<float> albedoMap, texture2d<float> normalMap, sampler s,
                       float3 worldPos, float3 origin, thread uint& tf, thread float3& albedo, thread float3& normal) {
    float height = 0.5;
    if (draw.featureMap.x <= 0.0) return height;
    float3 w = pow(abs(normal), float3(4.0));
    w /= (w.x + w.y + w.z);
    // (each copy reads its own patch of the texture)
    const float a = featureHash(origin + float3(0.17, 0.0, 0.0)), b = featureHash(origin * 1.37 + float3(5.3));
    const float3 shift = draw.featureMap.y > 0.0 ? float3(a, b, fract(a * 7.13)) * 37.0 : float3(0.0);
    const float3 p = (worldPos + shift) / draw.featureMap.x;
    if (tf & 1u) {
        const float4 c = triplanarSample(albedoMap, s, p, w);
        albedo *= pow(c.rgb, float3(2.2));   // (these maps are gamma-encoded)
        height = c.a;
    }
    if (tf & 4u)
        normal = triplanarNormal(normalMap, s, p, normal, w, draw.featureStrength.x > 0.0 ? draw.featureStrength.x : 1.0);
    tf &= ~5u;
    return height;
}

// Each copy its own brightness, a touch warmer or cooler.
float3 featureVariation(constant DrawUniforms& draw, float3 origin, float3 albedo) {
    const float amount = draw.featureMap.y;
    if (amount <= 0.0) return albedo;
    const float a = featureHash(origin + float3(0.17, 0.0, 0.0)), b = featureHash(origin * 1.37 + float3(5.3));
    const float3 warmCool = mix(float3(1.06, 1.0, 0.93), float3(0.94, 1.0, 1.07), b);
    return albedo * (1.0 + amount * (a - 0.5) * 0.7) * mix(float3(1.0), warmCool, min(amount, 1.0));
}

// THE TOP LAYER: moss, snow or dust on what looks up, broken by noise, settling first into the texture's low spots and
// mottled into lighter tufts and darker hollows.
void featureTopLayer(constant DrawUniforms& draw, float3 wp, float3 normal, float height,
                     thread float3& albedo, thread float& rough) {
    const float amount = draw.featureMap.z, threshold = draw.featureMap.w;
    if (amount <= 0.0) return;
    const float scale = max(draw.featureTop.w, 0.05);
    const float nz = fbm2(wp.x / scale + wp.y * 0.13, wp.z / scale - wp.y * 0.11);
    const float up = normal.y + (nz - 0.5) * 0.55 + (0.5 - height) * 0.4;
    float t = clamp(smoothstep(threshold - 0.2, threshold + 0.2, up) * amount, 0.0, 1.0);
    const float fine = vnoise2(wp.x * 9.0 + wp.y * 3.1, wp.z * 9.0 - wp.y * 2.7);
    t *= smoothstep(0.15, 0.55, fine + t * 0.6);
    albedo = mix(albedo, draw.featureTop.rgb * (0.65 + 0.35 * nz + 0.45 * fine), t);
    rough = mix(rough, 1.0, t);
}

// A normal map's relief with no mesh tangent: its frame from how the position and the UV change across the screen.
float3 derivedTangent(float3 N, float3 posDx, float3 posDy, float2 uvDx, float2 uvDy) {
    float3 T = cross(posDy, N) * uvDx.x + cross(N, posDx) * uvDy.x;
    T -= N * dot(N, T);
    // (the screen's y runs down, so across and down turn against the normal: without this every bump was a dent)
    T *= sign(dot(N, cross(posDx, posDy)));
    return dot(T, T) < 1e-20 ? float3(0.0) : normalize(T);   // (nothing: the uv stands still here)
}
float3 derivedNormal(float3 N, float3 posDx, float3 posDy, float2 uvDx, float2 uvDy, float3 tsN) {
    const float3 T = derivedTangent(N, posDx, posDy, uvDx, uvDy);
    if (all(T == 0.0)) return N;
    return normalize(T * tsN.x + cross(N, T) * tsN.y + N * tsN.z);
}
