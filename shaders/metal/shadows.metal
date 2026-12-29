// Shadow mapping: depth-only vertex stages for the shadow pass, and the PCF
// lookup used by the lit pass. The rasterization depth bias is applied on the
// shadow encoder (setDepthBias, driven by ShadowConfig::bias); the lookup-side
// controls (normalBias, pcfRadius) arrive via ShadowUniforms.

// Shadow depth-only vertex shaders (no fragment needed — Metal writes depth)
vertex float4 vertexShadow(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& lightCamera [[buffer(1)]],
    constant ModelUniforms& model [[buffer(2)]],
    uint vid [[vertex_id]]
) {
    float4 worldPos = model.model * float4(positionAt(vertices, vertexFloats, vid), 1.0);
    return lightCamera.viewProjection * worldPos;
}

vertex float4 vertexShadowInstanced(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& lightCamera [[buffer(1)]],
    const device GPUInstanceData* instances [[buffer(2)]],
    uint vid [[vertex_id]],
    uint iid [[instance_id]]
) {
    float4 worldPos = instances[iid].model * float4(positionAt(vertices, vertexFloats, vid), 1.0);
    return lightCamera.viewProjection * worldPos;
}

// A crowd body (crowd.metal), in the pose it is drawn in
vertex float4 vertexShadowCrowd(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& lightCamera [[buffer(1)]],
    device const float4x4* rows [[buffer(6)]],
    constant CrowdBody& body [[buffer(7)]],
    uint vid [[vertex_id]],
    uint row [[instance_id]]
) {
    const Vertex v = crowdVertex(vertexAt(vertices, vertexFloats, vid), body, rows, row);
    return lightCamera.viewProjection * crowdModel(rows, row) * float4(float3(v.position), 1.0);
}

// The leaf caster (ADR-0129; follows shaders/vulkan/mesh_shadow_alpha.vert/.frag): leaf cards cast dappled shade, not
// their solid rectangles, and one in a LOD band casts only on its side of the middle of each band edge, so a near
// tree and its far card never both cast. (A solid caster is kept or dropped whole, by the host.)
struct ShadowCutOut {
    float4 position [[position]];
    float3 worldPosition;
    float2 texcoord;
};

vertex ShadowCutOut vertexShadowCutInstanced(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& lightCamera [[buffer(1)]],
    const device GPUInstanceData* instances [[buffer(2)]],
    uint vid [[vertex_id]],
    uint iid [[instance_id]]
) {
    ShadowCutOut out;
    const float4 worldPos = instances[iid].model * float4(positionAt(vertices, vertexFloats, vid), 1.0);
    out.position = lightCamera.viewProjection * worldPos;
    out.worldPosition = worldPos.xyz;
    out.texcoord = texcoordAt(vertices, vertexFloats, vid);
    return out;
}

fragment void fragmentShadowCut(
    ShadowCutOut in [[stage_in]],
    constant ShadowCutUniforms& cut [[buffer(0)]],
    texture2d<float> albedoMap [[texture(3)]],
    sampler texSampler [[sampler(2)]]
) {
    const float alpha = albedoMap.sample(texSampler, in.texcoord).a;
    const float4 b = cut.lodBand;
    const float d = distance(in.worldPosition, cut.cameraPosition.xyz);
    if ((b.y > b.x && d < 0.5 * (b.x + b.y)) || (b.w > b.z && d >= 0.5 * (b.z + b.w))) discard_fragment();
    if (alpha < 0.5) discard_fragment();
}

// CDLOD terrain shadow caster (ADR-0036). Applies the SAME vertex morph as
// terrainVertexMain — by the MAIN camera distance (lightCamera.cameraPosition
// carries the real camera position; .viewProjection is the cascade's light VP) —
// so the caster geometry matches the morphed receiver exactly. Without this the
// un-morphed caster sits above the morphed surface and lit, sun-facing slopes
// self-shadow (acne).
vertex float4 terrainVertexShadow(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& lightCamera [[buffer(1)]],
    constant TerrainUniforms& terrain [[buffer(2)]],
    uint vid [[vertex_id]]
) {
    const Vertex v = vertexAt(vertices, vertexFloats, vid);
    float3 pos = float3(v.position);
    float3 morphTarget = float3(v.tangent);
    float dist = distance(lightCamera.cameraPosition, pos);
    float k = saturate((dist - terrain.morphStart) /
                       max(terrain.morphEnd - terrain.morphStart, 1e-3));
    float3 worldPos = float3(pos.x, mix(pos.y, morphTarget.y, k), pos.z);   // (the target's x, z: its normal)
    worldPos.y += snowRise(v.texcoord[0], terrain.snowRises);
    return lightCamera.viewProjection * float4(worldPos, 1.0);
}

// 3x3 PCF against one slice of the cascade array; pcfRadius spreads the taps.
float sampleShadowPCF(depth2d_array<float> shadowMap, sampler smp, uint slice,
                       float2 uv, float compareDepth, float texelSize,
                       float pcfRadius) {
    float shadow = 0.0;
    for (int y = -1; y <= 1; y++) {
        for (int x = -1; x <= 1; x++) {
            float2 offset = float2(x, y) * texelSize * pcfRadius;
            shadow += shadowMap.sample_compare(smp, uv + offset, slice, compareDepth);
        }
    }
    return shadow / 9.0;
}

// Visibility from one cascade: 1 = lit, 0 = shadowed (1 if outside the cascade
// bounds). The lookup point is pushed along the normal (normalBias) so the
// compare samples just off the surface, reducing acne on slopes.
// Where a point reads the sun's map: off its surface, on the sun's side, by the level's bias and 1.5 of the cascade's
// texels as the sun grazes it. (By a flat 2 cm, a wall the sun skims read its own neighbouring texels and striped itself.)
// Follows shaders/vulkan/lighting_common.glsl shadowLookup at ea0bca24.
float3 shadowLookup(float4x4 lightVP, float3 worldPos, float3 normal, constant ShadowUniforms& shadowData) {
    const float3 fromSun = normalize(float3(lightVP[0][2], lightVP[1][2], lightVP[2][2]));   // (the light's depth row)
    const float facing = dot(normal, fromSun);
    const float across = length(float3(lightVP[0][0], lightVP[1][0], lightVP[2][0]));        // (1 / the box's half width)
    const float texel = 2.0 / (float(shadowData.shadowMapSize) * max(across, 1e-6));         // metres
    return worldPos + (facing > 0.0 ? -normal : normal) *
                          (shadowData.normalBias + 1.5 * texel * sqrt(max(1.0 - facing * facing, 0.0)));
}

float sampleCascade(depth2d_array<float> shadowMap, sampler smp, uint slice,
                    float4x4 lightVP, float3 worldPos, float3 normal,
                    constant ShadowUniforms& shadowData) {
    float3 biasedPos = shadowLookup(lightVP, worldPos, normal, shadowData);
    float4 lightClip = lightVP * float4(biasedPos, 1.0);
    float3 ndc = lightClip.xyz / lightClip.w;
    float2 uv = ndc.xy * 0.5 + 0.5;
    uv.y = 1.0 - uv.y;  // Metal texture origin is top-left
    if (uv.x < 0 || uv.x > 1 || uv.y < 0 || uv.y > 1) return 1.0;
    // Outside the cascade's depth range (closer than its near plane or beyond its
    // far plane) the fragment isn't covered by this cascade — treat as lit, not
    // shadowed. Without this, terrain that pokes past the ortho far plane (tall
    // mountains, or the cascade fit sliding as the camera moves) reads as a hard
    // shadowed square. The forward-Z light depth is in [0,1].
    if (ndc.z < 0.0 || ndc.z > 1.0) return 1.0;
    float texelSize = 1.0 / float(shadowData.shadowMapSize);
    return sampleShadowPCF(shadowMap, smp, slice, uv, ndc.z, texelSize,
                           shadowData.pcfRadius);
}

// Cascaded shadow visibility. Selects the cascade by the fragment's view-space
// depth, then cross-fades into the next cascade over a small band before the
// split so the resolution change doesn't pop. 1 = lit, 0 = fully shadowed.
// THE SUN THROUGH GLASS (ADR-0658). A pane casts no depth shadow: the glass map holds, for each texel of a cascade, the
// depth of the pane nearest the sun and what of the sun it lets through. Follows shaders/vulkan/mesh_shadow_glass.frag
// at 186e8b6f and lighting_common.glsl glassSunShadow at ea0bca24.
struct GlassShadowOut {
    float4 position [[position]];
    float3 worldPosition;
    float opacity [[flat]];
    float3 toSun [[flat]];
};

vertex GlassShadowOut vertexShadowGlass(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& lightCamera [[buffer(1)]],
    const device GPUInstanceData* instances [[buffer(2)]],
    uint vid [[vertex_id]],
    uint iid [[instance_id]]
) {
    const float4 world = instances[iid].model * float4(positionAt(vertices, vertexFloats, vid), 1.0);
    const float4x4 vp = lightCamera.viewProjection;
    return GlassShadowOut{vp * world, world.xyz, instances[iid].opacity, normalize(float3(vp[0][2], vp[1][2], vp[2][2]))};
}

fragment uint2 fragmentShadowGlass(GlassShadowOut in [[stage_in]]) {
    const float3 n = cross(dfdx(in.worldPosition), dfdy(in.worldPosition));
    const float len = length(n);
    const float facing = len > 1e-12 ? abs(dot(n / len, in.toSun)) : 1.0;
    const float reflected = 0.04 + 0.96 * pow(1.0 - saturate(facing), 5.0);
    const float through = saturate((1.0 - 0.4 * saturate(in.opacity)) * (1.0 - reflected));
    // (pushed from the sun by the pane's own slope over a texel and the next, or a pane the sun skims stripes itself)
    const float slope = abs(dfdx(in.position.z)) + abs(dfdy(in.position.z));
    // (a float's bits, where Vulkan packs a colour: on an M3 what pack_float_to_unorm4x8 gives never reaches an integer
    // target, and the channel keeps its clear value)
    return uint2(as_type<uint>(in.position.z + 1.5 * slope), as_type<uint>(through));
}

// What of the sun the panes between here and the sun let through: 1 with none.
float glassSunShadow(texture2d_array<uint> glassMap, float3 worldPos, float3 normal, float viewDepth,
                      constant ShadowUniforms& shadowData) {
    const int count = shadowData.cascadeCount;
    if (count <= 0) return 1.0;
    int c = count - 1;
    for (int i = 0; i < count; ++i)
        if (viewDepth < shadowData.cascadeSplit[i]) { c = i; break; }
    const float4x4 vp = shadowData.cascadeViewProjection[c];
    const float4 clip = vp * float4(shadowLookup(vp, worldPos, normal, shadowData), 1.0);
    const float3 ndc = clip.xyz / clip.w;
    const float2 uv = float2(ndc.x, -ndc.y) * 0.5 + 0.5;
    if (any(uv < 0.0) || any(uv > 1.0) || ndc.z < 0.0 || ndc.z > 1.0) return 1.0;
    const int2 size = int2(glassMap.get_width(), glassMap.get_height());
    const float2 p = uv * float2(size) - 0.5;
    const int2 corner = int2(floor(p));
    const float2 f = p - float2(corner);
    float t[4];
    for (int k = 0; k < 4; ++k) {
        const uint2 pane = glassMap.read(uint2(clamp(corner + int2(k & 1, k >> 1), int2(0), size - 1)), uint(c)).xy;
        t[k] = ndc.z > as_type<float>(pane.x) + 3e-4 ? as_type<float>(pane.y) : 1.0;
    }
    return mix(mix(t[0], t[1], f.x), mix(t[2], t[3], f.x), f.y);
}

float computeShadow(depth2d_array<float> shadowMap, sampler smp,
                     float3 worldPos, float3 normal, float viewDepth,
                     constant ShadowUniforms& shadowData) {
    int count = shadowData.cascadeCount;
    if (count <= 0) return 1.0;

    int c = count - 1;
    for (int i = 0; i < count; i++) {
        if (viewDepth < shadowData.cascadeSplit[i]) { c = i; break; }
    }

    float v = sampleCascade(shadowMap, smp, uint(c),
                            shadowData.cascadeViewProjection[c],
                            worldPos, normal, shadowData);

    // Blend into the next cascade over the last 15% of this cascade's span.
    if (c + 1 < count) {
        float splitFar  = shadowData.cascadeSplit[c];
        float splitNear = (c == 0) ? 0.0 : shadowData.cascadeSplit[c - 1];
        float bandStart = mix(splitFar, splitNear, 0.15);
        if (viewDepth > bandStart) {
            float t = saturate((viewDepth - bandStart) / (splitFar - bandStart));
            float vNext = sampleCascade(shadowMap, smp, uint(c + 1),
                                        shadowData.cascadeViewProjection[c + 1],
                                        worldPos, normal, shadowData);
            v = mix(v, vNext, t);
        }
    } else {
        // Last cascade: fade shadow -> lit over its outer 20% so distant shadows
        // dissolve gracefully at the shadow-distance edge instead of popping off.
        float farSplit = shadowData.cascadeSplit[count - 1];
        float fadeStart = farSplit * 0.8;
        if (viewDepth > fadeStart) {
            float t = saturate((viewDepth - fadeStart) / (farSplit - fadeStart));
            v = mix(v, 1.0, t);
        }
    }
    return v;
}
