// --- Shared surface shading ---

// Material values after the per-draw uniforms / per-instance data are resolved;
// the only thing that differs between the two fragment entry points.
struct SurfaceMaterial {
    float3 albedo;
    float metallic;
    float roughness;
    float opacity;
    uint flags;
    float3 emission;
    uint textureFlags;
};

struct SurfaceGeometry {
    float3 worldPosition;
    float3 worldNormal;
    float3 worldTangent;
    float2 texcoord;
    float3 vertexColor;   // the emission tint, and a lit pane's packed glass + lit tint
};

GBufferOut shadeSurface(SurfaceGeometry geom, SurfaceMaterial mat,
                         constant CameraUniforms& camera,
                         device const LightUniforms& lightData,
                         constant ShadowUniforms& shadowData,
                         constant ProbeUniforms& probeParams,
                         device const GPUReflectionProbe* probes,
                         constant EnvUniforms& env,
                         depth2d_array<float> shadowMap,
                         texturecube_array<float> cubemapArray,
                         texture2d<float> brdfLUT,
                         texture2d<float> albedoMap,
                         texture2d<float> metalRoughMap,
                         texture2d<float> normalMap,
                         texture2d<float> aoMap,
                         texture2d<float> emissiveMap,
                         texturecube<float> prefilteredEnv,
                         texturecube<float> irradianceEnv,
                         sampler shadowSampler,
                         sampler envSampler,
                         sampler texSampler) {
    // Shadow debug view: the sun's shadow factor as grayscale (white = lit,
    // black = shadowed), to inspect the shadow path in isolation.
    if (shadowData.debugShadow == 5) {
        float viewDepth = -(camera.view * float4(geom.worldPosition, 1.0)).z;
        float s = 1.0;
        for (uint i = 0; i < uint(lightData.lightCount); i++) {
            if (lightData.lights[i].type == LightType_Directional &&
                lightData.lights[i].shadowMapIndex >= 0) {
                s = computeShadow(shadowMap, shadowSampler,
                                  geom.worldPosition,
                                  normalize(geom.worldNormal), viewDepth, shadowData);
                break;
            }
        }
        GBufferOut dbg;
        dbg.color = float4(s, s, s, 1.0);
        dbg.viewNormal = float4(0.5, 0.5, 1.0, 1.0);
        return dbg;
    }

    float3 albedo = mat.albedo;
    float mtl = mat.metallic;
    float rough = mat.roughness;
    float3 emit = mat.emission;
    // FLAG_EMISSIVE_VERTEX_TINT (32): the vertex colour tints the emission (the entry
    // points leave the albedo untinted for it).
    // A LIT PANE packs its glass and its lit tint in the vertex colour -- mirrors mesh.frag (litPaneColour).
    float3 paneTint = geom.vertexColor;
    if ((mat.flags & MaterialFlag_EmissiveVertexTint) && (mat.flags & MaterialFlag_InteriorMap)) {
        int3 by = int3(round(clamp(geom.vertexColor, 0.0, 1.0) * 255.0));
        int li = (by.r & 1) | ((by.g & 1) << 1) | ((by.b & 1) << 2);
        if (li > 0) {
            const float3 kLit[7] = {float3(1.00, 0.96, 0.88), float3(0.82, 0.90, 1.00), float3(1.00, 0.82, 0.58),
                                    float3(1.00, 0.72, 0.42), float3(1.00, 0.86, 0.64), float3(0.80, 0.88, 1.00),
                                    float3(0.72, 1.00, 0.78)};
            paneTint = kLit[li - 1];
            albedo = float3(by & int3(~1)) / 255.0;
        }
    }
    if (mat.flags & MaterialFlag_EmissiveVertexTint) emit *= paneTint;
    // FLAG_INTERIOR_MAP (bit 16): a virtual room behind the pane — mirrors
    // mesh.frag (see there for the layout of the room atlas in the albedo slot).
    const bool interiorMap = (mat.flags & MaterialFlag_InteriorMap) != 0u;
    if (interiorMap) {
        float3 Ng = normalize(geom.worldNormal);
        float3 Tg = geom.worldTangent - Ng * dot(geom.worldTangent, Ng);
        Tg = dot(Tg, Tg) > 1e-8 ? normalize(Tg) : float3(1.0, 0.0, 0.0);
        float3 Bg = cross(Tg, Ng);
        float3 vIn = normalize(geom.worldPosition - camera.cameraPosition);
        // The room in metres (mirrors mesh.frag): 3 m wide, a storey tall
        // (the storey height rides in the tangent's length), 4 m deep.
        float storeyH = clamp(length(geom.worldTangent), 1.0, 8.0);
        float3 d = float3(dot(vIn, Tg) / 3.0, dot(vIn, Bg) / storeyH, dot(vIn, Ng));
        d.z = min(d.z, -1e-3);
        const float depth = 4.0;
        float3 o = float3(fract(geom.texcoord.x), geom.texcoord.y, 0.0);
        float3 bound = float3(d.x > 0.0 ? 1.0 : 0.0, d.y > 0.0 ? 1.0 : 0.0, -depth);
        float3 tt = (bound - o) / d;
        float t = min(tt.x, min(tt.y, tt.z));
        float3 p = o + d * t;
        float3 roomCorner = geom.worldPosition - Tg * (o.x * 3.0) - Bg * (o.y * storeyH);
        float3 cellv = floor(roomCorner * 2.0 + 0.5);
        float rnd = fract(sin(dot(cellv, float3(12.9898, 78.233, 37.719))) * 43758.5453);
        float rnd2 = fract(sin(dot(cellv, float3(39.3467, 11.135, 83.155))) * 24634.6345);
        bool office = paneTint.b >= paneTint.r;
        float roomIdx = floor(rnd * 8.0) + (office ? 0.0 : 8.0);
        float2 tileO = float2(fmod(roomIdx, 4.0), floor(roomIdx / 4.0)) * 0.25;
        float2 faceUV;
        float2 faceO;
        if (t == tt.z) { faceUV = float2(p.x, 1.0 - p.y); faceO = float2(0.0, 0.0); }
        else if (t == tt.y) { faceUV = float2(p.x, -p.z / depth); faceO = d.y > 0.0 ? float2(0.125, 0.0) : float2(0.0, 0.125); }
        else { faceUV = float2(-p.z / depth, 1.0 - p.y); faceO = float2(0.125, 0.125); }
        float2 uvA = tileO + faceO + clamp(faceUV, 0.012, 0.988) * 0.125;
        float3 roomLight = albedoMap.sample(texSampler, uvA).rgb;
        if (rnd2 < 0.3) {
            float slat = fract(geom.texcoord.y * 12.0);
            roomLight *= 0.30 + 0.70 * smoothstep(0.30, 0.40, slat);
        }
        emit *= roomLight;
    }
    float ao = 1.0;
    float mapAlpha = 1.0;   // FLAG_ALPHA_FROM_MAP (64): the albedo map's alpha shapes the fragment
    uint tf = mat.textureFlags;
    if ((tf & 1u) && !interiorMap) {
        float4 base = albedoMap.sample(texSampler, geom.texcoord);
        // Alpha-cut foliage (FLAG_ALPHA_TEST): drop fragments under the leaf
        // silhouette so cards stay crisp in the opaque pass.
        if ((mat.flags & MaterialFlag_AlphaTest) && base.a < 0.5) discard_fragment();
        if (mat.flags & MaterialFlag_AlphaFromMap) mapAlpha = base.a;
        albedo *= base.rgb;
    }
    if (tf & 2u) {
        float4 mr = metalRoughMap.sample(texSampler, geom.texcoord);
        rough *= mr.g;
        mtl *= mr.b;
    }
    if (tf & 8u) ao = aoMap.sample(texSampler, geom.texcoord).r;
    if (tf & 16u) emit *= emissiveMap.sample(texSampler, geom.texcoord).rgb;
    if (!(tf & 1u) && (mat.flags & MaterialFlag_Checkerboard)) albedo = applyCheckerboard(albedo, geom.worldPosition);
    // Procedural surface library: a Surface id packed into flag bits 8..15
    // (brick/concrete/asphalt/...) shades the facade in world space — but only
    // when there's no baked albedo map, so a textured material (which keeps the
    // flag as provenance for save/load) lets its textures drive the look.
    uint surfId = (mat.flags >> 8) & 0xFFu;
    if (surfId != 0u && !(tf & 1u))
        albedo = applySurface(surfId, albedo, geom.worldPosition, normalize(geom.worldNormal),
                              geom.texcoord, camera.windTime);

    float3 normal = normalize(geom.worldNormal);
    if (tf & 4u) {
        float3 T = normalize(geom.worldTangent - normal * dot(normal, geom.worldTangent));
        float3 B = cross(normal, T);
        float3 tsNormal = normalMap.sample(texSampler, geom.texcoord).xyz * 2.0 - 1.0;
        normal = normalize(T * tsNormal.x + B * tsNormal.y + normal * tsNormal.z);
    }
    // Procedural relief for surfaces with no baked normal/roughness map (road,
    // water, terrain). Lives with each material in surface_*.metal.
    applySurfaceRelief(surfId, geom.worldPosition, geom.texcoord, camera.windTime,
                       camera.cameraPosition, normal, rough);
    float3 viewDir = normalize(camera.cameraPosition - geom.worldPosition);
    // FLAG_FRONT_ONLY (128): the back of this surface does not exist.
    if ((mat.flags & MaterialFlag_FrontOnly) && dot(normal, viewDir) < 0.0) discard_fragment();
    float NdotV = max(dot(normal, viewDir), 0.0);

    // Albedo debug view: output the final material color (after texture + tint),
    // before any lighting, to isolate material vs lighting issues.
    if (shadowData.debugShadow == 6) {
        GBufferOut dbg;
        dbg.color = float4(albedo, 1.0);
        dbg.viewNormal = float4(0.5, 0.5, 1.0, 1.0);
        return dbg;
    }

    // Cascade debug view: tint each fragment by which shadow cascade it lands in
    // (red/green/blue/yellow for 0..3) so the cascade fit is visible on-device.
    if (shadowData.debugShadow == 8) {
        float viewDepth = -(camera.view * float4(geom.worldPosition, 1.0)).z;
        int count = max(shadowData.cascadeCount, 1);
        int c = count - 1;
        for (int i = 0; i < count; i++) {
            if (viewDepth < shadowData.cascadeSplit[i]) { c = i; break; }
        }
        float3 tint = (c == 0) ? float3(1.0, 0.4, 0.4)
                    : (c == 1) ? float3(0.4, 1.0, 0.4)
                    : (c == 2) ? float3(0.4, 0.4, 1.0)
                               : float3(1.0, 1.0, 0.4);
        GBufferOut dbg;
        dbg.color = float4(tint, 1.0);
        dbg.viewNormal = float4(0.5, 0.5, 1.0, 1.0);
        return dbg;
    }

    // Sun shadow visibility, evaluated once. Artistic response (ADR-0017
    // Phase 2): occlusion lerps toward the shadow tint; `strength` scales the
    // direct-light occlusion, `ambientStrength` scales how much the same
    // shadow darkens the environment terms — without that, an HDR sky fills
    // shadows right back in through the (otherwise unshadowed) ambient path.
    float sunV = 1.0;
    float viewDepth = -(camera.view * float4(geom.worldPosition, 1.0)).z;
    for (int i = 0; i < lightData.lightCount && i < RT_MAX_LIGHTS; i++) {
        if (lightData.lights[i].shadowMapIndex >= 0) {
            sunV = computeShadow(shadowMap, shadowSampler,
                                 geom.worldPosition, normal, viewDepth, shadowData);
            break;
        }
    }
    float3 directShadow  = mix(float3(1.0), shadowData.shadowTint,
                               (1.0 - sunV) * shadowData.shadowStrength);
    float3 ambientShadow = mix(float3(1.0), shadowData.shadowTint,
                               (1.0 - sunV) * shadowData.ambientStrength);

    float3 reflectDir = reflect(-viewDir, normal);
    float3 f0 = mix(float3(0.04), albedo, mtl);

    // Unified environment path (ADR-0017 Phase 3): irradiance for ambient,
    // GGX-prefiltered radiance weighted by the split-sum BRDF LUT for
    // specular, with local reflection probes blended on top when present.
    float3 envDiffuse = envIrradiance(normal, env, irradianceEnv, envSampler,
                                      lightData);
    float3 envReflection = envPrefilteredRadiance(reflectDir, normal, 0.0, env,
                                                  prefilteredEnv, envSampler,
                                                  lightData);
    float3 envSpecular;
    if (probeParams.probeCount > 0) {
        envSpecular = sampleReflectionProbes(geom.worldPosition, reflectDir,
                                              rough, normal, NdotV, f0,
                                              probes, probeParams,
                                              cubemapArray, brdfLUT,
                                              prefilteredEnv, env, envSampler,
                                              lightData);
    } else {
        float2 brdf = brdfLUT.sample(envSampler, float2(NdotV, rough)).rg;
        float3 prefiltered = envPrefilteredRadiance(reflectDir, normal, rough,
                                                    env, prefilteredEnv,
                                                    envSampler, lightData);
        envSpecular = (f0 * brdf.x + brdf.y) * prefiltered;
    }

    float3 directLight = evaluateLighting(geom.worldPosition, normal, viewDir,
                                           albedo, mtl, rough,
                                           f0, lightData, directShadow);

    float3 ambientDiffuse = albedo * envDiffuse * lightData.ambientTint
                          * lightData.ambientMultiplier * (1.0 - mtl) * ao;
    float3 color = emit + directLight
                 + (ambientDiffuse + envSpecular) * ambientShadow;

    float alpha = mat.opacity * mapAlpha;
    if (alpha < 1.0) {
        float fresnelTerm = fresnelSchlick(NdotV, 0.04);
        alpha = mix(alpha, 1.0, fresnelTerm);
        color += envReflection * fresnelTerm * 0.8;
    }

    // Aerial-perspective fog (mirrors the offline tracer's Scene::fog): lerp the
    // lit radiance toward the fog color by 1-exp(-density*dist), so distant
    // terrain dissolves into atmosphere and the far clip / LOD seams hide. Done
    // here in scene-referred linear space, before the composite exposure/tonemap.
    // With fogHeightFalloff > 0 the density decays with altitude and the optical
    // depth uses the closed-form integral of exp(-b*y) along the ray — low-lying
    // haze a high camera looks down THROUGH, not a distance white-out.
    if (lightData.skyModel > 0.5) {
        // Scattering sky (cinematic-sky): physically-based aerial perspective.
        // Per-channel Rayleigh + Mie optical depth along the ray (closed-form
        // integral of the exponential height profiles, flat-world — exact at
        // these distances), then the surface fades toward the sky radiance in
        // the view direction, sampled from the sky-baked prefiltered
        // environment cube (mip 1 softens the sun disc into a forward glow).
        // Distant terrain thus dissolves into exactly the sky it occludes:
        // bluer away from the sun, warmer toward it.
        float dist = length(geom.worldPosition - camera.cameraPosition);
        float3 rd = (geom.worldPosition - camera.cameraPosition) / max(dist, 1e-4);
        float bR = 1.0 / max(lightData.skyRayleighH, 1.0);
        float bM = 1.0 / max(lightData.skyMieH, 1.0);
        float odR = exp(-bR * camera.cameraPosition.y) *
                    (fabs(rd.y) > 1e-4 ? (1.0 - exp(-bR * rd.y * dist)) / (bR * rd.y)
                                       : dist);
        float odM = exp(-bM * camera.cameraPosition.y) *
                    (fabs(rd.y) > 1e-4 ? (1.0 - exp(-bM * rd.y * dist)) / (bM * rd.y)
                                       : dist);
        float3 tau = (lightData.skyRayleighBeta * max(odR, 0.0)
                    + lightData.skyMieBeta * max(odM, 0.0)) * lightData.skyAerial;
        // AUTHORED FOG RIDES ON TOP (the P5 regression, docs/city-render-perf
        // R3: "the haze is off in practice"): aerial perspective at city
        // turbidity fades a 900 m ray 5-14% where the levels' authored exp fog
        // gave 63% — so P5's "aerial replaces fog" zeroed the atmosphere Glenn
        // tuned. The exp/height optical depth now ADDS to tau, and the fade
        // target is the sky the surface occludes (not the fixed fogColor), so
        // the haze stays color-correct at sunset and under the moon.
        if (lightData.fogDensity > 0.0) {
            float odF;
            if (lightData.fogHeightFalloff > 0.0) {
                float b = lightData.fogHeightFalloff;
                odF = lightData.fogDensity * exp(-b * camera.cameraPosition.y) *
                      (fabs(rd.y) > 1e-4
                           ? (1.0 - exp(-b * rd.y * dist)) / (b * rd.y)
                           : dist);
            } else {
                odF = lightData.fogDensity * dist;
            }
            tau += float3(max(odF, 0.0));
        }
        float3 tr = exp(-tau);
        float3 inscatter = (env.mode == 1)
            ? prefilteredEnv.sample(envSampler, rd, level(1.0)).rgb
            : sampleEnvironment(rd, lightData);   // pre-bake fallback (frame 0)
        color = color * tr + inscatter * (1.0 - tr);
    } else if (lightData.fogDensity > 0.0) {
        float dist = length(geom.worldPosition - camera.cameraPosition);
        float f;
        if (lightData.fogHeightFalloff > 0.0) {
            float b = lightData.fogHeightFalloff;
            float3 rd = (geom.worldPosition - camera.cameraPosition) / max(dist, 1e-4);
            float od = lightData.fogDensity * exp(-b * camera.cameraPosition.y) *
                       (fabs(rd.y) > 1e-4
                            ? (1.0 - exp(-b * rd.y * dist)) / (b * rd.y)
                            : dist);
            f = 1.0 - exp(-max(od, 0.0));
        } else {
            f = 1.0 - exp(-lightData.fogDensity * dist);
        }
        color = mix(color, lightData.fogColor, saturate(f));
    }

    // Exposure is applied once, uniformly, in the composite pass — sceneColor holds
    // linear scene-referred radiance, so do NOT pre-expose here.
    float3 viewN = normalize((camera.view * float4(normal, 0.0)).xyz);
    GBufferOut out;
    out.color = float4(color, alpha);
    // Pack perceptual roughness into .w so screen-space passes (SSR) can gate by
    // it — rough surfaces (ground, foliage) must not reflect like mirrors.
    out.viewNormal = float4(viewN * 0.5 + 0.5, rough);
    return out;
}
