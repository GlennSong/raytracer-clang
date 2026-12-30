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
    float3 worldTangent;  // FLAG_UV_BLEND: a second UV (xy) and its weight (z)
    float2 texcoord;
    float3 vertexColor;   // the emission tint, and a lit pane's packed glass + lit tint
    float2 pixel;         // the fragment's place on the screen, for the dithered cuts
    float2 groundXZ;      // FLAG_GRASS: its ground's normal, x and z
    float3 origin;        // where its model stands
    float wet;            // how wet a person is
};

// The cuts and the foliage lighting below follow shaders/vulkan/mesh.frag at cc84070.

// FLAG_LOD_BAND (ADR-0129): is this pixel cut? Drawn only inside a distance band, dithered at its edges on a 4x4 Bayer
// grid. A fade-out keeps the pixels under its threshold and a fade-in those above, so a model going and its stand-in
// arriving over the same band split every pixel between them.
bool outsideLodBand(uint flags, float4 band, float dist, float2 pixel) {
    if (!(flags & MaterialFlag_LodBand)) return false;
    const float bayer[16] = {0.0, 8.0, 2.0, 10.0, 12.0, 4.0, 14.0, 6.0, 3.0, 11.0, 1.0, 9.0, 15.0, 7.0, 13.0, 5.0};
    const int2 q = int2(pixel) & 3;
    const float threshold = (bayer[q.y * 4 + q.x] + 0.5) / 16.0;
    return (band.y > band.x && smoothstep(band.x, band.y, dist) <= 1.0 - threshold) ||
           (band.w > band.z && 1.0 - smoothstep(band.z, band.w, dist) <= threshold);
}

// The alpha an alpha-cut surface is cut by (under 0.5 is gone). A thin blade's alpha averages away down the mips, so
// grass and tree cards take it back (Golus); and a tree card seen edge-on is a sliver, so it thins away as the view
// grazes it (ADR-0190). `faceN` is the triangle's own face: a card's normals are bent out of the crown.
float leafCut(float alpha, float mip, uint flags, uint textureFlags, float3 worldNormal, float3 faceN, float3 toEye) {
    const bool treeCard = (flags & (MaterialFlag_LodBand | MaterialFlag_Foliage)) != 0u;
    if (treeCard || (flags & MaterialFlag_Grass)) alpha *= 1.0 + max(mip, 0.0) * 0.3;
    if ((flags & MaterialFlag_LodBand) && (textureFlags & 4u) && abs(worldNormal.y) > 0.9)
        alpha *= smoothstep(0.12, 0.42, abs(normalize(toEye).y));   // (an impostor's flat top card)
    else if (treeCard && dot(faceN, faceN) > 1e-20)
        alpha *= smoothstep(0.08, 0.3, abs(dot(normalize(faceN), normalize(toEye))));
    return alpha;
}

// THE AMBIENT OCCLUSION AT THIS PIXEL (ADR-0651): computed before the lit pass from the depth prepass (post_ao.metal), at
// a smaller size: r the share of the sky seen, g how far away the surface it was worked out for is. Read as a bilinear
// upsample that keeps only the texels found at this surface's own depth: a pane of glass in front of a wall, a blade of
// grass, a thing past the prepass's reach match none and take none (1). Plain white is "off".
// Follows shaders/vulkan/mesh.frag sceneOcclusion at cc84070.
// `matched` 0: nothing there was at this surface's depth, so none was found for it (view 17)
float sceneOcclusion(texture2d<float> map, float2 pixel, float depth, constant CameraUniforms& camera, thread float& matched) {
    matched = 1.0;
    if (camera.screenSize.x < 1.0) return 1.0;   // (a reflection probe's bake has no screen)
    const int2 size = int2(map.get_width(), map.get_height());
    const float2 p = pixel / camera.screenSize * float2(size) - 0.5;
    const float2 base = floor(p), f = p - base;
    float sum = 0.0, wsum = 0.0;
    for (int k = 0; k < 4; ++k) {
        const int2 o = int2(k & 1, k >> 1);
        const float2 t = map.read(uint2(clamp(int2(base) + o, int2(0), size - 1))).rg;
        const float bilinear = (o.x == 1 ? f.x : 1.0 - f.x) * (o.y == 1 ? f.y : 1.0 - f.y);
        // (the same surface: within 3% of the distance, and 5 cm up close)
        const float same = t.y > 0.0 ? max(0.0, 1.0 - abs(t.y - depth) / (0.03 * depth + 0.05)) : 0.0;
        sum += t.x * bilinear * same;
        wsum += bilinear * same;
    }
    matched = saturate(wsum);
    return wsum > 1e-4 ? sum / wsum : 1.0;
}

// A TYRE'S TREAD (vehicle_lamps.h kTreadTagBase, ADR-0763): how high the rubber stands, 0 a groove's floor .. 1 the
// face. a = 0..1 across, p = pitches round, soft = a pixel's own size in each.
float treadHeight(float a, float p, float2 soft) {
    const float rib = floor(a * 5.0);
    const float g = abs(fract(a * 5.0 + 0.5) - 0.5) / 5.0;
    const float inside = step(0.1, a) * step(a, 0.9);
    const float ring = mix(1.0, smoothstep(0.012, 0.024 + soft.x, g), inside);
    const float slant = (rib - 2.0) * (a * 5.0 - rib - 0.5) * 0.35;
    const float s = abs(fract(p + rib * 0.5 + slant + 0.5) - 0.5);
    return min(ring, smoothstep(0.05, 0.11 + soft.y, s));
}

GBufferOut shadeSurface(SurfaceGeometry geom, SurfaceMaterial mat,
                         constant DrawUniforms& draw,
                         constant CameraUniforms& camera,
                         device const LightUniforms& lightData,
                         LampLists lamps,
                         Rain rain,
                         GiProbes gi,
                         constant ShadowUniforms& shadowData,
                         constant ProbeUniforms& probeParams,
                         device const GPUReflectionProbe* probes,
                         constant EnvUniforms& env,
                         constant GroundUniforms& ground,
                         texture2d<float> groundNormalMap,
                         texture2d<float> groundCoverMap,
                         texture2d<float> groundMacroMap,
                         texture2d<float> groundHorizonMap,
                         depth2d_array<float> shadowMap,
                         texture2d_array<uint> glassMap,
                         texturecube_array<float> cubemapArray,
                         texture2d<float> brdfLUT,
                         texture2d<float> albedoMap,
                         texture2d<float> metalRoughMap,
                         texture2d<float> normalMap,
                         texture2d<float> aoMap,
                         texture2d<float> emissiveMap,
                         texturecube<float> prefilteredEnv,
                         texturecube<float> irradianceEnv,
                         texture3d<float> airLight,
                         texture3d<float> airThrough,
                         texture2d<float> cloudMap,
                         texture2d<float> occlusionMap,
                         sampler shadowSampler,
                         sampler envSampler,
                         sampler texSampler,
                         StreetProbes street,
                         thread ProbeTexel* capture = nullptr) {   // (given: what the surface is, for a probe, and no light)
    // (the derivatives first: they need the whole quad, and the cuts below end parts of it)
    const float3 posDx = dfdx(geom.worldPosition), posDy = dfdy(geom.worldPosition);
    const float2 uvDx = dfdx(geom.texcoord), uvDy = dfdy(geom.texcoord);
    const float3 faceN = cross(posDx, posDy);
    const float2 uvPixel = abs(uvDx) + abs(uvDy);
    const float2 uv2 = geom.worldTangent.xy, uv2Dx = dfdx(uv2), uv2Dy = dfdy(uv2);   // (FLAG_UV_BLEND's second UV)
    const bool uvBlend = (mat.flags & MaterialFlag_UvBlend) != 0u;
    const float blendWeight = clamp(geom.worldTangent.z, 0.0, 1.0);
    const float3 toEye = camera.cameraPosition - geom.worldPosition;
    if (((mat.flags >> 8) & 0xFFu) == RT_SURFACE_RAIN_SHEET)
        return rain.sheet(geom.worldPosition, geom.origin, geom.pixel, mat.albedo, mat.opacity);
    if (outsideLodBand(mat.flags, draw.lodBand, length(toEye), geom.pixel)) discard_fragment();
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
        dbg.gbuffer = gbufNothing();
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
    // a room's faint self-light stays in proportion to its paint
    else if (mat.flags & MaterialFlag_EmissionFollowsPaint) emit *= geom.vertexColor;
    // A VEHICLE PART'S OWN FINISH (vehicle_lamps.h kFinishTagBase, ADR-0762): rubber, chrome, black trim in the one body
    // mesh -- u = -1010 (not metal) or -1011 (metal), v the roughness; a tyre's tread below -1015
    if ((mat.flags & MaterialFlag_LampState) && geom.texcoord.x < -1009.5) {
        const bool tread = geom.texcoord.x < -1015.0;
        mtl = !tread && geom.texcoord.x < -1010.5 ? 1.0 : 0.0;
        rough = tread ? 0.92 : clamp(geom.texcoord.y, 0.04, 1.0);
        // (once a slot is under about two pixels the pattern gives way to its average, before it can crawl)
        if (tread)
            albedo *= mix(0.80, mix(0.30, 1.0, treadHeight(-1020.0 - geom.texcoord.x, geom.texcoord.y, uvPixel)),
                          1.0 - smoothstep(0.2, 0.5, uvPixel.y));
    }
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
        // EACH ROOM ITS OWN LIGHT (ADR-0378): about a fifth show only a desk lamp's warm pool, half are part-lit, a third
        // full; and the room's tint counts twice, so a warm room and a fluorescent one keep their colour through the
        // tone curve instead of all reading as the same white
        const float rnd3 = fract(sin(dot(cellv, float3(71.113, 23.917, 5.331))) * 15731.743);
        const float lit = rnd3 < 0.18 ? 0.15 : rnd3 < 0.70 ? mix(0.45, 0.8, (rnd3 - 0.18) / 0.52) : 1.0;
        roomLight *= lit * (rnd3 < 0.18 ? float3(1.0, 0.62, 0.32) : paneTint);
        emit *= roomLight;
    }
    float ao = 1.0;
    float mapAlpha = 1.0;   // FLAG_ALPHA_FROM_MAP (64): the albedo map's alpha shapes the fragment
    // Procedural surface library: a Surface id packed into flag bits 8..15.
    const uint surfId = (mat.flags >> 8) & 0xFFu;
    const bool layered = surfId == RT_SURFACE_TERRAIN_LAYERS;
    // (the layered ground's slots are its layers, not an albedo, a roughness, a normal and an occlusion)
    uint tf = layered ? 0u : mat.textureFlags;
    // THE GROUND UNDER THE SEA: too deep to be seen through the water over it, so it is filled dark, not shaded layer by
    // layer (ADR-0631). A camera at the water or under it (a swimmer) sees it all.
    if (layered && !capture && geom.worldPosition.y < draw.featureStrength.y - seaHiddenDepth() &&
        camera.cameraPosition.y > draw.featureStrength.y + 5.0) {
        GBufferOut hidden;
        hidden.color = float4(0.0, 0.0, 0.0, 1.0);
        hidden.gbuffer = gbufEncode(geom.worldNormal, 1.0, 0.0, false);
        return hidden;
    }
    // WATER (surface_water.metal): the sea reads its depth, its distance to the shore and its state here from its maps;
    // a pool has the first two in its u and v, and the one wind; a river or a lake has its own in its mesh
    const bool isSea = surfId == RT_SURFACE_WATER, isRiver = surfId == RT_SURFACE_RIVER;
    float2 meshUV = geom.texcoord;
    SeaHere sea = {normalize(camera.windDir.xz + float2(1e-5, 0.0)), camera.cameraPosition, float3(1.0),
                   camera.windSpeed, 1.0, 24.0, -1.0, -1.0, 0.0};
    if (isSea && draw.seaRings.x > 0.0) {
        sea.tint = draw.seaTint.rgb;
        if (draw.seaMap.z > 0.0) {
            bool dry;
            const float4 here = seaMapAt(draw, aoMap, metalRoughMap, geom.worldPosition.xz, dry);
            if (dry) discard_fragment();
            meshUV = here.rg;
            sea.offshore = here.a;
            sea.surfPhase = draw.seaClock.y;
            if (draw.seaRings.w > 0.0) {
                const float4 state = seaStateAt(draw, aoMap, emissiveMap, geom.worldPosition.xz);
                sea.wind = state.r;
                sea.developed = state.g;
                sea.surfSpacing = state.a;
            }
        }
    }
    if (surfId == SURF_CARRIAGEWAY && draw.kerbMap.z > 0.0) meshUV = streetAt(draw, aoMap, geom.worldPosition.xz);
    River river = {};
    if (isRiver) {
        river = riverAt(geom.worldTangent, geom.vertexColor, camera.windTime);
        albedo = riverColour(river, mat.albedo, geom.worldPosition.xz, geom.texcoord.x, camera.windTime);
        rough = mix(0.05, 0.45, river.foam);
        tf = 0u;
    }
    float3 normal = normalize(geom.worldNormal);
    float3 meshNormal = normal;   // (before any relief; the ground's is its normal map's)
    // MATERIAL FEATURES (material_features.metal); the top layer comes after the normal
    float featureHeight = 0.5;
    if (!layered)
        featureHeight = featureTriplanar(draw, albedoMap, normalMap, texSampler, geom.worldPosition, geom.origin,
                                         tf, albedo, normal);
    albedo = featureVariation(draw, geom.origin, albedo);
    // A FAR TREE (impostor_views.metal): its colour, outline and normal from the baked views about it
    const bool manyViews = (mat.flags & MaterialFlag_ImpostorViews) != 0u && (tf & 5u) == 5u;
    ImpostorCard farTree = {};
    ImpostorSample farSeen = {};
    if (manyViews) {
        farTree = impostorCard(geom.origin, geom.worldTangent, geom.texcoord, geom.groundXZ);
        farSeen = impostorSample(farTree, albedoMap, normalMap, texSampler, geom.worldPosition, posDx, posDy,
                                 camera.cameraPosition, true);
        if (impostorCut(farSeen) < 0.5) discard_fragment();
        albedo *= farSeen.colour.rgb;
    } else if ((tf & 1u) && !interiorMap) {
        float4 base = albedoMap.sample(texSampler, geom.texcoord);
        // FLAG_UV_BLEND: where a trunk meets a limb or a root, each in its own bark mapping, the bark crossfades
        if (uvBlend) base = mix(base, albedoMap.sample(texSampler, uv2), blendWeight);
        // Alpha-cut foliage (FLAG_ALPHA_TEST): drop fragments under the leaf
        // silhouette so cards stay crisp in the opaque pass.
        if (mat.flags & MaterialFlag_AlphaTest) {
            const float mip = albedoMap.calculate_clamped_lod(texSampler, geom.texcoord);
            if (leafCut(base.a, mip, mat.flags, tf, geom.worldNormal, faceN, toEye) < 0.5) discard_fragment();
        }
        if (mat.flags & MaterialFlag_AlphaFromMap) mapAlpha = base.a;
        albedo *= base.rgb;
    }
    if (tf & 2u) {
        float4 mr = metalRoughMap.sample(texSampler, geom.texcoord);
        // (an indoor finish -- polished tile, marble, a wood floor -- takes a quarter of the bake's roughness variation: the
        // outdoor bakes' pores were each a mirror for a ceiling lamp, and the floor glittered; ADR-0377)
        rough = clamp(rough * mix(1.0, mr.g, (mat.flags & MaterialFlag_Indoor) ? 0.25 : 1.0), 0.04, 1.0);
        mtl = clamp(mtl * mr.b, 0.0, 1.0);
    }
    if (tf & 8u) ao = aoMap.sample(texSampler, geom.texcoord).r;
    if (tf & 16u) emit *= emissiveMap.sample(texSampler, geom.texcoord).rgb;
    if (!(tf & 1u) && (mat.flags & MaterialFlag_Checkerboard)) albedo = applyCheckerboard(albedo, geom.worldPosition);
    // The library (brick/concrete/asphalt/...) shades the facade in world space — but only
    // when there's no baked albedo map, so a textured material (which keeps the
    // flag as provenance for save/load) lets its textures drive the look.
    if (surfId != 0u && !(tf & 1u))
        albedo = applySurface(surfId, albedo, geom.worldPosition, normalize(geom.worldNormal),
                              meshUV, camera.windTime, sea);

    const bool terrain = (mat.flags & MaterialFlag_Terrain) != 0u;
    if (terrain)
        meshNormal = normal = terrainMapNormal(groundNormalMap, texSampler, ground, geom.worldPosition, length(toEye), normal);
    if (layered) {
        // THE COVER MAP (ADR-0208): far off, where a triangle is tens of metres wide, the layers' weights per texel
        // instead of per vertex; and the macro map, which shades the ground everywhere it reaches.
        float4 cover = float4(geom.vertexColor, geom.texcoord.x);   // (w: the snow)
        float4 macro = float4(0.5, 0.0, 0.5, 0.0);
        if (terrain && ground.surfaceMaps.w > 0.5) {
            const float2 uv = (geom.worldPosition.xz - ground.surfaceMaps.xy) * ground.surfaceMaps.z;
            const float4 mapCover = groundCoverMap.sample(texSampler, uv);
            const float4 mapMacro = groundMacroMap.sample(texSampler, uv);
            if (all(uv >= 0.0) && all(uv <= 1.0)) {
                cover = mix(cover, mapCover, clamp((length(toEye) - ground.fades.z) * ground.fades.w, 0.0, 1.0));
                macro = mapMacro;
            }
        }
        const GroundPoint at = {geom.worldPosition, posDx, posDy, normal, length(abs(posDx) + abs(posDy))};
        GroundShade shade = {0.0, 0.0, 0.0};
        albedo = terrainLayers(albedoMap, metalRoughMap, normalMap, aoMap, texSampler, cover.rgb, cover.a, macro, at, shade);
        rough = 0.95 - 0.3 * macro.y * (1.0 - shade.snow);   // (wet ground is less rough)
        terrainRelief(at, shade, dfdx(shade.height), dfdy(shade.height), ground.detail > 0.5, normal, rough);
    }
    // FOLIAGE CARDS: a card lit by its own flat normal shows its orientation, its back face dark. Turn the normal to the
    // viewer, then bend it: grass mostly to its ground's normal (a meadow shades as the slope it grows on), a tree's
    // leaf cards part way to the sky. A card WITH a normal picture (a far tree) is turned after its picture is read.
    const bool grassCard = (mat.flags & MaterialFlag_Grass) && !(mat.flags & MaterialFlag_Clutter);
    const bool leafCard = (mat.flags & MaterialFlag_AlphaTest) &&
                          (mat.flags & (MaterialFlag_LodBand | MaterialFlag_Foliage)) != 0u;
    const bool pictureCard = leafCard && (tf & 4u) != 0u;
    const float3 cardN = normal;
    if ((grassCard || leafCard) && !pictureCard) {
        // (a blade by its horizontal facing only: leaning blades at eye height flipped as the eye passed them)
        if (grassCard ? dot(normal.xz, toEye.xz) < 0.0 : dot(normal, toEye) < 0.0) normal = -normal;
        const float2 slope = grassCard ? geom.groundXZ : float2(0.0);
        const float3 up = float3(slope.x, sqrt(max(1.0 - dot(slope, slope), 0.0)), slope.y);
        normal = normalize(mix(normal, up, grassCard ? 0.7 : 0.45));
    }
    // the tread's grooves in the light (treadHeight): the height's slope along the screen, turned to the surface's
    if ((mat.flags & MaterialFlag_LampState) && geom.texcoord.x < -1015.0) {
        const float a = -1020.0 - geom.texcoord.x, p = geom.texcoord.y, e = 0.004, f = 0.02;
        const float ha = (treadHeight(a + e, p, uvPixel) - treadHeight(a - e, p, uvPixel)) / (2.0 * e);
        const float hp = (treadHeight(a, p + f, uvPixel) - treadHeight(a, p - f, uvPixel)) / (2.0 * f);
        const float3 r1 = cross(posDy, normal), r2 = cross(normal, posDx);
        const float det = dot(posDx, r1);
        const float deep = 0.006 * (1.0 - smoothstep(0.2, 0.5, uvPixel.y));   // metres
        const float3 slope = sign(det) * deep * ((-ha * uvDx.x + hp * uvDx.y) * r1 + (-ha * uvDy.x + hp * uvDy.y) * r2);
        if (abs(det) > 1e-12) normal = normalize(abs(det) * normal - slope);
    }
    // LIGHT INSIDE IT (Scatter, lighting_brdf.metal): the curve's radius from how fast the mesh's normal turns
    Scatter scatter;
    if (any(draw.scatter.rgb > 0.0)) {
        const float3 turnX = dfdx(normal), turnY = dfdy(normal);
        const float turn = sqrt((dot(turnX, turnX) + dot(turnY, turnY)) / max(dot(posDx, posDx) + dot(posDy, posDy), 1e-12));
        scatter.on = true;
        scatter.angle = min(draw.scatter.rgb * turn, 0.5);   // (past half a radian it is no longer an edge to soften)
        scatter.red = scatter.green = scatter.blue = normal;
    }
    float bumpSpread = 0.0;   // the normal map's averaged-away bumps (Toksvig, ADR-0377)
    if ((tf & 4u) && uvBlend) {
        // each mapping's relief in its own frame, mixed by the second's weight (the mesh has no tangent to give)
        const float3 ts1 = normalMap.sample(texSampler, geom.texcoord).xyz * 2.0 - 1.0;
        const float3 ts2 = normalMap.sample(texSampler, uv2).xyz * 2.0 - 1.0;
        normal = normalize(mix(derivedNormal(normal, posDx, posDy, uvDx, uvDy, ts1),
                               derivedNormal(normal, posDx, posDy, uv2Dx, uv2Dy, ts2), blendWeight));
    } else if (manyViews) {
        normal = normalize(mix(farSeen.normal, float3(0.0, 1.0, 0.0), 0.2));   // (a little sky, as the near crowns get)
    } else if (tf & 4u) {
        // (where the tangent says how strands run, the map's frame is from its uv)
        float3 T = draw.strands.x > 0.5 ? derivedTangent(normal, posDx, posDy, uvDx, uvDy)
                                        : normalize(geom.worldTangent - normal * dot(normal, geom.worldTangent));
        float3 B = cross(normal, T);
        float3 tsNormal = normalMap.sample(texSampler, geom.texcoord).xyz * 2.0 - 1.0;
        // an indoor finish is polished: a twelfth of the outdoor bake's relief
        if (mat.flags & MaterialFlag_Indoor) tsNormal.xy *= 0.08;
        // the map's mips average its bumps, and an averaged normal is short: by how much the bumps in this pixel spread
        const float len = clamp(length(tsNormal), 1e-3, 1.0);
        bumpSpread = (1.0 - len) / len;
        if (scatter.on) {
            // each colour reads the map as blurred as it travels far: the mip whose texel is that wide
            const float perUv = sqrt(length(cross(posDx, posDy)) / max(abs(uvDx.x * uvDy.y - uvDx.y * uvDy.x), 1e-12));
            const float3 wide = draw.scatter.rgb * float(normalMap.get_width()) / max(perUv, 1e-9);
            const float3 mip = max(log2(max(wide, 1.0)), normalMap.calculate_clamped_lod(texSampler, geom.texcoord));
            const auto bent = [&](float at) {
                const float3 b = normalMap.sample(texSampler, geom.texcoord, level(at)).xyz * 2.0 - 1.0;
                return normalize(T * b.x + B * b.y + normal * b.z);
            };
            scatter.red = bent(mip.r);
            scatter.green = bent(mip.g);
            scatter.blue = bent(mip.b);
        }
        normal = normalize(T * tsNormal.x + B * tsNormal.y + normal * tsNormal.z);
        if (pictureCard) {
            // the crown from behind: mirrored through the card, so its sides are still out and its top still up
            if (dot(cardN, toEye) < 0.0) normal -= 2.0 * dot(normal, cardN) * cardN;
            normal = normalize(mix(normal, float3(0.0, 1.0, 0.0), 0.2));
        }
    }
    featureTopLayer(draw, geom.worldPosition, normal, featureHeight, albedo, rough);
    // Procedural relief for surfaces with no baked normal/roughness map (road,
    // water, terrain). Lives with each material in surface_*.metal.
    const float3 plainNormal = normal;
    applySurfaceRelief(surfId, geom.worldPosition, meshUV, camera.windTime, sea, normal, rough);
    if (isSea) rough = mix(rough, 0.6, sea.foam);
    if (isRiver) normal = riverNormal(river, geom.worldPosition.xz, normal);
    // THE RAIN on it (rain.metal): rings on open water, a person's wet clothes, the wet ground and its puddles
    Rain::Water rainWater = {0.0, 0.0};
    if (isSea || isRiver) rain.onOpenWater(geom.worldPosition, isSea ? sea.foam : river.foam, normal);
    rain.onPerson(geom.wet, albedo, rough);
    if (rain.g.wet.x > 0.0 && !(mat.flags & MaterialFlag_Indoor) && !isSea && !isRiver)
        rainWater = rain.onGround({surfId, mat.flags, mtl, geom.worldPosition, posDx, posDy, meshNormal, plainNormal, meshUV,
                                   uvPixel.x}, albedo, rough, normal);
    // A bumpy surface's normal turns within one pixel, so a narrow highlight lands on this pixel and misses the next: it
    // glitters. The normal's spread over the pixel widens the highlight to what the pixel covers; a flat face keeps its
    // own. Follows shaders/vulkan/mesh.frag's specular anti-aliasing at 501e0209 (ADR-0377).
    {
        const float3 nDx = dfdx(normal), nDy = dfdy(normal);
        const float spread = min(0.5 * (dot(nDx, nDx) + dot(nDy, nDy)) + bumpSpread, 0.25);
        const float a = rough * rough;
        rough = clamp(sqrt(sqrt(a * a + spread)), rough, 1.0);
    }
    float3 viewDir = normalize(camera.cameraPosition - geom.worldPosition);
    // FLAG_FRONT_ONLY (128): the back of this surface does not exist.
    if ((mat.flags & MaterialFlag_FrontOnly) && dot(normal, viewDir) < 0.0) discard_fragment();
    if (capture) {
        *capture = {float4(albedo, mtl), float4(normal * 0.5 + 0.5, rough),
                    float4(emit * lightData.skyPhysical3.y, length(toEye) * ((mat.flags & MaterialFlag_Indoor) ? -1.0 : 1.0))};
        return GBufferOut{};
    }
    float NdotV = max(dot(normal, viewDir), 0.0);

    // Albedo debug view: output the final material color (after texture + tint),
    // before any lighting, to isolate material vs lighting issues.
    if (shadowData.debugShadow == 6) {
        GBufferOut dbg;
        dbg.color = float4(albedo, 1.0);
        dbg.gbuffer = gbufNothing();
        return dbg;
    }

    // The rain map: blue where the rain reaches, orange under cover, grey while there is none
    if (shadowData.debugShadow == 11) {
        GBufferOut dbg;
        dbg.color = float4(rain.g.rainMap.x < 0.5 ? float3(0.5)
                                                  : mix(float3(1.0, 0.45, 0.05), float3(0.1, 0.35, 1.0),
                                                        rain.rainOpen(geom.worldPosition, meshNormal)), 1.0);
        dbg.gbuffer = gbufNothing();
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
        float3 tint = (c == 0) ? float3(1.0, 0.0, 0.0)
                    : (c == 1) ? float3(0.0, 1.0, 0.0)
                    : (c == 2) ? float3(0.0, 0.0, 1.0)
                               : float3(1.0, 1.0, 0.0);
        GBufferOut dbg;
        dbg.color = float4(tint, 1.0);
        dbg.gbuffer = gbufNothing();
        return dbg;
    }

    // Sun shadow visibility, evaluated once. Artistic response (ADR-0017
    // Phase 2): occlusion lerps toward the shadow tint; `strength` scales the
    // direct-light occlusion, `ambientStrength` scales how much the same
    // shadow darkens the environment terms — without that, an HDR sky fills
    // shadows right back in through the (otherwise unshadowed) ambient path.
    float sunV = 1.0;
    float throughGlass = 1.0;
    float viewDepth = -(camera.view * float4(geom.worldPosition, 1.0)).z;
    for (int i = 0; i < lightData.lightCount && i < RT_MAX_LIGHTS; i++) {
        if (lightData.lights[i].shadowMapIndex >= 0) {
            sunV = computeShadow(shadowMap, shadowSampler,
                                 geom.worldPosition, normal, viewDepth, shadowData);
            throughGlass = glassSunShadow(glassMap, geom.worldPosition, normal, viewDepth, shadowData);
            break;
        }
    }
    // The mountains' shadow rides the same visibility (light 0: the sun by day, the moon by night).
    if (lightData.lightCount > 0)
        sunV *= terrainShadow(groundHorizonMap, ground, geom.worldPosition, normalize(lightData.lights[0].direction));
    for (int i = 0; manyViews && i < lightData.lightCount && i < RT_MAX_LIGHTS; i++) {
        if (lightData.lights[i].type != LightType_Directional) continue;
        sunV *= impostorSelfShadow(farTree, albedoMap, normalMap, texSampler, farSeen,
                                   normalize(lightData.lights[i].direction));
        break;
    }
    // Under the physical sky (ADR-0367) neither is needed: a shadow is the sun's light missing, and the sky's own light
    // fills it with its own blue. All of the sun's (ADR-0653): the artistic strength let 5 % of it through walls.
    const bool physical = env.mode == 0 && skyIsPhysical(lightData);
    float3 directShadow  = mix(float3(1.0), physical ? float3(0.0) : shadowData.shadowTint,
                               (1.0 - sunV) * (physical ? 1.0 : shadowData.shadowStrength)) * throughGlass;
    // ...and the clouds take their share of the sun on the ground under them (ADR-0387: sky_common.glsl). Of the sun
    // alone: the sky's light still comes from the whole dome.
    if (lightData.lightCount > 0)
        directShadow *= cloudShadowOn(sampler2D{cloudMap}, lightData.cloudShadow, lightData.cloudShadow2,
                                      lightData.cloudTypeBase, lightData.cloudTypeMid, geom.worldPosition,
                                      normalize(lightData.lights[0].direction));
    float3 ambientShadow = physical ? float3(1.0)
                                    : mix(float3(1.0), shadowData.shadowTint, (1.0 - sunV) * shadowData.ambientStrength);

    // A rough surface's reflection comes from nearer its normal than a mirror's would (Lagarde & de Rousiers 2014): by the
    // mirror's direction a road seen at a low angle showed a smear of the houses beside it, not the sky above
    const float smoothness = 1.0 - rough;
    // (the strands lie in the surface as its relief leaves it, and lean what it mirrors: Strands, lighting_brdf.metal)
    Strands strands;
    float3 mirrorNormal = normal;
    if (draw.strands.x > 0.5 && draw.strands.y > 0.0) {
        const float3 along = geom.worldTangent - normal * dot(normal, geom.worldTangent);
        if (dot(along, along) > 1e-6) {
            strands.stretch = saturate(draw.strands.y);
            strands.along = normalize(along);
            strands.across = cross(normal, strands.along);
            mirrorNormal = strands.leaned(normal, viewDir, rough);
        }
    }
    float3 reflectDir = normalize(mix(mirrorNormal, reflect(-viewDir, mirrorNormal), smoothness * (sqrt(smoothness) + rough)));
    float3 f0 = mix(float3(0.04), albedo, mtl);
    // a film of water reflects 2 % head-on, not a dielectric's 4 %; a puddle, its floor's own sheen under it (ADR-0614)
    f0 = mix(f0, float3(0.02), rainWater.film * (1.0 - mtl));
    f0 = mix(f0, float3(rain.g.puddles2.w), rainWater.puddle * (1.0 - mtl));
    // A FACADE'S GLASS reflects like coated curtain-wall glass: its tints are 3-12 %, real office glass 15-40 %. Only the
    // facades' panes are this metallic and this smooth (shape_grammar materialFor); cars, trains and interiors are not.
    if (mtl > 0.85 && rough < 0.1) f0 = clamp(f0 * lightData.glass.z, 0.0, 0.9);

    // Unified environment path (ADR-0017 Phase 3): irradiance for ambient,
    // GGX-prefiltered radiance weighted by the split-sum BRDF LUT for
    // specular, with local reflection probes blended on top when present.
    float3 envDiffuse = envIrradiance(normal, env, irradianceEnv, envSampler,
                                      lightData);
    float3 envSpecular;
    // A room's surfaces take the little sky that gets in, never the open dome (ADR-0377)
    const bool indoors = physical && (mat.flags & MaterialFlag_Indoor) != 0u;
    if (indoors) envDiffuse = indoorSkyFill(lightData);
    // THE LIGHT PROBES' (ADR-0627) in its place, as far as they reach: a room's own for a room's surface, the boxes' round
    // the camera for the rest. A room's probes gather its lamps, so they take the lamps' guessed bounce's place too.
    float giCoverage = 0.0;
    float3 giLight = float3(0.0);
    if (physical && gi.onSurfaces()) {
        giLight = indoors ? gi.roomIrradiance(geom.worldPosition, normal, giCoverage)
                          : gi.irradiance(geom.worldPosition, normal, viewDir, giCoverage);
        envDiffuse = mix(envDiffuse, giLight, giCoverage);
    }
    // Their debug views: 12 their light (15 and 16 the same, gathered otherwise), 13 where they reach -- outdoors green to
    // red at the edge, indoors a colour a grid, dimmed until it is ready -- 14 what their rays met
    if (shadowData.debugShadow >= 12 && shadowData.debugShadow <= 16) {
        const int grid = indoors && gi.onSurfaces() ? gi.roomGridAt(geom.worldPosition, normal) : -1;
        const float3 hue = fract(float3(0.13, 0.57, 0.91) * float(grid + 1) * 7.31) * 0.8 + 0.2;
        const float3 where = indoors            ? (grid >= 0 ? hue * (0.15 + 0.85 * giCoverage) : float3(0.3))
                             : giCoverage > 0.0 ? mix(float3(1.0, 0.1, 0.1), float3(0.1, 1.0, 0.2), giCoverage)
                                                : float3(0.0);
        GBufferOut dbg;
        dbg.color = float4(shadowData.debugShadow == 13   ? where
                           : shadowData.debugShadow == 14 ? giLight * giCoverage
                                                          : giLight * giCoverage * lightData.ambientTint * lightData.ambientMultiplier *
                                                                lightData.preExposure, 1.0);
        dbg.gbuffer = gbufNothing();
        return dbg;
    }
    // Under the physical sky: the street's own probe, or the storey's, where one holds the surface (ADR-0373, 0380)
    float3 mirroredSky = float3(0.0);
    if (physical) {
        mirroredSky = indoors ? envDiffuse
                              : envPrefilteredRadiance(reflectDir, normal, rough, env, prefilteredEnv, envSampler, lightData);
        mirroredSky = street.reflection(geom.worldPosition, reflectDir, rough, mirroredSky, indoors);
        const float2 brdf = brdfLUT.sample(envSampler, float2(NdotV, rough)).rg;
        envSpecular = (f0 * brdf.x + brdf.y) * mirroredSky;
    } else if (probeParams.probeCount > 0) {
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

    // THE OCCLUSION OF THE INDIRECT LIGHT (ADR-0651): the material's own baked map and the scene's, on the light from all
    // round only -- the sky's and the reflections -- never the sun's or a lamp's own beam: a crevice is dark because the
    // sky can't see into it, not because the sun is dimmer there.
    float matched;
    const float occlusion = ao * sceneOcclusion(occlusionMap, geom.pixel, viewDepth, camera, matched);
    const float3 diffuseVisibility = occlusionMultiBounce(occlusion, albedo);
    const float specularVisibility = specularOcclusion(NdotV, occlusion, rough);
    const float3 openSpecular = envSpecular;   // (a pane's: what occludes at its pixel is what stands behind it)
    envSpecular *= specularVisibility;

    // THE CLEAR COAT (Coat, lighting_brdf.metal). It lies on the mesh and not on the relief under it, and its highlight is
    // widened by how much the mesh turns within the pixel, as the surface's own is above.
    Coat coat;
    float3 coatSky = float3(0.0);   // what it mirrors of the surroundings
    if (draw.featureStrength.z > 0.0) {
        const float3 nDx = dfdx(meshNormal), nDy = dfdy(meshNormal);
        const float ca = draw.featureStrength.w * draw.featureStrength.w;
        coat.amount = draw.featureStrength.z;
        coat.rough = clamp(sqrt(sqrt(ca * ca + min(0.5 * (dot(nDx, nDx) + dot(nDy, nDy)), 0.25))), 0.04, 1.0);
        coat.normal = meshNormal;
        coat.NdotV = max(dot(meshNormal, viewDir), 1e-4);
        const float3 mirrored = reflect(-viewDir, coat.normal);
        const float2 brdf = brdfLUT.sample(envSampler, float2(coat.NdotV, coat.rough)).rg;
        coatSky = indoors ? envDiffuse
                          : envPrefilteredRadiance(mirrored, coat.normal, coat.rough, env, prefilteredEnv, envSampler, lightData);
        if (physical) coatSky = street.reflection(geom.worldPosition, mirrored, coat.rough, coatSky, indoors);
        coatSky *= coat.amount * (0.04 * brdf.x + brdf.y) * specularOcclusion(coat.NdotV, occlusion, coat.rough);
    }

    // NEAR THE CAMERA THE RAYS ANSWER (ADR-0376, ray_reflect.metal): their share of the sky's reflection goes out here, and
    // its weight into the G-buffer, for them to put back. Not on what they never see: glass, a sprite.
    float rayWeight = 0.0, skyShare = 1.0;
    const bool raysSee = camera.rays.w > 0.0 && physical && (mat.opacity > 0.999 || isSea || isRiver) &&
                         !(mat.flags & MaterialFlag_AlphaFromMap);
    // (a pixel sends one ray: a coated one's is its coat's, which is the sharper reflection)
    bool coatRay = false;
    if (raysSee && coat.amount > 0.0) {
        const float share = coat.rough <= camera.rays.z
                                ? rayShare(camera, distance(geom.worldPosition, camera.cameraPosition), coat.rough) : 0.0;
        if (share > 0.0) {
            const float2 brdf = brdfLUT.sample(envSampler, float2(coat.NdotV, coat.rough)).rg;
            rayWeight = coat.amount * (0.04 * brdf.x + brdf.y) * specularOcclusion(coat.NdotV, occlusion, coat.rough);
            coatSky *= 1.0 - share;
            coatRay = true;
        }
    } else if (raysSee && rough <= camera.rays.z) {
        const float share = rayShare(camera, distance(geom.worldPosition, camera.cameraPosition), rough);
        if (share > 0.0) {
            const float2 brdf = brdfLUT.sample(envSampler, float2(NdotV, rough)).rg;
            rayWeight = dot(f0 * brdf.x + brdf.y, float3(0.2126, 0.7152, 0.0722)) * specularVisibility;
            skyShare = 1.0 - share;
            envSpecular *= skyShare;
        }
    }

    // The lamps' shadows debug view (ADR-0667): the share of the lamps' light that gets past their rays, grey; dark blue
    // where no lamp reaches.
    if (shadowData.debugShadow == 21) {
        LampLists open = lamps;
        open.shadows = uint2(0xFFFFFFFFu);
        const float3 luma = float3(0.2126, 0.7152, 0.0722);
        const float got = dot(evaluateLighting(geom.worldPosition, normal, viewDir, albedo, mtl, rough, f0, lightData, lamps, float3(0.0), 0.0), luma);
        const float all = dot(evaluateLighting(geom.worldPosition, normal, viewDir, albedo, mtl, rough, f0, lightData, open, float3(0.0), 0.0), luma);
        GBufferOut dbg;
        dbg.color = all > 1e-6 ? float4(float3(got / all), 1.0) : float4(0.0, 0.0, 0.15, 1.0);
        dbg.gbuffer = gbufNothing();
        return dbg;
    }

    float3 directLight = evaluateLighting(geom.worldPosition, normal, viewDir,
                                           albedo, mtl, rough,
                                           f0, lightData, lamps, directShadow,
                                           (mat.flags & MaterialFlag_Indoor) ? (1.0 - giCoverage) * dot(diffuseVisibility, float3(0.2126, 0.7152, 0.0722)) : 0.0,
                                           coat, strands, scatter);

    // SUN THROUGH BLADES AND LEAVES, the cheap stand-in for subsurface scattering: strongest looking toward the sun,
    // only where it reaches, warmer than the leaf; for grass more at the thin tips (v runs 0 root .. 1 tip). Leaves
    // that are not green -- a blossom, a red maple -- glow their own hue (ADR-0129).
    if (grassCard || leafCard) {
        for (int i = 0; i < lightData.lightCount && i < RT_MAX_LIGHTS; i++) {
            if (lightData.lights[i].type != LightType_Directional) continue;
            const float towardSun = max(dot(-viewDir, normalize(lightData.lights[i].direction)), 0.0);
            float3 through;
            if (grassCard) {
                through = albedo * float3(1.7, 1.9, 0.8) * (0.05 + 0.42 * pow(towardSun, 5.0))
                        * smoothstep(0.1, 1.0, geom.texcoord.y);
            } else {
                const float greenness = saturate((albedo.g - max(albedo.r, albedo.b)) * 10.0);
                through = albedo * mix(float3(1.8), float3(1.7, 2.1, 0.9), greenness)
                        * (0.06 + 0.75 * pow(towardSun, 4.0));
            }
            directLight += through * lightData.lights[i].color * (lightData.lights[i].intensity * sunV / M_PI_F);
            break;
        }
    }

    float3 ambientDiffuse = albedo * envDiffuse * lightData.ambientTint
                          * lightData.ambientMultiplier * (1.0 - mtl) * diffuseVisibility
                          * (1.0 - fresnelSchlickRoughness(max(NdotV, 1e-4), f0, rough));
    // (under a coat, what the coat lets through, and the coat's own reflection on top)
    if (coat.amount > 0.0) {
        const float through = 1.0 - coat.mirrors(coat.NdotV);
        ambientDiffuse *= through;
        envSpecular = envSpecular * through + coatSky;
    }
    // (a glow's emission brought into the physical sky's units, ADR-0369; 1 under any other sky)
    float3 color = emit * lightData.skyPhysical3.y + directLight
                 + (ambientDiffuse + envSpecular) * ambientShadow;

    // Debug views as Vulkan's mesh.frag draws them: 3 how near, 10 what the surface mirrors of its surroundings, 17 the
    // occlusion as applied (magenta where none was found), 18 whose light it is: red all round, green lamps, blue the sun
    const int view = shadowData.debugShadow;
    if (view == 3 || view == 10 || view == 17 || view == 18) {
        float3 shown;
        if (view == 3) {
            const float reach = shadowData.cascadeCount > 0 ? shadowData.cascadeSplit[shadowData.cascadeCount - 1] : 200.0;
            shown = float3(saturate(1.0 - viewDepth / max(reach, 1e-3)));
        } else if (view == 10) {
            shown = envSpecular * ambientShadow * lightData.preExposure;
        } else if (view == 17) {
            shown = mix(float3(0.8, 0.0, 0.8), float3(occlusion), matched);
        } else {
            const float3 luma = float3(0.2126, 0.7152, 0.0722);
            const float bounce = indoors ? (1.0 - giCoverage) * dot(diffuseVisibility, luma) : 0.0;
            const float bounced = dot(evaluateLighting(geom.worldPosition, normal, viewDir, albedo, mtl, rough, f0, lightData, lamps, float3(0.0), bounce), luma);
            const float beams = dot(evaluateLighting(geom.worldPosition, normal, viewDir, albedo, mtl, rough, f0, lightData, lamps, float3(0.0), 0.0), luma);
            const float around = dot((ambientDiffuse + envSpecular) * ambientShadow, luma), direct = dot(directLight, luma);
            shown = float3(around + bounced - beams, beams, direct - bounced) / max(direct + around, 1e-6);
        }
        GBufferOut dbg;
        dbg.color = float4(shown, 1.0);
        dbg.gbuffer = gbufNothing();
        return dbg;
    }

    float alpha = mat.opacity * mapAlpha;
    if (isSea || isRiver) {
        float foam = river.foam, depth = river.depth, absorb = river.absorb;
        if (isSea) { foam = sea.foam; depth = max(meshUV.x, 0.0); absorb = SEA_ABSORB; }
        const float2 brdf = brdfLUT.sample(envSampler, float2(NdotV, rough)).rg;
        const float3 sky = (physical ? mirroredSky : envPrefilteredRadiance(reflectDir, normal, rough, env, prefilteredEnv, envSampler,
                                                                            lightData)) * skyShare;
        const float4 water = waterOverBed(color, sky, f0 * brdf.x + brdf.y, depth, absorb, foam);
        color = water.rgb;
        alpha = water.a;
        // SPARKLE: the sun caught by facets smaller than a ripple -- a leaning normal for each 30 cm cell, drawn again a
        // few times a second, and only a small disc at a random spot in the cell. Under a pixel far off, and gone by 3 km.
        const float glintNear = 1.0 - smoothstep(1500.0, 3000.0, length(toEye));
        for (int i = 0; i < lightData.lightCount && i < RT_MAX_LIGHTS && glintNear > 0.0; i++) {
            if (lightData.lights[i].type != LightType_Directional) continue;   // the sun
            const float2 cell = floor(geom.worldPosition.xz * 3.3);
            const float tick = floor(camera.windTime * 8.0 + featureHash(float3(cell, 1.0)) * 8.0);
            const float h1 = featureHash(float3(cell, tick)), h2 = featureHash(float3(cell.yx, tick + 3.1));
            const float3 facet = normalize(normal + float3(h1 - 0.5, 0.0, h2 - 0.5) * 0.35);
            const float2 spot = fract(geom.worldPosition.xz * 3.3) -
                                float2(featureHash(float3(cell, 7.0)), featureHash(float3(cell, 9.0)));
            const float disc = 1.0 - smoothstep(0.06, 0.14, length(spot - round(spot)));
            const float3 toSun = normalize(lightData.lights[i].direction);
            const float glint = pow(max(dot(reflect(-toSun, facet), viewDir), 0.0), 900.0) * disc * (1.0 - foam);
            color += lightData.lights[i].color * (lightData.lights[i].intensity * glint * 4.0 * sunV * glintNear);
            break;
        }
    }

    // A RAINDROP or a splash is lit as a drop is, by what stands behind it, and falls under the open sky only (ADR-0668)
    if (surfId == RT_SURFACE_RAIN_DROP) {
        color = rain.rainLight(geom.worldPosition, viewDir, albedo);
        alpha *= rain.rainOpen(geom.worldPosition, float3(0.0, 1.0, 0.0));
    }

    // Aerial-perspective fog (mirrors the offline tracer's Scene::fog): lerp the
    // lit radiance toward the fog color by 1-exp(-density*dist), so distant
    // terrain dissolves into atmosphere and the far clip / LOD seams hide. Done
    // here in scene-referred linear space, before the composite exposure/tonemap.
    // With fogHeightFalloff > 0 the density decays with altitude and the optical
    // depth uses the closed-form integral of exp(-b*y) along the ray — low-lying
    // haze a high camera looks down THROUGH, not a distance white-out.
    if (physical) {
        // The physical sky's air stands in front of everything; the authored fog has no part in it (ADR-0370).
        if (lightData.skyPhysical2.w > 0.0)
            color = throughTheAir(color, geom.pixel / camera.screenSize,
                                  length(geom.worldPosition - camera.cameraPosition), airLight, airThrough, lightData);
    } else if (lightData.skyModel > 0.5) {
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

    // GLASS (glass.metal). Not water, which has its own way above, nor a sprite (FLAG_ALPHA_FROM_MAP: a puff of steam, a
    // beacon's glow), which is its own lit colour shaped by its map.
    if (alpha < 0.999 && !isSea && !isRiver && !(mat.flags & MaterialFlag_AlphaFromMap)) {
        const bool own = lightData.glass.x > 0.5 && inViewerBox(lightData, geom.worldPosition);
        const float2 brdf = brdfLUT.sample(envSampler, float2(NdotV, rough)).rg;
        const float3 reflectance = glassReflectance(own, f0, brdf);
        const float3 ambient = lightData.ambientTint * lightData.ambientMultiplier;
        float3 reflected = openSpecular * ambient * ambientShadow;
        if (own) {
            // the room behind the viewer: its walls in the day's light, its lamps, the ceiling's panels
            const float3 mirrored = reflect(-viewDir, dot(normal, viewDir) < 0.0 ? -normal : normal);
            const float3 wallsByDay = physical ? indoorSkyFill(lightData) * 0.7 : ambient * 0.35;
            // (near the camera the rays bring the room itself, window.metal: their share, and what the pane mirrors)
            const float share = camera.window.x > 0.0
                                    ? 1.0 - smoothstep(camera.window.x - camera.window.y, camera.window.x, length(toEye))
                                    : 0.0;
            rayWeight = share > 0.0 ? reflectance.r : 0.0;
            if (dot(normal, viewDir) < 0.0) normal = -normal;
            reflected = (1.0 - share) * reflectance * (wallsByDay + roomRadiance(lightData, lamps, geom.worldPosition) +
                                       ceilingPanels(lightData, geom.worldPosition, mirrored) * lightData.skyPhysical3.y);
        }
        const float4 pane = glassPane(lightData.glass.x, color, alpha, reflected, reflectance);
        color = pane.rgb;
        alpha = pane.a;
    }

    // The frame's exposure goes in here (preExposure, ADR-0366), so a night's tiny units and a noon's large ones both sit
    // where a half float is fine. What is left of it, none by default, is the composite's.
    GBufferOut out;
    out.color = float4(color * lightData.preExposure, alpha);
    out.gbuffer = gbufEncode(coatRay ? coat.normal : normal, coatRay ? coat.rough : rough, rayWeight, indoors);
    return out;
}
