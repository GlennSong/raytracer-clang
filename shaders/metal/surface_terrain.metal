// Natural ground (Surface::TerrainGround, id 13): albedo grain over the baked
// biome vertex colour, plus slope-scaled normal relief and roughness variation.

// Natural ground: the biome colour is baked in the vertex colour (grass/rock/sand/
// snow/sea floor); add fine albedo GRAIN so it isn't a flat wash. The normal
// micro-relief + roughness live below in surfaceReliefTerrain, like the road.
float3 surfTerrain(float3 base, float3 worldPos) {
    float g = fbm2(worldPos.x * 0.5, worldPos.z * 0.5) * 0.6 +
              fbm2(worldPos.x * 2.1, worldPos.z * 2.1) * 0.4;   // ~[0,1]
    return base * (0.90 + 0.18 * g);
}

    // Natural ground micro-relief (Surface::TerrainGround): the biome COLOUR is baked
    // in the vertex colour; here we give the ground a real SURFACE — a slope-scaled
    // normal perturbation (steep rock tilts hard, flat sand/grass stays gentle) plus
    // roughness variation (rock rough, high+flat snow a touch glossier for sheen) —
    // from the same world-planar value noise the road uses, so the terrain stops
    // reading as a flat-shaded plane. World-space, sub-metre to few-metre octaves.
void surfaceReliefTerrain(float3 worldPos, thread float3& normal, thread float& rough) {
        float wx = worldPos.x, wz = worldPos.z;
        float slope = clamp(1.0 - normal.y, 0.0, 1.0);
        // steeper => more relief; the fine octave stays low on the flat, where it read as white glitter
        float amp = 0.14 + 0.8 * slope;
        float fineW = 0.08 + 0.3 * slope;
        float g0 = vnoise2(wx * 1.7, wz * 1.7) + 0.5 * vnoise2(wx * 5.3, wz * 5.3)
                 + fineW * vnoise2(wx * 15.0, wz * 15.0);
        float gx = vnoise2(wx * 1.7 + 0.4, wz * 1.7) + 0.5 * vnoise2(wx * 5.3 + 1.7, wz * 5.3)
                 + fineW * vnoise2(wx * 15.0 + 2.3, wz * 15.0) - g0;
        float gz = vnoise2(wx * 1.7, wz * 1.7 + 0.4) + 0.5 * vnoise2(wx * 5.3, wz * 5.3 + 1.7)
                 + fineW * vnoise2(wx * 15.0, wz * 15.0 + 2.3) - g0;
        normal = normalize(normal + float3(-gx, 0.0, -gz) * amp);
        float snowy = clamp((worldPos.y - 80.0) / 30.0, 0.0, 1.0) * (1.0 - slope);
        rough = clamp(mix(0.93, 0.72, snowy) + (vnoise2(wx * 11.0, wz * 11.0) - 0.5) * 0.14,
                      0.55, 1.0);
}

// --- THE LAYERED GROUND (Surface::TerrainLayers) ----------------------------------------------------------------
// The vertex colour is not a colour here: it is how much grass, dirt and sand lies at a point (rock the rest, snow in
// the vertex u), and the material's four texture slots are those layers (rgb gamma-encoded, a a height). Follows
// shaders/vulkan/terrain_albedo.glsl and mesh.frag at cc84070; why each number is what it is, is written there.

// Where on the ground, with the position's change a pixel right and a pixel down. (Taken once by the caller: a layer
// is read only where it lies, and a derivative taken inside such a branch is undefined.)
struct GroundPoint {
    float3 wp;
    float3 dx;
    float3 dy;
    float3 normal;
    float pixel;   // how much ground one pixel covers (m)
};

// What the ground came out as, for its relief and roughness.
struct GroundShade {
    float rock;     // the share of rock, and of snow
    float snow;
    float height;   // the blended layers' own height (m)
};

constant float kLayerTile = 4.0;           // kGroundLayerTileMetres
constant float kLayerFar = 4.0 * 5.93;     // each layer again on a wide grid that never lines up with the near one

// HEX TILING (ADR-0210; Mikkelsen 2022): the plane cut into a triangle grid, each corner its own random offset into the
// texture, a pixel the sharpened blend of its triangle's three -- so the 4 m tile never repeats in rows.
struct HexTaps {
    float2 offset[3];
    float3 weight;
};
HexTaps hexTaps(float2 uv) {
    const float2 st = float2(uv.x - 0.57735027 * uv.y, 1.15470054 * uv.y) * 1.6;
    const float2 b = floor(st), f = fract(st);
    const float z = 1.0 - f.x - f.y;
    float2 v[3];
    float3 w;
    if (z > 0.0) {
        v[0] = b; v[1] = b + float2(0.0, 1.0); v[2] = b + float2(1.0, 0.0);
        w = float3(z, f.y, f.x);
    } else {
        v[0] = b + float2(1.0); v[1] = b + float2(1.0, 0.0); v[2] = b + float2(0.0, 1.0);
        w = float3(-z, 1.0 - f.y, 1.0 - f.x);
    }
    w = pow(max(w, 0.0), float3(6.0));
    HexTaps taps;
    taps.weight = w / (w.x + w.y + w.z);
    for (int k = 0; k < 3; ++k)
        taps.offset[k] = float2(hash21(v[k].x, v[k].y), hash21(v[k].y + 17.3, v[k].x - 5.1)) * 7.0;
    return taps;
}
float4 texHex(texture2d<float> t, sampler s, float2 uv, float2 dx, float2 dy) {
    const HexTaps taps = hexTaps(uv);
    float4 c = float4(0.0);
    for (int k = 0; k < 3; ++k) c += t.sample(s, uv + taps.offset[k], gradient2d(dx, dy)) * taps.weight[k];
    return c;
}
// THE ROCK ATLAS (ADR-0210): the rock slot holds four sub-layers, 2 x 2 -- face (0, 0), broken (1, 0), scree (0, 1),
// lichen (1, 1). One of them hex-tiled inside its quadrant `q`, clear of the edge by a texel of the mip it reads.
float4 texHexQuad(texture2d<float> t, sampler s, float2 uv, float2 dxFull, float2 dyFull, float2 q) {
    const float2 dx = dxFull * 0.5, dy = dyFull * 0.5;
    const HexTaps taps = hexTaps(uv);
    const float lod = max(0.0, log2(max(length(dx), length(dy)) * 1024.0));
    const float inset = min(0.25, exp2(lod) / 1024.0);
    float4 c = float4(0.0);
    for (int k = 0; k < 3; ++k) {
        const float2 a = clamp(fract(uv + taps.offset[k]), inset, 1.0 - inset) * 0.5 + q * 0.5;
        c += t.sample(s, a, gradient2d(dx, dy)) * taps.weight[k];
    }
    return c;
}
// The wide grid's brightness, against the texture's mean, varies the near sample by up to about a third: patches tens of
// metres across, over the same fine detail.
float4 withMacro(float4 close, float4 wide, float4 mean) {
    const float3 lw = float3(0.3, 0.5, 0.2);
    const float ratio = dot(wide.rgb, lw) / max(dot(mean.rgb, lw), 1e-3);
    return float4(close.rgb * clamp(1.0 + 0.7 * (ratio - 1.0), 0.65, 1.35), close.a);
}
float4 layerPlanar(texture2d<float> t, sampler s, float2 p, float2 dx, float2 dy) {
    return withMacro(texHex(t, s, p / kLayerTile, dx / kLayerTile, dy / kLayerTile),
                     texHex(t, s, p / kLayerFar + float2(0.31, 0.77), dx / kLayerFar, dy / kLayerFar),
                     t.sample(s, float2(0.5), level(12.0)));
}
float4 rockPlane(texture2d<float> t, sampler s, float2 p, float2 dx, float2 dy, float2 q) {
    return withMacro(texHexQuad(t, s, p / kLayerTile, dx / kLayerTile, dy / kLayerTile, q),
                     texHexQuad(t, s, p / kLayerFar + float2(0.31, 0.77), dx / kLayerFar, dy / kLayerFar, q),
                     t.sample(s, q * 0.5 + 0.25, level(9.0)));   // (the quadrant's mean: mip 9 is 2 x 2)
}
// One rock sub-layer: from three sides where the ground is steep, so a cliff does not stretch it.
float4 layerRockSub(texture2d<float> t, sampler s, GroundPoint g, float2 q) {
    if (abs(g.normal.y) > 0.85) return rockPlane(t, s, g.wp.xz, g.dx.xz, g.dy.xz, q);
    float3 w = pow(abs(g.normal), float3(4.0));
    w /= (w.x + w.y + w.z);
    return rockPlane(t, s, g.wp.zy, g.dx.zy, g.dy.zy, q) * w.x + rockPlane(t, s, g.wp.xz, g.dx.xz, g.dy.xz, q) * w.y +
           rockPlane(t, s, g.wp.xy, g.dx.xy, g.dy.xy, q) * w.z;
}
// The rock: a FACE where it is steep, SCREE in the hollows of moderate slopes, LICHEN where it is wet or turned north,
// BROKEN rock elsewhere. `macro` is the macro map's sample (convexity, wetness, tone, stains).
float4 layerRock(texture2d<float> t, sampler s, GroundPoint g, float4 macro) {
    const float steep = 1.0 - g.normal.y;
    const float face = smoothstep(0.3, 0.45, steep);
    // (GLSL's smoothstep with its edges reversed, written the way round Metal defines)
    const float scree = (1.0 - face) * (1.0 - smoothstep(0.3, 0.48, macro.x)) * smoothstep(0.08, 0.2, steep);
    const float lichen = (1.0 - scree) * clamp(macro.y * 1.6 + max(0.0, -g.normal.z) * 0.45 - 0.25, 0.0, 0.8);
    const float broken = max(0.0, 1.0 - face - scree - lichen * (1.0 - face));
    float4 w = float4(face * (1.0 - lichen), broken, scree, lichen);
    w /= max(w.x + w.y + w.z + w.w, 1e-4);
    const float2 quad[4] = {float2(0.0, 0.0), float2(1.0, 0.0), float2(0.0, 1.0), float2(1.0, 1.0)};
    float4 layer[4];
    float4 stand = float4(-1.0);
    for (int k = 0; k < 4; ++k) {
        layer[k] = float4(0.0);
        if (w[k] <= 0.02) continue;
        layer[k] = layerRockSub(t, s, g, quad[k]);
        stand[k] = w[k] + layer[k].a * 0.5;
    }
    const float top = max(max(stand.x, stand.y), max(stand.z, stand.w)) - 0.2;
    const float4 keep = max(stand - top, 0.0);
    return (layer[0] * keep.x + layer[1] * keep.y + layer[2] * keep.z + layer[3] * keep.w) /
           max(keep.x + keep.y + keep.z + keep.w, 1e-5);
}
// ROCK AT MOUNTAIN SCALE (ADR-0120): bedding bands on cliffs, broad warm and cool patches, dark stains running down
// steep faces -- what still reads once the 4 m texture has averaged to one grey.
float3 rockStructure(float3 c, GroundPoint g) {
    const float3 wp = g.wp, n = g.normal;
    const float cliff = smoothstep(0.45, 0.8, 1.0 - abs(n.y));
    const float warp = fbm2(wp.x * 0.018 + 1.3, wp.z * 0.018 - 4.2) * 14.0 + fbm2(wp.x * 0.07, wp.z * 0.07) * 3.0;
    const float bed = 0.5 + 0.5 * sin((wp.y + warp) * 0.85);   // ~7 m bands
    const float show = cliff * smoothstep(0.45, 0.7, vnoise2(wp.x * 0.02 + 9.1, wp.z * 0.02 - 2.3))
                     * clamp(1.0 - g.pixel * 2.5 / 7.0, 0.0, 1.0);
    c *= mix(1.0, mix(0.88, 1.04, smoothstep(0.2, 0.8, bed)), show);
    const float patchN = vnoise2(wp.x * 0.011 - 7.7, wp.z * 0.011 + 3.3);
    c *= mix(float3(1.08, 1.01, 0.93), float3(0.90, 0.95, 1.03), patchN);
    const float steep = smoothstep(0.35, 0.75, 1.0 - abs(n.y));
    if (steep > 0.001) {
        const float2 along = normalize(float2(-n.z, n.x) + float2(1e-5, 0.0));
        const float streak = smoothstep(0.55, 0.85, vnoise2(dot(wp.xz, along) * 0.35 + 2.0, wp.y * 0.02 - 5.0));
        c *= 1.0 - 0.35 * streak * steep;
    }
    return c;
}
// THE GROUND'S COLOUR. `cover` is grass, dirt, sand and `snowW` the snow. The layers are HEIGHT-BLENDED: a layer's own
// height lifts its weight and only those near the top survive, so sand lies between pebbles and rock comes through grass
// instead of all of them smearing together.
float3 terrainLayers(texture2d<float> grassTex, texture2d<float> dirtTex, texture2d<float> sandTex,
                     texture2d<float> rockTex, sampler s, float3 cover, float snowW, float4 macro, GroundPoint g,
                     thread GroundShade& shade) {
    const float3 wp = g.wp;
    const float wg = cover.r, wd = cover.g, ws = cover.b, wsn = clamp(snowW, 0.0, 1.0);
    const float wr = max(0.0, 1.0 - wg - wd - ws - wsn);
    const float4 none = float4(0.0);
    const float4 gr = wg > 0.001 ? layerPlanar(grassTex, s, wp.xz, g.dx.xz, g.dy.xz) : none;
    const float4 di = wd > 0.001 ? layerPlanar(dirtTex, s, wp.xz, g.dx.xz, g.dy.xz) : none;
    const float4 sa = ws > 0.001 ? layerPlanar(sandTex, s, wp.xz, g.dx.xz, g.dy.xz) : none;
    const float4 ro = wr > 0.001 ? layerRock(rockTex, s, g, macro) : none;
    const float bg = wg > 0.001 ? wg + gr.a * 0.5 : -1.0;
    const float bd = wd > 0.001 ? wd + di.a * 0.5 : -1.0;
    const float bs = ws > 0.001 ? ws + sa.a * 0.5 : -1.0;
    const float br = wr > 0.001 ? wr + ro.a * 0.5 : -1.0;
    // snow has no texture: settled powder, lying LOW, so its edge follows the hollows of the stone
    const float mottle = fbm2(wp.x * 0.11 + 5.3, wp.z * 0.11 - 2.2);
    const float bn = wsn > 0.001 ? wsn + (1.0 - ro.a) * 0.35 + 0.1 * mottle : -1.0;
    const float top = max(max(max(bg, bd), max(bs, br)), bn) - 0.18;
    const float kg = max(bg - top, 0.0), kd = max(bd - top, 0.0), ks = max(bs - top, 0.0), kr = max(br - top, 0.0),
                kn = max(bn - top, 0.0);
    const float sum = max(kg + kd + ks + kr + kn, 1e-5);
    float3 rock = kr > 0.0 ? rockStructure(pow(ro.rgb, float3(2.2)), g) : float3(0.0);
    // its bed's tone from the macro map: darker and cooler, or paler and warmer (exactly 1 at 0.5)
    rock *= mix(float3(0.55, 0.58, 0.64), float3(1.45, 1.42, 1.36), macro.z);
    const float3 snow = float3(0.80, 0.84, 0.90) * (0.92 + 0.1 * mottle) *
                        mix(float3(0.93, 0.96, 1.02), float3(1.0), smoothstep(0.75, 0.95, g.normal.y));
    float3 c = (pow(gr.rgb, float3(2.2)) * kg + pow(di.rgb, float3(2.2)) * kd + pow(sa.rgb, float3(2.2)) * ks +
                rock * kr + snow * kn) / sum;
    shade.rock = kr / sum;
    shade.snow = kn / sum;
    // each layer's relief (m for its alpha; the rock's shape is the ground's own), and its own thickness over the rock,
    // so where two meet the relief shows a lip and not a line of paint
    shade.height = (gr.a * 0.05 * kg + di.a * 0.035 * kd + sa.a * 0.025 * ks + (1.0 - ro.a) * 0.01 * kn) / sum
                 + 0.16 * wg + 0.10 * wd + 0.04 * ws + 0.35 * wsn;
    c *= 0.88 + 0.24 * vnoise2(wp.x * 0.008 + 3.1, wp.z * 0.008 - 1.7);
    // THE MACRO SHADING (ADR-0208): gullies darker, ridges a touch paler, damp ground darker, stains on bare rock
    const float gully = clamp((0.5 - macro.x) * 2.0, 0.0, 1.0), ridge = clamp((macro.x - 0.5) * 2.0, 0.0, 1.0);
    c *= (1.0 - 0.22 * gully) * (1.0 + 0.07 * ridge) * (1.0 - 0.22 * macro.y * (1.0 - shade.snow));
    return c * (1.0 - 0.45 * macro.w * shade.rock);
}

// THE GROUND'S RELIEF in the light. `heightDx` and `heightDy` are shade.height's own change a pixel right and down.
void terrainRelief(GroundPoint g, GroundShade shade, float heightDx, float heightDy, bool detail,
                   thread float3& normal, thread float& rough) {
    const float3 wp = g.wp;
    if (detail) {   // SURFACE RELIEF (ADR-0207): the layers' own height, then hummocks on the soft ground
        const float3 r1 = cross(g.dy, normal), r2 = cross(normal, g.dx);
        const float det = dot(g.dx, r1);
        const float fadeBump = 1.0 - smoothstep(0.04, 0.2, g.pixel);
        const float3 slope = sign(det) * (heightDx * r1 + heightDy * r2) * fadeBump;
        if (abs(det) > 1e-12) normal = normalize(abs(det) * normal - slope);
        const float soft = clamp(1.0 - shade.rock - shade.snow, 0.0, 1.0);
        if (soft > 0.01) {
            float2 grad = float2(0.0);
            for (int o = 0; o < 2; ++o) {
                const float L = o == 0 ? 5.0 : 1.6, amp = o == 0 ? 0.22 : 0.06;
                const float fade = clamp(1.0 - g.pixel * 6.0 / L, 0.0, 1.0);
                if (fade <= 0.0) continue;
                const float f = 1.0 / L, e = 0.15 * L, sx = o == 0 ? 7.3 : -2.9;
                const float a = fbm2(wp.x * f + sx, wp.z * f);
                grad += float2(fbm2((wp.x + e) * f + sx, wp.z * f) - a,
                               fbm2(wp.x * f + sx, (wp.z + e) * f) - a) / e * amp * fade;
            }
            normal = normalize(normal - float3(grad.x, 0.0, grad.y) * soft);
        }
    }
    const float hard = shade.rock + shade.snow;
    if (hard <= 0.01) return;
    // CRAGS (ADR-0120): three sizes of noise on the plane the face mostly lies in, each gone before a pixel outgrows it
    float3 aw = pow(abs(normal), float3(3.0));
    aw /= (aw.x + aw.y + aw.z);
    float3 bump = float3(0.0);
    for (int o = 0; o < 3; ++o) {
        const float L = o == 0 ? 80.0 : (o == 1 ? 22.0 : 6.0), amp = o == 0 ? 0.7 : (o == 1 ? 0.55 : 0.35);
        const float fade = clamp(1.0 - g.pixel * 6.0 / L, 0.0, 1.0);
        if (fade <= 0.0) continue;
        const float f = 1.0 / L, e = 0.15 * L;
        const float a = fbm2(wp.z * f, wp.y * f), ax = fbm2((wp.z + e) * f, wp.y * f), ay = fbm2(wp.z * f, (wp.y + e) * f);
        const float b = fbm2(wp.x * f + 3.1, wp.z * f), bx = fbm2((wp.x + e) * f + 3.1, wp.z * f),
                    bz = fbm2(wp.x * f + 3.1, (wp.z + e) * f);
        const float c = fbm2(wp.x * f - 5.2, wp.y * f), cx = fbm2((wp.x + e) * f - 5.2, wp.y * f),
                    cy = fbm2(wp.x * f - 5.2, (wp.y + e) * f);
        bump += (float3(0.0, ay - a, ax - a) * aw.x + float3(bx - b, 0.0, bz - b) * aw.y +
                 float3(cx - c, cy - c, 0.0) * aw.z) / e * amp * L * fade;
    }
    const float3 rockN = normalize(normal - (bump - normal * dot(bump, normal)) * 0.35);
    const float rip = fbm2(wp.x * 0.45 + 1.7, wp.z * 0.45 - 0.9);
    const float ripX = fbm2((wp.x + 0.3) * 0.45 + 1.7, wp.z * 0.45 - 0.9) - rip;
    const float ripZ = fbm2(wp.x * 0.45 + 1.7, (wp.z + 0.3) * 0.45 - 0.9) - rip;
    const float3 snowN = normalize(normal - float3(ripX, 0.0, ripZ) * 0.35 * clamp(1.0 - g.pixel * 4.0, 0.0, 1.0));
    normal = normalize(mix(normal, normalize(rockN * shade.rock + snowN * shade.snow), clamp(hard, 0.0, 1.0)));
    rough = mix(rough, 0.62, shade.snow);   // settled snow is smoother than stone
}

// THE TERRAIN NORMAL MAP (ADR-0205; lighting_common.glsl terrainMapNormal): far off, where the mesh is coarser than the
// map's texels, the ground lights by the baked slope of what it covers and not by its few vertices'.
float3 terrainMapNormal(texture2d<float> map, sampler s, constant GroundUniforms& ground, float3 wp, float eyeDistance,
                        float3 vertexN) {
    if (ground.normalMap.w < 0.5) return vertexN;
    const float2 uv = (wp.xz - ground.normalMap.xy) * ground.normalMap.z;
    const float2 t = map.sample(s, uv).rg * 2.0 - 1.0;
    if (any(uv < 0.0) || any(uv > 1.0)) return vertexN;
    const float3 mapN = float3(t.x, sqrt(max(1.0 - dot(t, t), 0.0)), t.y);
    return normalize(mix(vertexN, mapN, clamp((eyeDistance - ground.fades.x) * ground.fades.y, 0.0, 1.0)));
}

// THE MOUNTAINS' SHADOW: how much of the light `L` clears the ridges round a point, by the map the engine marched toward
// it. Follows shaders/vulkan/lighting_common.glsl terrainShadow at ea0bca24: a soft edge of about 1.4 degrees, and outside
// the map nothing shadows.
float terrainShadow(texture2d<float> map, constant GroundUniforms& ground, float3 wp, float3 L) {
    if (ground.horizon.w < 0.5) return 1.0;
    const float2 uv = (wp.xz - ground.horizon.xy) * ground.horizon.z;
    if (any(uv < 0.0) || any(uv > 1.0)) return 1.0;
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const float ridge = ground.horizonLow + ground.horizonSpan * map.sample(smooth, uv, level(0.0)).r;
    return smoothstep(ridge - 0.012, ridge + 0.012, L.y);
}

// SNOW HAS DEPTH (ADR-0210): the drawn ground rises with the snow on it (u its weight), up to 0.6 m, where `rises` is 1.
// Drawn and cast alike, or a snowfield would shadow itself (terrain.vert).
float snowRise(float u, float rises) { return rises * 0.6 * smoothstep(0.25, 0.9, u); }
