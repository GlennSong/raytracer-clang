// THE GROUND'S COLOUR (ADR-0208..0213; one copy since ADR-0627): the terrain's layers -- grass, dirt, sand, rock and
// snow, height-blended by the cover weights -- and its macro shading, for every shader that shades the ground: the scene
// pass (mesh.frag) and the light probes' rays that land on it (gi_update.comp). Moved here whole from mesh.frag.
// The includer may #define TERRAIN_NO_DERIVATIVES (a compute pass: no screen footprint): every layer is then read from
// a coarse mip (the ground's mean colour a few metres across, what bounce light wants) and the strata never fade by
// pixel size. Otherwise the fragment's own derivatives, as ever.
#ifdef TERRAIN_NO_DERIVATIVES
#define TERRAIN_DX(v) vec2(0.0)
#define TERRAIN_DY(v) vec2(0.0)
#define TERRAIN_SAMPLE(t, uv, dx, dy) textureLod(t, uv, 5.0)
#define TERRAIN_PIXEL(wp) 0.0
#else
#define TERRAIN_DX(v) dFdx(v)
#define TERRAIN_DY(v) dFdy(v)
#define TERRAIN_SAMPLE(t, uv, dx, dy) textureGrad(t, uv, dx, dy)
#define TERRAIN_PIXEL(wp) length(fwidth(wp))
#endif

float hash21(float a, float b) {
    uint h = floatBitsToUint(a) * 0x85EBCA6Bu ^ floatBitsToUint(b) * 0xC2B2AE35u;
    h = (h ^ (h >> 13)) * 0x27D4EB2Du;
    h ^= h >> 15;
    return float(h >> 8) * (1.0 / 16777216.0);
}
float vnoise2(float x, float y) {
    float xi = floor(x), yi = floor(y), xf = x - xi, yf = y - yi;
    float a = hash21(xi, yi), b = hash21(xi + 1.0, yi);
    float c = hash21(xi, yi + 1.0), d = hash21(xi + 1.0, yi + 1.0);
    float ux = xf * xf * (3.0 - 2.0 * xf), uy = yf * yf * (3.0 - 2.0 * yf);
    return a * (1.0 - ux) * (1.0 - uy) + b * ux * (1.0 - uy) +
           c * (1.0 - ux) * uy + d * ux * uy;
}
float fbm2(float x, float y) {
    float v = 0.0, amp = 0.5, f = 1.0;
    for (int i = 0; i < 4; ++i) { v += amp * vnoise2(x * f, y * f); f *= 2.0; amp *= 0.5; }
    return v;
}
// TERRAIN LAYERS (Surface::TerrainLayers, id 19; procgen/ground_layers.h): the vertex colour
// carries the ground-cover weights (r grass, g dirt, b sand, rock the rest) and the material's
// four texture slots the layers (rgb gamma-encoded, a height). Each layer is sampled world-planar
// (4 m a tile; rock triplanar, so cliffs don't stretch), broken up against tiling by a second,
// rotated sample and a macro tint, then HEIGHT-BLENDED: a layer's height lifts its weight, and
// only layers near the top survive -- so edges are crisp and natural (sand between pebbles,
// rock through grass) rather than a smear. The ground lights smooth: no bump noise.
const float kLayerTile = 4.0;   // kGroundLayerTileMetres
// HEX TILING (ADR-0210; Mikkelsen 2022, "Practical Real-Time Hex-Tiling", after Heitz & Neyret 2018; Glenn: the
// mountains' surface "a regular repeating pattern"): the plane cut into a triangle grid, each vertex its own random
// offset into the texture, a pixel the blend of its triangle's three (weights sharpened, so the blend keeps the
// texture's contrast) -- the 4 m tile never lines up with itself again. The gradients are the unshifted UV's, so the
// mips agree across the triangles' seams.
vec4 texHex(sampler2D t, vec2 uv) {
    const vec2 dx = TERRAIN_DX(uv), dy = TERRAIN_DY(uv);
    const vec2 st = vec2(uv.x - 0.57735027 * uv.y, 1.15470054 * uv.y) * 1.6;   // skewed: a triangle grid, ~0.6 tile
    const vec2 b = floor(st), f = fract(st);
    const float z = 1.0 - f.x - f.y;
    vec2 v0, v1, v2;
    vec3 w;
    if (z > 0.0) { v0 = b; v1 = b + vec2(0.0, 1.0); v2 = b + vec2(1.0, 0.0); w = vec3(z, f.y, f.x); }
    else { v0 = b + vec2(1.0); v1 = b + vec2(1.0, 0.0); v2 = b + vec2(0.0, 1.0); w = vec3(-z, 1.0 - f.y, 1.0 - f.x); }
    w = pow(max(w, 0.0), vec3(6.0));
    w /= w.x + w.y + w.z;
    vec4 c = vec4(0.0);
    vec2 vs[3] = vec2[3](v0, v1, v2);
    for (int k = 0; k < 3; ++k) {
        const vec2 off = vec2(hash21(vs[k].x, vs[k].y), hash21(vs[k].y + 17.3, vs[k].x - 5.1));
        c += TERRAIN_SAMPLE(t, uv + off * 7.0, dx, dy) * w[k];
    }
    return c;
}
// One layer, world-planar, hex-tiled (the old anti-tiling, a second rotated sample at another scale mixed in by
// `mixB`, still left the 4 m repeat in a grid across a mountainside)
// TWO SCALES (ADR-0210): one 4 m texture carried a mountainside alone -- uniform from afar however it tiled. Each layer
// is also read on a ~24 m hex grid of its own (an odd ratio: the two never line up), and that sample's brightness
// varies the near one by up to ~30%: tens-of-metres patches of lighter and darker ground over the same fine detail
// (only the brightness: a stone stays a stone's size).
// (against the texture's MEAN -- its last mip -- not the near sample's: that brightened every dark crack)
vec4 withMacro(vec4 near, vec4 far, vec4 mean) {
    const vec3 lw = vec3(0.3, 0.5, 0.2);
    const float ratio = dot(far.rgb, lw) / max(dot(mean.rgb, lw), 1e-3);
    return vec4(near.rgb * clamp(1.0 + 0.7 * (ratio - 1.0), 0.65, 1.35), near.a);
}
vec4 layerPlanar(sampler2D t, vec2 p, float mixB) {
    return withMacro(texHex(t, p / kLayerTile), texHex(t, p / (kLayerTile * 5.93) + vec2(0.31, 0.77)), textureLod(t, vec2(0.5), 12.0));
}
// THE ROCK ATLAS (ADR-0210, ground_layers.h): the rock slot holds four sub-layers, 2 x 2 -- face (0, 0), broken (1, 0),
// scree (0, 1), lichen (1, 1). One of them hex-tiled inside its quadrant (each tap wrapped into it, kept a texel off
// its edges; the gradients halved with it).
vec4 texHexQuad(sampler2D t, vec2 uv, vec2 q) {
    const vec2 dx = TERRAIN_DX(uv) * 0.5, dy = TERRAIN_DY(uv) * 0.5;
    const vec2 st = vec2(uv.x - 0.57735027 * uv.y, 1.15470054 * uv.y) * 1.6;
    const vec2 b = floor(st), f = fract(st);
    const float z = 1.0 - f.x - f.y;
    vec2 v0, v1, v2;
    vec3 w;
    if (z > 0.0) { v0 = b; v1 = b + vec2(0.0, 1.0); v2 = b + vec2(1.0, 0.0); w = vec3(z, f.y, f.x); }
    else { v0 = b + vec2(1.0); v1 = b + vec2(1.0, 0.0); v2 = b + vec2(0.0, 1.0); w = vec3(-z, 1.0 - f.y, 1.0 - f.x); }
    w = pow(max(w, 0.0), vec3(6.0));
    w /= w.x + w.y + w.z;
    // (kept clear of the quadrant's edge by a texel of the mip it reads: a fixed texel let the coarser mips bleed the
    // neighbouring quadrant in as dotted seams)
    const float lod = max(0.0, log2(max(length(dx), length(dy)) * 1024.0));
    const float inset = min(0.25, exp2(lod) / 1024.0);
    vec4 c = vec4(0.0);
    vec2 vs[3] = vec2[3](v0, v1, v2);
    for (int k = 0; k < 3; ++k) {
        const vec2 off = vec2(hash21(vs[k].x, vs[k].y), hash21(vs[k].y + 17.3, vs[k].x - 5.1));
        const vec2 a = clamp(fract(uv + off * 7.0), vec2(inset), vec2(1.0 - inset)) * 0.5 + q * 0.5;
        c += TERRAIN_SAMPLE(t, a, dx, dy) * w[k];
    }
    return c;
}
// Rock (one sub-layer): triplanar where the ground is steep (cliffs don't stretch), planar where it is not.
vec4 rockPlane(sampler2D t, vec2 p, vec2 q) {   // (one projection, at both scales; the quadrant's mean from mip 9, 2 x 2)
    return withMacro(texHexQuad(t, p / kLayerTile, q), texHexQuad(t, p / (kLayerTile * 5.93) + vec2(0.31, 0.77), q),
                     textureLod(t, q * 0.5 + 0.25, 9.0));
}
vec4 layerRockSub(sampler2D t, vec3 wp, vec3 n, vec2 q) {
    if (abs(n.y) > 0.85) return rockPlane(t, wp.xz, q);
    vec3 w = pow(abs(n), vec3(4.0));
    w /= (w.x + w.y + w.z);
    return rockPlane(t, wp.zy, q) * w.x + rockPlane(t, wp.xz, q) * w.y + rockPlane(t, wp.xy, q) * w.z;
}
// The macro map's sample here (convexity, wetness, tone, hardness), set before terrainLayers (the rock's sub-layers
// read it)
vec4 gMacro = vec4(0.5, 0.0, 0.5, 0.0);
// The rock: its sub-layers chosen by the ground -- the FACE on steep rock (over ~50 deg), SCREE in the hollows of
// moderate slopes, LICHEN where it is wet or turned north, BROKEN rock elsewhere -- height-blended as the layers are
vec4 layerRock(sampler2D t, vec3 wp, vec3 n, float mixB) {
    const float steep = 1.0 - n.y;
    const float face = smoothstep(0.3, 0.45, steep);
    const float scree = (1.0 - face) * smoothstep(0.48, 0.3, gMacro.x) * smoothstep(0.08, 0.2, steep);
    const float lichen = (1.0 - scree) * clamp(gMacro.y * 1.6 + max(0.0, -n.z) * 0.45 - 0.25, 0.0, 0.8);
    const float broken = max(0.0, 1.0 - face - scree - lichen * (1.0 - face));
    float wf = face * (1.0 - lichen), wb = broken, ws = scree, wl = lichen;
    const float sum0 = max(wf + wb + ws + wl, 1e-4);
    wf /= sum0; wb /= sum0; ws /= sum0; wl /= sum0;
    const vec4 none = vec4(0.0);
    const vec4 f = wf > 0.02 ? layerRockSub(t, wp, n, vec2(0.0, 0.0)) : none;
    const vec4 b = wb > 0.02 ? layerRockSub(t, wp, n, vec2(1.0, 0.0)) : none;
    const vec4 s = ws > 0.02 ? layerRockSub(t, wp, n, vec2(0.0, 1.0)) : none;
    const vec4 l = wl > 0.02 ? layerRockSub(t, wp, n, vec2(1.0, 1.0)) : none;
    const float bf = wf > 0.02 ? wf + f.a * 0.5 : -1.0, bb = wb > 0.02 ? wb + b.a * 0.5 : -1.0;
    const float bs = ws > 0.02 ? ws + s.a * 0.5 : -1.0, bl = wl > 0.02 ? wl + l.a * 0.5 : -1.0;
    const float top = max(max(bf, bb), max(bs, bl)) - 0.2;
    const float kf = max(bf - top, 0.0), kb = max(bb - top, 0.0), ks = max(bs - top, 0.0), kl = max(bl - top, 0.0);
    return (f * kf + b * kb + s * ks + l * kl) / max(kf + kb + ks + kl, 1e-5);
}
// The rock's BAND TONE from the macro map (ADR-0209: 0 dark .. 1 pale, 0.5 where the ground has no rock layers), set
// before terrainLayers: a face's beds in light and dark (Banded Peak)
float gRockTone = 0.5;
// The rock and snow shares terrainLayers settled on, for the relief below (ADR-0120); and the blended layers' HEIGHT
// in metres (each layer's alpha by its relief), the surface relief's bump (ADR-0207)
float gTerrainRock = 0.0, gTerrainSnow = 0.0, gTerrainH = 0.0;
// each layer's relief, metres for its alpha 0..1: a grass sward's clumps, a pebble, a ripple, a slab's crack
// (rock none: its texture bump outlined the sub-layers' block edges and the hex tiling's blend seams into a net of
// stair-stepped lines over every face -- Glenn, 2026-10-20; the rock's shape is the ground's own, ADR-0213)
const float kReliefGrass = 0.05, kReliefDirt = 0.035, kReliefSand = 0.025, kReliefRock = 0.0;
// ROCK AT MOUNTAIN SCALE (ADR-0120, Glenn: "bordering on realism, so better procedural texturing/
// materials for the rock surfaces and snow"). The 4 m rock texture averages to one grey past a few
// hundred metres; what reads on a mountain is structure at 5-200 m: STRATA (bedding bands along the
// height, bent by a slow warp), broad warm/cool PATCHES of different stone, and water STAINS -- dark
// streaks running straight down steep faces. Linear colour in, linear out.
vec3 rockStructure(vec3 c, vec3 wp, vec3 n) {
    // bedding shows on CLIFFS only, in patches, and never finer than a few pixels: a first cut banded
    // every rock slope like a contour map and aliased into scanlines at range
    float steepB = smoothstep(0.45, 0.8, 1.0 - abs(n.y));
    float pix = TERRAIN_PIXEL(wp);
    float warp = fbm2(wp.x * 0.018 + 1.3, wp.z * 0.018 - 4.2) * 14.0 + fbm2(wp.x * 0.07, wp.z * 0.07) * 3.0;
    float bed = 0.5 + 0.5 * sin((wp.y + warp) * 0.85);                     // ~7 m bands
    float show = steepB * smoothstep(0.45, 0.7, vnoise2(wp.x * 0.02 + 9.1, wp.z * 0.02 - 2.3))
               * clamp(1.0 - pix * 2.5 / 7.0, 0.0, 1.0);
    c *= mix(1.0, mix(0.88, 1.04, smoothstep(0.2, 0.8, bed)), show);
    float patchN = vnoise2(wp.x * 0.011 - 7.7, wp.z * 0.011 + 3.3);
    c *= mix(vec3(1.08, 1.01, 0.93), vec3(0.90, 0.95, 1.03), patchN);      // warm / cool stone
    float steep = smoothstep(0.35, 0.75, 1.0 - abs(n.y));
    if (steep > 0.001) {
        vec2 h = normalize(vec2(-n.z, n.x) + vec2(1e-5, 0.0));              // along the face, horizontally
        float u = dot(wp.xz, h);
        float streak = smoothstep(0.55, 0.85, vnoise2(u * 0.35 + 2.0, wp.y * 0.02 - 5.0));
        c *= 1.0 - 0.35 * streak * steep;                                    // stains run down, not across
    }
    return c;
}
vec3 terrainLayers(sampler2D grassTex, sampler2D dirtTex, sampler2D sandTex, sampler2D rockTex, vec3 cover, float wsn, vec3 wp, vec3 n) {
    // weights: grass, dirt, sand in the vertex colour, SNOW in the vertex u, rock the remainder
    float wg = cover.r, wd = cover.g, ws = cover.b;
    wsn = clamp(wsn, 0.0, 1.0);
    float wr = max(0.0, 1.0 - wg - wd - ws - wsn);
    float mixB = 0.6 * smoothstep(0.35, 0.65, fbm2(wp.x * 0.045, wp.z * 0.045));
    // only the layers present here are sampled
    const vec4 none = vec4(0.0);
    vec4 g = wg > 0.001 ? layerPlanar(grassTex, wp.xz, mixB) : none;
    vec4 d = wd > 0.001 ? layerPlanar(dirtTex, wp.xz, mixB) : none;
    vec4 s = ws > 0.001 ? layerPlanar(sandTex, wp.xz, mixB) : none;
    vec4 r = wr > 0.001 ? layerRock(rockTex, wp, n, mixB) : none;
    // height blend: weight plus height (a layer at weight 0 cannot appear), keep the top band
    const float depth = 0.18;
    float bg = wg > 0.001 ? wg + g.a * 0.5 : -1.0;
    float bd = wd > 0.001 ? wd + d.a * 0.5 : -1.0;
    float bs = ws > 0.001 ? ws + s.a * 0.5 : -1.0;
    float br = wr > 0.001 ? wr + r.a * 0.5 : -1.0;
    // snow has no texture: settled powder, a soft mottle, lying LOW (it fills the hollows of the
    // rock's height, so its edge follows the stone instead of a contour line)
    float snowMottle = fbm2(wp.x * 0.11 + 5.3, wp.z * 0.11 - 2.2);
    float bn = wsn > 0.001 ? wsn + (1.0 - r.a) * 0.35 + 0.1 * snowMottle : -1.0;
    vec3 snow = vec3(0.80, 0.84, 0.90) * (0.92 + 0.1 * snowMottle);
    float top = max(max(max(bg, bd), max(bs, br)), bn) - depth;
    float kg = max(bg - top, 0.0), kd = max(bd - top, 0.0), ks = max(bs - top, 0.0), kr = max(br - top, 0.0),
          kn = max(bn - top, 0.0);
    float sum = max(kg + kd + ks + kr + kn, 1e-5);
    vec3 rock = kr > 0.0 ? rockStructure(pow(r.rgb, vec3(2.2)), wp, n) : vec3(0.0);
    // (its bed's tone: darker and cooler or paler and warmer, as limestone, shale and sandstone beds alternate)
    rock *= mix(vec3(0.55, 0.58, 0.64), vec3(1.45, 1.42, 1.36), gRockTone);   // (exactly 1 at 0.5: no layers, no change)
    // snow: brighter on the flats, a faint cold blue where it sits steep or in a hollow of the rock
    snow *= mix(vec3(0.93, 0.96, 1.02), vec3(1.0), smoothstep(0.75, 0.95, n.y));
    vec3 c = (pow(g.rgb, vec3(2.2)) * kg + pow(d.rgb, vec3(2.2)) * kd + pow(s.rgb, vec3(2.2)) * ks +
              rock * kr + snow * kn) / sum;
    gTerrainRock = kr / sum; gTerrainSnow = kn / sum;
    // (each layer also stands at its own height over the rock -- Glenn: grass patches and snow "seem painted onto the
    // surface": the soil and turf a layer over the stone, the snow a blanket on top -- so where one meets another the
    // relief shows a LIP, lit one side and shaded the other, not a line of paint)
    // (the lip from the SMOOTH cover weights, ramping over the metre they blend across: from the crisp height-blend
    // shares it jumped within a pixel and drew a dark outline round every snowfield)
    gTerrainH = (g.a * kReliefGrass * kg + d.a * kReliefDirt * kd + s.a * kReliefSand * ks + r.a * kReliefRock * kr +
                 (1.0 - r.a) * 0.01 * kn) / sum + 0.16 * wg + 0.10 * wd + 0.04 * ws + 0.35 * wsn;
    // a broad macro tint so kilometres of ground aren't one tone (one cheap octave)
    c *= 0.88 + 0.24 * vnoise2(wp.x * 0.008 + 3.1, wp.z * 0.008 - 1.7);
    return c;
}

// THE MACRO SHADING (ADR-0208): the ground's own processes, at the scale the eye reads a hillside by -- gullies and
// hollows darker (shade, damp, deeper soil), ridges and spurs a touch paler (worn, dry), the ground where water gathers
// darker; and THE STAINS (ADR-0213): streaks down a face below its ledges, the creases darker -- on the rock, under no
// snow. `macro`: the macro map's sample (convexity, wetness, tone, hardness); after terrainLayers (its rock and snow shares)
vec3 terrainMacroShade(vec3 albedo, vec4 macro) {
    const float gully = clamp((0.5 - macro.x) * 2.0, 0.0, 1.0), ridge = clamp((macro.x - 0.5) * 2.0, 0.0, 1.0);
    albedo *= (1.0 - 0.22 * gully) * (1.0 + 0.07 * ridge) * (1.0 - 0.22 * macro.y * (1.0 - gTerrainSnow));
    return albedo * (1.0 - 0.45 * macro.w * gTerrainRock);
}

// THE COVER AND MACRO MAPS' SAMPLE at a ground point (set 0 bindings 6, 7; ADR-0208): the cover weights (rgb grass, dirt,
// sand; a snow) and the macro channels; false where the maps do not reach (or the level has none)
bool terrainMapsAt(vec3 wp, out vec4 cover, out vec4 macro) {
    cover = vec4(0.0);
    macro = vec4(0.5, 0.0, 0.5, 0.0);
    if (g.terrainSurface.w < 0.5) return false;
    const vec2 suv = (wp.xz - g.terrainSurface.xy) * g.terrainSurface.z;
    if (suv.x < 0.0 || suv.y < 0.0 || suv.x > 1.0 || suv.y > 1.0) return false;
    cover = textureLod(terrainCoverMap, suv, 0.0);
    macro = textureLod(terrainMacroMap, suv, 0.0);
    return true;
}
