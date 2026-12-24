// THE PROCEDURAL SURFACES (ADR-0640): what mesh.frag paints on a material by its surface id -- brick, concrete, stucco,
// roof tiles, shingles, corrugated sheet, asphalt, paving, cobbles, wood and the road's markings -- moved whole out of
// mesh.frag, so the rays' hits (rt_hit.glsl: the reflections and the light probes) take the same colours: the bounce off
// red brick is red. Needs terrain_albedo.glsl's noise first. The includer may #define SURF_NO_DERIVATIVES (a compute
// pass: no screen footprint): each surface's fine detail (flecks, cracks) is then faded as far road's is -- what a ray
// hit's diffuse bounce wants is the surface's average.
// The Metal renderer loads this file too (shaders/metal/glsl_shared.metal), so keep to words both languages have.
#define SURFACES_PI 3.14159265   // (mesh.frag's SURF_PI; a macro because Metal spells a file-wide constant another way)
#ifdef SURF_NO_DERIVATIVES
#define SURF_FWIDTH(x) (0.5)
#else
#ifndef DETAIL_FOOTPRINT
#define DETAIL_FOOTPRINT 1.0
#endif
#define SURF_FWIDTH(x) (fwidth(x) * DETAIL_FOOTPRINT)   // (upscaling, as at the window's size: ADR-0666)
#endif
#define SURF_CARRIAGEWAY 26u   // (renderer.h's Surface::Carriageway: a lane-built road, its mesh UV in metres from its kerb and along it)
#define SURF_KERBEDWALK 27u    // (Surface::KerbedWalk: its sidewalk, its mesh UV in metres from its kerb and along it)
#define SURF_ROADPAINT 28u     // (Surface::RoadPaint: its lines, bars and arrows)
#define SURF_WALK_SLAB 1.3     // (kerb_coords.h kWalkSlab)
#define SURF_KERBSTONE 0.15    // how wide the kerbstone is
// the ids this file colours; the ones it colours by the mesh's own UV; and the ones whose relief is the road's
#define SURF_IS_ANALYTIC(id) (((id) >= 1u && (id) <= 11u) || ((id) >= SURF_CARRIAGEWAY && (id) <= SURF_ROADPAINT))
#define SURF_BY_MESH_UV(id) ((id) == 11u || (id) == SURF_CARRIAGEWAY || (id) == SURF_KERBEDWALK)
#define SURF_IS_ROAD(id) ((id) == 7u || (id) == 11u || (id) == SURF_CARRIAGEWAY || (id) == SURF_ROADPAINT)
float tile1(float x, float m) { return x - m * floor(x / m); }
vec2 surfUV(vec3 p, vec3 n) {
    if (abs(n.y) > 0.5) return vec2(p.x, p.z);
    vec2 t = vec2(n.z, -n.x);
    float tl = length(t);
    t = tl < 1e-6 ? vec2(1.0, 0.0) : t / tl;
    return vec2(p.x * t.x + p.z * t.y, p.y);
}
vec3 surfBrick(vec3 base, float u, float v) {
    const float courseH = 0.075, brickL = 0.20, mortar = 0.011;
    float row = floor(v / courseH);
    float off = (mod(abs(row), 2.0) < 1.0) ? 0.0 : brickL * 0.5;
    float uu = u + off, col = floor(uu / brickL);
    float fy = v - row * courseH, fx = uu - col * brickL;
    float joint = min(min(fy, courseH - fy), min(fx, brickL - fx));
    float h = hash21(col, row), h2 = hash21(col * 1.7 + 3.1, row * 0.9 + 5.7);
    float shade = 0.74 + 0.46 * h;
    if (h2 < 0.12) shade *= 0.6;
    shade *= 0.94 + 0.12 * (fx / brickL);
    float t = clamp((joint - mortar) / 0.004, 0.0, 1.0);
    return mix(vec3(0.30, 0.29, 0.27), base * shade, t);
}
vec3 surfConcrete(vec3 base, float u, float v) {
    float n = fbm2(u * 0.6, v * 0.6), fine = vnoise2(u * 9.0, v * 9.0);
    float shade = 0.84 + 0.22 * n + 0.06 * (fine - 0.5);
    float gu = tile1(u, 3.0); gu = min(gu, 3.0 - gu);
    float gv = tile1(v, 3.0); gv = min(gv, 3.0 - gv);
    float jt = smoothstep(0.015, 0.04, min(gu, gv));
    return base * shade * (0.74 + 0.26 * jt);
}
vec3 surfStucco(vec3 base, float u, float v) {
    float n = fbm2(u * 3.0, v * 3.0), fine = vnoise2(u * 22.0, v * 22.0);
    return base * (0.90 + 0.12 * (n - 0.5) + 0.10 * (fine - 0.5));
}
vec3 surfRoofTile(vec3 base, float u, float v) {
    const float tileW = 0.18, rowH = 0.32;
    float row = floor(v / rowH);
    float off = (mod(abs(row), 2.0) < 1.0) ? 0.0 : tileW * 0.5;
    float uu = u + off, col = floor(uu / tileW);
    float fx = uu - col * tileW, fy = v - row * rowH;
    float curve = sin(SURFACES_PI * (fx / tileW));
    float valley = smoothstep(0.0, 0.02, min(fx, tileW - fx));
    float lap = smoothstep(0.0, 0.05, fy);
    float h = hash21(col, row);
    return base * ((0.55 + 0.5 * curve) * (0.85 + 0.30 * h) * valley * (0.6 + 0.4 * lap));
}
vec3 surfShingle(vec3 base, float u, float v) {
    const float tabW = 0.30, rowH = 0.14;
    float row = floor(v / rowH);
    float off = (mod(abs(row), 2.0) < 1.0) ? 0.0 : tabW * 0.5;
    float uu = u + off, col = floor(uu / tabW);
    float fx = uu - col * tabW, fy = v - row * rowH;
    float h = hash21(col, row);
    float key = smoothstep(0.0, 0.012, min(fx, tabW - fx));
    float shadow = smoothstep(0.0, 0.03, fy);
    return base * (0.82 + 0.32 * h) * (0.55 + 0.45 * key) * (0.5 + 0.5 * shadow);
}
vec3 surfCorrugated(vec3 base, float u, float v) {
    const float ribW = 0.12;
    float rib = cos(2.0 * SURFACES_PI * u / ribW);
    float shade = 0.72 + 0.28 * rib;
    float rust = fbm2(u * 1.5, v * 0.6);
    float rmask = clamp((rust - 0.62) / 0.18, 0.0, 1.0) * 0.45;
    return base * shade * (1.0 - rmask) + vec3(0.40, 0.22, 0.12) * rmask;
}
// ASPHALT'S STONES (#450): one in most 1.8 cm cells, of its own size, place and shade, standing a little proud of the
// tar. Its colour and its bump are the same stone. xy: how far the surface leans, z: how much of the stone is here, w:
// its shade, 0..1. `grain`: the centimetres' noise here, which bends the rows of cells so they never line up. The cells
// are counted within 4096, so a street far from the world's middle hashes as finely.
vec4 asphaltStone(float u, float v, float grain) {
    vec2 p = vec2(u, v) / 0.018 + vec2(1.1, -0.8) * grain;
    p.x += fract(floor(p.y) * 0.381966);              // (each row slid along its own way: no columns)
    vec2 cell = floor(p), id = cell - 4096.0 * floor(cell / 4096.0);
    float h = hash21(id.x, id.y), k = hash21(id.y + 7.7, id.x + 3.1);
    vec2 d = p - cell - 0.5 - 0.40 * (vec2(h, k) - 0.5);
    d.y *= 0.8 + 0.6 * fract(k * 13.0);               // (not all round)
    float r = 0.16 + 0.30 * fract(h * 7.0 + k);
    float in1 = 1.0 - smoothstep(0.65 * r, r, length(d));
    return vec4(d * (in1 / r), in1, k);
}
// how much of the stones a pixel `px` metres wide still shows: none by 1.6 cm, before they could shimmer
float asphaltStonesShown(float px) { return 1.0 - smoothstep(0.004, 0.016, px); }
float asphaltGrain(float u, float v) { return vnoise2(u * 27.0, v * 27.0); }
vec3 surfAsphalt(vec3 base, float u, float v) {
    // ASPHALT (ADR-0378, #450): the tar's dark field with its broad blotches; the stones in it; a coarser grain of a few
    // centimetres that carries on where the stones are too small to see; and thin dark CRACK seams. Each fades with
    // distance (fwidth: what a pixel covers) to its own average, so far road neither shimmers nor changes shade.
    float px = max(SURF_FWIDTH(u), SURF_FWIDTH(v));
    float fine = asphaltStonesShown(px);
    float grain = clamp(1.0 - px * 25.0, 0.0, 1.0);    // gone by 4 cm a pixel
    float mid = clamp(1.0 - px * 4.0, 0.0, 1.0);       // the cracks: gone by 25 cm a pixel
    float shade = 1.0 + 0.16 * (fbm2(u * 0.4, v * 0.4) - 0.5);
    if (grain > 0.0) {
        float n = asphaltGrain(u, v);
        shade += 0.42 * (n - 0.5) * grain;
        if (fine > 0.0) {
            vec4 stone = asphaltStone(u, v, n);
            shade *= mix(1.0, mix(0.86, 0.80 + 1.50 * stone.w * stone.w, stone.z), fine);
        }
    }
    if (mid > 0.0) {
        float cracked = smoothstep(0.48, 0.62, fbm2(u * 0.2 - 3.0, v * 0.2 + 1.0));
        if (cracked > 0.0) {
            float seam = abs(fbm2(u * 0.7 + 1.1, v * 0.7 + 4.2) - 0.5);
            shade *= 1.0 - 0.45 * mid * cracked * (1.0 - smoothstep(0.0, 0.006 + px * 0.5, seam));
        }
    }
    // (x1.45: the bundle's 0.085 is fresh-laid black; a city's roads are a weathered grey, ~0.12)
    return base * shade * 1.45;
}
// HOW A STREET WEARS (#450): as one road, not lane by lane. `kerb`: metres from the nearest kerb (kerb_coords.h; it runs on
// smoothly through a junction). x: the dirt and oil that gather in the gutter and where cars park; y: the middle, which
// the traffic polishes pale and smooth. Each 0..1, uneven along the street.
vec2 streetWear(float kerb, float u, float v) {
    float uneven = 0.65 + 0.7 * vnoise2(u * 0.16 + 5.3, v * 0.16 - 8.1);
    float dirt = 0.55 * (1.0 - smoothstep(0.8, 4.4, kerb)) + 0.45 * exp(-kerb / 0.40);
    return vec2(min(dirt * uneven, 1.0), smoothstep(1.8, 5.2, kerb) * (1.5 - 0.7 * uneven));
}
// `street`: metres from the kerb, and along it
vec3 surfCarriageway(vec3 base, vec2 street, float u, float v) {
    vec3 c = surfAsphalt(base, u, v);
    float px = max(SURF_FWIDTH(u), SURF_FWIDTH(v));
    vec2 wear = streetWear(street.x, u, v);
    c *= (1.0 - 0.52 * wear.x) * (1.0 + 0.45 * wear.y);
    c *= mix(vec3(1.0), vec3(1.0, 0.96, 0.90), wear.x);
    // what drips from the engines of parked cars: soft dark spots, a car's half-width from the kerb
    float parked = exp(-(street.x - 1.2) * (street.x - 1.2) / 0.18) * clamp(1.0 - px * 6.0, 0.0, 1.0);
    if (parked > 0.02) c *= 1.0 - 0.30 * parked * smoothstep(0.60, 0.80, vnoise2(u * 2.3 + 9.0, v * 2.3));
    // A REPAIR: a square-cut piece laid later, darker, a line of sealing tar round it, where the pipes run: 1.5 to 3 m from
    // a kerb. One 16 m of kerb in seven has one.
    if (street.x < 4.0) {
        float bay = floor(street.y / 16.0);
        float h = hash21(bay + 31.0, floor(u / 64.0) + 17.0 * floor(v / 64.0));
        if (h < 0.14) {
            float k = fract(h * 91.0), m = fract(h * 337.0);
            vec2 centre = vec2(2.2, (bay + 0.3 + 0.4 * k) * 16.0), halfSize = vec2(0.45 + 0.25 * m, 0.7 + 1.6 * k);
            vec2 q = abs(street - centre) - halfSize;
            float away = max(q.x, q.y);
            float inside = 1.0 - smoothstep(-px, px, away);
            float tar = (1.0 - smoothstep(0.02, 0.03 + px, abs(away))) * clamp(1.0 - px * 8.0, 0.0, 1.0);
            c *= (1.0 - 0.20 * inside) * (1.0 - 0.45 * tar);
        }
    }
    return c;
}
// ROAD PAINT (ADR-0793): a thin coat on the asphalt's stones, not a strip laid over them. The stones shade it, the tyres
// have worn it through in flecks and patches, and the street's dirt has greyed it.
vec3 surfRoadPaint(vec3 base, float u, float v) {
    float px = max(SURF_FWIDTH(u), SURF_FWIDTH(v));
    float fine = asphaltStonesShown(px), n = asphaltGrain(u, v);
    float patches = vnoise2(u * 1.1 + 3.0, v * 1.1), flecks = vnoise2(u * 11.0, v * 11.0 + 6.0);
    // how much is gone here: 0.10 or so on the whole, up to half in the worst patches
    float worn = 0.62 * patches + 0.38 * flecks;
    float bare = smoothstep(0.56, 0.80, worn + 0.22 * (n - 0.5));
    float shade = 0.80 + 0.14 * (n - 0.5) - 0.16 * patches;
    if (fine > 0.0) {
        vec4 stone = asphaltStone(u, v, n);
        // the tar between the stones keeps its paint longest and lies in their shade; their tops wear bare first
        bare = mix(bare, clamp(bare + (stone.z - 0.35) * 0.9 * smoothstep(0.40, 0.70, worn), 0.0, 1.0), fine);
        shade *= mix(1.0, 0.86 + 0.20 * stone.z, fine);
    }
    return mix(base * shade, surfAsphalt(vec3(0.085, 0.085, 0.090), u, v), 0.85 * bare);
}
// THE ROAD'S RELIEF: xy, how the stones lean its normal (world x and z); z, what they and the wear add to its roughness.
// No broader bumps: a low lamp or a headlight skims the road, and the waves of 3 to 40 cm that were here broke its
// light into black and white blotches (#450).
vec3 roadRelief(uint id, vec3 worldPos, vec2 street) {
    float px = max(SURF_FWIDTH(worldPos.x), SURF_FWIDTH(worldPos.z));
    float fine = asphaltStonesShown(px);
    vec3 relief = vec3(0.0);
    if (fine > 0.0) {
        vec4 stone = asphaltStone(worldPos.x, worldPos.z, asphaltGrain(worldPos.x, worldPos.z));
        relief = vec3(stone.xy * 0.30, 0.16 * (0.5 - stone.z)) * fine;
    }
    if (id == SURF_CARRIAGEWAY) relief.z -= 0.07 * streetWear(street.x, worldPos.x, worldPos.z).y;
    return relief;
}
// CONCRETE FLAGS (ADR-0793), as a sidewalk is poured: slabs parted by thin tooled grooves, each its own tone, every
// fourth joint across the walk a wider one, a few slabs replaced or cracked; then what the street leaves on them -- dirt
// in the joints, broad stains, spots of trodden gum. `p`: metres across the walk and along it. `u`, `v`: the world's, for
// what does not follow the slabs.
// How much of a pixel a line covers: `d` metres from its middle, the line `w` wide, the pixel `px` across it. Right at any
// distance, so a groove a centimetre wide thins out down the street instead of turning into a grey band.
float pavingLine(float d, float w, float px) { return clamp((0.5 * (w + px) - d) / max(px, 1e-4), 0.0, min(1.0, w / max(px, 1e-4))); }
vec3 surfFlags(vec3 base, vec2 p, float slab, float u, float v) {
    vec2 cell = floor(p / slab), f = p - cell * slab, edge = min(f, slab - f);
    vec2 lpx = vec2(SURF_FWIDTH(p.x), SURF_FWIDTH(p.y));
    float px = max(SURF_FWIDTH(u), SURF_FWIDTH(v));
    float h = hash21(cell.x + 3.0, cell.y), k = fract(h * 57.0), m = fract(h * 311.0);
    float tone = 1.0 + 0.11 * (h - 0.5);
    tone *= k < 0.05 ? 1.11 : (k > 0.94 ? 0.87 : 1.0);                    // (a newer slab; an older, dirtier one)
    float soiled = 0.65 * vnoise2(u * 0.6 + 7.0, v * 0.6 - 2.0) + 0.35 * vnoise2(u * 2.1, v * 2.1);
    tone *= 1.0 + 0.28 * (soiled - 0.5);
    float fine = clamp(1.0 - px * 60.0, 0.0, 1.0);                        // the sand's grain: gone by 1.7 cm a pixel
    if (fine > 0.0) tone *= 1.0 + fine * (0.13 * (vnoise2(u * 90.0, v * 90.0) - 0.5) + 0.09 * (vnoise2(u * 23.0, v * 23.0) - 0.5));
    // the grooves, and the dirt that gathers along them
    float line4 = floor(p.y / slab + 0.5);                                // (the joint across the walk nearest here)
    float wide = line4 - 4.0 * floor(line4 / 4.0) < 0.5 ? 0.016 : 0.009;
    float groove = max(pavingLine(edge.x, 0.009, lpx.x), pavingLine(edge.y, wide, lpx.y));
    float near = min(edge.x, edge.y), mid = clamp(1.0 - px * 12.0, 0.0, 1.0);
    tone *= 1.0 - 0.10 * mid * exp(-near / 0.035) * (0.5 + soiled);
    if (mid > 0.0) {
        // a hairline crack across one slab in twelve
        if (m < 0.08) {
            float seam = abs(fbm2(u * 0.8 + 1.1, v * 0.8 + 4.2) - 0.47);
            tone *= 1.0 - 0.42 * mid * (1.0 - smoothstep(0.0, 0.004 + px * 0.5, seam));
        }
        // gum: a dark spot of 2 to 4 cm in about one 45 cm square in four
        vec2 g = vec2(u, v) / 0.45, gc = floor(g), gi = gc - 2048.0 * floor(gc / 2048.0);
        float gh = hash21(gi.x + 0.5, gi.y + 0.25);
        if (gh < 0.24) {
            vec2 at = vec2(0.15) + 0.7 * vec2(fract(gh * 71.0), fract(gh * 193.0));
            float r = 0.010 + 0.011 * fract(gh * 419.0);
            tone *= 1.0 - 0.30 * mid * (1.0 - smoothstep(r - 0.004, r + 0.002 + px, length((g - gc - at) * 0.45)));
        }
    }
    // (the bundle's 0.6 is concrete just poured; walked on for years it is about 0.4)
    vec3 c = base * vec3(0.70, 0.695, 0.69) * tone;
    return c * mix(vec3(1.0), vec3(0.36, 0.34, 0.31), groove);
}
vec3 surfPavement(vec3 base, float u, float v) { return surfFlags(base, vec2(u, v), 1.2, u, v); }
// A SIDEWALK BESIDE ITS KERB: a kerbstone of its own colour, in lengths of two slabs, then the flags, laid along the
// street. `walk`: metres in from the kerb and along it (kerb_coords.h; past 12 m "in" there is no kerb).
vec3 surfKerbedWalk(vec3 base, vec2 walk, float u, float v) {
    vec3 c = surfFlags(base, vec2(walk.x - SURF_KERBSTONE, walk.y), SURF_WALK_SLAB, u, v);
    if (walk.x > 1.2) return c;
    vec2 lpx = vec2(SURF_FWIDTH(walk.x), SURF_FWIDTH(walk.y));
    // the kerbstone: greyer and a little darker, scuffed by tyres on its outer edge
    float len = 2.0 * SURF_WALK_SLAB, f = walk.y - len * floor(walk.y / len);
    float stoneTone = 0.92 + 0.10 * (hash21(floor(walk.y / len), 5.0) - 0.5);
    stoneTone *= 1.0 - 0.22 * exp(-walk.x / 0.03) * smoothstep(0.35, 0.65, vnoise2(walk.y * 1.7, 3.0));
    float stoneJoint = pavingLine(min(f, len - f), 0.010, lpx.y);
    vec3 stone = base * vec3(0.63, 0.64, 0.655) * stoneTone * (1.0 - 0.6 * stoneJoint);
    float isStone = clamp((SURF_KERBSTONE - walk.x) / max(lpx.x, 1e-4) + 0.5, 0.0, 1.0);
    c = mix(c, stone, isStone);
    c *= 1.0 - 0.55 * pavingLine(abs(walk.x - SURF_KERBSTONE), 0.012, lpx.x);
    // the street's grime, fading over the first metre
    return c * (1.0 - 0.10 * exp(-walk.x / 0.45));
}
vec3 surfCobble(vec3 base, float u, float v) {
    const float cell = 0.18;
    float cu = u / cell, cv = v / cell, iu = floor(cu), iv = floor(cv);
    float best = 1e9, bh = 0.0;
    for (int dj = -1; dj <= 1; ++dj)
        for (int di = -1; di <= 1; ++di) {
            float ci = iu + float(di), cj = iv + float(dj);
            float jx = hash21(ci, cj), jy = hash21(ci + 5.2, cj + 1.7);
            float px = ci + 0.5 + (jx - 0.5) * 0.7, py = cj + 0.5 + (jy - 0.5) * 0.7;
            float dx = cu - px, dy = cv - py, dd = dx * dx + dy * dy;
            if (dd < best) { best = dd; bh = hash21(ci + 9.1, cj + 4.3); }
        }
    float stone = smoothstep(0.0, 0.12, 0.62 - sqrt(best));
    return mix(vec3(0.32, 0.30, 0.27), base * (0.7 + 0.6 * bh), stone);
}
vec3 surfWood(vec3 base, float u, float v) {
    const float boardH = 0.18;
    float row = floor(v / boardH), fy = v - row * boardH;
    float h = hash21(row, 3.0), grain = vnoise2(u * 40.0, row * 9.0 + v * 2.0);
    float shadow = smoothstep(0.0, 0.02, fy);
    return base * (0.85 + 0.20 * h + 0.12 * (grain - 0.5)) * (0.55 + 0.45 * shadow);
}
vec3 surfRoadMarkings(vec3 base, float mu, float mv, float wu, float wv) {
    // One surface id covers the welded road, split by road-local mu: the
    // sidewalk/curb band (mu in [0,1]) wears concrete pavement, the carriageway
    // (mu in [1,3]) asphalt grain under the lane paint. wu/wv = the world-planar
    // UV the other surfaces tile by. Mirrors scene.cpp / WGSL / Metal.
    if (mu < 0.98) {
        // Sidewalk band: concrete grain + scoring joints that FOLLOW the curb
        // (slab tops bake u = -(metres along the kerb loop)). Curb faces (u = 0)
        // stay plain. Mirrors scene.cpp / WGSL / Metal.
        float spk = vnoise2(wu * 26.0, wv * 26.0);
        vec3 c = base * (0.92 + 0.10 * (spk - 0.5));
        float su = -mu;
        if (su > 0.02) {
            float t = tile1(su, 1.5);
            float jd = min(t, 1.5 - t);
            c = c * (0.68 + 0.32 * smoothstep(0.02, 0.06, jd));
        }
        return c;
    }
    vec3 deck = surfAsphalt(base, wu, wv);              // grained asphalt deck
    // Dashed lane DIVIDER strip (u = 4, v = raw arc-length): one thin strip per
    // internal same-direction lane boundary on multilane roads; 3 m of white
    // paint every 7.5 m. Mirrors scene.cpp / WGSL / Metal.
    if (mu > 3.5)
        return (fract(mv / 7.5) < 0.4) ? vec3(0.86, 0.86, 0.83) : deck;
    float lat = mu - 2.0;
    float yL = 1.0 - smoothstep(0.013, 0.019, abs(lat - 0.030));
    float yR = 1.0 - smoothstep(0.013, 0.019, abs(lat + 0.030));
    float y  = max(yL, yR);
    float wL = 1.0 - smoothstep(0.016, 0.022, abs(lat - 0.86));
    float wR = 1.0 - smoothstep(0.016, 0.022, abs(lat + 0.86));
    float w  = max(wL, wR);
    // The centreline ENDS before a crosswalk (device: the double yellow cut
    // through the zebra bars): the band ends at mv ~3.6, so the yellow fades in
    // just past it. Without crosswalks mv is a large sentinel (full-length line).
    y *= smoothstep(4.0, 4.8, mv);
    vec3 c = mix(deck, vec3(0.82, 0.68, 0.13), y);
    c = mix(c, vec3(0.86, 0.86, 0.83), w);
    // Zebra crosswalk painted into the road texture (ADR-0062): mv = metres PAST
    // the junction mouth (baked by the road mesher), so the band sits set back on
    // the approach, not in the intersection. Bars run across the carriageway (mu).
    // Mirror of the Metal path (shaders/metal/common.metal) for backend parity.
    // Only the carriageway (mu in [~1,3]) — the raised sidewalk/curb shares this
    // surface but carries a 0..1 UV, so gate on mu > 1.05 to keep paint off the curb.
    float cwEdge = smoothstep(0.5, 0.8, mv) * (1.0 - smoothstep(3.3, 3.6, mv));
    float bars = step(0.5, fract((mu - 1.0) * 4.0));
    c = mix(c, vec3(0.90, 0.90, 0.88), cwEdge * bars * step(1.05, mu));
    return c;
}

// A SURFACE'S COLOUR by its id (SURF_IS_ANALYTIC; any other: `base`), on a point with normal `n`; `meshUV` the road's road-local
// coordinates (id 11), or its kerb's (26, 27). mesh.frag's applySurface and the rays' hits both call it.
vec3 surfaceAlbedo(uint id, vec3 base, vec3 worldPos, vec3 n, vec2 meshUV) {
    vec2 uv = surfUV(worldPos, n);
    vec3 c;
    switch (id) {
        case 1u:  c = surfBrick(base, uv.x, uv.y); break;
        case 2u:  c = surfConcrete(base, uv.x, uv.y); break;
        case 3u:  c = surfStucco(base, uv.x, uv.y); break;
        case 4u:  c = surfRoofTile(base, uv.x, uv.y); break;
        case 5u:  c = surfShingle(base, uv.x, uv.y); break;
        case 6u:  c = surfCorrugated(base, uv.x, uv.y); break;
        case 7u:  c = surfAsphalt(base, uv.x, uv.y); break;
        case 8u:  c = surfPavement(base, uv.x, uv.y); break;
        case 9u:  c = surfCobble(base, uv.x, uv.y); break;
        case 10u: c = surfWood(base, uv.x, uv.y); break;
        case 11u: c = surfRoadMarkings(base, meshUV.x, meshUV.y, uv.x, uv.y); break;
        case SURF_CARRIAGEWAY: c = surfCarriageway(base, meshUV, uv.x, uv.y); break;
        case SURF_ROADPAINT: c = surfRoadPaint(base, uv.x, uv.y); break;
        case SURF_KERBEDWALK: c = surfKerbedWalk(base, meshUV, uv.x, uv.y); break;
        default:  return base;
    }
    return clamp(c, 0.0, 1.0);
}
