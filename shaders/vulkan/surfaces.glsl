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
// (the roads' ids: surface_ids.glsl)
#define SURF_WALK_SLAB 1.3     // (kerb_coords.h kWalkSlab)
#define SURF_KERBSTONE 0.15    // how wide the kerbstone is
// the ids this file colours; the ones it colours by the mesh's own UV; and the ones whose relief is the road's
#define SURF_IS_ANALYTIC(id) (((id) >= 1u && (id) <= 11u) || ((id) >= SURF_ROADS_FIRST && (id) <= SURF_ROADS_LAST))
#define SURF_BY_MESH_UV(id) ((id) == 11u || ((id) >= SURF_ROADS_FIRST && (id) <= SURF_ROADS_LAST && (id) != SURF_ROADPAINT))
#define SURF_IS_ROAD(id) ((id) == 7u || (id) == 11u || ((id) >= SURF_ROADS_FIRST && (id) <= SURF_ROADS_LAST && (id) != SURF_KERBEDWALK))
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
// how much of a pixel a line covers: `d` metres from its middle, the line `w` wide, the pixel `px` across it. Right at any
// distance, so a groove a centimetre wide thins out down the street instead of turning into a grey band.
float surfLine(float d, float w, float px) { return clamp((0.5 * (w + px) - d) / max(px, 1e-4), 0.0, min(1.0, w / max(px, 1e-4))); }
// CRACKS AS A ROAD HAS THEM (ADR-0795): the slab breaks into plates, straight-sided and meeting at corners. How far `p` (in
// plates) is from the nearest crack between two of them; `keep`: the share of the plates' sides that have cracked.
float asphaltCrack(vec2 p, float keep) {
    vec2 cell = floor(p), f = p - cell, mine = vec2(0.0), mineId = vec2(0.0);
    float nearest = 9.0;
    for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
        vec2 o = vec2(float(x), float(y)), id = cell + o; id -= 1024.0 * floor(id / 1024.0);
        vec2 d = o + 0.1 + 0.8 * vec2(hash21(id.x, id.y), hash21(id.y + 5.3, id.x + 1.7)) - f;
        if (dot(d, d) < nearest) { nearest = dot(d, d); mine = d; mineId = id; }
    }
    float away = 9.0;
    for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
        vec2 o = vec2(float(x), float(y)), id = cell + o; id -= 1024.0 * floor(id / 1024.0);
        vec2 d = o + 0.1 + 0.8 * vec2(hash21(id.x, id.y), hash21(id.y + 5.3, id.x + 1.7)) - f, across = d - mine;
        if (dot(across, across) < 1e-5 || hash21(id.x + mineId.x + 0.5, id.y + mineId.y + 0.25) > keep) continue;
        away = min(away, dot(0.5 * (mine + d), normalize(across)));
    }
    return away;
}
// x: the tar's and the stones' shade; y: its cracks', 1 where there is none (the paint laid over them cracks with them)
vec2 asphaltShade(float u, float v) {
    // ASPHALT (ADR-0378, #450, ADR-0795): the tar's field, the stones in it, and its cracks. Every scale of its grain, from a
    // broad blotch to a grain of sand, is drawn until a pixel is as big as it is, so the road is never smooth at any
    // distance and never shimmers.
    float px = max(SURF_FWIDTH(u), SURF_FWIDTH(v));
    float fine = asphaltStonesShown(px);
    float grain = clamp(1.0 - px * 25.0, 0.0, 1.0);    // gone by 4 cm a pixel
    float mid = clamp(1.0 - px * 9.0, 0.0, 1.0);       // by 11 cm
    float far = clamp(1.0 - px * 3.0, 0.0, 1.0);       // by 33 cm
    float shade = 1.0 + 0.26 * (fbm2(u * 0.35, v * 0.35) - 0.5);
    if (far > 0.0) shade += far * 0.20 * (vnoise2(u * 1.9 + 3.0, v * 1.9) - 0.5);
    if (mid > 0.0) shade += mid * (0.12 * (vnoise2(u * 5.3, v * 5.3 + 7.0) - 0.5) + 0.20 * (vnoise2(u * 14.1 + 1.0, v * 14.1) - 0.5));
    if (grain > 0.0) {
        float n = asphaltGrain(u, v);
        shade += grain * (0.40 * (n - 0.5) + 0.42 * (vnoise2(u * 58.0 + 5.0, v * 58.0) - 0.5) * clamp(1.6 - px * 80.0, 0.0, 1.0));
        if (fine > 0.0) {
            // stones of every grey, few of them pale, close set in tar a little darker than they are; sand between
            vec4 stone = asphaltStone(u, v, n);
            float sand = vnoise2(u * 260.0, v * 260.0) - 0.5;
            shade *= mix(1.0, mix(0.80 + 0.34 * sand, 0.86 + 0.42 * stone.w + 0.55 * stone.w * stone.w * stone.w * stone.w, stone.z), fine);
        }
    }
    float cracks = 1.0;
    if (far > 0.0) {
        vec2 bent = vec2(u, v) + 0.10 * vec2(vnoise2(u * 2.3, v * 2.3), vnoise2(u * 2.3 + 9.0, v * 2.3 + 4.0)) + 0.014 * vec2(vnoise2(u * 17.0, v * 17.0), vnoise2(u * 17.0 + 3.0, v * 17.0));
        // long cracks, a few metres apart, in the older stretches
        float old = smoothstep(0.50, 0.60, fbm2(u * 0.06 - 3.0, v * 0.06 + 1.0));
        if (old > 0.0) cracks *= 1.0 - 0.62 * old * surfLine(2.6 * asphaltCrack(bent / 2.6, 0.42), 0.007 + 0.006 * vnoise2(u * 3.0, v * 3.0), px);
        // and where it is worst, patches broken small, the dirt washed into them
        float broken = smoothstep(0.645, 0.70, fbm2(u * 0.16 + 11.0, v * 0.16 - 5.0));
        if (broken > 0.0 && mid > 0.0) cracks *= 1.0 - broken * mid * (0.10 + 0.55 * surfLine(0.17 * asphaltCrack(bent / 0.17, 0.90), 0.005, px));
    }
    return vec2(shade, cracks);
}
// (x1.45: the bundle's 0.085 is fresh-laid black; a city's roads are a weathered grey, ~0.12, and tar weathers warm)
#define ASPHALT_AGED vec3(1.47, 1.45, 1.40)
vec3 surfAsphalt(vec3 base, float u, float v) {
    vec2 a = asphaltShade(u, v);
    return base * ASPHALT_AGED * (a.x * a.y);
}
// HOW A STREET WEARS (#450): as one road, not lane by lane. `kerb`: metres from the nearest kerb (kerb_coords.h; it runs on
// smoothly through a junction). x: the dirt and oil that gather in the gutter and where cars park; y: the middle, which
// the traffic polishes pale and smooth. Each 0..1, uneven along the street.
vec2 streetWear(float kerb, float u, float v) {
    float uneven = 0.65 + 0.7 * vnoise2(u * 0.16 + 5.3, v * 0.16 - 8.1);
    float dirt = 0.55 * (1.0 - smoothstep(0.8, 4.4, kerb)) + 0.45 * exp(-kerb / 0.40);
    return vec2(min(dirt * uneven, 1.0), smoothstep(1.8, 5.2, kerb) * (1.5 - 0.7 * uneven));
}
// A REPAIR: a square-cut piece laid later, darker, a line of sealing tar round it, where the pipes run: beside a kerb and
// square to it. At most one to a square of ground this wide; it stays inside its square, so a point asks only its own.
#define SURF_REPAIR_SQUARE 16.0
#define SURF_REPAIR_CHANCE 0.35   // (of the squares a street's side runs through)
#define SURF_REPAIR_IN 2.2        // its middle, metres from the kerb
// where the square `p` lies in looks for one (xy), and its lot (z)
vec3 streetRepairSpot(vec2 p) {
    vec2 square = floor(p / SURF_REPAIR_SQUARE);
    float h = hash21(square.x + 31.0, square.y + 17.0);
    return vec3((square + 0.4 + 0.2 * vec2(fract(h * 91.0), fract(h * 337.0))) * SURF_REPAIR_SQUARE, h);
}
// metres out from that square's repair, less than 0 inside it. `kerb`: the distance from the kerb at the spot; `inward`: the
// way it grows there, its change over the 2 m round the spot along each axis.
float streetRepairAway(vec2 p, vec3 spot, float kerb, vec2 inward) {
    float steep = length(inward);
    if (kerb <= 0.0 || kerb > SURF_KERBMAP_TO - 0.5 || steep < 1.5) return SURF_NO_REPAIR;   // (no kerb near, or a corner)
    vec2 n = inward / steep, from = p - spot.xy - n * (SURF_REPAIR_IN - kerb);
    vec2 halfSize = vec2(0.45 + 0.25 * fract(spot.z * 53.0), 0.7 + 1.6 * fract(spot.z * 131.0));
    vec2 q = abs(vec2(dot(from, n), dot(from, vec2(-n.y, n.x)))) - halfSize;
    return max(q.x, q.y);
}
// `street`: metres from the kerb, and out from the nearest repair
vec3 surfCarriageway(vec3 base, vec2 street, float u, float v) {
    vec3 c = surfAsphalt(base, u, v);
    float px = max(SURF_FWIDTH(u), SURF_FWIDTH(v));
    vec2 wear = streetWear(street.x, u, v);
    c *= (1.0 - 0.52 * wear.x) * (1.0 + 0.45 * wear.y);
    c *= mix(vec3(1.0), vec3(1.0, 0.96, 0.90), wear.x);
    // what drips from the engines of parked cars: soft dark spots, a car's half-width from the kerb
    float parked = exp(-(street.x - 1.2) * (street.x - 1.2) / 0.18) * clamp(1.0 - px * 6.0, 0.0, 1.0);
    if (parked > 0.02) c *= 1.0 - 0.30 * parked * smoothstep(0.60, 0.80, vnoise2(u * 2.3 + 9.0, v * 2.3));
    if (street.y < 1.0) {   // (streetRepairAway)
        float inside = 1.0 - smoothstep(-px, px, street.y);
        float tar = (1.0 - smoothstep(0.02, 0.03 + px, abs(street.y))) * clamp(1.0 - px * 8.0, 0.0, 1.0);
        c *= (1.0 - 0.20 * inside) * (1.0 - 0.45 * tar);
    }
    return c;
}
// ROAD PAINT (ADR-0793, 0805): a thin coat on the asphalt's stones, not a strip laid over them. The stones shade it, the
// road's cracks run on through it, the tyres have worn it through in flecks and patches, and the street's dirt has greyed it.
// Some stretches were painted lately and some are nearly gone.
vec3 surfRoadPaint(vec3 base, float u, float v) {
    float px = max(SURF_FWIDTH(u), SURF_FWIDTH(v));
    float fine = asphaltStonesShown(px), n = asphaltGrain(u, v);
    vec2 road = asphaltShade(u, v);
    float patches = vnoise2(u * 1.1 + 3.0, v * 1.1), flecks = vnoise2(u * 11.0, v * 11.0 + 6.0);
    float age = smoothstep(0.30, 0.72, vnoise2(u * 0.045 + 12.0, v * 0.045 - 4.0));   // 0 lately painted .. 1 long ago
    // how much is gone here: a twentieth or so where it is new, about half where it is old
    float worn = 0.62 * patches + 0.38 * flecks + 0.26 * age - 0.07;
    // (paint lets go first along a crack, and where the road has broken up)
    worn += 0.30 * (1.0 - road.y);
    float bare = smoothstep(0.56, 0.80, worn + 0.22 * (n - 0.5));
    float shade = (0.84 - 0.12 * age) + 0.14 * (n - 0.5) - 0.16 * patches;
    if (fine > 0.0) {
        vec4 stone = asphaltStone(u, v, n);
        // the tar between the stones keeps its paint longest and lies in their shade; their tops wear bare first
        bare = mix(bare, clamp(bare + (stone.z - 0.35) * 0.9 * smoothstep(0.40, 0.70, worn), 0.0, 1.0), fine);
        shade *= mix(1.0, 0.86 + 0.20 * stone.z, fine);
    }
    vec3 asphalt = vec3(0.085, 0.085, 0.090) * ASPHALT_AGED * (road.x * road.y);
    return mix(base * shade * road.y, asphalt, 0.92 * bare);
}
// HOW A FREEWAY WEARS (ADR-0795): lane by lane, for its traffic keeps to its lanes -- unlike a street's, whose middle is
// polished and whose kerbs gather the dirt. `lane`: metres from its lane's middle. x: the strip of oil down the middle,
// between the wheels; y: the two tracks the wheels polish pale and smooth. Each 0..1, uneven along the road.
vec2 freewayWear(float lane, float u, float v) {
    // (nobody drives a line: the tracks wander a little and are wide and soft, and long stretches show them less than others)
    float side = abs(lane + 0.5 * (vnoise2(u * 0.05 + 7.0, v * 0.05) - 0.5));
    float worn = smoothstep(0.15, 0.85, 0.65 * vnoise2(u * 0.031 + 2.3, v * 0.031 - 6.1) + 0.35 * vnoise2(u * 0.23, v * 0.23 + 5.0));
    float oil = exp(-side * side / 0.22), track = exp(-(side - 0.90) * (side - 0.90) / 0.16);
    return vec2(oil, track) * (0.25 + 0.75 * worn);
}
// `lane`: metres from its lane's middle, and along the lane
vec3 surfFreeway(vec3 base, vec2 lane, float u, float v) {
    vec3 c = surfAsphalt(base, u, v);
    vec2 lpx = vec2(SURF_FWIDTH(lane.x), SURF_FWIDTH(lane.y));
    float px = max(SURF_FWIDTH(u), SURF_FWIDTH(v)), mid = clamp(1.0 - px * 6.0, 0.0, 1.0);
    vec2 wear = freewayWear(lane.x, u, v);
    c *= (1.0 - 0.26 * wear.x) * (1.0 + 0.20 * wear.y);
    // laid in lengths of 90 m, each its own age, a seam across the road where two meet
    float laid = floor(lane.y / 90.0), into = lane.y - 90.0 * laid;
    c *= 1.06 + 0.30 * hash21(laid + 3.0, 11.0);
    float tar = surfLine(min(into, 90.0 - into), 0.05, lpx.y);
    // CRACKS SEALED WITH TAR: across the road, wandering, one length of 11 m in two; and one down the lane's edge
    float wander = vnoise2(u * 0.35, v * 0.35) - 0.5 + 0.12 * (vnoise2(u * 2.9 + 5.0, v * 2.9) - 0.5);
    float bay = floor(lane.y / 11.0), h = hash21(bay + 7.0, 3.0);
    if (h < 0.55) {
        float at = (bay + 0.25 + 0.5 * fract(h * 83.0)) * 11.0 + 0.5 * wander;
        tar = max(tar, surfLine(abs(lane.y - at), 0.045, lpx.y) * smoothstep(0.38, 0.50, vnoise2(u * 0.13 + 9.0, v * 0.13)));
    }
    tar = max(tar, surfLine(abs(lane.x - 1.60 - 0.16 * wander), 0.045, lpx.x) * smoothstep(0.50, 0.60, vnoise2(u * 0.045 - 4.0, v * 0.045)));
    c *= 1.0 - 0.52 * tar;
    // where someone braked hard: two dark streaks in the wheels' tracks, fading in and out, one length of 70 m in three
    float stretch = floor(lane.y / 70.0), k = hash21(stretch + 19.0, 5.0);
    if (k < 0.34 && mid > 0.0) {
        float from = (stretch + 0.15 + 0.3 * fract(k * 47.0)) * 70.0, run = lane.y - from, len = 14.0 + 16.0 * fract(k * 131.0);
        float streak = 1.0 - smoothstep(0.07, 0.12, abs(abs(lane.x + 0.25 * (fract(k * 17.0) - 0.5)) - 0.78));
        c *= 1.0 - 0.42 * mid * streak * smoothstep(0.0, 0.35 * len, run) * (1.0 - smoothstep(0.92 * len, len, run)) * smoothstep(0.50, 0.58, vnoise2(u * 0.10, v * 0.10 + 3.0));
    }
    return c;
}
// THE HARD SHOULDER (ADR-0795): older, duller asphalt; the rumble strip cut into it beside the edge line; the sand and
// grit the traffic throws out, lying against the barrier. `out`: metres out from the lanes' edge, and along the road.
vec3 surfShoulder(vec3 base, vec2 edge, float u, float v) {
    vec3 c = surfAsphalt(base * 0.92, u, v);
    float grit = smoothstep(0.9, 2.4, edge.x) * smoothstep(0.25, 0.70, 0.6 * vnoise2(u * 0.35, v * 0.35 + 8.0) + 0.4 * vnoise2(u * 2.9, v * 2.9));
    c = mix(c, vec3(0.185, 0.170, 0.145) * (0.8 + 0.4 * vnoise2(u * 21.0, v * 21.0)), 0.50 * grit);
    // the strip: a groove 17 cm long every 30 cm of road, 30 cm wide
    float across = surfLine(abs(edge.x - 0.38), 0.30, SURF_FWIDTH(edge.x));
    float f = edge.y - 0.30 * floor(edge.y / 0.30);
    // (one side of each groove in its own shade, the other catching the light)
    float cut = across * surfLine(abs(f - 0.15), 0.17, SURF_FWIDTH(edge.y));
    return c * (1.0 - cut * mix(0.52, 0.10, smoothstep(0.07, 0.23, f)));
}
// A CAR PARK (ADR-0795): the aisle the cars drive polishes pale; the stalls either side keep what drips under a parked
// engine, and where tyres are turned on the spot. `at`: metres from the aisle's middle (its sign the side), and along the
// aisle from the first stall's line; below -SURF_STALL_LINE there are no stalls, only drive.
// city_lots.h's kCarParkAisle, kCarParkStallL and kCarParkStallW:
#define SURF_CARPARK_AISLE 6.0
#define SURF_STALL_L 5.0
#define SURF_STALL_W 2.7
#define SURF_STALL_LINE 0.12
float carParkInStall(vec2 at) { return at.y > -SURF_STALL_LINE ? abs(at.x) - 0.5 * SURF_CARPARK_AISLE : -1.0; }   // metres into a stall from its mouth
// x: the dirt and oil; y: what the wheels polish
vec2 carParkWear(vec2 at, float u, float v) {
    float uneven = 0.55 + 0.9 * vnoise2(u * 0.21 + 4.1, v * 0.21 - 2.7), in1 = carParkInStall(at);
    float drive = 1.0 - smoothstep(0.35 * SURF_CARPARK_AISLE, 0.62 * SURF_CARPARK_AISLE, abs(at.x));
    float bay = at.y / SURF_STALL_W, off = (bay - floor(bay) - 0.5) * SURF_STALL_W;                         // metres from the stall's middle
    float stall = smoothstep(0.2, 1.4, in1) * exp(-off * off / 0.55) * (0.35 + 0.65 * smoothstep(1.5, 3.8, in1));
    return min(vec2(stall * (0.15 + 0.85 * hash21(floor(bay) + 5.0, at.x < 0.0 ? 2.0 : 9.0)), drive) * uneven, vec2(1.0));
}
vec3 surfCarPark(vec3 base, vec2 at, float u, float v) {
    vec3 c = surfAsphalt(base, u, v);
    float px = max(SURF_FWIDTH(u), SURF_FWIDTH(v)), mid = clamp(1.0 - px * 6.0, 0.0, 1.0), in1 = carParkInStall(at);
    vec2 wear = carParkWear(at, u, v);
    c *= (1.0 - 0.30 * wear.x) * (1.0 + 0.22 * wear.y);
    if (in1 > 0.0) {
        float stall = floor(at.y / SURF_STALL_W), h = hash21(stall + 5.0, at.x < 0.0 ? 2.0 : 9.0);
        vec2 q = vec2(in1, at.y - (stall + 0.5) * SURF_STALL_W);
        // the drip under the engine, nose in: a stain with a ragged edge, black in the worst stalls, and drops round it
        vec2 oil = q - vec2(3.55 + 0.7 * fract(h * 31.0), 0.5 * (fract(h * 73.0) - 0.5));
        float ragged = length(oil) + 0.22 * (vnoise2(u * 5.0 + 2.0, v * 5.0) - 0.5) + 0.10 * (vnoise2(u * 19.0, v * 19.0) - 0.5), size = 0.10 + 0.24 * h;
        float stain = 1.0 - smoothstep(0.55 * size, size + px, ragged);
        float drops = smoothstep(0.70, 0.78, vnoise2(u * 9.0 + 7.0, v * 9.0)) * exp(-dot(oil, oil) / 0.35) * mid;
        c *= 1.0 - (0.18 + 0.50 * h) * max(stain, 0.7 * drops);
        // its lines, painted on: one between every two stalls, stopping short of the head
        float across = abs(at.y - SURF_STALL_W * floor(at.y / SURF_STALL_W + 0.5));
        float line = surfLine(across, SURF_STALL_LINE, SURF_FWIDTH(at.y)) * surfLine(abs(in1 - 0.5 * (SURF_STALL_L - 0.4)), SURF_STALL_L - 0.4, SURF_FWIDTH(in1));
        if (line > 0.0) c = mix(c, surfRoadPaint(vec3(0.90, 0.90, 0.87), u, v), line);
    }
    return c;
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
    if (id == SURF_FREEWAY) relief.z -= 0.09 * freewayWear(street.x, worldPos.x, worldPos.z).y;
    if (id == SURF_CARPARK) relief.z -= 0.06 * carParkWear(street, worldPos.x, worldPos.z).y;
    return relief;
}
// CONCRETE FLAGS (ADR-0793), as a sidewalk is poured: slabs parted by thin tooled grooves, each its own tone, every
// fourth joint across the walk a wider one, a few slabs replaced or cracked; then what the street leaves on them -- dirt
// in the joints, broad stains, spots of trodden gum. `p`: metres across the walk and along it. `u`, `v`: the world's, for
// what does not follow the slabs.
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
    float groove = max(surfLine(edge.x, 0.009, lpx.x), surfLine(edge.y, wide, lpx.y));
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
    float stoneJoint = surfLine(min(f, len - f), 0.010, lpx.y);
    vec3 stone = base * vec3(0.63, 0.64, 0.655) * stoneTone * (1.0 - 0.6 * stoneJoint);
    float isStone = clamp((SURF_KERBSTONE - walk.x) / max(lpx.x, 1e-4) + 0.5, 0.0, 1.0);
    c = mix(c, stone, isStone);
    c *= 1.0 - 0.55 * surfLine(abs(walk.x - SURF_KERBSTONE), 0.012, lpx.x);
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
// coordinates (id 11), or where it lies on its road (surface_ids.glsl). mesh.frag's applySurface and the rays' hits both call it.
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
        case SURF_FREEWAY: c = surfFreeway(base, meshUV, uv.x, uv.y); break;
        case SURF_SHOULDER: c = surfShoulder(base, meshUV, uv.x, uv.y); break;
        case SURF_CARPARK: c = surfCarPark(base, meshUV, uv.x, uv.y); break;
        case SURF_ROADPAINT: c = surfRoadPaint(base, uv.x, uv.y); break;
        case SURF_KERBEDWALK: c = surfKerbedWalk(base, meshUV, uv.x, uv.y); break;
        default:  return base;
    }
    return clamp(c, 0.0, 1.0);
}
