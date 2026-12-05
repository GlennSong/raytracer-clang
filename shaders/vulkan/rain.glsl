// THE RAIN, drawn (ADR-0618; the rings ADR-0619). Included by mesh.frag after globals.glsl and terrain_albedo.glsl (hash21).
//
// THE RAIN SHEET: the far rain, as streaks on a few cylinders round the camera (RainSystem keeps them centred on it,
// radii ~5, 11 and 24 m) instead of thousands of particles. A pixel of a sheet is a point on a ring at distance d from
// the camera; the ring is cut into cells -- a whole number of them round it, so the seam behind you is just another
// cell boundary -- each a streak or none (more of them the harder it rains), each falling at a drop's speed, slanted by
// the wind. A far ring's cells are wider and taller (each streak a few pixels across at any distance) and fainter, and
// the far ring lays a faint grey veil besides. Returns the sheet's opacity here, 0..1; the caller multiplies by the
// rain map (none under a roof). mesh.frag gives the sheets a path of their own at the top of main(): the empty pixels
// (most of a sheet) discarded, the streaks shaded by the sky alone -- no lighting.
float rainSheet(vec3 p, vec3 centre) {
    const float mmH = g.rainMap.y;
    const float density = g.rainDrops.w;   // (the share of cells streaked: 0 while it is dry)
    if (mmH <= 0.0 || density <= 0.0) return 0.0;
    // THE RAIN'S LOOK BY HOW HARD IT RAINS (ADR-0633: wetness.lua `rain`, read once a frame by RainSystem): how far it
    // has fallen (the frame's clock, at the drops' speed), how long and bright its streaks, how many cells hold one
    const float fallen = g.rainDrops.x, lengthK = g.rainDrops.y, bright = g.rainDrops.z;
    // round the sheet's OWN centre (its instance origin), not the camera's: d is then the ring's radius exactly and
    // the count of columns round it one number (read round the camera, any offset between the two -- a frame's move --
    // made the count change from pixel to pixel everywhere but straight ahead: speckle, and a band at the middle)
    const vec2 rel = p.xz - centre.xz;
    const float d = max(length(rel), 0.5);
    // THE WIND (ADR-0633): a drop falls along (carry, -fall), the near drops' very path (RainSystem hands the slope:
    // carry over fall, one vector for both). The pattern is laid on the world SHEARED along that path (a point's place
    // moved back up its drop's path to the camera's height: x + slope * height is the same all along a drop's fall), so
    // every streak slants as its drop falls, the same way as the drops round the camera, at any angle up to the most --
    // and the columns stay even, as a shear of the ring's own angle could not (the slant changes round the ring: such a
    // shear crushed the columns where it changed fastest, and its sign was the wrong way round). The move is held
    // under 0.8 of the ring's radius (eased in), far above and below the camera where it would turn the ring inside out
    vec2 slope = g.rainWind.xy;
    const float sl = length(slope);
    if (sl > g.rainWind.z) slope *= g.rainWind.z / sl;
    const vec2 shift = slope * (p.y - g.cameraPosition.y);
    const float sh = length(shift);
    const vec2 relS = rel + shift / sqrt(1.0 + (sh * sh) / (0.64 * d * d));
    const float ang = atan(relS.y, relS.x) * (1.0 / 6.2831853) + 0.5;   // 0..1 round the ring
    // cells: ~6 mm of arc a metre of distance across (a streak in it about a pixel wide at any range), ~d/3.5 m tall
    // (at least 1.6) by the drops' streak length: a streak is a drop's fall across the eye's blur
    const float n = max(8.0, floor(6.2831853 * d / (0.006 * d + 0.01)));
    const float cellH = max(1.6, d / 3.5) * lengthK;
    const float layer = d * 3.7;   // (each ring its own pattern)
    const float x = ang * n;
    const float col = floor(x);
    const float colW = mod(col, n);   // (the seam: the last cell's neighbour is the first)
    const float y = (p.y + fallen) / cellH + hash21(colW + layer, 7.3) * 17.0;   // each column's own phase
    const float row = floor(y);
    // past ~16 m the rain is a VEIL as much as streaks: a faint grey over what is behind it, the far rings', under the
    // open sky only -- the rain map read where it is laid (#377 review 4: unread, a grey band hung inside stations,
    // arcades and trains, where the far ring passes through a roofed room); one read a pixel, shared with a streak's
    const float veil = 0.05 * sqrt(clamp(mmH / 40.0, 0.0, 1.5)) * smoothstep(16.0, 21.0, d) * g.rainParts.y;
    if (hash21(colW + layer, row) > density) return veil > 0.0 ? veil * rainOpen(p, vec3(0.0, 1.0, 0.0)) : 0.0;
    const vec2 f = vec2(fract(x), fract(y));
    const float cx = 0.3 + 0.4 * hash21(colW + 0.5, row + layer);
    const float len = 0.4 + 0.5 * hash21(row, colW + 0.25 + layer);
    const float across = 1.0 - smoothstep(0.0, 0.28, abs(f.x - cx));   // soft-edged
    const float t = f.y / len;
    const float along = t < 1.0 ? smoothstep(0.0, 0.3, t) * (1.0 - smoothstep(0.65, 1.0, t)) : 0.0;   // soft both ends
    // faint and greyish, fainter with distance; a few brighter ones (the near drops are the particles)
    const float shine = 0.6 + 0.8 * step(0.93, hash21(row + 0.75, colW + layer));
    float a = across * along * shine * bright * (0.16 * (1.0 - smoothstep(6.0, 40.0, d)) + 0.05);
    // NO HEM (ADR-0633): each streak ends at its own height over whatever is under it (the ground, an awning, a roof:
    // the rain map), up to `end_jitter` of its distance above it -- not all along the line where the ring meets the
    // ground. Read only where a streak is, and lowered only below the camera's own height + 2 m (where the ground it
    // ends on can be); higher, the plain read (under the open sky only: no streak under an awning)
    const float drop = p.y < g.cameraPosition.y + 2.0 ? g.rainWind.w * d * hash21(row + 0.31, colW + layer) : 0.0;
    float open = 1.0;
    if (a > 0.004) open = rainOpen(p - vec3(0.0, drop, 0.0), vec3(0.0, 1.0, 0.0));
    else if (veil > 0.0) open = rainOpen(p, vec3(0.0, 1.0, 0.0));
    a *= open;
    return clamp(a + veil * open * (1.0 - a), 0.0, 1.0);
}

// RAIN RINGS (ADR-0615's puddle rings, shared with open water by ADR-0619): drops striking standing water, as the tilt
// they give its normal (subtract it from the normal's x and z). The surface is cut into 0.5 m cells, two layers offset;
// each cell starts a ring at its own moment, `ripple` rings a second per m^2 per mm/h (wetness.lua: puddles2.y), at the
// rain falling at the camera; a ring grows to `radiusM` over 0.7 s and fades. (0, 0) when it is dry. The puddles and
// open water take them at `ring_m` (rainRings); every other wet surface out in the rain, smaller (splash marks).
vec2 rainRingsSized(vec2 xz, float radiusM) {
    const float rate = g.puddles2.y * g.rainMap.y * 0.25;   // rings a second a cell
    if (rate <= 0.0) return vec2(0.0);
    const float life = 0.7;
    vec2 tilt = vec2(0.0);
    for (int layer = 0; layer < 2; ++layer) {
        const vec2 q = xz / 0.5 + float(layer) * vec2(0.37, 0.71);
        const vec2 cell = floor(q);
        const float h = hash21(cell.x + 13.0 * float(layer), cell.y);
        const float age = fract(g.wind1.w * rate + h) / rate;   // s since this cell's last ring
        if (age < life) {
            const vec2 c = cell + 0.2 + 0.6 * vec2(hash21(cell.y, cell.x + 5.0), hash21(cell.x - 3.0, cell.y));
            const vec2 d = (q - c) * 0.5;
            const float r = length(d), rad = radiusM * age / life;
            const float ring = exp(-pow((r - rad) / 0.012, 2.0)) * (1.0 - age / life);
            tilt += (r > 1e-4 ? d / r : vec2(0.0)) * ring * 0.35;
        }
    }
    return tilt;
}
// the puddles' and open water's rings, ADR-0615's size (wetness.lua `ripple_m`)
vec2 rainRings(vec2 xz) { return rainRingsSized(xz, g.puddles2.z); }
