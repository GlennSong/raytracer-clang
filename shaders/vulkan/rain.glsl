// THE RAIN, drawn (ADR-0618). Included by mesh.frag after globals.glsl and terrain_albedo.glsl (hash21).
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
    if (mmH <= 0.0) return 0.0;
    // round the sheet's OWN centre (its instance origin), not the camera's: d is then the ring's radius exactly and
    // the count of columns round it one number. Read round the camera, any offset between the two (a frame's move)
    // made d -- and the column count -- change from pixel to pixel everywhere but straight ahead and behind, where d
    // is stationary: speckle, with a band of true streaks at the middle of the view
    const vec2 rel = p.xz - centre.xz;
    const float d = max(length(rel), 0.5);
    const float ang = atan(rel.y, rel.x) * (1.0 / 6.2831853) + 0.5;   // 0..1 round the ring
    const vec2 tang = vec2(-rel.y, rel.x) / d;
    // cells: ~6 mm of arc a metre of distance across (a streak in it about a pixel wide at any range), ~d/3.5 m tall
    // (at least 1.6): a streak is a drop's fall across the eye's blur -- long and thin, 1:60 and more
    const float n = max(8.0, floor(6.2831853 * d / (0.006 * d + 0.01)));
    const float cellH = max(1.6, d / 3.5);
    // the fall: the pattern moves down at 8 m/s. The wind slants the streaks (a drop carried at half the wind, as the
    // near drops are: RainSystem) -- a shear by the height over the camera, never by the fall itself (the slant
    // changes round the ring: a shear growing with the clock would crush the columns), held small enough that the
    // columns stay even (|slant| <= 0.35, the height within 1.4 d)
    const float carry = min(6.0, 0.5 * g.wind2.w);
    const float slant = clamp(dot(vec2(g.wind1.x, g.wind1.z), tang) * carry / 8.0, -0.35, 0.35);   // m across per m down
    const float above = clamp(p.y - g.cameraPosition.y, -1.4 * d, 1.4 * d);
    const float fall = p.y + g.wind1.w * 8.0;
    const float x = ang * n - slant * above * n / (6.2831853 * d);
    const float col = floor(x);
    const float colW = mod(col, n);   // (the seam: the last cell's neighbour is the first)
    const float y = fall / cellH + hash21(colW, 7.3) * 17.0;   // each column's own phase
    const float row = floor(y);
    // past ~16 m the rain is a VEIL as much as streaks: a faint grey over what is behind it, the far ring's
    const float veil = 0.05 * sqrt(clamp(mmH / 40.0, 0.0, 1.5)) * smoothstep(16.0, 22.0, d);
    // how many cells hold a streak: a drizzle's few to a downpour's many
    const float density = clamp(0.06 + 0.45 * sqrt(mmH / 40.0), 0.0, 0.55);
    if (hash21(colW, row) > density) return veil;
    const vec2 f = vec2(fract(x), fract(y));
    const float cx = 0.3 + 0.4 * hash21(colW + 0.5, row);
    const float len = 0.4 + 0.5 * hash21(row, colW + 0.25);
    const float across = 1.0 - smoothstep(0.0, 0.28, abs(f.x - cx));   // soft-edged
    const float t = f.y / len;
    const float along = t < 1.0 ? smoothstep(0.0, 0.3, t) * (1.0 - smoothstep(0.65, 1.0, t)) : 0.0;   // soft both ends
    // faint and greyish, fainter with distance; a few brighter ones (the near drops are the particles)
    const float bright = 0.6 + 0.8 * step(0.93, hash21(row + 0.75, colW));
    const float a = across * along * bright * (0.16 * (1.0 - smoothstep(6.0, 40.0, d)) + 0.05);
    return clamp(a + veil * (1.0 - a), 0.0, 1.0);
}
