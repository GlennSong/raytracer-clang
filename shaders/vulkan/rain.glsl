// THE RAIN, drawn (ADR-0618; the rings ADR-0619). Included by mesh.frag after globals.glsl and terrain_albedo.glsl (hash21).
//
// THE RAIN SHEET: the far rain on a few cylinders round the camera (RainSystem keeps them centred on it, radii 4, 7,
// 12 and 22 m) instead of thousands of particles -- streaks on the inner ring, a moving veil of curtains on the far
// ones (#377). A pixel of a sheet is a point on a ring at distance d from the camera. The inner ring is cut into cells
// -- a whole number of them round it, so the seam behind you is just another cell boundary -- each a streak or none
// (more of them the harder it rains), each falling at a drop's speed, slanted by the wind. The far rings are a veil:
// curtains of rain, noise falling and drifting with the gusts. Returns the sheet's opacity here, 0..1, under the open
// sky only (the rain map). mesh.frag gives the sheets a path of their own at the top of main(): the empty pixels
// discarded, the rest lit as a raindrop is (rainLight: the probes or the sky round it, the lamps near it).
// THE LIGHT ON A RAINDROP (ADR-0668, #391): what a drop at p sends toward the eye (toEye: unit, from p to the camera),
// for the far rain's sheets and the near drops and splashes alike. A drop has no light of its own -- at night it shows
// only where something lights it, and all but vanishes in front of a dark car:
// - round it: the light probes' and the lamps' light (rain_light.glsl rainNearLight); where the probes do not reach,
//   the sky over it and the horizon behind it, as before;
// - the sun's forward glow when you look toward it, and a lightning flash.
// near: rainNearLight's answer -- worked here a pixel (the drops), or read from rain_light.comp's small picture (the
// sheets, rainSheetNearLight below)
// (Until ADR-0668 the drops carried a fixed glow, 0.04: unseen by day under a sky a hundred times brighter, it was all
// of a drop's light at night, and night's exposure made every streak and the far veil white.)
vec3 rainLightWith(vec4 near, vec3 toEye, vec3 albedo) {
    const vec3 view = -toEye;
    const vec3 behind = normalize(vec3(view.x, 0.05 * length(view.xz) + 1e-3, view.z));
    const vec3 sky = 0.55 * sampleEnvironment(vec3(0.0, 1.0, 0.0)) + 0.45 * sampleEnvironment(behind);
    const float toSun = max(dot(view, normalize(g.skySunDir.xyz)), 0.0);
    const vec3 forward = g.skySunColor.rgb * (0.06 * pow(toSun, 6.0)) * step(0.0, g.skySunDir.y);
    // (a lightning flash lights the rain round the camera -- seen in a downpour though its bolt is lost in the haze:
    //  LightningSystem's flashOnRain, the rain's parts' w)
    const vec3 flash = vec3(0.82, 0.86, 1.0) * g.rainParts.w;
    return albedo * (sky * (1.0 - near.a) + near.rgb) + forward + flash;
}
vec3 rainLight(vec3 p, vec3 toEye, vec3 albedo) { return rainLightWith(rainNearLight(p, toEye), toEye, albedo); }

// ...a SHEET's near light, from rain_light.comp's picture when it ran this frame (g.rainLit.x): one small picture of the
// screen a ring, side by side, each texel the light at the point where its pixel's ray crosses that ring. The veil and
// the streaks are lit smoothly at an eighth of the resolution, so the lamp loop and the probes run once a texel, not
// once for every pixel of four overlapping rings (2-3 ms at 2560x1366, ADR-0668). d: the pixel's distance from the
// ring's centre, which ring it is
vec4 rainSheetNearLight(vec3 p, vec3 toEye, float d, vec2 fragPx) {
    if (g.rainLit.x < 0.5) return rainNearLight(p, toEye);
    int k = 0;
    for (int i = 1; i < 4; ++i) if (abs(d - g.rainRings[i]) < abs(d - g.rainRings[k])) k = i;
    const vec2 size = vec2(textureSize(rainLightTex, 0));
    const float tileW = size.x * 0.25;
    vec2 uv = fragPx / g.aoApply.yz;   // (0..1 over the render size)
    uv.x = clamp(uv.x, 0.5 / tileW, 1.0 - 0.5 / tileW);   // (not into the next ring's picture)
    const vec4 lit = textureLod(rainLightTex, vec2((float(k) + uv.x) * 0.25, uv.y), 0.0);
    return vec4(lit.rgb / max(g.cameraPosition.w, 1e-12), lit.a);   // (stored pre-exposed, rain_light.comp)
}

float rainSheet(vec3 p, vec3 centre) {
    const float mmH = g.rainMap.y;
    const float density = g.rainDrops.w;   // (the share of the inner ring's cells streaked: 0 while it is dry)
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
    // and the columns stay even, as a shear of the ring's own angle could not. The move is held under 0.8 of the
    // ring's radius (eased in), far above and below the camera where it would turn the ring inside out
    vec2 slope = g.rainWind.xy;
    const float sl = length(slope);
    if (sl > g.rainWind.z) slope *= g.rainWind.z / sl;
    const vec2 shift = slope * (p.y - g.cameraPosition.y);
    const float sh = length(shift);
    const vec2 relS = rel + shift / sqrt(1.0 + (sh * sh) / (0.64 * d * d));
    const float ang = atan(relS.y, relS.x) * (1.0 / 6.2831853) + 0.5;   // 0..1 round the ring
    // THE VEIL (#377, Glenn: "what is that regular diagonal streaking noise? ... it doesn't read like that"): past a few
    // metres rain is not separate streaks but a soft moving veil -- curtains of it, metres wide and tens of metres tall,
    // falling and drifting with the gusts, denser and thinner as they pass. Two octaves of the shared value noise on the
    // ring (its arc in metres across, the drops' fall down it), a slow gust over it all; none nearer than ~6 m (the
    // streaks' and the near drops' room) and fading in to 8 m. Under the open sky only (the rain map, read once below)
    float veil = 0.0;
    if (d > 5.0 && g.rainParts.y > 0.0) {
        const float t = g.wind1.w;
        const float arc = ang * 6.2831853 * d;
        const float cx = arc / 4.0 + t * 0.12 + d * 1.7, cy = (p.y + fallen) / 28.0;
        const float n = 0.65 * vnoise2(cx, cy) + 0.35 * vnoise2(2.3 * cx + 5.1, 2.1 * cy - 3.7);
        const float gust = 0.6 + 0.4 * vnoise2(t * 0.06 + d * 0.3, 7.7);
        veil = 0.05 * sqrt(clamp(mmH / 40.0, 0.0, 1.5)) * mix(0.3, 1.0, smoothstep(0.3, 0.8, n)) * gust *
               smoothstep(5.0, 8.0, d) * g.rainParts.y;
    }
    // THE STREAKS: the inner ring only (the near drops' neighbours; past ~6 m the veil). Cells ~6 mm of arc a metre of
    // distance across, ~d/3.5 m tall (at least 1.6) by the drops' streak length; each streak its own (#377): its
    // length, width, brightness and a slight lean jittered, its column's phase its own -- no two alike, no even grid
    float a = 0.0;
    float dropAt = 0.0;
    if (d < 6.0) {
        const float n = max(8.0, floor(6.2831853 * d / (0.006 * d + 0.01)));
        const float cellH = max(1.6, d / 3.5) * lengthK;
        const float layer = d * 3.7;   // (each ring its own pattern)
        const float x = ang * n;
        const float col = floor(x);
        const float colW = mod(col, n);   // (the seam: the last cell's neighbour is the first)
        const float y = (p.y + fallen) / cellH + hash21(colW + layer, 7.3) * 17.0;   // each column's own phase
        const float row = floor(y);
        if (hash21(colW + layer, row) <= density) {
            const vec2 f = vec2(fract(x), fract(y));
            const float lean = (hash21(row + 2.3, colW + layer) - 0.5) * 0.5;          // (a quarter cell over its height)
            const float cx = 0.3 + 0.4 * hash21(colW + 0.5, row + layer) + lean * (f.y - 0.5);
            const float len = (0.4 + 0.5 * hash21(row, colW + 0.25 + layer)) * (0.5 + hash21(row + 9.1, colW + layer));
            const float wide = 0.6 + 0.8 * hash21(colW + 4.4, row + layer);
            const float across = 1.0 - smoothstep(0.0, 0.28 * wide, abs(f.x - cx));   // soft-edged
            const float tt = f.y / max(0.05, len);
            const float along = tt < 1.0 ? smoothstep(0.0, 0.35, tt) * (1.0 - smoothstep(0.6, 1.0, tt)) : 0.0;   // soft ends
            const float shine = 0.5 + 0.9 * hash21(row + 0.75, colW + layer);
            a = across * along * shine * bright * 0.16;
            // NO HEM (ADR-0633): each streak ends at its own height over whatever is under it, below the camera + 2 m
            dropAt = p.y < g.cameraPosition.y + 2.0 ? g.rainWind.w * d * hash21(row + 0.31, colW + layer) : 0.0;
        }
    }
    if (a <= 0.004 && veil <= 0.0) return 0.0;
    // (one rain-map read a pixel: the streak's own end, else the veil's point -- no rain under a roof, ADR-0633/#377)
    const float open = rainOpen(p - vec3(0.0, a > 0.004 ? dropAt : 0.0, 0.0), vec3(0.0, 1.0, 0.0));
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
