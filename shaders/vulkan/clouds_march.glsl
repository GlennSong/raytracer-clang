// THE VOLUMETRIC CLOUDS: their density, light and march, one text for both renderers. clouds.frag includes it; Metal
// loads it as it is, inside a struct (shaders/metal/clouds_open.metal), so a change to the clouds is made once, here.
// The includer has these names in scope already:
//   u            -- the clouds' settings (clouds.frag's CloudUniforms; filled by src/renderer/cloud_march_params.h)
//   baseNoise, detailNoise -- the tiling noise volumes (cloud_noise.h)
//   weatherMap   -- R coverage, G cloud type, B wetness or the cell's height, A the high air's moisture; tiling
//   highClouds   -- the high clouds' patterns, R hairs, G ripples, B veil (high_cloud_noise.h); tiling, mipped
// Written in the words the two languages share: no `out` parameters, no array constructors, no gl_ names.
//
// It covers two domains, by u.layer.w: 0 a SLAB (the cloudscape over a ground scene) and 1 a SHELL (a planet's deck).

float clRemap(float x, float a, float b, float c, float d) {
    return c + (x - a) / max(b - a, 1e-5) * (d - c);
}

// A pixel's own number in [0, 1), a hash with no pattern in it
float clHash(uvec2 pixel, uint salt) {
    uint h = pixel.x * 2654435761u ^ pixel.y * 2246822519u ^ salt;
    h = (h ^ (h >> 16)) * 0x7feb352du;
    h = (h ^ (h >> 15)) * 0x846ca68bu;
    h ^= h >> 16;
    return float(h & 0xFFFFFFu) / 16777216.0;
}

float clLayerHeight(vec3 p) {
    float h = (u.layer.w < 0.5) ? p.y : (length(p - u.planetCenter.xyz) - u.layer.z);
    return clamp((h - u.layer.x) / max(1e-4, u.layer.y - u.layer.x), 0.0, 1.0);
}

// The WEATHER MAP: a kilometres-scale coverage field over the deck, reusing
// the base texture's perlin-worley R at ~140x the billow scale — formations
// and true gaps, with the tile period beyond the march distance. Fixed
// mid-slice: the field must not swim as the ray climbs the slab.
// THE WIND moves the WHOLE field (#59, Glenn: "the clouds still wobble"): only the billow noise used to drift,
// through a coverage map pinned to the ground, so every cloud stood still while its insides churned through it --
// clouds that boil and wobble in place. Now the weather map, the shape and the detail all ride the same wind:
// a cloud drifts across the sky as one body; the detail runs a little ahead, so its edges still evolve, slowly.
vec3 clWind() { return vec3(u.windOffset.x, 0.0, u.windOffset.y); }   // (the weather's wind, integrated: ADR-0337)

// THE WEATHER MAP (ADR-0336): x the coverage field, y the cloud type at this point (the map's G spread over the live
// weather's type range). Its own 2D texture, R the slice of the base volume the march used to read, so the sky keeps
// its layout.
// THE WEATHER MAP THAT PLACES THE CLOUDS (ADR-0386; engine/sky/cloud_map.h): x the footprint (the coverage here: 0
// clear air .. 1 a cloud's heart), y the cell's type slot, z its own top as a fraction of its type's height; zero
// past the map's square. Laid out in the air: the world plus the drift.
vec3 clMap(vec2 xz) {
    vec2 uv = (xz + clWind().xz - u.mapRect.xy) * u.mapRect.z;
    if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0)))) return vec3(0.0);
    return textureLod(weatherMap, uv, 0.0).rgb;
}
bool clMapOn() { return u.mapRect.w > 0.5; }

// The type's shape at this height: x density from its profile, y its density scale, z erosion, w anvil -- the four
// types blended along the axis by where `type` falls between neighbours
vec4 clTypeShape(float type, float hf) {
    const float a = clamp(type, 0.0, 1.0) * 3.0;
    const int i = min(int(a), 2);
    const float f = a - float(i);
    const vec4 P = mix(u.typeProfile[i], u.typeProfile[i + 1], f);
    const vec4 Q = mix(u.typeParams[i], u.typeParams[i + 1], f);
    const float prof = smoothstep(P.x, max(P.y, P.x + 1e-3), hf) * (1.0 - smoothstep(P.z, max(P.w, P.z + 1e-3), hf));
    return vec4(prof, Q.x, Q.y, Q.z);
}

// A map cell's base and top (m). The slot is the cell's own (the map's G), between two types only where the bilinear
// read crosses cells; its top is its own here (the map's B: lower for a small cell, and toward any cell's rim).
vec2 clCellSpan(float slot, float topFrac) {
    const float a = clamp(slot, 0.0, 1.0) * 3.0;
    const int i = min(int(a), 2);
    const vec2 H = mix(u.typeHeights[i].xy, u.typeHeights[i + 1].xy, a - float(i));
    return vec2(H.x, H.x + (H.y - H.x) * topFrac);
}

vec2 clWeather(vec2 xz) {
    if (clMapOn()) {
        const vec3 m = clMap(xz);
        return vec2(m.x, m.y);
    }
    vec2 q = (xz + clWind().xz) * (u.params.z * 0.035);
    if (u.detail.w > 0.5) return vec2(textureLod(baseNoise, vec3(q.x, 0.37, q.y), 0.0).r, 2.0 / 3.0);   // (RT_CLOUD_TYPES=0: the old slice, cumulus)
    const vec4 w = textureLod(weatherMap, q, 0.0);
    return vec2(w.r, mix(u.typeRange.x, u.typeRange.y, w.g));
}
// Coverage after the weather map: fair skies carve banks with real gaps,
// storm coverage saturates the field into a full deck.
float clLocalCoverage(float weather) {
    // LOW coverage is gated by the weather map, not just scaled: the threshold
    // rides the top of a noise field, and 3 % still peppered the whole sky
    // with popcorn. Under ~0.25 only the field's peaks may hold cloud, so a
    // clear day is a few isolated puffs; fair and up are unchanged.
    float gate = mix(smoothstep(0.55, 0.85, weather), 1.0, smoothstep(0.05, 0.25, u.params.x));
    return clamp(u.params.x * (0.30 + 1.4 * weather) * gate, 0.0, 1.0);
}

// THE FINE EROSION at the point `q` of the shape noise's space: how much of a thin edge the detail noise eats, 0..1.
// WISPS (ADR-0384; Glenn, 2026-11-08: "the clouds are very solid looking and lack any of the wispiness of real
// clouds"). As Schneider's Nubis (2015/2017): the detail's lookup SWIRLED by a low-frequency warp (a coarse read of the
// same volume standing in for his curl texture), most at the base, where cumulus tears into strands, least at the
// billowing top; WISPY at the base and BILLOWY above (the fBm, inverted over the lowest tenth).
// `fine` (0..1): how much of it the picture can hold here; past that the warp's own coarse read takes over, so far
// banks keep a ragged outline without cells finer than a pixel.
// Two sizes of lump, their contrast stretched (kRagged: the noise keeps near its middle, and eaten evenly an edge only
// moves back, as smooth as it was).
const vec2 kRagged = vec2(0.2, 0.8);
const float kCrumbScale = 5.0;       // the smaller lumps' lookup, and their part
const float kCrumbShare = 0.3;
// How much less the finest erosion takes from a cloud's top than from its foot: domes above, rags below (ADR-0810)
const float kDomeSmooth = 0.45;
float clErosion(vec3 q, float hf, float fine) {
    const vec3 dq = q + clWind() * (0.08 * u.params.z) + vec3(0.0, 0.002 * u.skyAmbient.w * u.params.z, 0.0);
    const vec3 wv = textureLod(detailNoise, dq * 0.5 + vec3(0.31, 0.17, 0.53), 0.0).rgb;
    float erode = (wv.r * 0.625 + wv.g * 0.25 + wv.b * 0.125) * (1.0 - fine) * 0.8;
    if (fine > 0.0) {
        const vec3 warp = (wv - 0.5) * 2.0 * (0.15 * u.frame.z) * (1.0 - 0.6 * hf);
        const vec3 det = textureLod(detailNoise, (dq + warp) * 2.0, 0.0).rgb;
        const float fbm = det.r * 0.625 + det.g * 0.25 + det.b * 0.125;
        const vec3 small = textureLod(detailNoise, (dq + warp) * kCrumbScale, 0.0).rgb;
        const float crumbs = small.r * 0.625 + small.g * 0.25 + small.b * 0.125 - 0.5;
        const float lump = smoothstep(kRagged.x, kRagged.y, fbm + crumbs * kCrumbShare * fine);
        erode += mix(lump, 1.0 - lump, clamp(hf * 10.0, 0.0, 1.0)) * fine;
    }
    return erode * (1.0 - kDomeSmooth * smoothstep(0.15, 0.6, hf));
}

// The billows at `q`: perlin-worley, shaped by the finer Worleys beside it. 0 the hollows .. 1 the lumps' hearts
float clBillows(vec3 q) {
    const vec4 n = textureLod(baseNoise, q * 0.25, 0.0);   // (one level: the march's derivatives are undefined)
    return clamp(clRemap(n.r, n.g * 0.625 + n.b * 0.25 + n.a * 0.125 - 1.0, 1.0, 0.0, 1.0), 0.0, 1.0);
}

// How deep the billows cut into a cell's body (the share of it they may take), and how fast it is whole past its face
const float kBillowDepth = 0.85;
// How far a cloud's foot is lifted between the lumps that hang from it: metres, and at most this
// share of its height (a share alone stood a storm on legs three kilometres long)
const float kFootLift = 450.0;
const float kFootShare = 0.45;
const float kBodyRise = 3.0;
// ...and how deep the finest erosion does
const float kErodeBody = 2.0;
// A cell this tall (m) starts to billow at a tower's scale as well, wholly by the second (a fair-weather cloud partly:
// by the small ones alone its top was rubble, ADR-0810): lumps a few hundred metres
// across on a cloud 8 km high read as gravel stuck to a wall
const float kTowerFrom = 200.0;
const float kTowerFull = 2200.0;
const float kTowerShare = 0.75;      // how much of a full tower's shape the great billows are
// NOT ALL ONE SIZE: a slow noise says where a cloud swells into broad smooth domes and where it is crowded with small
// puffs, so the lumps' size and how torn they are change from place to place
const float kCalmFrom = 0.45;
const float kCalmFull = 0.7;
const float kCalmScale = 0.045;
const float kBroadScale = 0.15;
const float kTowerScale = 0.42;      // the tower's billows against the small ones (their tile near 7 km)
// How far a tower leans (m, either way), from this height to that, and the noise it leans by: far longer
// than its billows (at 0.1 it shredded every tower's upper half into popcorn)
const float kLean = 900.0;
const float kLeanFrom = 1500.0;
const float kLeanFull = 5000.0;
const float kLeanScale = 0.02;
// The footprint at which a cell would be its whole body (over 1: none is quite, so the billows shape its heart too)
const float kSideShare = 1.25;

// The cloud's extinction at p, per metre. `fine` 0..1: how much of the finest erosion to cut (clErosion); below 0 the
// shape alone, which is all the light's own marches need.
// `blur` 0..1: the cloud as a long step sees it, its billows smoothed out and its face a slope. A sample that stands for
// a kilometre must not say all or nothing: the light behind it came in flat patches with hard edges.
//
// WITH THE MAP (ADR-0386) A CLOUD IS A BODY WITH ITS SURFACE CUT BACK BY NOISE (ADR-0796). The body: 0 at the
// cell's outline, 1 in its heart, from the footprint sideways and the type's profile between its base and ITS OWN TOP
// HERE -- the map's top is already domed toward the cell's rim (cloud_map.cpp). The billows then eat in from the
// surface, each at its own depth in all three directions. Before, the noise was cut by a footprint that was the same at
// every height: a tall cell stood as that outline pulled upward, a wall with upright streaks.
float clDensity(vec3 p, float fine, float blur) {
    float hf = clLayerHeight(p);
    if (hf <= 0.0 || hf >= 1.0) return 0.0;
    const vec3 q = (p + clWind()) * (u.params.z * max(u.shape.x, 1e-3));
    vec4 shape;
    float d;
    float torn = 1.0;
    if (clMapOn()) {
        // (a tower LEANS AND BULGES as it rises: high up, the map is read a little to one side, by a slow noise. Read
        // straight down, every nick in the footprint's rim ran the whole height of the cloud as a ridge)
        vec2 lean = vec2(0.0);
        const float high = smoothstep(kLeanFrom, kLeanFull, p.y);
        if (high > 0.0) lean = (textureLod(baseNoise, q * kLeanScale, 0.0).gb - 0.5) * (2.0 * kLean * high);
        const vec3 m = clMap(p.xz + lean);
        if (m.x <= 0.004) return 0.0;
        const vec2 H = clCellSpan(m.y, m.z);
        hf = (p.y - H.x) / max(1.0, H.y - H.x);
        if (hf <= 0.0 || hf >= 1.0) return 0.0;
        const float calm = blur >= 1.0 ? 0.5 : smoothstep(kCalmFrom, kCalmFull, textureLod(baseNoise, q * kCalmScale + vec3(0.63, 0.29, 0.11), 0.0).r);
        const float small = 1.0 - mix(0.5, 1.0, calm) * mix(kTowerShare, 0.9, calm) * smoothstep(kTowerFrom, kTowerFull, H.y - H.x);   // (the small billows' part)
        const bool great = blur < 1.0 && small < 1.0;
        float dome = 0.5;
        if (great) dome = mix(calm < 1.0 ? clBillows(q * kTowerScale + vec3(0.37, 0.11, 0.73)) : 0.0,
                              calm > 0.0 ? clBillows(q * kBroadScale + vec3(0.71, 0.43, 0.19)) : 0.0, calm);
        torn = mix(1.25, 0.45, calm);
        // (THE FOOT hangs in the same great lumps: one height all over, it was a flat grey ceiling)
        const float lift = min(kFootLift / max(1.0, H.y - H.x), kFootShare) * (1.0 - dome) * (1.0 - hf) * (1.0 - hf);
        shape = clTypeShape(m.y, max(hf - lift, 0.0));
        const float body = shape.x * min(m.x / kSideShare, 1.0);
        if (body <= 0.0) return 0.0;
        // (a tower's shadow needs its great billows only: the small ones at their middle)
        float billow = blur >= 1.0 || (fine < 0.0 && small <= 1.0 - kTowerShare + 1e-3) ? 0.5 * small : clBillows(q) * small;
        if (blur >= 1.0) billow = 0.5;
        else if (great) billow += dome * (1.0 - small);
        billow = mix(billow, 0.5, blur);
        const float cut = (1.0 - billow) * kBillowDepth;
        d = (body - cut) / (1.0 - cut);
    } else {
        const vec2 wx = clWeather(p.xz);
        shape = clTypeShape(wx.y, hf);
        if (shape.x <= 0.0) return 0.0;
        // (the anvil: its coverage grows near the top)
        const float cov = pow(clLocalCoverage(wx.x), clRemap(clamp(hf, 0.7, 0.8), 0.7, 0.8, 1.0, mix(1.0, 0.5, shape.w)));
        d = clamp((clBillows(q) - (1.0 - cov)) / max(1e-3, cov), 0.0, 1.0) * shape.x;
    }
    if (d <= 0.0) return 0.0;
    const float rise = clMapOn() ? mix(kBodyRise, 1.0, blur) : 1.0;
    // the erosion as a remap, so a thin edge is eaten whole and the heart stays solid
    if (fine >= 0.0) {
        const float e = clamp(clErosion(q, hf, fine) * u.detail.x * shape.z * torn * (clMapOn() ? kErodeBody : 1.8), 0.0, 0.95);
        d = (d - e * (1.0 - clamp(d, 0.0, 1.0))) / (1.0 - e * (1.0 - clamp(d, 0.0, 1.0)));
    }
    // (the skin thins as a square: a rim you can see into, not a shell)
    const float whole = clamp(d * rise, 0.0, 1.0);
    return whole * mix(whole, 1.0, whole) * shape.y * u.params.y;
}

// Henyey-Greenstein, normalised so isotropic (g = 0) returns 1 — the result
// multiplies a directional sun term that carries no compensating 4pi.
float clPhaseHG(float mu, float g) {
    float g2 = g * g;
    return (1.0 - g2) / pow(1.0 + g2 - 2.0 * g * mu, 1.5);
}

// Two lobes when the wisps are on (ADR-0384): the cloud's own and a sharp forward one -- the bright rim of a cloud
// edge in front of the sun (the silver lining), which one broad lobe could not give
float clPhase(float mu, float g) {
    float p = clPhaseHG(mu, g);
    return u.frame.z > 0.0 ? mix(p, clPhaseHG(mu, 0.8), 0.1) : p;
}

// Where a ray enters and leaves the layer (x, y; metres along it). It misses where y <= x.
vec2 clLayerInterval(vec3 origin, vec3 dir) {
    const vec2 MISS = vec2(0.0, -1.0);
    if (u.layer.w < 0.5) {
        if (abs(dir.y) < 1e-5) {
            if (origin.y < u.layer.x || origin.y > u.layer.y) return MISS;
            return vec2(0.0, u.march.w);
        }
        float ta = (u.layer.x - origin.y) / dir.y;
        float tb = (u.layer.y - origin.y) / dir.y;
        return vec2(max(min(ta, tb), 0.0), max(ta, tb));
    }
    vec3 oc = origin - u.planetCenter.xyz;
    float b = dot(oc, dir);
    float cOut = dot(oc, oc) - u.layer.y * u.layer.y;
    float discOut = b * b - cOut;
    if (discOut < 0.0) return MISS;
    float sOut = sqrt(discOut);
    float outerFar = -b + sOut;
    if (outerFar < 0.0) return MISS;
    float t0 = max(-b - sOut, 0.0);
    float t1 = outerFar;
    float cIn = dot(oc, oc) - u.layer.x * u.layer.x;
    float discIn = b * b - cIn;
    if (discIn > 0.0) {
        float innerNear = -b - sqrt(discIn);
        if (innerNear > 0.0) t1 = min(t1, innerNear);
    }
    return vec2(t0, t1);
}

// THE HIGH CLOUDS (ADR-0384, ADR-0797): the ice sheet 9 km up, thin and far enough off that it has no depth to march --
// one flat reading of patterns baked once (high_cloud_noise.h) and drawn out along the sweep, drifting with the deck.
// Three kinds, each covering the share of the sky the weather gives it (u.high): CIRRUS, hairs of falling ice;
// RIPPLES, a mackerel sky's rows of grains; the VEIL, a milky sheet that rings the sun. The high air's moisture places
// them (the weather map's A), and one kind passes into another. Over the slab only. Premultiplied rgb, and its opacity.

// The high clouds' patterns at a place on the sheet, x along the sweep (m); `metres` across the pixel there
vec3 clHighPattern(vec2 p, float metres) {
    const float kTile = 26000.0, kTexels = 1024.0;   // the picture's width, m; high_cloud_noise.h kHighSize
    return textureLod(highClouds, p / kTile, log2(max(metres * kTexels / kTile, 1.0))).rgb;
}
// How deep a place lies in a cloud covering the share `cover` of the sky, 0 at its edge .. 1, `soft` of the axis wide
float clHighDepth(float cover, float air, float soft) {
    return cover <= 0.0 ? 0.0 : clamp((air - (1.0 - cover)) / soft, 0.0, 1.0);
}
vec4 clHighClouds(vec3 camPos, vec3 dir, vec3 sunDir) {
    const float kHeight = 9000.0;
    if (max(u.high.x, max(u.high.y, u.high.z)) <= 0.0 || u.layer.w > 0.5 || dir.y < 0.02 || camPos.y > kHeight) return vec4(0.0);
    const float t = (kHeight - camPos.y) / dir.y;
    const vec3 P = camPos + dir * t;
    const vec2 sweep = u.shape.yz, xz = P.xz + u.windOffset.xy;
    const vec2 p = vec2(dot(xz, sweep), dot(xz, vec2(-sweep.y, sweep.x)));
    const float kPixel = 0.0015;                          // a half-size pixel's angle, about; the sheet lies slant to it
    const float metres = t * kPixel / sqrt(dir.y);
    const vec3 pattern = clHighPattern(p, metres);

    // THE HIGH AIR's moisture: the map's, passing before its edge into the veil's own pattern read very large -- the
    // sheet runs on to the horizon, where a flat map 40 km across does not reach
    float air = clHighPattern(p * 0.31, 0.0).b;
    if (clMapOn()) {
        const float mapped = 1.0 - smoothstep(20000.0, 32000.0, length(P.xz - camPos.xz));
        air = mix(air, textureLod(weatherMap, (xz - u.mapRect.xy) * u.mapRect.z, 0.0).a, mapped);
    }
    const float fade = 1.0 - smoothstep(60000.0, 200000.0, t);   // (into the haze)

    // CIRRUS: at a patch's edge only its strongest hairs stand, so it frays; deeper in the fainter ones join
    const float tuft = clHighDepth(u.high.x, air, 0.55);
    const float hairs = tuft <= 0.0 ? 0.0 : smoothstep(0.0, 1.0, pattern.r * 0.95 - 0.4 * (1.0 - tuft)) * smoothstep(0.0, 0.5, tuft);
    // RIPPLES: where the air is drier than the hairs' (they are a different cloud, seldom in one place)
    const float shoal = clHighDepth(u.high.z, 1.0 - air, 0.4);
    float grains = 0.0, relief = 0.0;
    if (shoal > 0.0) {
        grains = smoothstep(0.0, 0.8, pattern.g - 0.3 * (1.0 - shoal)) * smoothstep(0.0, 0.5, shoal);
        // each grain brighter on the side toward the sun (the pattern a little way that way is thinner)
        const float kGrain = 110.0;                       // m
        const vec2 toSun = normalize(vec2(dot(sunDir.xz, sweep), dot(sunDir.xz, vec2(-sweep.y, sweep.x))) + vec2(1e-5, 0.0));
        relief = (pattern.g - clHighPattern(p + toSun * kGrain, metres).g) * grains;
    }
    // THE VEIL: it comes in everywhere at once and thickens, only a little sooner where the air is moist (left to the air
    // alone it stood in marbled swirls), and a little thicker in drawn-out bands
    const float sheet = u.high.y <= 0.0 ? 0.0 : smoothstep(0.0, 1.0, 1.5 * u.high.y - 0.2 * (1.0 - air)) * (0.7 + 0.3 * pattern.b);

    // (each lets through what the others leave)
    const float kHairs = 0.55, kGrains = 0.30, kSheet = 0.4;   // the most each hides of the sky
    const float alpha = (1.0 - (1.0 - kHairs * hairs) * (1.0 - kGrains * grains) * (1.0 - kSheet * sheet)) * fade;

    // THE LIGHT: the ice scatters the sun forward, and through a veil its crystals ring the sun at 22 degrees -- a sharp
    // inner edge, fading outward
    const float cosSun = dot(dir, sunDir);
    const float out22 = 57.29578 * acos(clamp(cosSun, -1.0, 1.0)) - 22.0;
    const float halo = smoothstep(-0.8, 0.2, out22) * exp(-max(out22, 0.0) / 2.0) * sheet;
    const vec3 sunLight = u.sunColor.rgb * u.sunColor.w;
    const float kHalo = 0.45, kRelief = 0.10;
    const vec3 lit = sunLight * (0.6 * clPhase(cosSun, 0.6) + kHalo * halo + kRelief * relief) + u.skyAmbient.rgb;
    return vec4(max(lit, vec3(0.0)) * alpha, alpha);
}

// What a pixel's ray found: the overlay (rgb the light the cloud adds, a the share of what is behind that comes
// through), and THE CLOUD'S DEPTH (ADR-0334): the distance to the cloud, weighted by what each step added to the pixel;
// -1 where it found none. The history reprojects by it (clouds_resolve.frag) -- by the deck's middle height it pasted
// last frame's clouds in the wrong place whenever the camera was near or above the deck, and they slid.
struct CloudSample {
    vec4 overlay;
    float depth;
};
CloudSample clSample(vec4 overlay, float depth) {
    CloudSample s;
    s.overlay = overlay;
    s.depth = depth;
    return s;
}

// THE LIGHT AT A POINT IN A CLOUD (ADR-0796).
// How much cloud (optical depth) lies from p along `dir`: `count` samples, each step longer than the last, so the first
// feel the lump the point is in and the last the tower beside it. `first` the first step's length, `grow` each next one's
// against it. The shape alone: light spreads, so the finest edges cast no shadow worth its price.
// (past this depth the diffuse light left is under a twentieth: no need to look further)
const float kDark = 200.0;
// A step this long (m) sees the cloud wholly smoothed
const float kBlurOver = 800.0;
float clDepthAlong(vec3 p, vec3 dir, float first, float grow, int count, float metre, float jitter) {
    float depth = 0.0, at = 0.0, len = first;
    for (int j = 0; j < count && depth < kDark; ++j) {
        depth += clDensity(p + dir * (at + len * jitter), -1.0, min(len / (kBlurOver * metre), 1.0)) * len;
        at += len;
        len *= grow;
    }
    return depth;
}
// Light that has scattered many times over still comes through a cloud: of what enters a slab of optical depth t,
// 1 / (1 + t * 3/4 (1 - g)) leaves its far side when nothing is absorbed (the two-stream result; a droplet's g is 0.85,
// so 0.11). It falls slowly and never to nothing, which is what makes a cloud's shaded side grey and its base dark
// without a black core.
// (0.23, between the droplets' 0.11, by which a fair-weather cloud lit through on every side showed no shade at all, and
// 0.3, by which its underside was one flat grey: ADR-0810)
const float kDiffuse = 0.23;
float clDiffuse(float depth) { return 1.0 / (1.0 + kDiffuse * depth); }

// The sun's march: from this first step (m), each this much longer, so six reach some 1.6 km
const float kSunStep = 18.0;
const float kSunGrow = 2.3;
// The sky's: straight up, two samples
const float kSkyStep = 90.0;
const float kSkyGrow = 5.0;
const int kSkySamples = 2;
// How bright the many-times-scattered sunlight is against the light straight from the sun
const float kScatteredSun = 0.7;

vec3 clLight(vec3 p, vec3 sunDir, float mu, float metre, float jitter) {
    const vec3 sun = u.sunColor.rgb * u.sunColor.w;
    const float toSun = clDepthAlong(p, sunDir, kSunStep * metre, kSunGrow, int(u.march.y), metre, jitter);
    const float toSky = clDepthAlong(p, vec3(0.0, 1.0, 0.0), kSkyStep * metre, kSkyGrow, kSkySamples, metre, jitter);
    vec3 light = sun * (exp(-toSun) * clPhase(mu, u.march.z) + kScatteredSun * clDiffuse(toSun));
    // the sky above through what cloud is over the point, and the sunlit ground's light from below
    light += u.skyAmbient.rgb * (0.35 + 0.65 * clDiffuse(toSky));
    light += sun * (0.06 * (1.0 - clLayerHeight(p)) * max(0.0, sunDir.y));
    // A LIGHTNING FLASH (ADR-0635): the cloud round the channel lit from inside, falling off with the distance
    // (the light scattered many times over: no shadow march, the falloff is its whole shape)
    if (u.flash.w > 0.0) {
        const vec3 df = p - u.flash.xyz;
        light += vec3(0.82, 0.86, 1.0) * (u.flash.w / (dot(df, df) + 40000.0));
    }
    return light;
}

// THE MARCH'S STEPS (m, and shares of the distance t from the camera, since a far step covers fewer pixels)
const float kSearchLeast = 45.0;      // looking for a cloud
const float kSearchMost = 220.0;
const float kSearchShare = 0.012;
const float kSearchFrom = 1000.0;     // (nearer than this the least step grows no smaller)
const int   kFaceHalvings = 5;        // finding its face: the last search step halved this often
const float kInsideLeast = 4.0;       // inside it
const float kInsideShare = 0.0012;
const float kInsideDepth = 0.5;      // ...no more optical depth than this a step
const float kInsideGrow = 1.7;
const int   kOutside = 2;             // this many empty steps together, and the ray is out of it
const float kFineFrom = 4500.0;       // the finest erosion's cells near a pixel's size: it hands over from here
const float kFineGone = 16000.0;      // ...to here

// The march of one ray: `pixel` its place on the half-size target, `dir` its direction (unit), `openSky` nothing of the
// scene is in the way, else tScene metres along it.
//
// SEARCH, FIND THE FACE, THEN SHORT STEPS INSIDE (ADR-0796; Glenn, 2026-12-28: "Find the edge of the cloud with a ray
// and then take shorter steps inside of the cloud volume"). Light dies within some 7 m of a storm cloud and 20 m of a fair one,
// so what a pixel shows is the cloud's face, and a march that lands anywhere in a 100 m step shows a different depth in
// each pixel: grain, and shelves where the steps line up.
//
// `part` (THE CLOUD DOME, ADR-0815): 0 the whole deck; 1 only what is near, 2 only what is far, each a share of the same
// density that hands over between kDomeFrom and kDomeWhole, so that the two, one behind the other, are the whole again.
const float kDomeFrom = 8000.0, kDomeWhole = 10000.0;   // m
float clShareOf(int part, float t) {
    const float far = smoothstep(kDomeFrom, kDomeWhole, t);
    return part == 0 ? 1.0 : (part == 1 ? 1.0 - far : far);
}
// The sample `behind` seen through `s`, both premultiplied
CloudSample clBefore(CloudSample s, vec4 behind) {
    return clSample(vec4(s.overlay.rgb + s.overlay.a * behind.rgb, s.overlay.a * behind.a), s.depth);
}
CloudSample clMarchPart(vec2 pixel, vec3 camPos, vec3 dir, float tEnd, int part) {
    const vec3 sunDir = normalize(u.sunDirection.xyz);
    const vec2 span = clLayerInterval(camPos, dir);
    const float t0 = span.x;               // (where the ray enters the deck: its haze goes by this, whatever the part)
    const float tFrom = part == 2 ? max(t0, kDomeFrom) : t0;
    const float t1 = min(min(span.y, tEnd), part == 1 ? kDomeWhole : span.y);
    if (t1 <= tFrom) return clSample(vec4(0.0, 0.0, 0.0, 1.0), -1.0);

    const int steps = int(u.march.x);
    // (the lengths above are a sky's, in metres; a planet's shell has its own scale, a cloudscape's deck being ~1500 m)
    const float metre = clMapOn() ? 1.0 : max(1e-6, (u.layer.y - u.layer.x) / 1500.0);
    const float mu = dot(dir, sunDir);
    // every pixel starts its steps at its own offset, re-rolled each frame, and the history averages what is left of the
    // steps away (ADR-0332, ADR-0328)
    const uvec2 px = uvec2(pixel);
    const float jitter = fract(clHash(px, 374761393u) + u.frame.x);
    // (the light's samples only round the middle of their steps: the last are a kilometre long, and one that may land
    // anywhere in it lights a pixel and leaves its neighbour dark)
    const float lightJitter = 0.25 + 0.5 * fract(clHash(px, 26699u) + u.frame.x);

    float transmittance = 1.0;
    vec3 scattered = vec3(0.0);
    float depthSum = 0.0, depthW = 0.0;
    float t = tFrom;
    float clear = tFrom;       // the last place along the ray known to hold no cloud
    bool inside = false;
    vec3 light = vec3(0.0);
    int lit = 0;            // the steps taken in this cloud
    int empty = 0;          // ...and how many of the last found nothing
    float len = 0.0, density = 0.0;
    // (the search and the steps inside each have their own `steps`: a thin cloud in front must not leave the ones behind
    // it to be looked for in strides that miss them)
    int looked = 0;
    for (int i = 0; i < 2 * steps && looked < steps && t < t1; ++i) {
        // THE RAY ALWAYS REACHES ITS END: the least a search step may be is the one that, growing with the distance,
        // brings the steps left to it. (Shared out evenly, a ray 40 km long strode hundreds of metres right in front of
        // the camera, and a near cloud's thin rim was met by one pixel and missed by the next: speckle)
        const float from = max(t, kSearchFrom * metre);
        const float least = from * (pow(max(t1 / from, 1.0), 1.0 / float(steps - looked)) - 1.0);
        const float search = max(clamp(kSearchShare * t, kSearchLeast * metre, kSearchMost * metre), least);
        const float fine = 1.0 - smoothstep(kFineFrom * metre, kFineGone * metre, t);
        if (!inside) {
            ++looked;
            const float at = min(t + search * jitter, t1);
            if (clDensity(camPos + dir * at, fine, 0.0) <= 0.0) {
                clear = at;
                t += search;
                continue;
            }
            // THE FACE lies between the last clear place and here
            float a = max(clear, at - search), b = at;
            for (int k = 0; k < kFaceHalvings; ++k) {
                const float m = 0.5 * (a + b);
                if (clDensity(camPos + dir * m, fine, 0.0) > 0.0) b = m;
                else a = m;
            }
            t = b;
            inside = true;
            lit = 0;
            empty = 0;
        }
        // INSIDE: a step of a little optical depth by the density just met, sampled at the pixel's own offset within it
        // (growing no faster than kInsideGrow a step: the face is thin and the heart behind it is not)
        const float shortest = max(kInsideLeast * metre, kInsideShare * t);
        len = lit == 0 ? shortest : clamp(kInsideDepth / max(density, 1e-6), shortest, min(len * kInsideGrow, 0.5 * search));
        const vec3 p = camPos + dir * (t + len * jitter);
        density = clDensity(p, fine, 0.0) * clShareOf(part, t + len * jitter);
        t += len;
        empty = density > 0.0 ? 0 : empty + 1;
        if (density <= 0.0) {
            if (empty >= kOutside) {   // out the other side
                clear = t - len * (1.0 - jitter);
                inside = false;
            }
            ++lit;
            continue;
        }
        // (the step's own light over it, whole: source x (1 - exp(-depth)))
        const float through = exp(-density * len);
        const float share = transmittance * (1.0 - through);
        // (the light at every other step: it is the dearest thing here, and over two short steps it hardly changes)
        if (lit % 2 == 0 || depthW <= 0.0) light = clLight(p, sunDir, mu, metre, lightJitter);
        ++lit;
        scattered += share * light;
        depthSum += length(p - camPos) * share;
        depthW += share;
        transmittance *= through;
        // (the march stops here: the cloud past this point is as good as opaque. The 1% left let the sun's disc --
        //  up to 2000x the sky's light, sky_physical.glsl -- glow through a storm deck as a bright spot: ADR-0650)
        if (transmittance < 0.01) { transmittance = 0.0; break; }
    }

    // Distant clouds sit behind kilometres of atmosphere: contrast washes
    // toward the sky (the cloud overlay composites after the scene's own
    // aerial perspective, so the deck needs its own), and the deck ends
    // SOFTLY at the march clamp instead of on a crisp entry ring.
    float aerial = smoothstep(5000.0, 0.85 * u.march.w, t0) * 0.7;
    // (the haze tints the CLOUD a ray found, in proportion to it -- it was mixed into every marched ray, empty ones too, and
    // rays the weather probe skipped got none: the weather map's 320 m texels showed round every far cloud as pale squares,
    // Glenn, 2026-11-05: "squares around the clouds ... they stand out as weird squares")
    // ...and the haze in front of a far cloud is light ADDED, not a hole in it: the old lift of its transmittance (up to
    // 35% more of what is behind) showed the sun's disc through far clouds at sunrise and sunset (ADR-0650)
    const vec3 haze = u.skyAmbient.rgb * 1.15 * (1.0 - transmittance);
    scattered = mix(scattered, haze, aerial) + haze * (aerial * 0.35);

    float ringFade = 1.0 - smoothstep(0.75 * u.march.w, u.march.w, t0);
    scattered *= ringFade;
    transmittance = mix(1.0, transmittance, ringFade);
    return clSample(vec4(scattered, transmittance), depthW > 1e-3 ? depthSum / depthW : -1.0);
}

// The deck, and the high clouds behind everything it holds, over the open sky only (ADR-0384)
CloudSample clMarch(vec2 pixel, vec3 camPos, vec3 dir, bool openSky, float tScene) {
    const CloudSample s = clMarchPart(pixel, camPos, dir, openSky ? u.march.w : tScene, 0);
    if (!openSky) return s;
    const vec4 high = clHighClouds(camPos, dir, normalize(u.sunDirection.xyz));
    return clBefore(s, vec4(high.rgb, 1.0 - high.a));
}

// The same with the far part read from the dome (`far`: the light it adds, the share it lets through; `farDepth` how far off
// it is), open sky only
CloudSample clMarchDomed(vec2 pixel, vec3 camPos, vec3 dir, vec4 far, float farDepth) {
    CloudSample s = clMarchPart(pixel, camPos, dir, u.march.w, 1);
    const float near = s.depth > 0.0 ? 1.0 - s.overlay.a : 0.0, behind = s.overlay.a * (1.0 - far.a);
    const float seen = near + behind;   // (the cloud's distance: each part's by how much of the pixel it is)
    s = clBefore(s, far);
    if (seen > 1e-3 && behind > 0.0) s.depth = (near * s.depth + behind * farDepth) / seen;
    const vec4 high = clHighClouds(camPos, dir, normalize(u.sunDirection.xyz));
    return clBefore(s, vec4(high.rgb, 1.0 - high.a));
}

// THE DOME'S LAYOUT: all the way round across, and up from straight down (0) to straight up (1), with most of its rows near
// the horizon, where the far clouds are
vec2 clDomeUv(vec3 dir) {
    const float up = asin(clamp(dir.y, -1.0, 1.0)) / 1.5707963;
    const float v = pow(abs(up), 0.6);
    return vec2(atan(dir.z, dir.x) / 6.2831853 + 0.5, 0.5 + 0.5 * (up < 0.0 ? -v : v));
}
vec3 clDomeDir(vec2 uv) {
    const float v = 2.0 * uv.y - 1.0, a = (uv.x - 0.5) * 6.2831853;
    const float up = pow(abs(v), 1.0 / 0.6) * 1.5707963 * (v < 0.0 ? -1.0 : 1.0);
    return vec3(cos(up) * cos(a), sin(up), cos(up) * sin(a));
}

// THE SUN'S RAYS (ADR-0798). The haze in front of things (aerial_volume.comp) and in the sky is lit as if nothing stood
// between it and the sun. This walks the same air and TAKES AWAY the sunlight that a cloud or a building kept off it:
// what is left stands as beams, under the clouds' gaps and between the towers, over the same patches of ground that are
// lit, and as strong as the air is hazy. A cloud has no such haze in front of it yet (it is drawn over the scene), so in
// front of one, as far as it hides what is behind, the walk ADDS the haze the sun does reach. Of the sun a closed deck
// spreads out (ADR-0650) no beam is left: that share lights the haze alike from every side, with no glow about the sun.
CloudSample clSunRays(CloudSample s, vec3 camPos, vec3 dir, float tEnd, float jitter) {
    const int kSteps = 28;
    const float kMost = 0.9;   // (never all of it: the two are not worked out in the same steps)
    const float reach = min(tEnd, u.raySun.w);
    const float mu = dot(dir, u.rayDir.xyz), g = u.rayDir.w, kPi = 3.14159265;
    const float air = 3.0 / (16.0 * kPi) * (1.0 + mu * mu);
    const float haze = 3.0 / (8.0 * kPi) * (1.0 - g * g) * (1.0 + mu * mu) / ((2.0 + g * g) * pow(1.0 + g * g - 2.0 * g * mu, 1.5));
    const float seen = s.overlay.a, hidden = s.depth > 0.0 ? 1.0 - seen : 0.0;   // (what is behind the cloud, the cloud)
    vec3 through = vec3(1.0), toCloud = vec3(1.0), kept = vec3(0.0), lit = vec3(0.0);
    for (int i = 0; i < kSteps; ++i) {
        // (steps growing with the distance: a street is near, a cloud's shadow far)
        const float a = float(i) / float(kSteps), b = float(i + 1) / float(kSteps);
        const float len = reach * (b * b - a * a), at = a + (b - a) * jitter;
        const float t = reach * at * at;
        const vec3 p = camPos + dir * t;
        const float h = max(p.y - u.rayHaze.w, 0.0);
        const float thinAir = exp(-h / u.rayAir.w), thinHaze = exp(-h / u.rayHaze.z);
        const vec3 past = exp(-(u.rayAir.rgb * thinAir + vec3(u.rayHaze.y * thinHaze)) * len);
        const float sun = clPastClouds(p) * clPastSolid(p);
        const vec3 glow = through * (u.rayAir.rgb * (air * thinAir) + vec3(u.rayHaze.x * haze * thinHaze)) * len;
        const vec3 even = through * (u.rayAir.rgb * thinAir + vec3(u.rayHaze.x * thinHaze)) * (len / (4.0 * kPi));
        const vec3 reached = glow * (sun * u.sunMapCount.y) + even * (1.0 - u.sunMapCount.y);
        kept += glow - reached;
        through *= past;
        if (t < s.depth) {
            lit += reached;
            toCloud = through;
        }
    }
    s.overlay.rgb = s.overlay.rgb * mix(vec3(1.0), toCloud, hidden) + u.raySun.rgb * (lit * hidden - kept * (seen * kMost));
    return s;
}

// What a ray meets: the clouds (clMarch), and the air in front of them.
CloudSample clWithAir(CloudSample s, vec2 pixel, vec3 camPos, vec3 dir, bool openSky, float tScene) {
    if (u.raySun.w <= 0.0) return s;
    const float jitter = fract(clHash(uvec2(pixel), 91138233u) + u.frame.x);
    return clSunRays(s, camPos, dir, openSky ? u.raySun.w : tScene, jitter);
}
CloudSample clSkyAndAir(vec2 pixel, vec3 camPos, vec3 dir, bool openSky, float tScene) {
    return clWithAir(clMarch(pixel, camPos, dir, openSky, tScene), pixel, camPos, dir, openSky, tScene);
}
