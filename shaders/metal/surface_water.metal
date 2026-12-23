// WATER: the sea (Surface::Water) and the rivers and lakes (Surface::River). What each is coloured, how its ripples
// tilt the light, and where it foams; shadeSurface then lays it over its bed (waterOverBed).
// Follows shaders/vulkan/mesh.frag at cc84070. The sea's height, wave trains and whitecaps are not copied: they are
// sea_waves.glsl and sea_caps.glsl themselves, loaded before this file (glsl_shared.metal).

// The water's absorption (/m): how fast its own colour hides the bed as it deepens
constant float SEA_ABSORB = 0.6;
// ground deeper than this under the sea is out of sight: under 1/255 of it comes through, and 3 m for a storm's trough
float seaHiddenDepth() { return log(255.0) / SEA_ABSORB + 3.0; }

// --- The sea's maps ---
// The sea's rings move with the camera, so they carry no depth of their own: it is read by world position from the sea
// map (r the depth, g the distance to the shore, b whether this cell is water, a the distance offshore, uncapped) and,
// past that map's edge, from its coarse twin over the open ocean (ADR-0620, ADR-0631). Metres, all of them.

// Where `xz` falls on the sea map, in its texels
float2 seaMapTexel(constant DrawUniforms& draw, float2 xz) { return (xz - draw.seaMap.xy) / draw.seaMap.z; }

float4 seaMapAt(constant DrawUniforms& draw, texture2d<float> seaMap, texture2d<float> outerMap, float2 xz,
                thread bool& dry) {
    constexpr sampler s(filter::linear, address::clamp_to_edge);
    const float2 size = float2(seaMap.get_width(), seaMap.get_height());
    const float2 raw = seaMapTexel(draw, xz);
    dry = false;
    if (draw.seaMap.w > 0.0 && (any(raw < float2(0.5)) || any(raw > size - 0.5))) {
        const float2 outerSize = float2(outerMap.get_width(), outerMap.get_height());
        const float2 corner = draw.seaMap.xy + size * draw.seaMap.z * 0.5 - outerSize * draw.seaMap.w * 0.5;
        const float2 t = clamp((xz - corner) / draw.seaMap.w, float2(0.5), outerSize - 0.5);
        return outerMap.sample(s, t / outerSize, level(0.0));
    }
    const float2 t = clamp(raw, float2(0.5), size - 0.5);
    const float4 here = seaMap.sample(s, t / size, level(0.0));
    // A cell the map calls dry is left out only where the ground is clearly above the water, or clearly below it (a
    // river's channel near its mouth: the river's own water). Between, the sea is drawn and the ground's own depth cuts
    // the waterline: cut by the 20 m cell, the shore was a staircase.
    const float wet = seaMap.read(uint2(clamp(floor(t - 0.5), float2(0.0), size - 1.0))).b;
    dry = wet < 0.5 && (here.r < -0.5 || here.r > 1.0);
    return here;
}
// The sea's state over the same square (ADR-0621): r the wind (m/s), g how developed the sea is, b the open sea's wave
// height (m), a the breakers' spacing (m)
float4 seaStateAt(constant DrawUniforms& draw, texture2d<float> seaMap, texture2d<float> stateMap, float2 xz) {
    constexpr sampler s(filter::linear, address::clamp_to_edge);
    const float2 size = float2(seaMap.get_width(), seaMap.get_height());
    return stateMap.sample(s, clamp(seaMapTexel(draw, xz), float2(0.5), size - 0.5) / size, level(0.0));
}

// The sea at one pixel: what its colour and its ripples both read, and the foam its colour finds
struct SeaHere {
    float2 windDir;      // unit: where the wind goes
    float3 eye;          // the camera
    float3 tint;         // the weather's colour over the whole palette
    float  wind;         // m/s
    float  developed;    // 0..1, the fetch's share of a fully developed sea
    float  surfSpacing;  // m between breakers
    float  surfPhase;    // breaker cycles; < 0: one every 8 s
    float  offshore;     // m from the waterline, uncapped; < 0: the shore distance is all there is
    float  foam;         // 0..1, found by surfWater: foam is opaque and matte
};

// How rough: as authored at a moderate 6 m/s over an open sea; a calm's a third, a gale's over twice, and a young sea (a
// bay, the lee of the island) down to a third of that
float seaRoughness(SeaHere sea) {
    return clamp(sea.wind / 6.0, 0.35, 2.3) * mix(0.3, 1.0, sqrt(clamp(sea.developed, 0.0, 1.0)));
}

// THE SEA'S COLOUR: graded by its depth, with whitecaps, streaks, the washing edge at the shore and the surf.
// `shore` is the distance to land (m), `time` the wind's clock (s).
float3 surfWater(float3 base, float depth, float shore, float3 worldPos, float time, thread SeaHere& sea) {
    depth = max(depth, 0.0);   // (signed: negative on land)
    const float3 deep = base;
    const float3 mid = base * 2.0 + float3(0.010, 0.045, 0.050);       // green-blue
    const float3 shallow = base * 3.0 + float3(0.030, 0.130, 0.120);   // teal shallows
    const float t = clamp(depth / 30.0, 0.0, 1.0);
    float3 c = t < 0.5 ? mix(shallow, mid, t * 2.0) : mix(mid, deep, (t - 0.5) * 2.0);
    // two scales of mottling, each drifting at its own rate; the finer is under a pixel far off and fades to its mean
    const float eyeDist = distance(worldPos, sea.eye);
    const float farOff = smoothstep(2500.0, 4000.0, eyeDist);
    const float m1 = fbm2(worldPos.x * 0.011 + time * 0.006, worldPos.z * 0.011 - time * 0.002);
    const float m2 = farOff < 1.0 ? mix(fbm2(worldPos.x * 0.055 - time * 0.010, worldPos.z * 0.055 + time * 0.004), 0.47, farOff)
                                  : 0.47;
    c *= 0.88 + 0.12 * m1 + 0.07 * m2;
    c *= sea.tint;
    const float dev = clamp(sea.developed, 0.0, 1.0);
    const float2 wd = sea.windDir;
    if (farOff < 1.0) {
        // whitecaps, on the crests of the long trains (sea_caps.glsl)
        float cap = seaWhitecap(worldPos.xz, time, wd, sea.wind, dev);
        if (cap > 0.0) {
            cap *= clamp(depth / 8.0, 0.0, 1.0) * 0.75 * (1.0 - farOff);
            c = mix(c, float3(0.85, 0.92, 0.95), cap);
            sea.foam = max(sea.foam, cap * 0.6);
        }
        // FOAM STREAKS: a strong wind draws the foam out into lanes along itself, broken into dashes, out where the
        // water is open. Gone by 1 km, where a lane is thinner than a pixel.
        const float streakW = smoothstep(8.0, 14.0, sea.wind) * dev * (1.0 - smoothstep(350.0, 1000.0, eyeDist)) *
                              smoothstep(1.5, 4.0, depth) * smoothstep(20.0, 60.0, shore);
        if (streakW > 0.0) {
            const float a = dot(worldPos.xz, wd), x = dot(worldPos.xz, float2(-wd.y, wd.x));
            // lanes from noise that varies fast across the wind and slowly along it, bent by a slow warp
            const float bend = 22.0 * vnoise2(a * 0.0028 + 1.3, x * 0.004 - 0.7) + 7.0 * vnoise2(a * 0.009 + 5.0, x * 0.012 + 3.1);
            const float xb = x + bend;
            const float sn = 0.65 * vnoise2(xb * 0.09, a * 0.002 - 0.3) + 0.35 * vnoise2(xb * 0.23 + 11.0, a * 0.005 + 2.0);
            const float ridge = 1.0 - abs(2.0 * sn - 1.0);
            const float lane = smoothstep(0.90 - fwidth(ridge), 0.985, ridge);
            // dashes of every length carried downwind, and whole stretches without
            const float dash = smoothstep(0.40, 0.62, fbm2(a * 0.035 - time * 0.25 + xb * 0.023, xb * 0.19 + a * 0.006));
            const float patches = smoothstep(0.35, 0.75, fbm2(a * 0.003 + 4.1, x * 0.009 - 2.7));
            const float streak = lane * dash * patches * streakW * 0.35;
            c = mix(c, float3(0.86, 0.92, 0.95), streak);
            sea.foam = max(sea.foam, streak * 0.6);
        }
    }
    // THE WASHING EDGE: a narrow band of foam lapping at the shore, in patchy streaks (never wider than 13 m)
    const float band = shore > 0.001 && shore < 13.0
                           ? 6.0 + 4.5 * fbm2(worldPos.x * 0.05, worldPos.z * 0.05) +
                                 2.5 * sin(time * 0.8 + 6.2831853 * fbm2(worldPos.x * 0.02, worldPos.z * 0.02))
                           : 0.0;
    if (shore > 0.001 && shore < band) {
        const float u = 1.0 - shore / band;
        float pattern = fbm2(worldPos.x * 0.35 + time * 0.22, worldPos.z * 0.35 - time * 0.13);
        pattern *= pattern;
        float f = u * u * (0.20 + 0.60 * pattern);
        f += smoothstep(0.85, 1.0, u) * 0.30;   // bright at the waterline itself
        f = clamp(f, 0.0, 1.0);
        c = mix(c, float3(0.92, 0.96, 0.98), f);
        sea.foam = max(sea.foam, f);
    }
    // THE SURF (ADR-0330, ADR-0621): breakers rolling in on the shore distance, each a sharp white front with foam
    // lingering behind it. They break only where the water is shallow enough, so a steep shore gets one line at its foot
    // and a long shelf several; over a bar or a reef far out too, when the sea is rough enough (ADR-0631). Each crest is
    // broken along the shore by noise its own number seeds, so no two match.
    const float rough = seaRoughness(sea);
    const float breakDepth = clamp(4.0 * sqrt(rough), 1.0, 7.0);
    const float outward = sea.offshore >= 0.0 && shore > 100.0 ? max(shore, sea.offshore) : shore;
    const float offshoreBreak = smoothstep(0.6, 1.0, rough);
    if (shore > 1.0 && outward < 3500.0 && depth < breakDepth && (shore < 110.0 || offshoreBreak > 0.0)) {
        const float warp = 9.0 * fbm2(worldPos.x * 0.004 + 3.1, worldPos.z * 0.004 - 1.7);   // (not quite the contours)
        const float cyc = sea.surfPhase >= 0.0 ? sea.surfPhase : time / 8.0;
        const float ph = (outward + warp) / max(sea.surfSpacing, 4.0) + cyc + 0.5;
        const float id = floor(ph), w = fract(ph) - 0.5;   // w: 0 at the crest, < 0 shoreward, > 0 the trail behind
        // (the front widens to the pixel's own size: far off it neither crawls nor thins to nothing)
        const float fw = fwidth(ph);
        const float front = smoothstep(-0.05 - fw, 0.0, w) * exp(-max(w, 0.0) * 6.0 / (1.0 + 6.0 * fw));
        const float calmer = 0.6 + 0.6 * fbm2(worldPos.x * 0.003 - 4.2, worldPos.z * 0.003 + 2.6);
        const float along = fbm2(worldPos.x * 0.018 + id * 7.13, worldPos.z * 0.018 - id * 3.71) * calmer;
        const float zone = (1.0 - smoothstep(0.5 * breakDepth, breakDepth, depth)) * smoothstep(1.0, 3.0, shore);
        const float lace = fbm2(worldPos.x * 0.45 + cyc * 0.4, worldPos.z * 0.45 - id * 1.3);
        float surf = front * smoothstep(0.38, 0.62, along) * (0.45 + 0.75 * lace) * zone;
        // the foam the last crest left: `age` its cycles since it passed; the lace coarsens as the bubbles spread
        const float age = fract(ph - 0.5), last = floor(ph - 0.5);
        const float alongLast = last == id ? along : fbm2(worldPos.x * 0.018 + last * 7.13, worldPos.z * 0.018 - last * 3.71) * calmer;
        const float sc = 0.45 / (1.0 + 2.0 * age);
        const float old = fbm2(worldPos.x * sc + last * 2.9, worldPos.z * sc - last * 1.7);
        const float linger = exp(-2.5 * age) * smoothstep(0.40 + 0.30 * age, 0.60 + 0.30 * age, old) *
                             smoothstep(0.30, 0.55, alongLast) * zone * 0.75;
        surf = max(surf, linger);
        // a faint wash over the whole zone, thicker nearer the beach
        surf = max(surf, zone * (1.0 - smoothstep(0.0, 1.5, depth)) * 0.35 * smoothstep(0.5, 0.8, lace) *
                             (1.0 - smoothstep(60.0, 110.0, shore)));
        if (shore >= 110.0) surf *= offshoreBreak;
        surf = clamp(surf * clamp(0.35 + 0.65 * rough, 0.2, 1.3), 0.0, 1.0);
        c = mix(c, float3(0.90, 0.94, 0.96), surf);
        sea.foam = max(sea.foam, surf);
    }
    return c;
}

// THE SEA'S RIPPLES: its four wave trains (sea_caps.glsl: the whitecaps ride the same crests) as a tilt of the surface,
// each fading once its waves near a pixel's size, and a fine ripple near the camera.
void surfaceReliefWater(float3 worldPos, float depth, float time, SeaHere sea, thread float3& normal, thread float& rough) {
    const float wx = worldPos.x, wz = worldPos.z;
    const float depthFade = 0.15 + 0.85 * clamp(depth / 6.0, 0.0, 1.0);   // (the shallows' waterline stays put)
    float slopeX = 0.0, slopeZ = 0.0, crest = 0.0;
    const float seaState = seaRoughness(sea);
    const float dist = length(sea.eye - worldPos);
    const float trainAmp[4] = {0.115, 0.100, 0.075, 0.080};   // (their slopes: the ripples' alone)
    const float trainFade[4] = {0.00035, 0.00045, 0.0012, 0.0035};
    for (int i = 0; i < 4; ++i) {
        const float fade = exp(-dist * trainFade[i]);
        if (fade < 0.02) continue;
        const float2 d = seaTrainDir(i, sea.windDir);
        const float ph = seaTrainPhase(i, worldPos.xz, time, sea.windDir);
        const float s = sin(ph);
        const float w = trainAmp[i] * seaTrainGroup(i, worldPos.xz) * fade * seaState;
        const float slope = w * cos(ph) * (0.55 + 0.45 * (s * 0.5 + 0.5));   // sharpened crests
        slopeX += d.x * slope;
        slopeZ += d.y * slope;
        crest += w * (s * 0.5 + 0.5);
    }
    const float lodFade = exp(-dist * 0.004);
    if (lodFade > 0.02) {
        const float g0 = vnoise2(wx * 1.6 + time * 0.50, wz * 1.6 + time * 0.23) +
                         0.5 * vnoise2(wx * 4.7 - time * 0.40, wz * 4.7 + time * 0.31);
        const float gx = vnoise2(wx * 1.6 + 0.30 + time * 0.50, wz * 1.6 + time * 0.23) +
                         0.5 * vnoise2(wx * 4.7 + 0.30 - time * 0.40, wz * 4.7 + time * 0.31) - g0;
        const float gz = vnoise2(wx * 1.6 + time * 0.50, wz * 1.6 + 0.30 + time * 0.23) +
                         0.5 * vnoise2(wx * 4.7 - time * 0.40, wz * 4.7 + 0.30 + time * 0.31) - g0;
        slopeX += gx * 0.45 * lodFade;
        slopeZ += gz * 0.45 * lodFade;
    }
    normal = normalize(float3(-slopeX * depthFade, 1.0, -slopeZ * depthFade));
    // glassy troughs, scuffed crests: the sun's lane breaks along the waves
    rough = clamp(rough + smoothstep(0.10, 0.30, crest) * 0.10, 0.02, 0.30);
}

// --- Rivers and lakes (ADR-0099) ---
// One mesh for all of them. Its tangent is the way the water flows, its colour's r the speed (0 still .. 1 rapids), g
// its fade into the sea at a mouth, b its depth (over 8 m), and u the distance from the bank (0 .. 0.5 open water).
// The pattern on it is carried along the flow in two phases half a cycle apart, faded from one to the other, so neither
// is ever seen stretched (a flow map: Vlachos, Portal 2).
struct River {
    float  speed;       // 0..1
    float  fade;        // 0 at a mouth
    float  depth;       // m
    float  absorb;      // /m: a lake is murky, a running river shows its stones
    float2 flowA, flowB;   // how far each phase has been carried (m)
    float  blend;       // 1: all of phase B
    float  foam;        // 0..1, found by riverColour
};

River riverAt(float3 flow, float3 data, float time) {
    River r;
    r.speed = clamp(data.r, 0.0, 1.0);
    r.fade = clamp(data.g, 0.0, 1.0);
    r.depth = clamp(data.b, 0.0, 1.0) * 8.0;
    r.absorb = mix(1.1, 0.5, smoothstep(0.05, 0.3, r.speed));
    const float2 dir = dot(flow.xz, flow.xz) > 1e-8 ? normalize(flow.xz) : float2(1.0, 0.0);
    const float2 vel = dir * (0.25 + 3.0 * r.speed);   // m/s; still water still drifts
    const float cycle = 2.0;                           // s a phase
    const float ph0 = fract(time / cycle), ph1 = fract(time / cycle + 0.5);
    r.flowA = vel * cycle * ph0;
    r.flowB = vel * cycle * ph1 + float2(17.3, 9.1);   // (offset: two different patterns)
    r.blend = abs(1.0 - 2.0 * ph0);
    r.foam = 0.0;
    return r;
}

// Its colour by depth, with foam: a thin lace at the banks, white water in patches only where it runs fast, and a band
// that laps where still water meets the land. `edge` is the mesh's u.
float3 riverColour(thread River& r, float3 deep, float2 xz, float edge, float time) {
    edge = clamp(edge, 0.0, 0.5);
    const float3 shallow = deep * 2.4 + float3(0.02, 0.07, 0.06);
    const float3 body = mix(shallow, deep, smoothstep(0.2, 2.5, r.depth));
    const float2 pa = (xz - r.flowA) * 0.12, pb = (xz - r.flowB) * 0.12;
    const float n1 = mix(fbm2(pa.x, pa.y), fbm2(pb.x, pb.y), r.blend);
    const float n2 = mix(vnoise2(pa.x * 7.0, pa.y * 7.0), vnoise2(pb.x * 7.0, pb.y * 7.0), r.blend);
    const float foam = (1.0 - smoothstep(0.0, 0.035, edge)) * (0.15 + 0.5 * n2) * (0.3 + 0.7 * r.speed) +
                       smoothstep(0.55, 1.0, r.speed) * smoothstep(0.72, 0.92, n1 + 0.35 * n2) * 0.85;
    const float lap = 0.28 + 0.14 * sin(time * 1.3 + n1 * 6.2831853);
    const float shoreFoam = (1.0 - smoothstep(0.03, lap, r.depth)) * smoothstep(0.35, 0.65, n2 + 0.25) *
                            (1.0 - smoothstep(0.1, 0.4, r.speed)) *
                            (1.0 - smoothstep(0.02, 0.12, edge));   // (at the bank, not over a whole shallow pond)
    r.foam = clamp(max(foam, shoreFoam * 0.9), 0.0, 1.0) * r.fade;
    return mix(body, float3(0.82, 0.88, 0.9), r.foam);
}

// Its ripples: the slope of the noise the two phases carry, a metre or so across
float3 riverNormal(River r, float2 xz, float3 normal) {
    const float e = 0.04;
    const float2 pa = (xz - r.flowA) * 0.2, pb = (xz - r.flowB) * 0.2;
    const float a0 = fbm2(pa.x, pa.y), b0 = fbm2(pb.x, pb.y);
    const float2 ga = float2(fbm2(pa.x + e, pa.y) - a0, fbm2(pa.x, pa.y + e) - a0);
    const float2 gb = float2(fbm2(pb.x + e, pb.y) - b0, fbm2(pb.x, pb.y + e) - b0);
    const float2 grad = mix(ga, gb, r.blend) / e;
    return normalize(normal - float3(grad.x, 0.0, grad.y) * ((0.035 + 0.25 * r.speed) * 0.1));
}

// WATER OVER ITS BED. What should reach the eye is F * sky + (1 - F) * (a * body + (1 - a) * bed), with F the share the
// surface mirrors and `a` how much of the bed its own colour hides, from the depth. The bed is already drawn, so the
// blend's alpha is 1 - (1 - F)(1 - a) and the colour the first two terms over it. Foam hides the bed and mirrors nothing.
float4 waterOverBed(float3 lit, float3 sky, float3 reflectance, float depth, float absorb, float foam) {
    const float a = max(max(1.0 - exp(-absorb * depth), 0.18), foam);
    const float F = clamp(max(reflectance.r, max(reflectance.g, reflectance.b)), 0.0, 1.0) * (1.0 - foam);
    const float alpha = 1.0 - (1.0 - F) * (1.0 - a);
    return float4((F * sky + (1.0 - F) * a * lit) / max(alpha, 1e-4), alpha);
}
