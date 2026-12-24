// (inside struct Rain: rain_open.metal opened it, and shaders/vulkan/rain.glsl's functions are already in it)

// DOES THE RAIN REACH THIS POINT? 1 under the open sky, 0 under a roof, an awning or a canopy. A wall cannot be judged by
// the depth at its own point -- from above it is edge-on -- so it reads the air just outside it.
// Follows shaders/vulkan/lighting_common.glsl rainOpen at ea0bca24.
float rainOpen(float3 worldPos, float3 N) {
    if (g.rainMap.x < 0.5) return 1.0;
    const float size = float(map.get_width());
    const float texelM = 2.0 / (abs(g.rainVP[0][0]) * size);   // (rainVP's x scale: 1 / the half-width)
    float3 p = worldPos + N * 0.25;
    const float steep = 1.0 - smoothstep(0.3, 0.5, abs(N.y));
    if (steep > 0.0 && dot(N.xz, N.xz) > 1e-4) p.xz += normalize(N.xz) * (steep * max(0.6, 4.0 * texelM));
    return rainMapOpen(map, mapCompare, g.rainVP, g.rainMap.z, p);
}

// THE NEAR LIGHT ON A RAINDROP (ADR-0668): the lamps near it, each through a drop's forward-throwing phase, so a lamp
// behind the rain lights it about ten times as much as one behind you; and the light probes', which take the sky's place as
// far as they reach. rgb the light, a how far.
// Follows shaders/vulkan/rain_light.glsl at 3e3de673.
float3 rainLampLight(GPUClusterLight lamp, float3 p, float3 toEye) {
    const int type = int(lamp.typeRange.x);
    if (type == LightType_Room) return float3(0.0);   // (no rain falls in a room)
    const float3 to = lamp.positionIntensity.xyz - p;
    const float dist = length(to);
    if (dist >= lamp.typeRange.y) return float3(0.0);
    const float3 L = to / max(dist, 1e-6);
    float reach = lamp.positionIntensity.w * distanceAttenuation(dist, lamp.typeRange.y);
    // (a spot's cone opened right out, so it fades smoothly from its axis to behind it: in rain a beam has no edge)
    if (type == LightType_Spot)
        reach *= smoothstep(lamp.colorOuter.w - 1.0, lamp.directionInner.w, dot(-L, normalize(lamp.directionInner.xyz)));
    const float forward = 0.6;
    const float phase = (1.0 - forward * forward) / pow(1.0 + forward * forward - 2.0 * forward * dot(-L, toEye), 1.5);
    return lamp.colorOuter.rgb * (reach * phase);
}
float4 rainNearLight(float3 p, float3 toEye) {
    float coverage;
    const float3 round = probes.irradiance(p, -toEye, toEye, coverage);   // (E / pi: a white drop's radiance)
    float3 light = float3(0.0);
    uint first, count;
    if (clusterCellAt(lamps, p, first, count)) {
        for (uint k = 0u; k < count; ++k) light += rainLampLight(lamps.lights[lamps.indices[first + k]], p, toEye);
    } else {
        for (int i = 0; i < lightData.lightCount && i < RT_MAX_LIGHTS; ++i)
            if (lightData.lights[i].type != LightType_Directional) light += rainLampLight(lightData.lights[i].lamp, p, toEye);
    }
    return float4(round * coverage + light * (1.0 / M_PI_F), coverage);
}

// THE FAR RAIN (Surface::RainSheet, ADR-0618), a path of its own before any lighting: nothing where no streak falls, and
// where one does the light on a falling drop. `centre`: the ring's.
GBufferOut sheet(float3 worldPos, float3 centre, float2 pixel, float3 albedo, float opacity) {
    float a = rainSheet(worldPos, centre);
    if (a <= 0.004) discard_fragment();
    a *= opacity;
    const float3 toEye = normalize(g.cameraPosition.xyz - worldPos);
    const float4 near = rainSheetNearLight(worldPos, toEye, length(worldPos.xz - centre.xz), pixel);
    GBufferOut out;
    out.color = float4(rainLightWith(near, toEye, albedo) * g.cameraPosition.w, a);
    out.gbuffer = gbufNothing();   // (not written: the transparent pass keeps the surface's behind it)
    return out;
}

// RAIN ON OPEN WATER (ADR-0619): the sea, a river and a lake take the puddles' rings while it rains, within 60 m (past it
// a ring is under a pixel), under the open sky only, none on the foam.
// This and the wet surfaces below follow shaders/vulkan/mesh.frag at 501e0209.
void onOpenWater(float3 worldPos, float foam, thread float3& N) {
    if (g.rainMap.y <= 0.0) return;
    const float near = 1.0 - smoothstep(30.0, 60.0, distance(worldPos, g.cameraPosition.xyz));
    if (near <= 0.0) return;
    const float2 tilt = rainRings(worldPos.xz) * (near * (1.0 - foam));
    if (any(tilt != 0.0)) N = tilted(N, tilt * rainOpen(worldPos, float3(0.0, 1.0, 0.0)));
}
static float3 tilted(float3 N, float2 tilt) { return normalize(float3(N.x - tilt.x, N.y, N.z - tilt.y)); }

// A PERSON GETTING WET (ADR-0616): their clothes and hair darken from the first drops, and take a sheen once soaked
// through. `wet` is theirs, 0 dry .. 1 soaked.
void onPerson(float wet, thread float3& albedo, thread float& roughness) {
    if (wet <= 0.001) return;
    const float dry = 1.0 - clamp(wet / 0.6, 0.0, 1.0);
    albedo *= mix(1.0, g.wet.y, (1.0 - dry * dry) * g.people.x);
    roughness = clamp(mix(roughness, min(roughness, g.people.y), smoothstep(0.5, 1.0, wet)), 0.04, 1.0);
}

// How a surface takes the wet (ADR-0613/0614): x its porosity -- how much water its pores take, darkening it -- and y the
// share of the film it keeps on top; by its surface id (wetness.lua's table), else what it is.
// Follows shaders/vulkan/lighting_common.glsl wetPorosity at ea0bca24.
float2 porosityOf(uint surface, uint flags, float metallic, float roughness) {
    // (a lane-built carriageway takes the wet as the asphalt it is, and its sidewalk as paving; the table ends at 23)
    if (surface == SURF_CARRIAGEWAY) surface = 7u; else if (surface == SURF_KERBEDWALK) surface = 8u;
    if (surface != 0u && surface < 24u)
        return float2(g.porosity[surface >> 2u][surface & 3u], g.film[surface >> 2u][surface & 3u]);
    if (flags & MaterialFlag_Grass) return float2(g.wetLook.w, g.wetFilm.x);
    if (flags & (MaterialFlag_Foliage | MaterialFlag_AlphaTest)) return float2(g.wetClass.w, g.wetFilm.y);
    if (metallic > 0.85 && roughness < 0.1) return float2(g.wetClass.y, 1.0);   // glass
    return float2(metallic > 0.5 ? g.wetClass.x : g.wetClass.z, 1.0);           // metal; paint and plastic
}

// The surface the rain falls on: what the wet shading reads of it...
struct Ground {
    uint surface, flags;
    float metallic;
    float3 worldPos, posDx, posDy;
    float3 normal;         // the mesh's (the terrain's map's), before any relief
    float3 plainNormal;    // the material's own, before the procedural relief: a film keeps its bevels and joints
    float2 uv;
    float uvPixel;         // how much of uv.x a pixel covers
};
// ...and how much water stands on it, for its reflectance: a film's share and a puddle's
struct Water { float film, puddle; };

// THE FIRST DROPS IN SPOTS (ADR-0634): a shower's first drops darken flat ground mark by mark, each wet once the wetness
// passes its own threshold, joining into an even wet by 0.6. Two layers of cells, each mark its own size and place, its
// edge as wide as a pixel; even from 10-25 m, or where a mark is under about half a pixel.
float spotted(float wet, float3 worldPos, float pixel) {
    const float even = max(smoothstep(10.0, 25.0, distance(worldPos, g.cameraPosition.xyz)), smoothstep(0.35, 0.8, pixel));
    if (even >= 1.0) return wet;
    float spot = 0.0;
    for (int layer = 0; layer < 2; ++layer) {
        const float scale = layer == 0 ? 1.0 : 0.77, l = float(layer);
        const float2 q = worldPos.xz * (18.0 * scale) + l * float2(0.5, 0.37);
        const float2 cell = floor(q);
        const float threshold = 0.55 * hash21(cell.x + 31.0 * l, cell.y);
        const float2 centre = 0.2 + 0.6 * float2(hash21(cell.y + 3.1, cell.x + l), hash21(cell.x + 1.7, cell.y - l));
        const float radius = 0.1 + 0.22 * hash21(cell.x - 7.3, cell.y + 2.9 * l);
        const float edge = pixel * scale;
        const float disc = 1.0 - smoothstep(radius - edge, radius + edge, length(fract(q) - centre));
        spot = max(spot, disc * smoothstep(threshold, threshold + 0.06, wet));
    }
    return mix(mix(spot, wet, smoothstep(0.1, 0.6, wet)), wet, even);
}

// SURFACES WET (ADR-0613 to 0615, 0633, 0634): the ground's wetness round the camera, where the rain map says the rain
// reached this point. Water fills a porous surface's pores first -- it darkens and smooths -- then a film forms on top,
// smooth enough to show the street in it; a sealed surface has the film from the start. Then the marks of the drops
// striking it, and puddles where it pools.
Water onGround(Ground at, thread float3& albedo, thread float& roughness, thread float3& N) {
    Water water = {0.0, 0.0};
    // (the pixel's footprint in each pattern first: it needs the pixel's neighbours, and what follows varies by pixel)
    const float dropPixel = max(length(abs(at.posDx.xz) + abs(at.posDy.xz)) * 18.0, 1e-4);
    float pool = 0.0, poolPixel = 0.0;
    if (g.rainParts.z > 0.0) {
        pool = fbm2(at.worldPos.x * g.puddles.z + 17.3, at.worldPos.z * g.puddles.z - 4.1);
        poolPixel = fwidth(pool);
    }
    float wet = g.wet.x * rainOpen(at.worldPos, at.normal);
    if (wet > 0.001 && wet < 0.6 && at.normal.y > 0.5) wet = spotted(wet, at.worldPos, dropPixel);
    if (wet <= 0.001) return water;

    const float2 takes = porosityOf(at.surface, at.flags, at.metallic, roughness);
    const float porosity = takes.x;
    const float soak = smoothstep(0.0, g.wet.z, wet) * porosity;
    albedo *= mix(1.0, g.wet.y, soak);
    roughness *= 1.0 - g.wetLook.z * soak;
    const float film = smoothstep(g.wet.w * porosity, 1.0, wet) *
                       mix(g.wetLook.y, 1.0, smoothstep(0.3, 0.9, at.normal.y)) * takes.y;   // (it runs off a wall)
    // (rougher on a porous surface, thin and broken by the grain: only standing water is a mirror)
    roughness = clamp(mix(roughness, min(roughness, mix(g.wetLook.x, g.wetFilm.z, porosity)), film), 0.04, 1.0);
    // the film fills the fine relief, or a bumpy asphalt under it glitters like sequins
    N = normalize(mix(N, at.plainNormal, film * (1.0 - g.wetFilm.w * porosity)));
    water.film = film;

    // SPLASH MARKS: each drop leaves a tiny ring on any wet ground, within 25 m
    if (film > 0.05 && at.normal.y > 0.7 && g.rainMap.y > 0.0 && g.rainParts.x > 0.0) {
        const float near = 1.0 - smoothstep(15.0, 25.0, distance(at.worldPos, g.cameraPosition.xyz));
        if (near > 0.0) N = tilted(N, rainRingsSized(at.worldPos.xz, 0.07) * (0.6 * film * near));
    }

    // PUDDLES: standing water, once the ground is soaked past puddles.x, in a paving's dips (slow noise) and beside a
    // carriageway's kerbs, on the flat surfaces that hold it. They fill later and slower than the film (rainParts.z).
    const uint pools = at.surface == SURF_CARRIAGEWAY || at.surface == SURF_ROADPAINT ? 7u : at.surface == SURF_KERBEDWALK ? 8u : at.surface;   // (as above)
    if (wet <= g.puddles.x || pools >= 24u || at.normal.y <= 0.96) return water;
    const float share = g.puddle[pools >> 2u][pools & 3u];
    if (share <= 0.0) return water;
    const float level = g.rainParts.z * share, cover = level * g.puddles.y;
    const float from = cover > 0.0 ? 0.70 - 0.5 * cover : 2.0;   // (the dips past this: about `cover` of the ground)
    const float edge = max(1e-4, poolPixel + g.puddles3.x);
    float p = smoothstep(from, from + edge, pool);
    float rim = smoothstep(from - 6.0 * edge, from, pool) * (1.0 - p);   // (just outside the shore: darker)
    if (at.surface == RT_SURFACE_ROAD_MARKINGS && at.uv.x >= 1.0 && at.uv.x <= 3.0) {
        const float e = min(at.uv.x - 1.0, 3.0 - at.uv.x);   // 0 at a kerb, 1 at the crown
        const float along = vnoise2(at.worldPos.x * 0.35 + 3.0, at.worldPos.z * 0.35 - 7.0);
        const float w = g.puddles.w * level * (0.4 + 0.8 * along), ew = max(1e-4, at.uvPixel) * 1.5;
        const float gutter = w > 0.0 ? 1.0 - smoothstep(w - ew, w, e) : 0.0;
        rim = max(rim * (1.0 - gutter), (1.0 - gutter) * (w > 0.0 ? 1.0 - smoothstep(w, w + 0.04, e) : 0.0));
        p = max(p, gutter);
    }
    const float onFlat = smoothstep(0.96, 0.99, at.normal.y);
    p *= onFlat;
    rim *= onFlat;
    albedo *= 1.0 - g.puddles3.y * rim;
    roughness = mix(roughness, min(roughness, g.wetLook.x), rim);
    if (p <= 0.0) return water;
    // a flat mirror of water: the floor darker under it, the face's own normal, and rings while it rains
    albedo *= mix(1.0, g.puddles2.x, p);
    roughness = mix(roughness, 0.03, p);
    N = normalize(mix(N, tilted(at.normal, rainRings(at.worldPos.xz)), p));
    water.film = max(film, p);
    water.puddle = p;
    return water;
}
};   // Rain, opened in rain_open.metal

// THE FAR RAIN'S NEAR LIGHT, before the scene pass: worked out once for each texel of a small picture, an eighth of the
// picture's size each way, one a ring side by side, where the texel's ray crosses that ring. The veil and the streaks
// change smoothly enough for that, and the lamps are then not summed for every pixel of four overlapping rings.
// Follows shaders/vulkan/rain_light.comp at 3e3de673.
kernel void rainLightKernel(constant RainUniforms& g [[buffer(0)]], device const LightUniforms& lightData [[buffer(1)]],
                            constant ClusterUniforms& clusters [[buffer(2)]], device const GPUClusterLight* lamps [[buffer(3)]],
                            device const uint* lampCells [[buffer(4)]], device const uint* lampIndices [[buffer(5)]],
                            constant float4x4& inverseViewProjection [[buffer(6)]],
                            device const GiState& giState [[buffer(7)]], device const float4* giSlots [[buffer(8)]],
                            depth2d<float> map [[texture(0)]], texture2d<float> none [[texture(1)]],
                            texture2d<float, access::write> out [[texture(2)]], texture2d<float> giLight [[texture(3)]],
                            texture2d<float> giReach [[texture(4)]], sampler compare [[sampler(0)]],
                            uint2 at [[thread_position_in_grid]]) {
    const uint2 size = uint2(out.get_width(), out.get_height());
    if (any(at >= size)) return;
    const uint across = size.x / 4u, ring = min(at.x / across, 3u);
    const float2 uv = (float2(at - uint2(ring * across, 0u)) + 0.5) / float2(float(across), float(size.y));
    const float4 clip = inverseViewProjection * float4(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, 0.5, 1.0);
    const float3 eye = g.cameraPosition.xyz, dir = normalize(clip.xyz / clip.w - eye);
    // (the camera is inside every ring; straight up or down, the sheet's top or bottom)
    const float3 p = eye + dir * (g.rainRings[ring] / max(length(dir.xz), 1e-3));
    Rain rain = {g, map, compare, sampler2D{none}, lightData, LampLists{&clusters, lamps, lampCells, lampIndices},
                 GiProbes{&giState, giSlots, giLight, giReach}};
    const float4 light = rain.rainNearLight(p, -dir);
    out.write(float4(light.rgb * g.cameraPosition.w, light.a), at);   // (pre-exposed; rainSheetNearLight takes it out)
}

// WHO IS UNDER COVER (ADR-0616): the rain map asked at the heads of the people nearest the camera, and the player's.
// Follows shaders/vulkan/rain_cover.comp at aa782bb6.
struct RainQueryPoint { packed_float3 at; uint id; };
kernel void rainCover(constant RainQueryPoint* asked [[buffer(0)]], device float* open [[buffer(1)]],
                      constant RainUniforms& g [[buffer(2)]], depth2d<float> map [[texture(0)]],
                      sampler compare [[sampler(0)]], uint i [[thread_position_in_grid]]) {
    open[i] = rainMapOpen(map, compare, g.rainVP, g.rainMap.z, float3(asked[i].at));
}
