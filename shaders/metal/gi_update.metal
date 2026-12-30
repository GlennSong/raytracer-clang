// THE LIGHT PROBES, GATHERED (ADR-0627): a threadgroup a probe, a thread a ray. This frame's share of the probes each send
// 64 rays into the near scene, turned anew every frame. What a ray meets is lit as a reflection's hit is, with the probes'
// own light of last frame as its light from all round, so the bounces build up; a miss is the sky that way, or the ground.
// Then the probe's two tiles (gi_probes.metal), each blended into what it held. A probe whose rays mostly meet the backs of
// things is inside one: dead, and nothing reads it.
// Follows shaders/vulkan/gi_update.comp at bda3be99, which has the reasons. What differs: a tile is worked out whole in
// threadgroup memory and written once, border and all (an M3 cannot read an rg16f picture that it writes).

constant int GI_RAYS = 64;
constant int GI_LIGHT_IN = GI_LIGHT_TILE - 2, GI_REACH_IN = GI_REACH_TILE - 2;   // a tile inside its border

// this frame's turn of the ray pattern: a rotation from a hash of the frame's number
float3x3 giFrameTurn(uint frame) {
    uint h = frame * 747796405u + 2891336453u;
    h = ((h >> ((h >> 28u) + 4u)) ^ h) * 277803737u;
    const float a = float(h & 0xFFFFu) / 65536.0 * 6.2831853, b = float(h >> 16u) / 65536.0 * 2.0 - 1.0;
    const float3 u = normalize(float3(cos(a) * sqrt(1.0 - b * b), b, sin(a) * sqrt(1.0 - b * b)));
    const float angle = float((h * 2654435761u) & 0xFFFFu) / 65536.0 * 6.2831853;
    const float c = cos(angle), s = sin(angle), t = 1.0 - c;
    return float3x3(float3(t * u.x * u.x + c, t * u.x * u.y + s * u.z, t * u.x * u.z - s * u.y),
                    float3(t * u.x * u.y - s * u.z, t * u.y * u.y + c, t * u.y * u.z + s * u.x),
                    float3(t * u.x * u.z + s * u.y, t * u.y * u.z - s * u.x, t * u.z * u.z + c));
}
// the i-th of n directions spread evenly over the sphere
float3 giSpread(int i, int n) {
    const float phi = 2.0 * M_PI_F * fract(float(i) * 0.61803398875);
    const float y = 1.0 - (2.0 * float(i) + 1.0) / float(n), r = sqrt(max(0.0, 1.0 - y * y));
    return float3(cos(phi) * r, y, sin(phi) * r);
}
// which texel inside a tile's border a texel of the whole tile shows: itself, or on the border the one the fold meets
int giInside(int2 at, int tile) {
    const bool2 low = at == 0, high = at == tile - 1, edge = low || high;
    int2 from = at;
    if (all(edge)) from = select(int2(1), int2(tile - 2), low);
    else if (edge.y) from = int2(tile - 1 - at.x, low.y ? 1 : tile - 2);
    else if (edge.x) from = int2(low.x ? 1 : tile - 2, tile - 1 - at.y);
    from -= 1;
    return from.y * (tile - 2) + from.x;
}

// A ROOM PROBE'S OWN GRID POINT, so that a moved one is held near it; `spacing` its grid's smallest. False: no grid's.
bool giRoomHome(device const GiState& state, int point, thread float3& home, thread float& spacing) {
    for (int g = 0; g < state.rooms.w; ++g) {
        const float4 place = state.roomGrid[g].place, span = state.roomGrid[g].span;
        const int4 n = state.roomGrid[g].counts;
        const int k = point - n.w;
        if (k < 0 || k >= n.x * n.y * n.z) continue;
        const int3 at = int3(k / (n.y * n.z), k % n.y, (k / n.y) % n.z);   // (along u outermost, then across, then up)
        const float3 f = select(float3(0.5), float3(at) / float3(max(n.xyz - 1, 1)), n.xyz > 1);
        const float2 u = place.zw, xz = place.xy + u * mix(-span.x, span.x, f.x) + float2(-u.y, u.x) * mix(-span.y, span.y, f.z);
        home = float3(xz.x, mix(span.z, span.w, f.y), xz.y);
        const float3 step = select(float3(1e9), float3(2.0 * span.x, span.w - span.z, 2.0 * span.y) / float3(max(n.xyz - 1, 1)), n.xyz > 1);
        spacing = min3(step.x, step.y, step.z);
        return spacing < 1e8;
    }
    return false;
}

// A hit's light from all round: the probes' of last frame by how far they reach, the sky's past them. (None of the old where
// every probe is gathered afresh: a debug view's colours would ride on in the bounce.)
float3 giIndirect(thread const RayWorld& world, thread const GiProbes& before, constant GiRound& now, thread const HitSurface& h, float3 dir) {
    if (now.view == 15) return float3(0.0);
    float coverage;
    const float3 probes = h.indoor ? before.roomIrradiance(h.P, h.N, coverage) : before.irradiance(h.P, h.N, -dir, coverage);
    return mix(world.skyFill(h), probes, now.fresh != 0 ? 0.0 : coverage) * world.lightData.ambientTint * world.lightData.ambientMultiplier;
}

kernel void giUpdate(
    constant GiRound& turn [[buffer(0)]],
    device const LightUniforms& lightData [[buffer(1)]],
    constant ClusterUniforms& clusters [[buffer(2)]],
    device const GPUClusterLight* lampData [[buffer(3)]],
    device const uint* lampCells [[buffer(4)]],
    device const uint* lampIndices [[buffer(5)]],
    raytracing::instance_acceleration_structure nearScene [[buffer(6)]],
    device const RaySurface* surfaces [[buffer(7)]],
    constant RainUniforms& rainState [[buffer(8)]],
    device const GiState& state [[buffer(9)]],
    device float4* slots [[buffer(10)]],
    device const float4* slotsBefore [[buffer(11)]],
    constant GroundUniforms& ground [[buffer(12)]],
    texture2d<float, access::write> lightOut [[texture(0)]],
    texture2d<float, access::write> reachOut [[texture(1)]],
    texture2d<float> lightBefore [[texture(2)]],
    texture2d<float> reachBefore [[texture(3)]],
    texture2d<float> cloudMap [[texture(4)]],
    depth2d<float> rainMap [[texture(5)]],
    texture2d<float> none [[texture(6)]],
    texture2d<float> skyView [[texture(7)]],
    array<texture2d<float>, 4> layers [[texture(8)]],   // the ground's: grass, dirt, sand, rock
    texture2d<float> coverMap [[texture(12)]],
    texture2d<float> macroMap [[texture(13)]],
    sampler compare [[sampler(0)]],
    sampler tiling [[sampler(1)]],
    uint group [[threadgroup_position_in_grid]],
    uint lane [[thread_index_in_threadgroup]]
) {
    threadgroup float3 rayDir[GI_RAYS], rayLight[GI_RAYS];
    threadgroup float rayReach[GI_RAYS], rayBack[GI_RAYS];   // (rayBack: how far off the back face it met; -1 none)
    threadgroup float3 tileLight[GI_LIGHT_IN * GI_LIGHT_IN];
    threadgroup float2 tileReach[GI_REACH_IN * GI_REACH_IN];

    // Which probe
    const GiProbes before = {&state, slotsBefore, lightBefore, reachBefore};   // (last frame's: no group reads what another writes)
    const int point = int((turn.first + group) % max(turn.total, 1u));
    int c = 0, slot;
    int3 index = int3(0);
    float3 P;
    bool fresh;
    if (turn.rooms != 0) {
        slot = state.rooms.x + point;
        const float4 held = slotsBefore[slot];
        if (held.w < -1.5) return;   // (a grid point that is no probe)
        P = held.xyz;
        fresh = held.w < 0.0;
    } else {
        const int inFine = state.counts[0].x * state.counts[0].y * state.counts[0].z;
        c = point < inFine ? 0 : 1;
        const int local = point - (c == 0 ? 0 : inFine);
        const int3 n = state.counts[c].xyz;
        index = int3(state.origin[c].xyz) + int3(local % n.x, (local / n.x) % n.y, local / (n.x * n.y));
        slot = before.slotOf(c, index);
        P = float3(index) * state.origin[c].w;
        fresh = any(int3(slotsBefore[slot].xyz) != index) || slotsBefore[slot].w < 0.0;
    }

    // ITS RAY
    LampLists lamps = {&clusters, lampData, lampCells, lampIndices};
    lamps.aroundCamera = (uint(lightData.glass.w) & 4u) != 0u;   // (`overlay hitlook`)
    lamps.nearest = 0.3;
    lamps.matte = true;   // (a highlight is where an eye stands, and a probe is no eye)
    Rain rain = {rainState, rainMap, compare, sampler2D{none}, lightData, lamps, GiProbes{}};
    const RayWorld world = {nearScene, surfaces, lightData, lamps, rain, cloudMap};
    float groundY;
    const bool hasGround = before.groundAt(c, P.xz, groundY);
    const bool underground = hasGround && P.y < groundY - 0.05;   // (dead, as one inside a building is)
    const float3 dir = normalize(giFrameTurn(uint(state.atlas.z)) * giSpread(int(lane), GI_RAYS));
    float3 light = float3(0.0);
    float reach = turn.reach, solid = turn.reach;   // (what its record says it saw; how far it really went)
    float back = -1.0;
    if (underground) {
        reach = 0.05;
        back = 1e30;
    } else {
        const raytracing::ray ray = raytracing::ray(P, dir, 0.02, turn.reach);
        const SceneHit hit = sceneTracer(false, raytracing::triangle_cull_mode::back).intersect(ray, nearScene, RAY_OPAQUE);
        if (hit.type != raytracing::intersection_type::none) {
            reach = solid = hit.distance;
            HitSurface h = world.surfaceAt(hit, dir, sqrt(4.0 * M_PI_F / float(GI_RAYS)));   // (its share of all round)
            if (h.back) {
                back = hit.distance;
                reach *= 0.2;
            } else {
                if (turn.view == 16) { h.albedo = float3(0.7); h.metallic = 0.0; h.rough = 1.0; h.emission = float3(0.0); }
                light = world.shade(h, dir, giIndirect(world, before, turn, h, dir));
            }
        } else {
            light = skyViewRadiance(lightData, skyView, dir);
            // Down, and met nothing: the ground, which is not in the near scene. The plane at its height under the probe,
            // then once more at the height where that landed.
            if (hasGround && dir.y < -0.02) {
                float t = (groundY - P.y) / dir.y, there;
                if (before.groundAt(c, (P + dir * t).xz, there)) t = (there - P.y) / dir.y;
                if (t > 0.0 && t < turn.reach) {
                    HitSurface h;
                    h.P = P + dir * t;
                    const float e = state.ground[c].z;
                    float x0, x1, z0, z1;
                    before.groundAt(c, h.P.xz - float2(e, 0.0), x0);
                    before.groundAt(c, h.P.xz + float2(e, 0.0), x1);
                    before.groundAt(c, h.P.xz - float2(0.0, e), z0);
                    before.groundAt(c, h.P.xz + float2(0.0, e), z1);
                    h.N = normalize(float3(x0 - x1, 2.0 * e, z0 - z1));
                    float4 cover = float4(1.0, 0.0, 0.0, 0.0), macro = float4(0.5, 0.0, 0.5, 0.0);   // (no maps: grass)
                    const float2 uv = (h.P.xz - ground.surfaceMaps.xy) * ground.surfaceMaps.z;
                    if (ground.surfaceMaps.w > 0.5 && all(uv >= 0.0) && all(uv <= 1.0)) {
                        cover = coverMap.sample(tiling, uv, level(0.0));
                        macro = macroMap.sample(tiling, uv, level(0.0));
                    }
                    // (its layers' mean colour an eighth of a metre across, which is what a bounce wants)
                    const GroundPoint at = {h.P, float3(0.125, 0.0, 0.0), float3(0.0, 0.0, 0.125), h.N, 0.0};
                    GroundShade shade = {0.0, 0.0, 0.0};
                    h.albedo = turn.view == 16 ? float3(0.7)
                                                : terrainLayers(layers[0], layers[1], layers[2], layers[3], tiling, cover.rgb, cover.a, macro, at, shade);
                    h.emission = float3(0.0);
                    h.metallic = 0.0;
                    h.rough = 0.95;
                    h.back = h.indoor = false;
                    light = world.shade(h, dir, giIndirect(world, before, turn, h, dir));
                    reach = solid = t;
                }
            }
        }
        // GLASS ON THE WAY (ADR-0648) ends what the probe sees, but not the light that came through it
        bool glass = false;
        if (back < 0.0) {
            const SceneHit pane = sceneTracer(false, raytracing::triangle_cull_mode::none)
                                      .intersect(raytracing::ray(P, dir, 0.02, solid), nearScene, RAY_GLASS);
            glass = pane.type != raytracing::intersection_type::none;
            if (glass) {
                light *= saturate(1.0 - 0.4 * surfaces[pane.instance_id].opacity);
                reach = pane.distance;
            }
        }
        if (turn.view == 14 && back < 0.0) {   // THE MISSES VIEW: what the rays met, in place of their light
            light = glass                  ? float3(0.0, 1.0, 1.0)
                    : reach < turn.reach ? float3(0.0, 0.0, 1.0)
                    : dir.y > 0.35        ? float3(1.0, 0.0, 0.0)
                                          : float3(0.0, 1.0, 0.0);
        } else {   // no brighter than 16 times the screen's white, or twice a white wall square on to the sun
            const float3 luma = float3(0.2126, 0.7152, 0.0722);
            const float bright = dot(light, luma);
            float most = 16.0 / max(lightData.preExposure, 1e-8);
            if (lightData.lightCount > 0 && lightData.lights[0].type == LightType_Directional)
                most = max(most, 2.0 * dot(lightData.lights[0].color, luma) * lightData.lights[0].intensity / M_PI_F);
            if (bright > most) light *= most / bright;
        }
        if (any(isnan(light)) || any(isinf(light))) light = float3(0.0);
    }
    rayDir[lane] = dir;
    rayLight[lane] = light;
    rayReach[lane] = min(reach, 2.0 * state.origin[c].w);   // (no farther than two spacings: ADR-0645)
    rayBack[lane] = back;
    threadgroup_barrier(mem_flags::mem_threadgroup);

    // ITS TILES
    const float keep = fresh ? 0.0 : turn.hysteresis;   // (0: what was there is not looked at -- it may be nothing)
    const uint2 lightCorner = before.tileCorner(slot, GI_LIGHT_TILE), reachCorner = before.tileCorner(slot, GI_REACH_TILE);
    if (int(lane) < GI_LIGHT_IN * GI_LIGHT_IN) {
        const int2 t = int2(int(lane) % GI_LIGHT_IN, int(lane) / GI_LIGHT_IN);
        const float3 toward = giOctDecode((float2(t) + 0.5) / float(GI_LIGHT_IN) * 2.0 - 1.0);
        float3 sum = float3(0.0);
        float total = 0.0;
        for (int r = 0; r < GI_RAYS; ++r) {
            const float w = max(dot(toward, rayDir[r]), 0.0);
            sum += rayLight[r] * w;
            total += w;
        }
        sum = total > 1e-4 ? sum / total : float3(0.0);
        tileLight[lane] = keep > 0.0 ? mix(sum, lightBefore.read(lightCorner + uint2(t) + 1u).rgb, keep) : sum;
    }
    for (int k = int(lane); k < GI_REACH_IN * GI_REACH_IN; k += GI_RAYS) {
        const int2 t = int2(k % GI_REACH_IN, k / GI_REACH_IN);
        const float3 toward = giOctDecode((float2(t) + 0.5) / float(GI_REACH_IN) * 2.0 - 1.0);
        float2 sum = float2(0.0);
        float total = 0.0;
        for (int r = 0; r < GI_RAYS; ++r) {
            const float w = pow(max(dot(toward, rayDir[r]), 0.0), 50.0), d = rayReach[r];
            sum += float2(d, d * d) * w;
            total += w;
        }
        const bool any = total > 1e-6;
        const float2 held = keep > 0.0 ? reachBefore.read(reachCorner + uint2(t) + 1u).rg : float2(0.0);
        tileReach[k] = any ? mix(sum / max(total, 1e-6), held, keep) : held;
    }
    threadgroup_barrier(mem_flags::mem_threadgroup);
    for (int k = int(lane); k < GI_LIGHT_TILE * GI_LIGHT_TILE; k += GI_RAYS) {
        const int2 t = int2(k % GI_LIGHT_TILE, k / GI_LIGHT_TILE);
        lightOut.write(float4(tileLight[giInside(t, GI_LIGHT_TILE)], 1.0), lightCorner + uint2(t));
    }
    for (int k = int(lane); k < GI_REACH_TILE * GI_REACH_TILE; k += GI_RAYS) {
        const int2 t = int2(k % GI_REACH_TILE, k / GI_REACH_TILE);
        reachOut.write(float4(tileReach[giInside(t, GI_REACH_TILE)], 0.0, 0.0), reachCorner + uint2(t));
    }
    if (lane != 0u) return;

    // DEAD OR ALIVE, and slow to change its mind: the rays turn every time, and one near a wall must not flicker
    int backs = 0, nearest = 0;
    float nearestBack = 1e30;
    for (int r = 0; r < GI_RAYS; ++r) {
        if (rayBack[r] < 0.0) continue;
        ++backs;
        if (rayBack[r] < nearestBack) { nearestBack = rayBack[r]; nearest = r; }
    }
    const bool lived = slotsBefore[slot].w >= 0.5;
    const bool dead = fresh ? backs > GI_RAYS / 4 : lived ? backs > GI_RAYS * 3 / 8 : backs >= GI_RAYS / 8;
    // A ROOM PROBE INSIDE SOMETHING MOVES OUT (ADR-0654) through the nearest back it met, never far from its own grid
    // point, and gathers afresh there.
    float3 home;
    float spacing;
    if (dead && turn.rooms != 0 && nearestBack < 1e29 && giRoomHome(state, point, home, spacing)) {
        float3 to = P + rayDir[nearest] * (nearestBack + 0.2 * spacing) - home;
        const float most = 0.45 * spacing;
        if (length(to) > most) to *= most / length(to);
        if (distance(home + to, P) > 0.01) {
            slots[slot] = float4(home + to, -1.0);
            return;
        }
    }
    slots[slot] = float4(turn.rooms != 0 ? P : float3(index), dead ? 0.0 : 1.0);
}
