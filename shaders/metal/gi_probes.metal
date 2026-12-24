// THE LIGHT PROBES, READ (ADR-0627): points round the camera that each hold the light arriving from every direction,
// gathered by rays a few probes a frame (gi_update.metal), so that a surface in the shade is lit by what stands round it
// -- a sunlit wall, a lamp's pool, a room's floor -- and not by the open sky alone.
//
// - A BOX is a grid of probes centred on the camera: a fine one, and a coarse, wider one round it. Past both, the sky.
// - A probe's SLOT is its grid index wrapped by the box's size, so it keeps what it gathered while the camera moves.
// - A probe's directions are folded onto a square TILE (an octahedron's): 8 x 8 texels of light, 16 x 16 of distance, each
//   with a border of one so that the filter never mixes two probes.
// - The light is E / pi, as the sky's own (skyIrradianceSH): a surface takes its albedo times it.
// - The distances say whether a probe could see a point at all: what keeps light from leaking through walls.
// - A ROOM's surfaces read their own room's probes (a grid that fills the room) and never the boxes'.
//
// Follows shaders/vulkan/gi_common.glsl at 8680c4a5, which has the reasons. Off: GiProbes{}, or a state that is all zero.

constant int GI_LIGHT_TILE = 8, GI_REACH_TILE = 16;   // texels a probe's tiles, their borders included

inline float2 giOctWrap(float2 v) { return (1.0 - abs(v.yx)) * select(float2(-1.0), float2(1.0), v >= 0.0); }
inline float2 giOctEncode(float3 n) {
    n /= abs(n.x) + abs(n.y) + abs(n.z);
    return n.y >= 0.0 ? n.xz : giOctWrap(n.xz);
}
inline float3 giOctDecode(float2 p) {
    float3 n = float3(p.x, 1.0 - abs(p.x) - abs(p.y), p.y);
    if (n.y < 0.0) n.xz = giOctWrap(n.xz);
    return normalize(n);
}

struct GiProbes {
    device const GiState* state;
    device const float4* slots;     // xyz a box probe's grid index, or a room probe's place; w 1 live, 0 inside something,
                                    // -1 not gathered yet, -2 no probe
    texture2d<float> light;         // rgb E / pi
    texture2d<float> reach;         // r how far its rays went that way on average, g the average of its square

    bool gathering() const { return !is_null_texture(light) && state->params.x > 0.5; }
    bool onSurfaces() const { return gathering() && state->params.x < 1.5; }   // (not `overlay gi off`)

    // THE GROUND'S HEIGHT under xz, from box c's columns: the terrain is not in the near scene
    bool groundAt(int c, float2 xz, thread float& height) const {
        height = 0.0;
        const float4 at = state->ground[c];
        const int nx = int(at.w), nz = state->counts[c].z;
        if (nx <= 0 || at.z <= 0.0) return false;
        const float2 t = clamp((xz - at.xy) / at.z, float2(0.0), float2(nx - 1, nz - 1) - 1e-3);
        const int2 i = int2(floor(t));
        const float2 f = t - float2(i);
        device const float* h = state->groundH + c * RT_GI_GROUND + i.y * nx + i.x;
        height = mix(mix(h[0], h[1], f.x), mix(h[nx], h[nx + 1], f.x), f.y);
        return true;
    }

    int slotOf(int c, int3 index) const {
        const int3 n = state->counts[c].xyz, s = ((index % n) + n) % n;
        return state->counts[c].w + (s.y * n.z + s.z) * n.x + s.x;
    }
    uint2 tileCorner(int slot, int tile) const { return uint2(slot % state->atlas.x, slot / state->atlas.x) * uint(tile); }

    float4 read(texture2d<float> atlas, int slot, float3 dir, int tile) const {
        constexpr sampler smooth(filter::linear, address::clamp_to_edge);
        const float2 inside = (giOctEncode(dir) * 0.5 + 0.5) * float(tile - 2) + 1.0;
        return atlas.sample(smooth, (float2(tileCorner(slot, tile)) + inside) / float2(atlas.get_width(), atlas.get_height()), level(0.0));
    }

    // WHICH ROOM'S GRID holds a surface point, stepped off the surface into its room; -1 none
    int roomGridAt(float3 P, float3 N) const {
        const float inset = float(state->rooms.z) * 0.001;
        const float3 at = P + N * 0.15;
        for (int i = 0; i < state->rooms.w; ++i) {
            const float4 place = state->roomGrid[i].place, span = state->roomGrid[i].span;
            const float2 u = place.zw, d = at.xz - place.xy;
            if (abs(dot(d, u)) <= span.x + inset && abs(dot(d, float2(-u.y, u.x))) <= span.y + inset && at.y >= span.z - inset &&
                at.y <= span.w + inset)
                return i;
        }
        return -1;
    }

    // THE ROOM'S OWN LIGHT: the eight probes round P, by distance and by which side of the surface each is on. `weight`:
    // how far to take it over the cheap fill (no pop as a grid fills or is let go); 0 where no room's grid holds P.
    float3 roomIrradiance(float3 P, float3 N, thread float& weight) const {
        weight = 0.0;
        const int i = roomGridAt(P, N);
        if (i < 0) return float3(0.0);
        const float3 at = P + N * 0.15;
        const float4 place = state->roomGrid[i].place, span = state->roomGrid[i].span;
        const int4 n = state->roomGrid[i].counts;
        const float2 u = place.zw, d = at.xz - place.xy;
        const float3 most = float3(n.xyz - 1);
        const float3 along = float3((dot(d, u) + span.x) / max(2.0 * span.x, 1e-4), (at.y - span.z) / max(span.w - span.z, 1e-4),
                                    (dot(d, float2(-u.y, u.x)) + span.y) / max(2.0 * span.y, 1e-4));
        const float3 g = clamp(along * most, float3(0.0), most);
        const int3 base = min(int3(floor(g)), max(n.xyz - 2, int3(0)));
        const float3 t = g - float3(base);
        float3 sum = float3(0.0);
        float total = 0.0;
        for (int k = 0; k < 8; ++k) {
            const int3 o = int3(k & 1, (k >> 1) & 1, (k >> 2) & 1);
            const int3 c = min(base + o, n.xyz - 1);
            const int slot = state->rooms.x + n.w + (c.x * n.z + c.z) * n.y + c.y;
            const float4 probe = slots[slot];
            if (probe.w < 0.5) continue;
            const float3 near = mix(1.0 - t, t, float3(o));
            const float side = (dot(normalize(probe.xyz - at + N * 1e-3), N) + 1.0) * 0.5;
            const float w = near.x * near.y * near.z * (side * side + 0.05);
            sum += read(light, slot, N, GI_LIGHT_TILE).rgb * w;
            total += w;
        }
        if (total <= 1e-5) return float3(0.0);
        weight = saturate(state->roomGrid[i].ready);
        return sum / total;
    }

    // ONE BOX's light at P: false outside it, or where every probe round P is ruled out. `fade`: 1 well inside, 0 at its edge
    bool boxAt(int c, float3 P, float3 N, float3 V, thread float3& irradiance, thread float& fade) const {
        irradiance = float3(0.0);
        fade = 0.0;
        const float spacing = state->origin[c].w;
        if (spacing <= 0.0) return false;
        const float3 at = P + N * state->params.z + V * state->params.w;   // (off the surface, toward the eye)
        const float3 g = at / spacing - state->origin[c].xyz, n = float3(state->counts[c].xyz);
        if (any(g < 0.0) || any(g >= n - 1.0)) return false;
        const float3 edge = min(g, n - 1.0 - g);
        fade = saturate(min3(edge.x, edge.y, edge.z) / max(state->params.y, 0.5));
        int3 base = int3(floor(g));
        float3 t = g - float3(base);
        const bool coarse = c == RT_GI_BOXES - 1;   // (the four of its nearest layer: far off, eight cost most of all this)
        if (coarse) {
            base.y += t.y >= 0.5 ? 1 : 0;
            t.y = 0.0;
        }
        float3 sum = float3(0.0);
        float total = 0.0;
        for (int k = 0; k < (coarse ? 4 : 8); ++k) {
            const int3 o = coarse ? int3(k & 1, 0, (k >> 1) & 1) : int3(k & 1, (k >> 1) & 1, (k >> 2) & 1);
            const int3 index = int3(state->origin[c].xyz) + base + o;
            const int slot = slotOf(c, index);
            const float4 probe = slots[slot];
            if (probe.w < 0.5 || any(int3(probe.xyz) != index)) continue;
            const float3 toProbe = float3(index) * spacing - at;
            const float d = length(toProbe);
            const float3 dir = toProbe / max(d, 1e-4);
            const float3 near = mix(1.0 - t, t, float3(o));
            const float side = (dot(dir, N) + 1.0) * 0.5;
            float w = near.x * near.y * near.z * (side * side + 0.02);
            const float2 seen = read(reach, slot, -dir, GI_REACH_TILE).rg;   // could its rays reach P? (Chebyshev's bound)
            if (d > seen.x) {
                const float variance = abs(seen.y - seen.x * seen.x), past = d - seen.x;
                const float chance = variance / (variance + past * past);
                w *= max(chance * chance * chance, 0.0);
            }
            if (w <= 1e-5) continue;
            sum += read(light, slot, N, GI_LIGHT_TILE).rgb * w;
            total += w;
        }
        if (total <= 1e-5) return false;
        irradiance = sum / total;
        return true;
    }

    // THE BOXES' LIGHT at an outdoor point, the fine one blended into the coarse over its edge. `coverage`: 1 well inside,
    // 0 past the coarse one's last probes, where the caller has the sky's.
    float3 irradiance(float3 P, float3 N, float3 V, thread float& coverage) const {
        coverage = 0.0;
        if (!gathering()) return float3(0.0);
        float3 fine, coarse;
        float fineFade, coarseFade;
        const bool fineOk = boxAt(0, P, N, V, fine, fineFade);
        if (fineOk && fineFade >= 1.0) {
            coverage = 1.0;
            return fine;
        }
        const bool coarseOk = boxAt(1, P, N, V, coarse, coarseFade);
        if (!coarseOk) {
            coverage = fineOk ? 1.0 : 0.0;
            return fine;
        }
        coverage = fineOk ? mix(coarseFade, 1.0, fineFade) : coarseFade;
        return fineOk ? mix(coarse, fine, fineFade) : coarse;
    }
};
