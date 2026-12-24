// THE REFLECTION PROBES, READ (ADR-0372 to 0375, 0380): what stands round a point along a street, or in the storey the
// camera is on, as a small cubemap blurred for each roughness. A smooth surface mirrors that in place of the open sky.
// reflect_probes_relight.metal makes them; src/renderer/metal/reflect_probes.h keeps them.
// Follows shaders/vulkan/globals.glsl's probeReflection at bda3be99.

struct StreetProbes {
    device const ReflectProbes& state;
    texturecube_array<float> light;

    // The light from R at P, out of the probe whose box holds P: where the ray leaves the box, seen from the probe.
    // `fallback` (the sky's) where none does, and mixed in over the last 4 m to a box's walls.
    float3 reflection(float3 P, float3 R, float roughness, float3 fallback, bool indoor) const {
        if (state.grid.x < 0.5) return fallback;
        const int2 at = int2(floor((P.xz - state.grid.yz) / state.grid.w));
        if (any(at < 0) || any(at >= RT_REFLECT_GRID)) return fallback;
        // a cell names two street probes, nearest first, and a storey's: a street's surface reads the first two
        const uint named = state.cells[at.y * RT_REFLECT_GRID + at.x];
        int best = -1;
        for (int j = indoor ? 2 : 0; j < (indoor ? 3 : 2) && best < 0; ++j) {
            const int i = int((named >> (8 * j)) & 0xFFu) - 1;
            if (i < 0) break;
            device const ReflectProbe& p = state.probes[i];
            if (p.position.w > 0.5 && all(P >= p.boxMin.xyz) && all(P <= p.boxMax.xyz)) best = i;
        }
        if (best < 0) return fallback;
        device const ReflectProbe& p = state.probes[best];
        const float3 r = normalize(R);
        const float3 leaves = max((p.boxMax.xyz - P) / r, (p.boxMin.xyz - P) / r);
        const float3 toward = P + r * min3(leaves.x, leaves.y, leaves.z) - p.position.xyz;
        constexpr sampler smooth(filter::linear, mip_filter::linear, address::clamp_to_edge);
        const float3 seen = light.sample(smooth, toward, uint(best), level(roughness * 4.0)).rgb;
        const float3 inside = min(P - p.boxMin.xyz, p.boxMax.xyz - P);
        return mix(fallback, seen, saturate(min(min(inside.x, inside.z), inside.y + 100.0) / 4.0));   // (not the floor)
    }
};
