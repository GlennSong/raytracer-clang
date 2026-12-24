// THE LIGHTS BINNED ON THE GPU: which lamps reach which part of the view, so that a pixel is lit by the handful near it
// and not by every lamp in the city. The view is cut into froxels (screen tiles by depth slices); one threadgroup a
// froxel, its 64 threads test every light's sphere against the froxel's box in view space, keep the 64 nearest its
// middle when there are more, and write them in light order. The same box, test and cap as the CPU's `buildClusters`
// (src/renderer/light_clusters.cpp), which RT_CLUSTER_CHECK=1 compares it with.
//
// After the froxels, a second grid: boxes of the world round the camera (ADR-0640), for what a ray hits, which the camera
// may not see.
// Follows shaders/vulkan/cluster_bin.comp at bda3be99.

constant uint CLUSTER_SLOTS = 64u;     // kept a froxel; each owns this many places in `indices`
constant uint CLUSTER_GATHER = 256u;   // touching lights looked at before the nearest are picked

float clusterSliceNear(constant ClusterUniforms& c, int s) {
    return c.zNear * pow(c.zFar / c.zNear, float(s) / float(c.slices));
}

kernel void clusterBin(
    constant ClusterUniforms& c [[buffer(0)]],
    device const GPUClusterLight* lights [[buffer(1)]],
    device uint* cells [[buffer(2)]],
    device uint* indices [[buffer(3)]],
    uint cell [[threadgroup_position_in_grid]],
    uint t [[thread_index_in_threadgroup]]
) {
    threadgroup uint candIdx[CLUSTER_GATHER];
    threadgroup float candD2[CLUSTER_GATHER];
    threadgroup uint candKeep[CLUSTER_GATHER];
    threadgroup uint batchHit[64];
    threadgroup uint candCount;
    const int s = int(cell) / (c.tilesX * c.tilesY);
    const int ty = (int(cell) / c.tilesX) % c.tilesY;
    const int tx = int(cell) % c.tilesX;
    // the froxel's box in view space (x right, y up, depth forward)
    const float zn = clusterSliceNear(c, s), zf = clusterSliceNear(c, s + 1);
    const float2 tanHalf = float2(c.tanHalfX, c.tanHalfY), tiles = float2(c.tilesX, c.tilesY);
    const float2 r0 = tanHalf * (2.0 * float2(tx, ty) / tiles - 1.0), r1 = tanHalf * (2.0 * float2(tx + 1, ty + 1) / tiles - 1.0);
    const float3 lo = float3(min(r0 * zn, r0 * zf), zn), hi = float3(max(r1 * zn, r1 * zf), zf);
    const float zm = 0.5 * (zn + zf);
    const float3 mid = float3(0.5 * (r0 + r1) * zm, zm);
    const uint lightCount = uint(c.lightCount);
    // (...or the box, in the world)
    const int froxels = c.tilesX * c.tilesY * c.slices, box = int(cell) - froxels;
    const int3 boxes = max(c.boxCount.xyz, 1);
    const float3 boxLo = c.boxes.xyz + float3(int3(box % boxes.x, (box / boxes.x) % boxes.y, box / (boxes.x * boxes.y))) * c.boxes.w;

    if (t == 0u) candCount = 0u;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    // Gathered in light order, 64 a pass: past CLUSTER_GATHER it is always the same lights that go unseen
    for (uint first = 0u; first < lightCount; first += 64u) {
        const uint i = first + t;
        bool hit = false;
        float d2 = 0.0;
        if (i < lightCount) {
            const float r = lights[i].typeRange.y;
            if (box >= 0) {
                const float3 at = lights[i].positionIntensity.xyz, d = at - (boxLo + 0.5 * c.boxes.w);
                const float3 q = clamp(at, boxLo, boxLo + c.boxes.w) - at;
                hit = r > 0.0 && dot(q, q) <= r * r;
                d2 = dot(d, d);
            }
            float3 p = (c.view * float4(lights[i].positionIntensity.xyz, 1.0)).xyz;
            p.z = -p.z;
            // The first cut, as the CPU's: the sphere's depth span and the tiles its view-ratio span reaches. (A
            // froxel's box overhangs the view's wedge; this keeps out a light that only touches the overhang.)
            if (box < 0 && r > 0.0 && p.z + r >= c.zNear && p.z - r <= c.zFar) {
                const float dMin = max(p.z - r, c.zNear), dMax = min(p.z + r, c.zFar);
                const float2 least = min((p.xy - r) / dMin, (p.xy - r) / dMax), most = max((p.xy + r) / dMin, (p.xy + r) / dMax);
                if (all(most >= r0) && all(least <= r1) && s >= clusterSliceOf(c, dMin) && s <= clusterSliceOf(c, dMax)) {
                    const float3 q = clamp(p, lo, hi) - p, d = p - mid;
                    hit = dot(q, q) <= r * r;
                    d2 = dot(d, d);
                }
            }
        }
        batchHit[t] = hit ? 1u : 0u;
        threadgroup_barrier(mem_flags::mem_threadgroup);
        if (hit) {
            uint slot = candCount;
            for (uint j = 0u; j < t; ++j) slot += batchHit[j];
            if (slot < CLUSTER_GATHER) {
                candIdx[slot] = i;
                candD2[slot] = d2;
            }
        }
        threadgroup_barrier(mem_flags::mem_threadgroup);
        if (t == 0u)
            for (uint j = 0u; j < 64u; ++j) candCount += batchHit[j];
        threadgroup_barrier(mem_flags::mem_threadgroup);
    }
    const uint n = min(candCount, CLUSTER_GATHER);
    // Over the cap the nearest the middle stay (ties by light order, so the pick is the same every frame)
    for (uint k = t; k < n; k += 64u) {
        uint nearer = 0u;
        if (n > CLUSTER_SLOTS)
            for (uint j = 0u; j < n; ++j)
                if (candD2[j] < candD2[k] || (candD2[j] == candD2[k] && candIdx[j] < candIdx[k])) ++nearer;
        candKeep[k] = nearer < CLUSTER_SLOTS ? 1u : 0u;
    }
    threadgroup_barrier(mem_flags::mem_threadgroup);
    const uint base = cell * CLUSTER_SLOTS;
    for (uint k = t; k < n; k += 64u) {
        if (candKeep[k] == 0u) continue;
        uint before = 0u;
        for (uint j = 0u; j < k; ++j) before += candKeep[j];   // (they were gathered in light order)
        indices[base + before] = candIdx[k];
    }
    if (t == 0u) cells[cell] = base | (min(n, CLUSTER_SLOTS) << 24);   // offset, and the count in the top 8 bits
}
