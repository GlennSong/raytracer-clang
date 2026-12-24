// THE LAMPS' SHADOWS (ADR-0667), by rays, between the depth prepass and the lit pass. A thread stands for a block of 2x2
// pixels and traces for one of them a frame, each in its turn: the lamps that cast shadows and light the point most (at
// most 4), one ray to each, at a point of its glowing disc that moves every frame. The mask it writes is half the
// picture's size. Vulkan leaves the averaging of hits and misses to its temporal resolve; MetalFX does not average a
// lone dark pixel away, and every soft edge crawled with dots, so here lampShadowSmooth does it first: over the blocks
// round each, and over the frames before.
// Follows shaders/vulkan/lamp_shadow.comp at bda3be99 (but for the one-way panes, which the scene itself culls here:
// ray_scene.h).
#include <metal_raytracing>

constant uint RAY_SOLID = 0x01u;   // RayScene::SOLID: no window and no leaf card, whose whole quad would shadow

// interleaved gradient noise (Jimenez 2014): neighbours differ evenly
float gradientNoise(float2 p) { return fract(52.9829189 * fract(dot(p, float2(0.06711056, 0.00583715)))); }

// The pixel a block stands for this frame, the four in turn (a diagonal pair first: two frames running span the block)
uint2 blockPixel(uint2 block, uint frame, uint2 size) {
    const uint2 turns[4] = {uint2(0, 0), uint2(1, 1), uint2(1, 0), uint2(0, 1)};
    return min(block * 2u + turns[frame & 3u], size - 1u);
}

kernel void lampShadows(
    constant CameraUniforms& camera [[buffer(0)]],
    constant LampShadowUniforms& u [[buffer(1)]],
    constant ClusterUniforms& clusters [[buffer(2)]],
    device const GPUClusterLight* lampData [[buffer(3)]],
    device const uint* lampCells [[buffer(4)]],
    device const uint* lampIndices [[buffer(5)]],
    raytracing::instance_acceleration_structure nearScene [[buffer(6)]],
    texture2d<float, access::read> depthTex [[texture(0)]],
    texture2d<float, access::read> normalTex [[texture(1)]],
    texture2d<uint, access::write> mask [[texture(2)]],
    uint2 block [[thread_position_in_grid]]
) {
    if (block.x >= mask.get_width() || block.y >= mask.get_height()) return;
    LampSlots slotRules;
    const uint2 size = uint2(depthTex.get_width(), depthTex.get_height());
    const uint2 px = blockPixel(block, u.frame, size);
    const uint4 none = uint4(0xFFFFFFFFu, 0xFFFFFFFFu, 0u, 0u);
    const float depth = depthTex.read(px).x;
    if (depth <= 0.0) { mask.write(none, block); return; }   // nothing the prepass drew
    const float3 seen = ssrViewPos(depth, (float2(px) + 0.5) / float2(size), camera.invProjection);
    const float3x3 toWorld = transpose(float3x3(camera.view[0].xyz, camera.view[1].xyz, camera.view[2].xyz));
    const float3 P = toWorld * seen + camera.cameraPosition;
    const float camDist = length(seen);
    const LampLists lamps = {&clusters, lampData, lampCells, lampIndices};
    uint first, count;
    if (camDist > u.near || !clusterCellAt(lamps, P, first, count)) { mask.write(none, block); return; }
    const float3 N = gbufNormal(normalTex.read(px));

    // the strongest lamps here that cast shadows, strongest first
    const int keep = clamp(u.lamps, 0, 4);
    uint best[4] = {~0u, ~0u, ~0u, ~0u};
    float bestW[4] = {0.0, 0.0, 0.0, 0.0};
    for (uint k = 0u; k < count && keep > 0; ++k) {
        const uint index = lampIndices[first + k];
        const GPUClusterLight L = lampData[index];
        if (L.shadow.x <= 0.0) continue;
        const float3 to = L.positionIntensity.xyz - P;
        const float dist = max(length(to), 1e-4);
        const float3 dirL = to / dist;
        const int type = int(L.typeRange.x);
        const float gate = type == LightType_Spot ? smoothstep(L.colorOuter.w, L.directionInner.w, dot(-dirL, L.directionInner.xyz))
                         : type == LightType_Room ? roomLightInside(L, P) : 1.0;
        const float w = slotRules.lampWeight(L.positionIntensity.w * dot(L.colorOuter.rgb, float3(0.2126, 0.7152, 0.0722)),
                                             L.typeRange.y, dist, dot(N, dirL), gate);
        if (w <= bestW[keep - 1]) continue;
        int at = keep - 1;
        for (; at > 0 && w > bestW[at - 1]; --at) {
            bestW[at] = bestW[at - 1];
            best[at] = best[at - 1];
        }
        bestW[at] = w;
        best[at] = index;
    }

    raytracing::intersector<raytracing::triangle_data, raytracing::instancing> tracer;
    tracer.accept_any_intersection(true);
    tracer.assume_geometry_type(raytracing::geometry_type::triangle);
    tracer.force_opacity(raytracing::forced_opacity::opaque);
    tracer.set_triangle_front_facing_winding(winding::clockwise);
    tracer.set_triangle_cull_mode(raytracing::triangle_cull_mode::back);
    // (by the block, not the pixel: then any 3 x 3 blocks, which lampShadowSmooth averages, hold an even spread of it)
    const float2 at2 = float2(block) + float2(5.588238) * float(u.frame);
    const float3 origin = P + N * (0.02 + 0.0004 * camDist);   // off the surface (more far away: the depth's own step grows)
    uint slots[4] = {0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu};      // LAMP_SLOT_EMPTY
    for (int j = 0; j < keep; ++j) {
        if (best[j] == ~0u || bestW[j] < u.share * bestW[0]) break;   // (strongest first: the rest are weaker)
        const GPUClusterLight L = lampData[best[j]];
        const float radius = L.shadow.x;
        const float3 C = L.positionIntensity.xyz;
        const float3 w = (C - origin) / max(length(C - origin), 1e-4);
        const float3 a = normalize(cross(w, abs(w.y) < 0.9 ? float3(0.0, 1.0, 0.0) : float3(1.0, 0.0, 0.0)));
        const float3 b = cross(w, a);
        const float2 seed = at2 + float2(float(j) * 37.0, float(j) * 71.0);
        const float turn = 6.2831853 * gradientNoise(seed);
        const float reach = radius * sqrt(gradientNoise(seed.yx));   // (uniform over the disc's area)
        const float3 toS = C + (a * cos(turn) + b * sin(turn)) * reach - origin;
        const float dS = length(toS);
        const float tMax = dS - radius;   // (stopped the lamp's size short: its own fitting is not in the way)
        float vis = 1.0;
        if (tMax > 0.03) {
            const raytracing::ray r(origin, toS / max(dS, 1e-4), 0.01, tMax);
            if (tracer.intersect(r, nearScene, RAY_SOLID).type != raytracing::intersection_type::none) vis = 0.0;
        }
        // faded to clear toward the near scene's edge -- the point's or the lamp's, whichever is farther
        const float edge = max(camDist, distance(C, camera.cameraPosition));
        vis = mix(vis, 1.0, smoothstep(u.near - u.fade, u.near, edge));
        slots[j] = slotRules.lampSlotPack(best[j], vis, gradientNoise(seed + float2(13.0, 29.0)));
    }
    mask.write(uint4(slots[0] | (slots[1] << 16u), slots[2] | (slots[3] << 16u), 0u, 0u), block);
}

// A lamp by where it stands: its place in the list changes as the camera moves
static uint lampName(GPUClusterLight L) {
    const uint3 p = uint3(int3(floor(L.positionIntensity.xyz * 16.0)));
    return hashCell(p.x, p.y, p.z) & 0xFFFFu;
}

// THE MASK MADE SMOOTH: each lamp's visibility at a block, averaged over the 5 x 5 blocks round it that lie on the same
// surface and traced the same lamp, then blended with what this point had last frame. That is held close to what
// those blocks found, so a shadow that has moved on leaves nothing behind in the open. Kept a block: the four lamps'
// names, how far the point was from the eye (a float's bits), and the four shares in 8 bits each.
kernel void lampShadowSmooth(
    constant CameraUniforms& camera [[buffer(0)]],
    constant LampShadowUniforms& u [[buffer(1)]],
    device const GPUClusterLight* lampData [[buffer(3)]],
    texture2d<float, access::read> depthTex [[texture(0)]],
    texture2d<float, access::read> normalTex [[texture(1)]],
    texture2d<uint, access::write> mask [[texture(2)]],
    texture2d<uint, access::read> traced [[texture(3)]],
    texture2d<uint, access::read> before [[texture(4)]],
    texture2d<uint, access::write> kept [[texture(5)]],
    uint2 block [[thread_position_in_grid]]
) {
    const int2 blocks = int2(mask.get_width(), mask.get_height());
    if (any(int2(block) >= blocks)) return;
    LampSlots slotRules;
    const uint2 own = traced.read(block).xy;
    if (all(own == 0xFFFFFFFFu)) {
        mask.write(uint4(own, 0u, 0u), block);
        kept.write(uint4(0u), block);
        return;
    }
    const uint2 size = uint2(depthTex.get_width(), depthTex.get_height());
    const uint2 px = blockPixel(block, u.frame, size);
    const float3 P = ssrViewPos(depthTex.read(px).x, (float2(px) + 0.5) / float2(size), camera.invProjection);
    const float3 facing = gbufNormal(normalTex.read(px));   // (the world's; the places here are the view's)
    const float3 N = (camera.view * float4(facing, 0.0)).xyz;
    const float thick = 0.01 + 0.004 * length(P);   // how far off the surface's plane still counts as on it (m)
    const uint slots[4] = {own.x & 0xFFFFu, own.x >> 16u, own.y & 0xFFFFu, own.y >> 16u};
    float sum[4] = {0.0, 0.0, 0.0, 0.0}, weight[4] = {0.0, 0.0, 0.0, 0.0};
    float squares[4] = {0.0, 0.0, 0.0, 0.0};
    for (int y = -2; y <= 2; ++y) {
        for (int x = -2; x <= 2; ++x) {
            const int2 at = int2(block) + int2(x, y);
            if (any(at < 0) || any(at >= blocks)) continue;
            const uint2 theirs = traced.read(uint2(at)).xy;
            if (all(theirs == 0xFFFFFFFFu)) continue;
            const uint2 q = blockPixel(uint2(at), u.frame, size);
            const float3 Q = ssrViewPos(depthTex.read(q).x, (float2(q) + 0.5) / float2(size), camera.invProjection);
            const float3 M = gbufNormal(normalTex.read(q));
            const float w = exp(-0.3 * float(x * x + y * y)) * saturate(2.0 - abs(dot(N, Q - P)) / thick) *
                            smoothstep(0.7, 0.95, dot(facing, M));
            if (w <= 0.0) continue;
            const uint near[4] = {theirs.x & 0xFFFFu, theirs.x >> 16u, theirs.y & 0xFFFFu, theirs.y >> 16u};
            for (int j = 0; j < 4; ++j) {
                if (slots[j] == 0xFFFFu) break;
                for (int k = 0; k < 4 && near[k] != 0xFFFFu; ++k) {
                    if (((near[k] ^ slots[j]) & 4095u) != 0u) continue;
                    const float seen = slotRules.lampSlotVisibility(near[k]);
                    sum[j] += w * seen;
                    weight[j] += w;
                    squares[j] += w * seen * seen;
                    break;
                }
            }
        }
    }
    // where this point was on last frame's picture, if it was, and what was kept there
    uint4 past = uint4(0u);
    if (u.history > 0.0) {
        const float3x3 toWorld = transpose(float3x3(camera.view[0].xyz, camera.view[1].xyz, camera.view[2].xyz));
        const float3 world = toWorld * P + camera.cameraPosition;
        const float4 clip = u.lastViewProjection * float4(world, 1.0);
        const float2 uv = float2(clip.x, -clip.y) / clip.w * 0.5 + 0.5;
        if (clip.w > 0.0 && all(uv >= 0.0) && all(uv < 1.0)) {
            past = before.read(uint2(uv * float2(blocks)));
            const float away = distance(world, u.lastEye);
            if (abs(as_type<float>(past.z) - away) > 0.03 * away + 0.05) past = uint4(0u);   // (something else stood there)
        }
    }
    const uint names[4] = {past.x & 0xFFFFu, past.x >> 16u, past.y & 0xFFFFu, past.y >> 16u};
    uint made[4] = {0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu}, name[4] = {0u, 0u, 0u, 0u}, share[4] = {0u, 0u, 0u, 0u};
    const float dither = gradientNoise(float2(block) + float2(5.588238) * float(u.frame));
    for (int j = 0; j < 4 && slots[j] != 0xFFFFu; ++j) {
        float seen = weight[j] > 0.0 ? sum[j] / weight[j] : slotRules.lampSlotVisibility(slots[j]);
        name[j] = lampName(lampData[slots[j] & 4095u]);
        for (int k = 0; k < 4 && past.z != 0u; ++k) {
            if (names[k] != name[j]) continue;
            const float then = float((past.w >> (8u * uint(k))) & 255u) / 255.0;
            // (in a soft edge the rays round here say both 0 and 1, so their range would let anything through: a
            // moving bus left ragged edges. Their average can be off by a part of their spread, and no more is let by.)
            const float spread = weight[j] > 0.0 ? sqrt(max(squares[j] / weight[j] - seen * seen, 0.0)) : 0.0;
            seen = mix(seen, clamp(then, seen - 0.4 * spread, seen + 0.4 * spread), u.history);
            break;
        }
        made[j] = slotRules.lampSlotPack(slots[j] & 4095u, seen, dither);
        share[j] = uint(min(floor(saturate(seen) * 255.0 + dither), 255.0));   // (dithered, or a slow change would stall)
    }
    mask.write(uint4(made[0] | (made[1] << 16u), made[2] | (made[3] << 16u), 0u, 0u), block);
    kept.write(uint4(name[0] | (name[1] << 16u), name[2] | (name[3] << 16u), as_type<uint>(length(P)),
                     share[0] | (share[1] << 8u) | (share[2] << 16u) | (share[3] << 24u)), block);
}
