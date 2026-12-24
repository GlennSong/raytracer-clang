// THE CROWD ON THE GPU: people the CPU never touches in a frame. Two sorts, each written into its kind's run of rows and
// drawn by one indirect draw a kind, its count made here:
//   a FAR TRAVELLER is a route and a clock. Where it is now is how far it had come at t0 plus its speed times the time
//     since, found along the route's running distances, set off sideways to its pavement.
//   a NEAR WALKER is a record with both ends of a step in it, slid along the step (tick_slide.h's rule, which is what
//     CityRenderSystem::drawnAgentPos uses: change one, change both). Its body is posed here too: its clips sampled
//     between their frames and blended into one matrix a joint, which the vertex stages skin the body by.
// Each row also gets where it stood last frame, for the motion the temporal passes read.
//
// Follows shaders/vulkan/crowd.comp at 4ce5d54a, and the skinned parts of mesh.vert at 3a19d8b7 and mesh_shadow_skin.vert.

constant uint CROWD_JOINTS = 24u;     // Renderer::kCrowdJoints
constant uint CROWD_NO_CLIP = 0xFFFFu;// Renderer::kNoClip

struct CrowdAgent {     // Renderer::CrowdAgent
    uint routeOff, routeLen;   // its entries in the routes
    float dist0, t0;           // metres along the route at t0 (sim seconds)
    float speed;
    float side;                // metres to the right of the link's middle
    uint kind;
    uint live;                 // bit 0; bits 8..15 how wet it is, 0..255
};
struct CrowdPosed {     // Renderer::CrowdPosed
    packed_float3 from, to;    // the body's middle, as the slide begins and ends
    float yawFrom, yawTo;
    float scale;
    uint kind;
    float wet;
    uint clips;                // clip A (low 16 bits), clip B (high)
    float tA0, tA1, tB0, tB1;  // their times as the slide begins and ends
    float blend0, blend1;      // A's weight over B
    uint flags;                // 1: slides along the engine's step, not the sim's tick
    float pad;
};
struct CrowdClip { uint firstFrame, frames; float fps, duration; };   // Renderer::CrowdClip
static_assert(sizeof(CrowdAgent) == 32 && sizeof(CrowdPosed) == 80 && sizeof(CrowdClip) == 16, "as the engine writes them");
struct CrowdKind {
    uint base;          // its first row
    float yOffset;      // how far above the road its middle is
    float maxDistance, minDistance;
};
struct CrowdDrawArguments {   // MTLDrawIndexedPrimitivesIndirectArguments
    uint indexCount;
    atomic_uint instanceCount;
    uint indexStart;
    int baseVertex;
    uint baseInstance;
};

// --- Placing them ---

float4x4 crowdRow(float3 right, float3 forward, float scale, float3 at, float wet) {
    return float4x4(float4(right * scale, 0.0), float4(0.0, scale, 0.0, 0.0), float4(forward * scale, wet), float4(at, 1.0));
}

bool crowdSeen(float3 p, CrowdKind k, constant CrowdUniforms& c) {
    const float d = distance(p, c.eye.xyz);
    if (d > k.maxDistance || d < k.minDistance) return false;
    for (int i = 0; i < 5; ++i)
        if (dot(c.planes[i].xyz, p) + c.planes[i].w < -4.0) return false;   // (a body's slack)
    return true;
}

// Where a far traveller stands `along` its route (m), and which way it faces there (xz)
float3 crowdPlaceAt(CrowdAgent a, float along, device const uint2* routes, device const packed_float3* links, thread float2& dir) {
    uint lo = a.routeOff, hi = a.routeOff + a.routeLen - 1u;
    while (lo < hi) {   // the last entry that starts at or before it
        const uint mid = (lo + hi + 1u) / 2u;
        if (as_type<float>(routes[mid].y) <= along) lo = mid; else hi = mid - 1u;
    }
    const uint link = routes[lo].x;
    const float3 p0 = links[link * 2u], p1 = links[link * 2u + 1u];
    const float2 way = p1.xz - p0.xz;
    const float len = max(length(way), 1e-4);
    dir = way / len;
    float3 p = mix(p0, p1, clamp((along - as_type<float>(routes[lo].y)) / len, 0.0, 1.0));
    p.xz += float2(dir.y, -dir.x) * a.side;
    return p;
}

// One joint of one clip `t` seconds in (it loops): the three rows of its matrix
float3x4 crowdClipJoint(CrowdClip c, float t, uint j, device const float4* frames) {
    const float u = c.duration > 0.0 ? mod(t, c.duration) * c.fps : 0.0;
    const uint n = max(c.frames, 1u);
    const uint f0 = min(uint(u), n - 1u), f1 = (f0 + 1u) % n;
    const float a = clamp(u - float(f0), 0.0, 1.0);
    const uint o0 = ((c.firstFrame + f0) * CROWD_JOINTS + j) * 3u, o1 = ((c.firstFrame + f1) * CROWD_JOINTS + j) * 3u;
    return float3x4(mix(frames[o0], frames[o1], a), mix(frames[o0 + 1u], frames[o1 + 1u], a),
                    mix(frames[o0 + 2u], frames[o1 + 2u], a));
}

// A walker's pose `s` of the way along its slide, one matrix a joint from row `at` on
void crowdWritePose(CrowdPosed r, float s, uint at, device float4x4* rows, device const CrowdClip* clips,
                    device const float4* frames) {
    const uint a = r.clips & 0xFFFFu, b = r.clips >> 16u;
    const float w = b == CROWD_NO_CLIP ? 1.0 : clamp(mix(r.blend0, r.blend1, s), 0.0, 1.0);
    for (uint j = 0u; j < CROWD_JOINTS; ++j) {
        float3x4 m = crowdClipJoint(clips[a], mix(r.tA0, r.tA1, s), j, frames);
        if (w < 1.0) {
            const float3x4 under = crowdClipJoint(clips[b], mix(r.tB0, r.tB1, s), j, frames);
            for (int k = 0; k < 3; ++k) m[k] = mix(under[k], m[k], w);
        }
        rows[at + j] = transpose(float4x4(m[0], m[1], m[2], float4(0.0, 0.0, 0.0, 1.0)));
    }
}

// The far travellers' indices come first, then the near walkers'.
kernel void crowdPlace(
    constant CrowdUniforms& c [[buffer(0)]],
    device const packed_float3* links [[buffer(1)]],     // two a link: its ends
    device const uint2* routes [[buffer(2)]],            // a link, and how far along the route it starts (a float's bits)
    device const CrowdAgent* agents [[buffer(3)]],
    device const CrowdKind* kinds [[buffer(4)]],
    device CrowdDrawArguments* draws [[buffer(5)]],
    device float4x4* rows [[buffer(6)]],                 // CrowdUniforms says what stands where
    device const CrowdPosed* walkers [[buffer(7)]],
    device const float4* frames [[buffer(8)]],           // CROWD_JOINTS joints a frame, three rows a joint
    device const CrowdClip* clips [[buffer(9)]],
    uint i [[thread_position_in_grid]]
) {
    if (i < c.agents) {
        const CrowdAgent a = agents[i];
        if ((a.live & 1u) == 0u || a.routeLen == 0u) return;
        const uint2 last = routes[a.routeOff + a.routeLen - 1u];
        const float total = as_type<float>(last.y) + distance(float3(links[last.x * 2u]).xz, float3(links[last.x * 2u + 1u]).xz);
        const float along = a.dist0 + a.speed * max(c.eye.w - a.t0, 0.0);
        if (along >= total) return;   // there: indoors, or parked
        const CrowdKind k = kinds[a.kind];
        float2 dir, dirBefore;
        float3 p = crowdPlaceAt(a, along, routes, links, dir);
        p.y += k.yOffset;
        if (!crowdSeen(p, k, c)) return;
        float3 before = crowdPlaceAt(a, a.dist0 + a.speed * max(c.clockBefore - a.t0, 0.0), routes, links, dirBefore);
        before.y += k.yOffset;
        const uint row = k.base + atomic_fetch_add_explicit(&draws[a.kind].instanceCount, 1u, memory_order_relaxed);
        rows[row] = crowdRow(float3(dir.y, 0.0, -dir.x), float3(dir.x, 0.0, dir.y), c.scale, p, float((a.live >> 8u) & 255u) / 255.0);
        rows[c.runRows + row] = crowdRow(float3(dirBefore.y, 0.0, -dirBefore.x), float3(dirBefore.x, 0.0, dirBefore.y), c.scale, before, 0.0);
        return;
    }
    if (i - c.agents >= c.walkers) return;
    const CrowdPosed r = walkers[i - c.agents];
    const bool step = (r.flags & 1u) != 0u;
    const float t = clamp(step ? c.step : c.tick, 0.0, 1.0);
    const float tBefore = clamp(step ? c.stepBefore : c.tickBefore, -1.0, 1.0);   // (before this slide began: carried back along it)
    const float3 from = r.from, to = r.to, p = mix(from, to, t);
    const CrowdKind k = kinds[r.kind];
    if (!crowdSeen(p, k, c)) return;
    float turn = r.yawTo - r.yawFrom;
    turn -= 2.0 * M_PI_F * round(turn / (2.0 * M_PI_F));   // (the short way round)
    const float yaw = r.yawFrom + turn * t, yawBefore = r.yawFrom + turn * tBefore;
    const uint row = k.base + atomic_fetch_add_explicit(&draws[r.kind].instanceCount, 1u, memory_order_relaxed);
    rows[row] = crowdRow(float3(cos(yaw), 0.0, -sin(yaw)), float3(sin(yaw), 0.0, cos(yaw)), r.scale, p, r.wet);
    rows[c.runRows + row] = crowdRow(float3(cos(yawBefore), 0.0, -sin(yawBefore)), float3(sin(yawBefore), 0.0, cos(yawBefore)),
                                     r.scale, mix(from, to, tBefore), 0.0);
    if ((r.clips & 0xFFFFu) == CROWD_NO_CLIP || row < c.skinStart || row >= c.runRows) return;
    const uint skinned = c.runRows - c.skinStart, slot = row - c.skinStart;
    crowdWritePose(r, t, 2u * c.runRows + slot * CROWD_JOINTS, rows, clips, frames);
    crowdWritePose(r, tBefore, 2u * c.runRows + (skinned + slot) * CROWD_JOINTS, rows, clips, frames);
}

// --- Drawing them (vertexCrowd, prepassVertexCrowd and vertexShadowCrowd, each beside its instanced twin) ---

float4x4 crowdModel(device const float4x4* rows, uint row) {
    float4x4 m = rows[row];
    m[2][3] = 0.0;   // (how wet it is: data, not part of the matrix)
    return m;
}

// The body's matrix at a vertex, from its four joints and weights as packSkinInfluences left them in the texcoord
float4x4 crowdSkin(device const float4x4* rows, uint at, float2 packedSkin) {
    const uint j = uint(packedSkin.x + 0.5), w = uint(packedSkin.y + 0.5);
    const float w0 = float(w & 255u) / 255.0, w1 = float((w >> 8u) & 255u) / 255.0, w2 = float((w >> 16u) & 255u) / 255.0;
    const float w3 = max(1.0 - w0 - w1 - w2, 0.0);
    return rows[at + (j & 31u)] * w0 + rows[at + ((j >> 5u) & 31u)] * w1 + rows[at + ((j >> 10u) & 31u)] * w2 +
           rows[at + ((j >> 15u) & 31u)] * w3;
}
// ...and where that body's pose stands, this frame's or last frame's
uint crowdPoseOf(constant CrowdBody& body, uint row, bool lastFrame) {
    const uint skinned = body.runRows - body.skinStart;
    return 2u * body.runRows + (row - body.skinStart + (lastFrame ? skinned : 0u)) * CROWD_JOINTS;
}

// A vertex of a crowd body as it is posed now. (A skinned one's texcoord is its joints, not a place on a map.)
Vertex crowdVertex(Vertex v, constant CrowdBody& body, device const float4x4* rows, uint row) {
    if (body.skinned == 0u) return v;
    const float4x4 s = crowdSkin(rows, crowdPoseOf(body, row, false), v.texcoord);
    v.position = (s * float4(float3(v.position), 1.0)).xyz;
    v.normal = normalize((s * float4(float3(v.normal), 0.0)).xyz);
    v.tangent = normalize((s * float4(float3(v.tangent), 0.0)).xyz);
    v.texcoord = float2(0.0);
    return v;
}

// ...and the instance it is drawn as: its kind's material at its own row
GPUInstanceData crowdInstance(constant GPUInstanceData& kind, device const float4x4* rows, uint row) {
    GPUInstanceData inst = kind;
    inst.model = crowdModel(rows, row);
    inst.normalMatrix = inst.model;   // (turned and scaled evenly, and the normal is made unit after)
    inst.rowData[2] = rows[row][2][3];
    return inst;
}
