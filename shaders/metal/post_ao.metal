// AMBIENT OCCLUSION, GROUND-TRUTH STYLE (GTAO: Jimenez, Wu, Pesce, Jarabo, "Practical Realtime Strategies for Accurate
// Indirect Occlusion", 2016; ADR-0651): how much of the sky a point can see past what stands round it, worked out from the
// depth prepass BEFORE the lit pass, which takes it from the light from all round alone (sceneOcclusion,
// lighting_surface.metal). Half size. Every picture here holds two things: r that share, 1 open sky, g how far away the
// surface it was found for is (m; 0 the sky), by which the blur and the lit pass know one surface from another.
// Follows shaders/vulkan/gtao.frag and gtao_blur.frag at 381e36df.
//
// For a few directions round the pixel (the slices), each a plane through the eye's ray: walk the depth picture out on
// both sides, keep the highest thing seen on each (the horizon), then work out how much of the half-circle between the
// two the surface faces, weighted as a matte surface takes light. The slices' average is the answer.
//
// A surface whose material has a BAKED OCCLUSION MAP has its own crevices dark already, so nothing of the same thing
// darkens it again here; another thing still does (a crate's contact on a baked floor).

// The full-size texel under one of these half-size ones
static uint2 aoCoordToGBuffer(uint2 aoCoord, float2 aoSize, uint2 gbSize) {
    return min(uint2((float2(aoCoord) + 0.5) / aoSize * float2(gbSize)), gbSize - uint2(1));
}

kernel void gtaoCompute(
    texture2d<float, access::read> depthTex [[texture(0)]],
    texture2d<float, access::write> aoResult [[texture(1)]],
    texture2d<float, access::read> surfaceTex [[texture(2)]],   // the prepass's (gbuffer.metal prepassEncode)
    constant CameraUniforms& camera [[buffer(0)]],
    constant SSAOUniforms& params [[buffer(1)]],
    uint2 gid [[thread_position_in_grid]]
) {
    const uint2 size = uint2(aoResult.get_width(), aoResult.get_height());
    if (any(gid >= size)) return;
    const int2 full = int2(depthTex.get_width(), depthTex.get_height());
    const int2 centre = int2(aoCoordToGBuffer(gid, float2(size), uint2(full)));
    const float depth = depthTex.read(uint2(centre)).x;
    if (depth <= 0.0) {   // the sky (reverse-Z)
        aoResult.write(float4(1.0, 0.0, 0.0, 0.0), gid);
        return;
    }
    const auto viewPosAt = [&](int2 texel, float d) {
        return ssrViewPos(d, (float2(texel) + 0.5) / float2(full), camera.invProjection);
    };
    const float3 P = viewPosAt(centre, depth);
    const float viewDepth = -P.z;
    // the radius in these texels: how many a metre takes at 1 m, over the distance
    const float radius = params.radius;
    const float radiusPx = radius * camera.projection[1][1] * float(size.y) * 0.5 / viewDepth;
    const float farFade = smoothstep(params.fadeNear, params.fadeFar, viewDepth);
    if (radiusPx < 1.0 || farFade >= 1.0) {   // under a texel, or past the fade: nothing to find
        aoResult.write(float4(1.0, viewDepth, 0.0, 0.0), gid);
        return;
    }
    const float4 surface = surfaceTex.read(uint2(centre));
    const float3 N = normalize((camera.view * float4(gbufNormal(surface), 0.0)).xyz);
    const bool baked = prepassBaked(surface);
    const float self = prepassObject(surface);
    const float3 V = normalize(-P);

    const int slices = max(params.directions, 1), steps = max(params.steps, 1);
    const float falloffRange = 0.615 * radius;
    const float falloffMul = -1.0 / falloffRange;
    const float falloffAdd = (radius - falloffRange) / falloffRange + 1.0;
    // the pattern's turn: per pixel, and moved on every frame, for aoTemporal to average (gradientNoise: lamp_shadow.metal)
    const float2 pixel = float2(gid) + 0.5;
    const float2 frameShift = float2(5.588238 * params.frameTurn);
    const float noiseSlice = gradientNoise(pixel + frameShift);
    // (the steps' from the transposed pixel: a shift of the same one would turn both together)
    const float noiseStep = gradientNoise(pixel.yx + frameShift);
    const float reachPx = min(radiusPx, 256.0);
    const float minS = 1.3 / reachPx;   // (nearer than that reads the centre's own texel)

    float visibility = 0.0;
    for (int i = 0; i < slices; ++i) {
        const float phi = (float(i) + noiseSlice) * M_PI_F / float(slices);
        const float2 dirPx = float2(cos(phi), -sin(phi));       // on the screen (y down) ...
        const float3 dir = float3(dirPx.x, -dirPx.y, 0.0);      // ... and in view space (y up)
        const float3 orthoDir = dir - dot(dir, V) * V;
        const float3 axis = normalize(cross(orthoDir, V));
        const float3 projN = N - axis * dot(N, axis);
        const float projLen = length(projN);
        if (projLen < 1e-4) continue;
        const float cosN = saturate(dot(projN, V) / projLen);
        const float n = sign(dot(orthoDir, projN)) * acos(cosN);
        const float low0 = cos(n + M_PI_2_F), low1 = cos(n - M_PI_2_F);
        float hc0 = low0, hc1 = low1;
        for (int j = 0; j < steps; ++j) {
            float s = (float(j) + noiseStep) / float(steps);
            s = s * s + minS;   // (denser near the centre, where what hides most is)
            const float2 off = dirPx * (s * reachPx) * 2.0;   // in full-size texels
            for (int side = 0; side < 2; ++side) {
                const int2 t = centre + int2(rint(side == 0 ? off : -off));
                if (any(t < 0) || any(t >= full)) continue;
                const float sd = depthTex.read(uint2(t)).x;
                if (sd <= 0.0) continue;
                if (baked && abs(prepassObject(surfaceTex.read(uint2(t))) - self) < 0.5 / 255.0) continue;
                const float3 d = viewPosAt(t, sd) - P;
                const float dist = length(d);
                if (dist < 1e-6) continue;
                const float w = saturate(dist * falloffMul + falloffAdd);
                if (side == 0) hc0 = max(hc0, mix(low0, dot(d / dist, V), w));
                else hc1 = max(hc1, mix(low1, dot(d / dist, V), w));
            }
        }
        // the two horizons as angles from the eye's ray, each kept within the half-circle the surface faces
        const float h0 = n + clamp(-acos(clamp(hc1, -1.0, 1.0)) - n, -M_PI_2_F, M_PI_2_F);
        const float h1 = n + clamp(acos(clamp(hc0, -1.0, 1.0)) - n, -M_PI_2_F, M_PI_2_F);
        const float sinN = sin(n);
        visibility += projLen * 0.25 * ((cosN + 2.0 * h0 * sinN - cos(2.0 * h0 - n)) +
                                        (cosN + 2.0 * h1 * sinN - cos(2.0 * h1 - n)));
    }
    visibility = saturate(visibility / float(slices));
    // (gone by distance, ADR-0128: contact shadow means nothing past a few hundred metres)
    aoResult.write(float4(mix(mix(1.0, visibility, params.intensity), 1.0, farFade), viewDepth, 0.0, 0.0), gid);
}

// Its blur, run across and then down: each neighbour counts by how near its depth is to the centre's, so a wall's
// occlusion never spreads onto the street in front of it.
kernel void aoBlur(
    texture2d<float, access::read> input [[texture(0)]],
    texture2d<float, access::write> output [[texture(1)]],
    constant int2& along [[buffer(1)]],
    uint2 gid [[thread_position_in_grid]]
) {
    const int2 size = int2(output.get_width(), output.get_height());
    if (any(int2(gid) >= size)) return;
    const float2 c = input.read(gid).rg;
    if (c.y <= 0.0) {   // the sky
        output.write(float4(c, 0.0, 0.0), gid);
        return;
    }
    float sum = c.x, wsum = 1.0;
    for (int i = -4; i <= 4; ++i) {
        if (i == 0) continue;
        const float2 s = input.read(uint2(clamp(int2(gid) + along * i, int2(0), size - 1))).rg;
        const float near = s.y > 0.0 ? max(0.0, 1.0 - abs(s.y - c.y) / (0.03 * c.y)) : 0.0;   // (3% of the distance)
        const float w = exp(-float(i * i) / 8.0) * near;
        sum += s.x * w;
        wsum += w;
    }
    output.write(float4(sum / wsum, c.y, 0.0, 0.0), gid);
}

// Temporal AO resolve: blends the (blurred) current-frame AO with last frame's
// AO reprojected to this pixel. Foliage is sub-pixel, so with no AA each pixel
// flips between leaf and background as the camera moves, swinging AO 0.5<->1.0
// frame to frame; both values are individually valid, so only accumulating over
// time stabilizes it. Ghosting/disocclusion are bounded by clamping the history
// sample to the 3x3 neighborhood of the current AO (TAA-style neighborhood clamp)
// and by rejecting history that reprojects off-screen.
kernel void aoTemporal(
    texture2d<float, access::read>   currentAO  [[texture(0)]],
    texture2d<float, access::read>   depthTex   [[texture(1)]],
    texture2d<float, access::sample> historyAO  [[texture(2)]],
    texture2d<float, access::write>  resolvedAO [[texture(3)]],
    constant CameraUniforms& camera [[buffer(0)]],
    constant AOTemporalUniforms& t  [[buffer(1)]],
    uint2 gid [[thread_position_in_grid]]
) {
    uint2 size = uint2(resolvedAO.get_width(), resolvedAO.get_height());
    if (gid.x >= size.x || gid.y >= size.y) return;

    // AO is half-res; read depth at the matching full-res G-buffer texel.
    uint2 gbSize = uint2(depthTex.get_width(), depthTex.get_height());
    const float2 current = currentAO.read(gid).rg;
    float cur = current.r;
    float depth = depthTex.read(aoCoordToGBuffer(gid, float2(size), gbSize)).x;

    // No history to blend (first frame / resize), or sky: pass current through.
    if (t.alpha <= 0.0 || depth <= 0.0) {   // reverse-Z background
        resolvedAO.write(float4(current, 0.0, 0.0), gid);
        return;
    }

    // Reconstruct this pixel's world position, then project it into last frame.
    float2 uv = (float2(gid) + 0.5) / float2(size);
    float2 ndc = float2(uv.x * 2.0 - 1.0, -(uv.y * 2.0 - 1.0));
    float4 world = camera.invViewProjection * float4(ndc, depth, 1.0);
    world /= world.w;
    float4 prevClip = t.prevViewProjection * world;
    float resolved = cur;
    if (prevClip.w > 0.0) {
        // (the jitter back in: a still camera's history is then read at its own texel, whatever the frame's nudge)
        float2 prevNdc = prevClip.xy / prevClip.w + camera.jitter;
        float2 prevUV = float2(prevNdc.x * 0.5 + 0.5, 0.5 - prevNdc.y * 0.5);
        if (all(prevUV >= float2(0.0)) && all(prevUV <= float2(1.0))) {
            // Neighborhood min/max of the current AO bounds plausible values;
            // clamping the reprojected history to it suppresses ghosting and
            // disocclusion bleed without needing a history-depth buffer.
            float mn = cur, mx = cur;
            for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++) {
                    uint2 c = uint2(clamp(int2(gid) + int2(dx, dy),
                                          int2(0), int2(size) - 1));
                    float s = currentAO.read(c).r;
                    mn = min(mn, s);
                    mx = max(mx, s);
                }
            constexpr sampler hsmp(filter::linear, address::clamp_to_edge);
            float hist = clamp(historyAO.sample(hsmp, prevUV).r, mn, mx);
            resolved = mix(cur, hist, t.alpha);
        }
    }
    resolvedAO.write(float4(resolved, current.g, 0.0, 0.0), gid);
}
