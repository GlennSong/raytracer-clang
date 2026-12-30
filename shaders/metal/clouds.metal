};   // CloudMarch, opened in clouds_open.metal: Vulkan's march (clouds_march.glsl) is its functions

// THE VOLUMETRIC CLOUDS' three passes (metal_renderer.mm, "Volumetric clouds"). Follows shaders/vulkan/clouds.frag,
// clouds_resolve.frag and clouds_composite.frag at cc84070.
//   1. fragmentClouds marches a ray a pixel (or a share of them, by turns: ADR-0816) at HALF resolution into a premultiplied overlay -- rgb the light the clouds
//      add, a the share of what is behind them that comes through -- reading only the scene's depth (reverse-Z: 0 is
//      the open sky), and writes how far off each pixel's cloud is.
//   2. fragmentCloudsResolve blends that with last frame's, so the march's grain averages away.
//   3. fragmentCloudComposite brings the result up to full size over the lit scene, before the post passes read it.
// CloudUniforms: shader_types.h, filled by src/renderer/cloud_march_params.h, as Vulkan's is.

struct CloudsOut {
    float4 position [[position]];
    float2 uv;
};

vertex CloudsOut vertexClouds(uint vid [[vertex_id]]) {
    CloudsOut out;
    float2 uv = float2((vid << 1) & 2, vid & 2);
    out.position = float4(uv * 2.0 - 1.0, 0.0, 1.0);
    // Flip Y to Metal's texture origin (top-left), exactly like vertexAtmosphere
    // — cloudNdc and the depth read both assume this y-down uv. Without the
    // flip the ray's Y is inverted and the cloud deck mirrors vertically as the
    // camera pitches.
    out.uv = float2(uv.x, 1.0 - uv.y);
    return out;
}

// A place on the screen (y down) in Metal's clip space (y up), and back
static float2 cloudNdc(float2 uv) { return float2(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0); }
static float2 cloudUv(float2 ndc) { return float2(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5); }

// From the camera to the point at `depth` on this pixel's ray
static float3 cloudOffset(constant CloudUniforms& u, float2 ndc, float depth) {
    const float4 p = u.invViewProjection * float4(ndc, depth, 1.0);
    return p.xyz / p.w;
}
// The ray itself, from a point some 100 m out rather than the near plane: there it would be a 10 cm vector, too short to
// keep its direction in a float (ADR-0332)
static float3 cloudRay(constant CloudUniforms& u, float2 ndc) { return normalize(cloudOffset(u, ndc, 0.002)); }

static float cloudSceneDepth(depth2d<float> sceneDepth, float2 uv) {
    const uint2 size = uint2(sceneDepth.get_width(), sceneDepth.get_height());
    return sceneDepth.read(min(uint2(uv * float2(size)), size - 1));
}

struct CloudsMarched {
    float4 overlay [[color(0)]];
    float  depth   [[color(1)]];   // metres to this pixel's cloud, -1 where there is none (ADR-0334)
};

// The pixel of the clouds' picture that texel `m` of this frame's march is for
static uint2 cloudDue(constant CloudTurnUniforms& turn, uint2 m) {
    const uint other = turn.block.x > turn.block.y ? m.y : 0;   // (2 x 1: a chequerboard)
    return min(m * turn.block + uint2((turn.pixel.x + other) % turn.block.x, turn.pixel.y), turn.size - 1);
}

fragment CloudsMarched fragmentClouds(CloudsOut in [[stage_in]],
                                      depth2d<float> sceneDepth [[texture(0)]],
                                      texture3d<float> baseNoise [[texture(1)]],
                                      texture3d<float> detailNoise [[texture(2)]],
                                      texture2d<float> weatherMap [[texture(3)]],
                                      texture2d<float> highClouds [[texture(4)]],
                                      depth2d_array<float> sunMaps [[texture(5)]],
                                      texture2d<float> dome [[texture(6)]],
                                      texture2d<float> domeDepth [[texture(7)]],
                                      constant CloudUniforms& u [[buffer(0)]],
                                      constant CloudTurnUniforms& turn [[buffer(1)]]) {
    const float2 at = float2(cloudDue(turn, uint2(in.position.xy))) + 0.5, uv = at / float2(turn.size);
    const float2 ndc = cloudNdc(uv);
    const float depth = cloudSceneDepth(sceneDepth, uv);
    const bool openSky = depth <= 0.0;
    CloudMarch march{u, sampler3D{baseNoise}, sampler3D{detailNoise}, TilingPicture{highClouds}, TilingPicture{weatherMap}, sunMaps};
    if (u.detail.y > 0.5 && openSky) {   // the far clouds from the dome (ADR-0815), kept there without the exposure
        constexpr sampler round(filter::linear, s_address::repeat, t_address::clamp_to_edge);
        const float3 dir = cloudRay(u, ndc);
        const float2 on = march.clDomeUv(dir);
        float4 far = dome.sample(round, on, level(0.0));
        far.rgb *= u.cameraPosition.w;
        if (u.detail.y > 1.5) far.rgb *= float3(1.0, 0.25, 0.2);   // (RT_CLOUD_DOME=show: what is the dome's, in red)
        const auto near = march.clMarchDomed(at, u.cameraPosition.xyz, dir, far, domeDepth.sample(round, on, level(0.0)).r);
        const auto all = march.clWithAir(near, at, u.cameraPosition.xyz, dir, true, u.march.w);
        return {all.overlay, all.depth};
    }
    const auto s = march.clSkyAndAir(at, u.cameraPosition.xyz, cloudRay(u, ndc), openSky,
                                 openSky ? u.march.w : length(cloudOffset(u, ndc, depth)));
    return {s.overlay, s.depth};
}

// THE CLOUD DOME (ADR-0815): the clouds past kDomeFrom, marched from where the camera is into a picture of the whole sky
// round it. One texel of every block a frame: what is on the screen is never more than block.x * block.y frames old, the
// rest four times that.
kernel void cloudDome(texture2d<float, access::read_write> dome [[texture(0)]],
                      texture3d<float> baseNoise [[texture(1)]],
                      texture3d<float> detailNoise [[texture(2)]],
                      texture2d<float> weatherMap [[texture(3)]],
                      texture2d<float> highClouds [[texture(4)]],
                      depth2d_array<float> sunMaps [[texture(5)]],
                      texture2d<float, access::write> domeDepth [[texture(6)]],
                      constant CloudUniforms& u [[buffer(0)]],
                      constant CloudDomeUniforms& d [[buffer(1)]],
                      uint2 gid [[thread_position_in_grid]]) {
    const uint2 size = uint2(dome.get_width(), dome.get_height()), at = gid * d.block + d.texel;
    if (any(at >= size)) return;
    CloudMarch march{u, sampler3D{baseNoise}, sampler3D{detailNoise}, TilingPicture{highClouds}, TilingPicture{weatherMap}, sunMaps};
    const float3 dir = march.clDomeDir((float2(at) + 0.5) / float2(size));
    if (d.viewOnly != 0) {   // (what is on the screen, and a little round it)
        const float4 clip = u.prevViewProjection * float4(dir, 0.0);
        if (clip.w <= 0.0 || any(abs(clip.xy) > clip.w * 1.25)) return;
    }
    const auto far = march.clMarchPart(float2(at), u.cameraPosition.xyz, dir, u.march.w, 2);
    float4 s = far.overlay;
    domeDepth.write(float4(far.depth > 0.0 ? far.depth : u.march.w), at);
    s.rgb /= max(u.cameraPosition.w, 1e-9);
    dome.write(d.keep > 0.0 ? mix(s, dome.read(at), d.keep) : s, at);
}

// THE CLOUDS' HISTORY (#187): this frame's march blended with last frame's result, read where that cloud was on screen
// then. Without it the grain of the march's start offsets shimmers as the camera moves. A pixel whose turn it is not
// (ADR-0816) is last frame's, or with none to be had, what the marched ones round it make of it.
// Each pixel's `rays` are counted: sky that has just come into view would keep its first ray's grain for as long as an old
// pixel keeps its history, so a young one goes by the few it has had, softened by the pixels round it.
// `t` at `uv`, by a Catmull-Rom curve through 4 x 4 texels in five reads. The clouds drift, so the history is read between
// its texels every frame, and a straight blend blurs it a little each time: over the frames a pixel is carried, a lot.
static float4 cloudsSharp(texture2d<float> t, sampler smooth, float2 uv) {
    const float2 size = float2(t.get_width(), t.get_height()), at = uv * size, mid = floor(at - 0.5) + 0.5, f = at - mid;
    const float2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f)), w1 = 1.0 + f * f * (-2.5 + 1.5 * f);
    const float2 w2 = f * (0.5 + f * (2.0 - 1.5 * f)), w3 = f * f * (-0.5 + 0.5 * f), w12 = w1 + w2;
    const float2 a = (mid - 1.0) / size, b = (mid + w2 / w12) / size, c = (mid + 2.0) / size;
    float4 sum = t.sample(smooth, b) * (w12.x * w12.y);   // (the four corners are left out: they weigh next to nothing)
    sum += t.sample(smooth, float2(a.x, b.y)) * (w0.x * w12.y) + t.sample(smooth, float2(c.x, b.y)) * (w3.x * w12.y);
    sum += t.sample(smooth, float2(b.x, a.y)) * (w12.x * w0.y) + t.sample(smooth, float2(b.x, c.y)) * (w12.x * w3.y);
    return sum / (w12.x * w12.y + (w0.x + w3.x) * w12.y + w12.x * (w0.y + w3.y));
}

constant float kMostRays = 64.0;   // (counted no further: by then a pixel keeps its history's full share)
struct CloudsResolved {
    float4 overlay [[color(0)]];
    float  rays    [[color(1)]];
};
fragment CloudsResolved fragmentCloudsResolve(CloudsOut in [[stage_in]],
                                      texture2d<float> current [[texture(0)]],
                                      texture2d<float> history [[texture(1)]],
                                      depth2d<float> sceneDepth [[texture(2)]],
                                      texture2d<float> cloudDepth [[texture(3)]],
                                      texture2d<float> raysBefore [[texture(4)]],
                                      constant CloudUniforms& u [[buffer(0)]],
                                      constant CloudTurnUniforms& turn [[buffer(1)]]) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const uint2 here = uint2(in.position.xy), mine = here / turn.block;
    const int2 last = int2((turn.size + turn.block - 1) / turn.block) - 1;
    const bool some = any(turn.block > 1), marched = all(cloudDue(turn, mine) == here);
    float4 cur = current.read(mine);
    if (u.frame.y <= 0.0 && turn.young <= 0.0) return {cur, 1.0};   // (no history kept: every pixel is marched)

    // the range of the 3 x 3 marched pixels round this one, which the history is held to: no ghost where a cloud's edge or
    // a hill's outline has moved. And what they make of a pixel not marched: the near ones, of what stands as far off
    const float2 ndc = cloudNdc(in.uv);
    const float depth = cloudSceneDepth(sceneDepth, in.uv);
    float cloud = cloudDepth.read(mine).r;
    float4 lo = cur, hi = cur, sum = float4(0.0), fill = float4(0.0);
    float fillW = 0.0, cloudSum = 0.0, cloudW = 0.0;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x) {
            const uint2 m = uint2(clamp(int2(mine) + int2(x, y), int2(0), last));
            const float4 s = current.read(m);
            lo = min(lo, s);
            hi = max(hi, s);
            sum += s;
            const float2 at = float2(cloudDue(turn, m)) + 0.5, off = at - in.position.xy;
            const float there = cloudSceneDepth(sceneDepth, at / float2(turn.size));
            // (reverse-Z: the depths' ratio is the distances', and 0 is the open sky)
            const float rel = max(depth, there) > 0.0 ? min(depth, there) / max(depth, there) - 1.0 : 0.0;
            const float alike = exp(-50.0 * rel * rel) + 1e-6, w = exp(-0.5 * dot(off, off)) * alike;   // (off: in the clouds' pixels)
            fill += s * w;
            fillW += w;
            const float c = cloudDepth.read(m).r;
            if (c > 0.0) { cloudSum += c * w; cloudW += w; }
        }
    const float4 soft = fill / fillW;
    if (!marched) {
        cur = soft;
        cloud = cloudW > 0.25 * fillW ? cloudSum / cloudW : -1.0;
    }
    const CloudsResolved fresh = {soft, marched ? 1.0 : 0.0};
    if (u.frame.y <= 0.0) return fresh;
    // In low light the camera brightens the grain several stops, so there the pixel goes most of the way to those nine
    // pixels' mean first (ADR-0379). By the exposure already in the picture: none of it by day, all of it at night.
    const float lowLight = smoothstep(1.0, 5.0, log2(max(u.cameraPosition.w, 1e-6)));
    cur = mix(cur, sum / 9.0, 0.7 * lowLight);

    // Where this pixel's cloud was: the point on its ray at that cloud's distance, or with none, where the ray meets the
    // deck's middle height -- or the scene, where that is nearer -- through last frame's camera (ADR-0334), and where the
    // wind has brought it from
    const float3 dir = cloudRay(u, ndc);
    float t = u.march.w;
    if (abs(dir.y) > 1e-4) {
        const float middle = (0.5 * (u.layer.x + u.layer.y) - u.cameraPosition.y) / dir.y;
        if (middle > 0.0) t = min(t, middle);
    }
    float3 blown = float3(0.0);
    if (cloud > 0.0 && u.detail.z > 0.5) {   // (u.detail.z 0: RT_CLOUD_DEPTH=0, the comparison)
        t = cloud;
        blown = float3(turn.blown.x, 0.0, turn.blown.y);
    }
    if (depth > 0.0) t = min(t, length(cloudOffset(u, ndc, depth)));

    const float4 then = u.prevViewProjection * float4(dir * t + blown, 1.0);
    const float2 uv = cloudUv(then.xy / then.w);
    if (then.w <= 0.0 || any(uv < float2(0.0)) || any(uv > float2(1.0))) return fresh;   // off last frame's screen
    if (some) {   // (fewer pixels to know the range by, and further apart: a little wider)
        const float4 wider = 0.25 * (hi - lo);
        lo = max(lo - wider, 0.0);
        hi += wider;
    }
    const float4 before = clamp(cloudsSharp(history, smooth, uv), lo, hi);
    const float rays = raysBefore.sample(smooth, uv).r, grown = saturate(rays / max(turn.young, 1e-3));
    if (!marched) return {rays < 1.0 ? mix(soft, before, 0.5) : before, rays};
    // (each ray counts for more than the one before it, so that the first, softened ones are soon forgotten)
    return {mix(mix(soft, cur, grown), before, min(turn.keep, rays / (rays + 2.0))), min(rays + 1.0, kMostRays)};
}

// Depth-guided bilateral upsample of the half-res cloud overlay at a full-res
// pixel: bilinear weights modulated by how well each half-res texel's depth
// matches this pixel (sky texels stay off building silhouettes and vice versa).
static float4 cloudOverlaySample(float2 uv, texture2d<float> cloudTex,
                                 depth2d<float> depthTex, constant CameraUniforms& camera) {
    float2 cSize = float2(cloudTex.get_width(), cloudTex.get_height());
    float d0 = cloudSceneDepth(depthTex, uv);

    float2 pos = uv * cSize - 0.5;
    float2 f = fract(pos);
    int2 base = int2(floor(pos));
    float4 acc = float4(0.0);
    float wSum = 0.0;
    // A 4x4 tent over the half-res texels (mirrors clouds_composite.frag):
    // every full-res pixel sees all four phases of the march's 2x2 dither
    // at least twice, so the stipple the 2x2 blend left behind averages out;
    // the weight still varies per pixel, so no screen-locked grid forms.
    // The depth term stays: it stops the deck bleeding across a silhouette.
    for (int j = -1; j <= 2; j++) {
        for (int i = -1; i <= 2; i++) {
            int2 c = clamp(base + int2(i, j), int2(0), int2(cSize) - 1);
            float2 cuv = (float2(c) + 0.5) / cSize;
            float dd = cloudSceneDepth(depthTex, cuv);
            float dx = abs(float(i) - f.x), dy = abs(float(j) - f.y);
            float tent = max(0.0, 2.0 - dx) * max(0.0, 2.0 - dy);
            float w = tent * bilateralDepthWeight(d0, dd, camera.nearPlane,
                                                  camera.farPlane, 0.10) + 1e-5;
            acc += cloudTex.read(uint2(c)) * w;
            wSum += w;
        }
    }
    return acc / wSum;
}

// Full-res composite of the half-res cloud overlay onto the HDR scene target.
// Blend state: RGB = One + SourceAlpha (dest * transmittance + scattered),
// alpha untouched.
fragment float4 fragmentCloudComposite(CloudsOut in [[stage_in]],
                                       texture2d<float> cloudTex [[texture(0)]],
                                       depth2d<float> depthTex [[texture(1)]],
                                       constant CameraUniforms& camera [[buffer(1)]]) {
    return cloudOverlaySample(in.uv, cloudTex, depthTex, camera);
}
