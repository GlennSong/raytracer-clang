};   // CloudMarch, opened in clouds_open.metal: Vulkan's march (clouds_march.glsl) is its functions

// THE VOLUMETRIC CLOUDS' three passes (metal_renderer.mm, "Volumetric clouds"). Follows shaders/vulkan/clouds.frag,
// clouds_resolve.frag and clouds_composite.frag at cc84070.
//   1. fragmentClouds marches a ray a pixel at HALF resolution into a premultiplied overlay -- rgb the light the clouds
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

fragment CloudsMarched fragmentClouds(CloudsOut in [[stage_in]],
                                      depth2d<float> sceneDepth [[texture(0)]],
                                      texture3d<float> baseNoise [[texture(1)]],
                                      texture3d<float> detailNoise [[texture(2)]],
                                      texture2d<float> weatherMap [[texture(3)]],
                                      texture2d<float> highClouds [[texture(4)]],
                                      depth2d_array<float> sunMaps [[texture(5)]],
                                      texture2d<float> dome [[texture(6)]],
                                      texture2d<float> domeDepth [[texture(7)]],
                                      constant CloudUniforms& u [[buffer(0)]]) {
    const float2 ndc = cloudNdc(in.uv);
    const float depth = cloudSceneDepth(sceneDepth, in.uv);
    const bool openSky = depth <= 0.0;
    CloudMarch march{u, sampler3D{baseNoise}, sampler3D{detailNoise}, TilingPicture{highClouds}, TilingPicture{weatherMap}, sunMaps};
    if (u.detail.y > 0.5 && openSky) {   // the far clouds from the dome (ADR-0815), kept there without the exposure
        constexpr sampler round(filter::linear, s_address::repeat, t_address::clamp_to_edge);
        const float3 dir = cloudRay(u, ndc);
        const float2 on = march.clDomeUv(dir);
        float4 far = dome.sample(round, on, level(0.0));
        far.rgb *= u.cameraPosition.w;
        if (u.detail.y > 1.5) far.rgb *= float3(1.0, 0.25, 0.2);   // (RT_CLOUD_DOME=show: what is the dome's, in red)
        const float2 at = in.position.xy;
        const auto near = march.clMarchDomed(at, u.cameraPosition.xyz, dir, far, domeDepth.sample(round, on, level(0.0)).r);
        const auto all = march.clWithAir(near, at, u.cameraPosition.xyz, dir, true, u.march.w);
        return {all.overlay, all.depth};
    }
    const auto s = march.clSkyAndAir(in.position.xy, u.cameraPosition.xyz, cloudRay(u, ndc), openSky,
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
// then. Without it the grain of the march's start offsets shimmers as the camera moves.
fragment float4 fragmentCloudsResolve(CloudsOut in [[stage_in]],
                                      texture2d<float> current [[texture(0)]],
                                      texture2d<float> history [[texture(1)]],
                                      depth2d<float> sceneDepth [[texture(2)]],
                                      texture2d<float> cloudDepth [[texture(3)]],
                                      constant CloudUniforms& u [[buffer(0)]]) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const int2 here = int2(in.position.xy);
    const int2 last = int2(current.get_width(), current.get_height()) - 1;
    float4 cur = current.read(uint2(here));
    if (u.frame.y <= 0.0) return cur;

    // the range of the 3 x 3 pixels round this one, which the history is held to: no ghost where a cloud's edge or a
    // hill's outline has moved
    float4 lo = cur, hi = cur, sum = float4(0.0);
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x) {
            const float4 s = current.read(uint2(clamp(here + int2(x, y), int2(0), last)));
            lo = min(lo, s);
            hi = max(hi, s);
            sum += s;
        }
    // In low light the camera brightens the grain several stops, so there the pixel goes most of the way to those nine
    // pixels' mean first (ADR-0379). By the exposure already in the picture: none of it by day, all of it at night.
    const float lowLight = smoothstep(1.0, 5.0, log2(max(u.cameraPosition.w, 1e-6)));
    cur = mix(cur, sum / 9.0, 0.7 * lowLight);

    // Where this pixel's cloud was: the point on its ray at that cloud's distance, or with none, where the ray meets the
    // deck's middle height -- or the scene, where that is nearer -- through last frame's camera (ADR-0334)
    const float2 ndc = cloudNdc(in.uv);
    const float3 dir = cloudRay(u, ndc);
    float t = u.march.w;
    if (abs(dir.y) > 1e-4) {
        const float middle = (0.5 * (u.layer.x + u.layer.y) - u.cameraPosition.y) / dir.y;
        if (middle > 0.0) t = min(t, middle);
    }
    const float cloud = cloudDepth.read(uint2(here)).r;
    if (cloud > 0.0 && u.detail.z > 0.5) t = cloud;   // (u.detail.z 0: RT_CLOUD_DEPTH=0, the comparison)
    const float depth = cloudSceneDepth(sceneDepth, in.uv);
    if (depth > 0.0) t = min(t, length(cloudOffset(u, ndc, depth)));

    const float4 then = u.prevViewProjection * float4(dir * t, 1.0);
    const float2 uv = cloudUv(then.xy / then.w);
    if (then.w <= 0.0 || any(uv < float2(0.0)) || any(uv > float2(1.0))) return cur;   // off last frame's screen
    return mix(cur, clamp(history.sample(smooth, uv), lo, hi), u.frame.y);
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
