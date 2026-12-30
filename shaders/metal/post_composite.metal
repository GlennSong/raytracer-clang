// --- Composite pass: tone map + gamma from HDR scene texture to LDR drawable ---

// Color grade applied in scene-linear, BEFORE the tone map (the "Look" stage, in
// Blender terms) — so it is display-agnostic and survives an SDR->HDR output swap.
// Both ops are identity at the neutral defaults (contrast=1, saturation=1).
float3 applyGrade(float3 x, float contrast, float saturation) {
    // Saturation around Rec.709 luma.
    float luma = dot(x, float3(0.2126, 0.7152, 0.0722));
    x = max(luma + saturation * (x - luma), 0.0);
    // Contrast in log2 around middle grey (0.18): a filmic S-curve that behaves
    // consistently across the whole HDR range (no crushed/blown ends).
    const float grey = 0.18;
    float3 lx = log2(max(x, 1e-5));
    lx = (lx - log2(grey)) * contrast + log2(grey);
    return exp2(lx);
}

// The display transfer function, applied EXACTLY ONCE per frame.
//
// Which of shader or hardware owns it depends on the render target, and until
// visionOS every backend assumed the same answer. macOS picks a linear-storage
// BGRA8Unorm drawable and Vulkan hunts for a UNORM swapchain, both so the
// shader could own it; CompositorServices refuses anything but an sRGB format
// ("Layer configuration not supported"), so there the hardware owns it and the
// shader must not encode. That implicit global assumption is now an explicit
// per-target flag.
//
// `linearInput` says whether the value still needs the transform at all. Scene
// colour does; most debug views are already display-referred visualisations of
// unit-range data and would be washed out by a second application.
float4 encodeForTarget(float3 c, bool targetEncodesSRGB, bool linearInput) {
    if (linearInput && !targetEncodesSRGB) c = pow(saturate(c), float3(1.0 / 2.2));
    else if (!linearInput && targetEncodesSRGB) {
        // Already display-referred, but the hardware is about to encode: undo it
        // so the net transform is identity. Debug views only — the main path
        // stays linear all the way to the single encode above.
        c = pow(saturate(c), float3(2.2));
    }
    return float4(c, 1.0);
}

// ACES filmic (Stephen Hill fit) — RGB matrices preserve saturation. Returns
// SCENE-REFERRED (linear) colour; the display encode is applied by
// encodeForTarget, not folded in here.
float3 tonemapACES(float3 x) {
    float3 ci = float3(dot(float3(0.59719, 0.35458, 0.04823), x),
                       dot(float3(0.07600, 0.90834, 0.01566), x),
                       dot(float3(0.02840, 0.13383, 0.83777), x));
    float3 cf = (ci * (ci + 0.0245786) - 0.000090537) /
                (ci * (0.983729 * ci + 0.432951) + 0.238081);
    float3 c = float3(dot(float3( 1.60475, -0.53108, -0.07367), cf),
                      dot(float3(-0.10208,  1.10813, -0.00605), cf),
                      dot(float3(-0.00327, -0.07276,  1.07602), cf));
    return saturate(c);   // linear; encodeForTarget applies the display transform
}

// AgX (minimal fit, Benjamin Wrensch / Troy Sobotka) — a modern film view
// transform: gentle highlight rolloff with far less hue skew than ACES. The
// log+sigmoid produces a ~2.2 display-encoded result. Unlike ACES the encode is
// NOT a liftable trailing pow — it is inside the polynomial fit — so linear
// output is recovered by an approximate inverse at the end of tonemapAgX. That
// round-trips cleanly against the shader's own pow(1/2.2), but against a
// hardware sRGB target it differs slightly near black, where true sRGB has a
// linear toe that pure 2.2 does not. A proper linear-output AgX fit would remove
// the approximation; see docs/TECH_DEBT.md.
float3 agxContrastApprox(float3 x) {
    float3 x2 = x * x;
    float3 x4 = x2 * x2;
    return 15.5 * x4 * x2 - 40.14 * x4 * x + 31.96 * x4
         - 6.868 * x2 * x + 0.4298 * x2 + 0.1191 * x - 0.00232;
}

float3 tonemapAgX(float3 val) {
    const float3x3 agxMat = float3x3(
        float3(0.842479062253094, 0.0423282422610123, 0.0423756549057051),
        float3(0.0784335999999992, 0.878468636469772, 0.0784336),
        float3(0.0792237451477643, 0.0791661274605434, 0.879142973793104));
    const float3x3 agxMatInv = float3x3(
        float3(1.19687900512017, -0.0528968517574562, -0.0529716355144438),
        float3(-0.0980208811401368, 1.15190312990417, -0.0980434501171241),
        float3(-0.0990297440797205, -0.0989611768448433, 1.15107367264116));
    const float minEv = -12.47393;
    const float maxEv = 4.026069;
    val = agxMat * val;
    val = clamp(log2(max(val, 1e-10)), minEv, maxEv);
    val = (val - minEv) / (maxEv - minEv);
    val = agxContrastApprox(val);   // -> AgX display-encoded [0,1]
    val = agxMatInv * saturate(val);
    // Back to linear. The encode is inside agxContrastApprox rather than a
    // trailing pow, so this inverse is approximate — see the note above.
    return pow(saturate(val), float3(2.2));
}

struct CompositeOut {
    float4 position [[position]];
    float2 uv;
};

vertex CompositeOut vertexComposite(uint vid [[vertex_id]]) {
    float2 uv = float2((vid << 1) & 2, vid & 2);
    CompositeOut out;
    out.position = float4(uv * 2.0 - 1.0, 0.0, 1.0);
    out.uv = float2(uv.x, 1.0 - uv.y);  // flip Y for Metal texture origin
    return out;
}

// XR depth carry: moves scene depth into the compositor drawable's depth
// buffer, clamping the reverse-Z far background (0.0 = infinity) to a finite
// virtual sky plane. The Vision Pro compositor reprojects each presented
// frame by its depth, tile by tile; all-infinity tiles come back as
// flickering garbage or dropped-black pixels, so the sky must present as a
// very distant surface instead. skyFloor is that plane's reverse-Z depth,
// computed per view by the renderer from the view's own projection.
struct DepthCarryOut { float depth [[depth(any)]]; };

fragment DepthCarryOut fragmentDepthCarry(
    CompositeOut in [[stage_in]],
    depth2d<float, access::read> src [[texture(0)]],
    constant float& skyFloor [[buffer(0)]]
) {
    DepthCarryOut out;
    out.depth = max(src.read(uint2(in.position.xy)), skyFloor);
    return out;
}

// --- Under the water. Follows shaders/vulkan/composite.frag (caustic, underwaterScene) at b783715f. ---

// Moving caustics: the light the rippling surface gathers into bright threads on the bed. `p` in metres, a 4 m tile.
static float caustic(float2 p, float t) {
    constexpr float turn = 6.28318;
    const float2 turned = p * (turn / 4.0);
    const float2 q = turned - turn * floor(turned / turn) - 250.0;
    float2 i = q;
    float c = 1.0;
    for (int n = 0; n < 4; ++n) {
        const float tt = t * (1.0 - 3.5 / float(n + 1));
        i = q + float2(cos(tt - i.x) + sin(tt + i.y), sin(tt - i.y) + cos(tt + i.x));
        c += 1.0 / length(float2(q.x * 0.005 / sin(i.x + tt), q.y * 0.005 / cos(i.y + tt)));
    }
    c = 1.17 - pow(c / 4.0, 1.4);
    return clamp(pow(abs(c), 8.0), 0.0, 3.0);
}

// The scene from under the water. Along each view ray, up to the bed or the surface, light is absorbed (red first, blue
// last) and replaced by what the water scatters toward the eye. A ray that reaches the surface within about 48.6 degrees
// of straight up sees the world above; past that the surface mirrors the depths.
static float3 underwaterScene(float3 hdr, float2 uv, float depth, float3 normal, constant CameraUniforms& camera,
                              constant CompositeUniforms& params, device const LightUniforms& light) {
    const float3 luma = float3(0.2126, 0.7152, 0.0722);
    const float2 ndc = float2(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0);
    const float3 cam = camera.cameraPosition;
    const float4 nearW = camera.invViewProjection * float4(ndc, 1.0, 1.0);
    const float3 dir = normalize(nearW.xyz / nearW.w - cam);
    float tScene = 1e9;
    float3 P = cam;
    if (depth > 0.0) {   // (reverse-Z: 0 is the sky)
        const float4 w = camera.invViewProjection * float4(ndc, depth, 1.0);
        P = w.xyz / w.w;
        tScene = length(P - cam);
    }
    const float surface = params.underwater.y, time = params.underwater.w;
    const float tSurface = dir.y > 1e-4 ? (surface - cam.y) / dir.y : 1e9;
    // The light that comes down into the water: measured under the physical sky, else the sky's own colours.
    const float sunUp = max(light.skySunDir.y, 0.0);
    const bool physical = light.skyModel == 2;
    float down = dot(light.skyZenith, luma) * 1.2 + dot(light.skyHorizon, luma) * 0.5 +
                 dot(light.skySunColor, luma) * sunUp * 0.08;
    if (physical) {
        down = max(dot(skyIrradianceSH(light, float3(0.0, 1.0, 0.0)), luma), 0.0);
        if (light.lightCount > 0 && light.lights[0].type == LightType_Directional)
            down += dot(light.lights[0].color, luma) * light.lights[0].intensity *
                    max(normalize(light.lights[0].direction).y, 0.0) / M_PI_F;
        down = max(down, 1e-9);
    }
    const float3 scatter = params.underwaterColor * down * exp(-max(surface - cam.y, 0.0) / 22.0) * light.preExposure * 1.6;
    const float3 through = exp(-float3(2.6, 1.0, 0.75) / params.underwater.z * min(tScene, tSurface));
    // (the water's own mesh, seen from below, is the surface and not the bed)
    if (tSurface > tScene && !(depth > 0.0 && P.y > surface - 0.25)) {
        // the bed and what stands in the water: caustics where it faces up and the sun reaches
        const float reach = exp(-max(surface - P.y, 0.0) / 7.0) * smoothstep(0.2, 0.8, normal.y) * (0.25 + sunUp);
        return hdr * (1.0 + caustic(P.xz, time * 0.8) * 1.4 * reach) * through + scatter * (1.0 - through);
    }
    const float window = smoothstep(0.62, 0.70, dir.y);   // (cos 48.6 degrees = 0.661)
    const float3 hue = mix(light.skyHorizon, light.skyZenith, smoothstep(0.66, 1.0, dir.y));
    const float3 above = (physical ? hue / max(dot(hue, luma), 1e-4) * down : hue * 1.1) * light.preExposure *
                         (0.9 + 0.2 * caustic(cam.xz + dir.xz / max(dir.y, 0.2) * (surface - cam.y), time * 0.6));
    const float edge = (dir.y - 0.661) / 0.02;
    const float3 seen = mix(scatter * 0.55, above * 1.3, window) + scatter * (exp(-edge * edge) * 0.6);
    return seen * through + scatter * (1.0 - through);
}

fragment float4 fragmentComposite(
    CompositeOut in [[stage_in]],
    texture2d<float> sceneColor [[texture(0)]],
    texture2d<float> ssrTexture [[texture(1)]],
    texture2d<float> aoTexture [[texture(2)]],
    depth2d<float> depthTex [[texture(3)]],
    texture2d<float> normalTexture [[texture(4)]],
    texture2d<float> bloomTexture [[texture(5)]],
    texture3d<float> localGrid [[texture(6)]],
    texture2d<float> shaftsTexture [[texture(7)]],
    constant CameraUniforms& camera [[buffer(0)]],
    constant CompositeUniforms& params [[buffer(1)]],
    device const LightUniforms& lightData [[buffer(4)]],
    sampler smp [[sampler(0)]]
) {
    // The scene may have been drawn smaller than this target (upscaling): its depth and normals are read where this
    // pixel lies in it. (sceneColor is already the target's size when an upscaler ran, and is stretched when none did)
    const uint2 drawn = uint2(depthTex.get_width(), depthTex.get_height());
    const uint2 at = min(uint2(in.uv * float2(drawn)), drawn - 1);
    float depth = depthTex.read(at);

    // --- Debug visualization modes ---
    if (params.debugView == 1) {
        // AO only — white = no occlusion, black = full occlusion
        float ao = aoTexture.sample(smp, in.uv).r;
        if (depth <= 0.0) ao = 1.0;   // reverse-Z background
        return encodeForTarget(float3(ao), params.targetEncodesSRGB, false);
    }
    if (params.debugView == 2) {
        // SSR only — show reflected color where SSR hit, black elsewhere
        float4 ssr = ssrTexture.sample(smp, in.uv);
        return encodeForTarget(ssr.rgb * ssr.a, params.targetEncodesSRGB, false);
    }
    if (params.debugView == 3) {
        // How near (the lit pass wrote it: white near, black as far as the shadows reach, as on Vulkan)
        return encodeForTarget(depth <= 0.0 ? float3(0.0) : sceneColor.sample(smp, in.uv).rgb, params.targetEncodesSRGB, false);
    }
    if (params.debugView == 4) {
        // The normals, in the world's directions (as Vulkan shows them)
        const float3 n = gbufNormal(normalTexture.read(at)) * 0.5 + 0.5;
        if (depth <= 0.0)
            return encodeForTarget(float3(0.5, 0.5, 1.0), params.targetEncodesSRGB, false);
        return encodeForTarget(n, params.targetEncodesSRGB, false);
    }
    if (params.debugView == 5) {
        // Shadow factor (the lit pass wrote grayscale into sceneColor) — raw, no
        // tone map. White = lit, black = shadowed. Sky shows mid-gray.
        if (depth <= 0.0)
            return encodeForTarget(float3(0.3), params.targetEncodesSRGB, false);
        return encodeForTarget(sceneColor.sample(smp, in.uv).rgb, params.targetEncodesSRGB, false);
    }
    if (params.debugView == 6) {
        // Albedo (the lit pass wrote raw material color into sceneColor) — no
        // exposure or tone map, gamma only, so material color shows directly.
        if (depth <= 0.0)
            return encodeForTarget(float3(0.0), params.targetEncodesSRGB, false);
        // Albedo is LINEAR material colour, so it is the one debug view that
        // genuinely needs the display transform.
        return encodeForTarget(sceneColor.sample(smp, in.uv).rgb, params.targetEncodesSRGB, true);
    }
    if (params.debugView == 7) {
        // Facing test: green = front-facing (G-buffer normal points toward the
        // camera), red = facing away. Every visible fragment should be green;
        // red marks a flipped normal or a shown back-face. Brightness = |N·V|.
        if (depth <= 0.0)
            return encodeForTarget(float3(0.0), params.targetEncodesSRGB, false);
        float3 n = normalize((camera.view * float4(gbufNormal(normalTexture.read(at)), 0.0)).xyz);
        float3 viewPos = ssrViewPos(depth, in.uv, camera.invProjection);
        float ndv = dot(n, normalize(-viewPos));   // V points to the camera (origin)
        return encodeForTarget(ndv >= 0.0 ? float3(0.0, ndv, 0.0) : float3(-ndv, 0.0, 0.0),
                               params.targetEncodesSRGB, false);
    }
    if (params.debugView == 8) {
        // Shadow cascades: the lit pass wrote a per-cascade tint into sceneColor
        // (red/green/blue/yellow = cascade 0..3); show it raw.
        if (depth <= 0.0)
            return encodeForTarget(float3(0.0), params.targetEncodesSRGB, false);
        return encodeForTarget(sceneColor.sample(smp, in.uv).rgb, params.targetEncodesSRGB, false);
    }

    if (params.debugView == 9)   // roughness: what the reflections go by (black a mirror)
        return encodeForTarget(depth <= 0.0 ? float3(0.0, 0.0, 0.3) : float3(gbufRoughness(normalTexture.read(at))),
                               params.targetEncodesSRGB, false);
    if (params.debugView >= 10)  // the rest are the lit pass's own, as it wrote them
        return encodeForTarget(depth <= 0.0 && params.debugView != 20 ? float3(0.0) : sceneColor.sample(smp, in.uv).rgb,
                               params.targetEncodesSRGB, false);   // (20 marks the open sky)

    // --- Normal rendering ---
    float3 hdrColor;
    if (depth <= 0.0) {   // reverse-Z background (cleared far value)
        // Sky pixel — pass the scene image through. The skybox pass already
        // drew the active environment (HDR cube or procedural + clouds) behind
        // the geometry with the real rasterization camera, so it is correct on
        // every projection the engine renders with — including the device
        // compositor's asymmetric infinite-far per-eye matrices. This branch
        // once re-derived the sky from invViewProjection instead: a June 2026
        // workaround (dfc88fc) for a then-misoriented skybox/bake path, kept
        // after the bake was fixed, and the duplicated ray math broke under XR
        // projections (NaN far-plane unproject; device-only black sky). One
        // sky, one code path — skip SSR, which is a geometry effect.
        hdrColor = sceneColor.sample(smp, in.uv).rgb;
    } else {
        float4 hdr = sceneColor.sample(smp, in.uv);

        // (No ambient occlusion here: the lit pass took it, from the light it belongs to. This once darkened the whole
        // pixel by it, the sun and the lamps included.)

        // Blend SSR reflections if enabled
        if (params.ssrEnabled != 0) {
            float4 ssr = ssrTexture.sample(smp, in.uv);
            hdr.rgb = mix(hdr.rgb, ssr.rgb, ssr.a * params.ssrBlendStrength);
        }

        hdrColor = hdr.rgb;
    }
    // LOCAL EXPOSURE (ADR-0812): by the scene as the grid counted it, before the water and the lens have their part
    const float local = params.localExposure.w > 0.5 ? localExposureGain(localGrid, in.uv, hdrColor, params.localExposure.xyz) : 1.0;
    if (params.underwater.x > 0.5) {
        // the water ripples what is seen through it: a gentle wobble of the lookup
        const float2 wobble = 0.0015 * float2(sin(in.uv.y * 40.0 + params.underwater.w * 1.7),
                                              cos(in.uv.x * 35.0 + params.underwater.w * 1.3));
        hdrColor = underwaterScene(mix(hdrColor, sceneColor.sample(smp, saturate(in.uv + wobble)).rgb, 0.7), in.uv, depth,
                                   gbufNormal(normalTexture.read(at)), camera, params, lightData);
    }

    // The bloom, added in the light's own units, before what is left of the exposure (as shaders/vulkan/composite.frag has it)
    if (params.bloomEnabled != 0) hdrColor += bloomTexture.sample(smp, in.uv).rgb * params.bloomIntensity;
    if (params.bloomEnabled != 0 && params.flare > 0.0 && params.underwater.x < 0.5) {   // (it reads the bloom's bright picture)
        const float4 sun = camera.viewProjection * float4(lightData.skySunDir, 0.0);
        if (sun.w > 0.0)
            hdrColor += lensFlare(sampler2D{bloomTexture}, in.uv, sun.xy / sun.w * float2(0.5, -0.5) + 0.5,
                                  float(sceneColor.get_width()) / float(sceneColor.get_height()), 1.0 / lightData.exposure) * params.flare;
    }

    // What is left of the camera's exposure: the scene passes draw with it
    // already in (LightUniforms::preExposure, ADR-0366), so this is 1 unless
    // RT_PREEXPOSE=0 leaves it all to here, before tone mapping.
    hdrColor *= lightData.exposure * local;

    // The shafts of light, gathered small before this pass (sun_shafts.metal), in whites
    if (params.shafts > 0.0 && params.underwater.x < 0.5) {
        const float4 at = camera.invViewProjection * float4(in.uv.x * 2.0 - 1.0, 1.0 - in.uv.y * 2.0, depth, 1.0);
        const float far = depth > 0.0 ? length(at.xyz / at.w - camera.cameraPosition) : 1e6;
        hdrColor += sunShaftsShown(sunShaftsAt(shaftsTexture, in.uv), far, params.shafts);
    }

    // Color grade (the "Look": contrast + saturation) in scene-linear, then the
    // tone map / view transform. Both stages run before the display encode, which
    // each tone mapper folds in — see applyGrade/tonemapACES/tonemapAgX.
    hdrColor = applyGrade(hdrColor, params.gradeContrast, params.gradeSaturation);
    float3 color = (params.tonemapOp == 1) ? tonemapAgX(hdrColor)
                                           : tonemapACES(hdrColor);
    // color is LINEAR here: the tone mappers now return scene-referred values
    // and the display transform is applied once, below.
    return encodeForTarget(color, params.targetEncodesSRGB, true);
}
