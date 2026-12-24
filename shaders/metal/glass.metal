// --- Glass ---
// Clear glass has no colour of its own to lay over the view: it lets nearly all of it through and ADDS what it reflects.
// Out in the open that is the sky and the street; a window of the viewer's own building or cabin mirrors the dim room
// behind them instead. Follows shaders/vulkan/mesh.frag at cc84070. Vulkan's ray-traced room in the nearest panes is
// not here: Metal has no reflection rays yet, so the stand-in below serves at every distance.

// Is p inside the viewer's box: the building they stand in, the cabin they ride (SceneLighting::viewerBox)
bool inViewerBox(device const LightUniforms& lights, float3 p) {
    if (lights.viewerBoxA.w <= 0.0) return false;
    const float3 d = p - lights.viewerBoxA.xyz;
    const float2 u = lights.viewerBoxB.xy;
    return abs(dot(d.xz, u)) <= lights.viewerBoxA.w && abs(dot(d.xz, float2(-u.y, u.x))) <= lights.viewerBoxB.z &&
           abs(d.y) <= lights.viewerBoxB.w;
}

// THE ROOM A WINDOW REFLECTS: the light its lamps throw here, as the radiance of the room's surfaces they light -- an
// average reflectance of 0.6 over pi, half of it facing the glass. Only lamps in the viewer's own box.
float3 roomLampAt(device const LightUniforms& lights, GPUClusterLight lamp, float3 worldPos) {
    const float3 at = lamp.positionIntensity.xyz;
    const int type = int(lamp.typeRange.x);
    if ((type != LightType_Point && type != LightType_Room) || !inViewerBox(lights, at)) return float3(0.0);
    return lamp.colorOuter.rgb * (lamp.positionIntensity.w * distanceAttenuation(length(at - worldPos), lamp.typeRange.y));
}

float3 roomRadiance(device const LightUniforms& lights, LampLists lamps, float3 worldPos) {
    float3 e = float3(0.0);
    uint first, count;
    if (clusterCellAt(lamps, worldPos, first, count)) {
        for (uint k = 0u; k < count; ++k) e += roomLampAt(lights, lamps.lights[lamps.indices[first + k]], worldPos);
    } else {
        for (int i = 0; i < lights.lightCount && i < RT_MAX_LIGHTS; ++i)
            if (lights.lights[i].type != LightType_Directional) e += roomLampAt(lights, lights.lights[i].lamp, worldPos);
    }
    return e * (0.6 / M_PI_F) * 0.5;
}

// THE CEILING'S PANELS IN A WINDOW: the reflected ray out to the ceiling, and a lit 600 x 1200 mm panel wherever it
// lands on the office grid, every 2.4 m and square to the building, as furniture.cpp hangs them.
float3 ceilingPanels(device const LightUniforms& lights, float3 P, float3 R) {
    const float ceiling = lights.glass.y;
    const float t = (ceiling - 0.02 - P.y) / max(R.y, 0.02);
    const float2 u = lights.viewerBoxB.xy;
    const float2 d = P.xz + R.xz * t - lights.viewerBoxA.xz;
    const float2 q = float2(dot(d, u), dot(d, float2(-u.y, u.x)));
    const float2 fw = max(fwidth(q), float2(1e-3));   // (before the ways out: it needs the pixel's neighbours)
    if (ceiling <= 0.0 || R.y < 0.02 || t <= 0.0 || t > 40.0) return float3(0.0);
    if (abs(q.x) > lights.viewerBoxA.w || abs(q.y) > lights.viewerBoxB.z) return float3(0.0);   // past the walls
    const float2 c = abs(fract(q / 2.4) - 0.5) * 2.4;   // from the cell's centre
    const float on = (1.0 - smoothstep(0.6 - fw.x, 0.6 + fw.x, c.x)) * (1.0 - smoothstep(0.3 - fw.y, 0.3 + fw.y, c.y));
    return float3(2.2, 2.1, 1.9) * on;   // the panel's own emission (furniture_draw.cpp)
}

// How much of the light a pane mirrors. A window of the viewer's own is DOUBLE GLAZED: four faces, about 15 % head-on.
float3 glassReflectance(bool own, float3 f0, float2 brdf) { return (own ? float3(0.15) : f0) * brdf.x + brdf.y; }

// A pane, as the transparent pass blends it (colour * alpha + behind * (1 - alpha)). `lit` its own colour lit, `opacity`
// as authored, `reflected` the light it mirrors, already times `reflectance`; `mode` GlassLook's.
float4 glassPane(float mode, float3 lit, float opacity, float3 reflected, float3 reflectance) {
    if (mode > 1.5) return float4(0.0);   // (RT_GLASS=none)
    const float F = clamp(max(reflectance.r, max(reflectance.g, reflectance.b)), 0.0, 1.0);
    if (mode > 0.5) {
        // the filter: the authored opacity read as what the glass absorbs, 0.4 of it (a 0.24 pane passes 90 %)
        const float alpha = 1.0 - (1.0 - 0.4 * opacity) * (1.0 - F);
        return float4(reflected / max(alpha, 1e-4), alpha);
    }
    // (RT_GLASS=old: the tinted pane with its reflection over what comes through)
    const float alpha = opacity + (1.0 - opacity) * F;
    return float4((lit * opacity + reflected * (1.0 - opacity)) / max(alpha, 1e-4), alpha);
}
