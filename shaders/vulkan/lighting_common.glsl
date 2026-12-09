// THE LIGHT ON A SURFACE (ADR-0372): the GGX terms, the lights' falloff, the sun's cascaded and the mountains' shadow,
// and one light's contribution -- shared by mesh.frag and probe_relight.comp (include after globals.glsl).

float distributionGGX(float NdotH, float a2) {
    float d = NdotH * NdotH * (a2 - 1.0) + 1.0;
    return a2 / max(PI * d * d, 1e-6);
}
float visibilitySmithGGX(float NdotV, float NdotL, float a2) {
    float gv = NdotL * sqrt(NdotV * NdotV * (1.0 - a2) + a2);
    float gl = NdotV * sqrt(NdotL * NdotL * (1.0 - a2) + a2);
    return 0.5 / max(gv + gl, 1e-5);
}
vec3 fresnelSchlickVec(float cosTheta, vec3 f0) {
    return f0 + (1.0 - f0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}
#include "lamp_shadows.glsl"   // a lamp's falloff, and the lamp shadows' mask (ADR-0667)
// The nearest a lamp's light is measured from (m): 0 for the scene's own surfaces; a ray's hit (rt_hit.glsl) sets it to
// a lamp head's size, so a hit a hand's width from a bulb -- its own housing -- is not lit as if the bulb were a point
// there (ADR-0627: the light probes gathered those 1/d^2 blow-ups into white blotches at night)
float lightMinDist = 0.0;
float distanceAttenuation(float dist, float range) { return lampFalloff(dist, range, lightMinDist); }

// Roughness-aware Fresnel for the ambient/IBL term.
vec3 fresnelSchlickRoughness(float cosTheta, vec3 F0, float roughness) {
    vec3 r = max(vec3(1.0 - roughness), F0);
    return F0 + (r - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}


// ---- cascaded shadows (ported from shadows.metal) --------------------------
// Vulkan: no uv y-flip (the shadow VP is unflipped, so write and read use the
// same NDC->uv mapping). Forward-Z light depth in [0,1].
// WHERE A POINT READS THE SUN'S MAPS (ADR-0658 addendum): off the surface along its normal, sided toward the sun, by the
// level's normalBias plus 1.5 of the cascade's texels as the sun grazes it (x the sine of its angle to the normal). A
// flat 2 cm was under one texel of the near cascade's reach at a low sun: a wall, a spandrel or a chair back the sun
// skims read the depth of its own neighbouring texels through the 3x3 PCF and striped itself in a texel-wide sawtooth.
// The texel is the cascade's own (its ortho scale), so a far cascade's coarse texel offsets more and a near one less.
// Sided by the sun, not the eye: a pane or a leaf seen from its unlit side reads toward the sun, not into its shade.
vec3 shadowLookup(int slice, vec3 worldPos, vec3 N) {
    const mat4 vp = g.cascadeVP[slice];
    const vec3 depthAxis = vec3(vp[0][2], vp[1][2], vp[2][2]);   // the light's depth row: away from the sun
    const float cosL = dot(N, normalize(depthAxis));
    const vec3 toSun = cosL > 0.0 ? -N : N;
    const float texelWorld = 2.0 / (g.shadowParams.z * max(length(vec3(vp[0][0], vp[1][0], vp[2][0])), 1e-6));
    const float sinL = sqrt(max(1.0 - cosL * cosL, 0.0));
    return worldPos + toSun * (g.shadowParams.x + 1.5 * texelWorld * sinL);
}

float sampleCascade(int slice, vec3 worldPos, vec3 N) {
    vec3 biased = shadowLookup(slice, worldPos, N);
    vec4 clip = g.cascadeVP[slice] * vec4(biased, 1.0);
    vec3 ndc = clip.xyz / clip.w;
    vec2 uv = ndc.xy * 0.5 + 0.5;
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0) return 1.0;
    if (ndc.z < 0.0 || ndc.z > 1.0) return 1.0;
    float texel = 1.0 / g.shadowParams.z;                   // 1 / mapSize
    float pcf = g.shadowParams.y;                           // pcfRadius
    float s = 0.0;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x) {
            vec2 off = vec2(float(x), float(y)) * texel * pcf;
            s += texture(shadowMap, vec4(uv + off, float(slice), ndc.z));
        }
    return s / 9.0;
}

// HOW A SURFACE TAKES THE WET (ADR-0613/0614; one rule since ADR-0640, the scene pass's and the rays' hits'): its
// porosity -- how much water its pores take, darkening it -- and the share of the film it keeps on top, by its surface
// id (wetness.lua's table), else grass, foliage, glass, metal, or paint and plastic. `rawFlags`: its RenderMaterial flags.
void wetPorosity(uint sid, uint rawFlags, float metallic, float roughness, out float por, out float keep) {
    keep = 1.0;
    if (sid != 0u && sid < 24u) { por = g.porosity[sid >> 2u][sid & 3u]; keep = g.film[sid >> 2u][sid & 3u]; }
    else if ((rawFlags & (1u << 17)) != 0u) { por = g.wetLook.w; keep = g.wetFilm.x; }           // grass
    else if ((rawFlags & ((1u << 22) | 2u)) != 0u) { por = g.wetClass.w; keep = g.wetFilm.y; }   // foliage
    else if (metallic > 0.85 && roughness < 0.1) por = g.wetClass.y;                    // glass
    else if (metallic > 0.5) por = g.wetClass.x;                                        // metal
    else por = g.wetClass.z;                                                            // paint, plastic
}
// ...and how soaked it is at wetness `wet` (0..1): its albedo goes toward g.wet.y by this
float wetSoak(float wet, float por) { return smoothstep(0.0, g.wet.z, wet) * por; }

// UNDER THE OPEN SKY (ADR-0612, #377 step 2): 1 where the rain reaches a point -- it is the first thing the rain map,
// drawn from straight above, sees there (to the depth bias) -- 0 under a roof, an awning, a shelter or a canopy. Outside
// the map's square, or while it is dry (the map not kept), 1: open. The steps after (wetness, puddles, people getting
// wet) read this. Read off the surface along its normal `N` (as the shadows' normal bias): a roof or an awning reads
// the air just over it, not its own depth. A WALL (steep: |N.y| under ~0.3) can't be judged by the depth at its own
// point -- seen from above it is edge-on -- so it reads the air outside it, pushed out level along its normal by a
// few of the map's texels (at least 0.6 m): is the sky open outside this wall? A facade under the open sky is open,
// one under an eave or an awning covered. (How wet a wall gets, the rain driven on it, is step 3's.) Filtered over
// 3x3 texels (PCF, as the shadows are), so a roof's edge reads as a straight soft line, not the texels' steps.
float rainOpen(vec3 worldPos, vec3 N) {
    if (g.rainMap.x < 0.5) return 1.0;
    const float size = float(textureSize(shadowMap, 0).x);
    const float texelM = 2.0 / (abs(g.rainVP[0][0]) * size);   // (rainVP's x scale: 1 / the half-width)
    vec3 p = worldPos + N * 0.25;
    const float steep = 1.0 - smoothstep(0.3, 0.5, abs(N.y));
    if (steep > 0.0 && dot(N.xz, N.xz) > 1e-4) p.xz += normalize(N.xz) * (steep * max(0.6, 4.0 * texelM));
    vec4 clip = g.rainVP * vec4(p, 1.0);
    vec3 ndc = clip.xyz / clip.w;
    vec2 uv = ndc.xy * 0.5 + 0.5;
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || ndc.z < 0.0 || ndc.z > 1.0) return 1.0;
    // (4 compare reads 0.75 texel off the point, each the hardware's bilinear 2x2: a 3x3 texel footprint for the
    //  price of 4, against 9 before -- every wet pixel reads this, ADR-0614)
    const float o = 0.75 / size, d = ndc.z - g.rainMap.z;
    return 0.25 * (texture(shadowMap, vec4(uv + vec2(-o, -o), g.rainMap.w, d)) + texture(shadowMap, vec4(uv + vec2(o, -o), g.rainMap.w, d)) +
                   texture(shadowMap, vec4(uv + vec2(-o, o), g.rainMap.w, d)) + texture(shadowMap, vec4(uv + vec2(o, o), g.rainMap.w, d)));
}

// TERRAIN HORIZON: mountain shadows at landscape scale (see
// engine/procgen/terrain_horizon.h). sin(horizon elevation) toward the
// slot-0 light over the world square; the light below it is behind the
// ridge. A soft edge of ~1.4 deg so the shadow line does not shimmer as
// the sun moves; outside the map, nothing is known and nothing shadows.
float terrainShadow(vec3 worldPos, vec3 L) {
    if (g.terrainHorizon.w < 0.5) return 1.0;
    vec2 uv = (worldPos.xz - g.terrainHorizon.xy) * g.terrainHorizon.z;
    if (uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0) return 1.0;
    float h = g.terrainHorizon2.x + g.terrainHorizon2.y * texture(terrainHorizonMap, uv).r;
    return smoothstep(h - 0.012, h + 0.012, L.y);
}

// THE CLOUDS' SHADOW (ADR-0387; Glenn, 2026-11-08, the weather plan's part B): the light's line from this point read
// against the weather map where it crosses each cloud type's middle -- a cloud's footprint there takes up to `w` of the
// sun (a heart ~85 %: the rest comes through and round it, scattered), less for a small shallow cell. Soft, as a
// cloud's shadow on the ground is (the footprint's own edge, ~100 m). Above the deck, or past the map: none.
// Each type at its own height: read at the whole deck's middle, a fair-weather cumulus at 1.5 km under a storm's
// range (the deck to 12 km) was read at ~5 km and cast its shadow kilometres along the sun (until 2026-11-09). A read
// counts only where the map's cell is that type (G: the slot), so a type's line never borrows another's footprint.
float cloudShadowAt(vec2 xz, vec3 L, float y, float height, out vec3 m) {
    float t = (height - y) / L.y;
    m = vec3(0.0);
    if (t <= 0.0) return 0.0;
    vec2 uv = (xz + L.xz * t + g.cloudShadow2.xy - g.cloudShadow.xy) * g.cloudShadow.z;
    if (uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0) return 0.0;
    m = textureLod(cloudShadowMap, uv, 0.0).rgb;
    float depth = 0.55 + 0.45 * clamp(m.b + m.g * 0.5, 0.0, 1.0);   // a deep or severe cell shades more
    return smoothstep(0.2, 0.7, m.r) * depth;
}
float cloudShadow(vec3 worldPos, vec3 L) {
    if (g.cloudShadow.w <= 0.0 || L.y <= 0.02) return 1.0;
    float shade = 0.0;
    bool typed = false;
    for (int k = 0; k < 4; ++k) {
        if (g.cloudTypeMid[k] <= g.cloudTypeBase[k]) continue;
        typed = true;
        vec3 m;
        float s = cloudShadowAt(worldPos.xz, L, worldPos.y, g.cloudTypeMid[k], m);
        if (abs(m.g * 3.0 - float(k)) < 0.5) shade = max(shade, s);
    }
    if (!typed) {   // (no types handed over: the deck's middle, as before)
        vec3 m;
        shade = cloudShadowAt(worldPos.xz, L, worldPos.y, g.cloudShadow2.z, m);
    }
    return 1.0 - g.cloudShadow.w * shade;
}

// THE TERRAIN NORMAL MAP (ADR-0205, engine/procgen/terrain_normal_map.h): beyond the distance where the CDLOD mesh
// grows coarser than a texel, the ground lights by the baked slope of what it covers rather than its vertices' (16-64
// m apart on a far tile) -- the erosion's gullies and spurs on the far mountains. Blended in over one level's range,
// so no tile edge shows; outside the map's square, the vertex normal.
vec3 terrainMapNormal(vec3 worldPos, vec3 vertexN) {
    if (g.terrainNormal.w < 0.5) return vertexN;
    const vec2 uv = (worldPos.xz - g.terrainNormal.xy) * g.terrainNormal.z;
    const vec2 t = texture(terrainNormalMap, uv).rg * 2.0 - 1.0;   // (uniform flow: a draw is terrain or not)
    if (uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0) return vertexN;
    const vec3 mapN = vec3(t.x, sqrt(max(1.0 - dot(t, t), 0.0)), t.y);
    const float w = clamp((distance(worldPos, g.cameraPosition.xyz) - g.terrainNormal2.x) * g.terrainNormal2.y, 0.0, 1.0);
    return normalize(mix(vertexN, mapN, w));
}

float computeShadow(vec3 worldPos, vec3 N, float viewDepth) {
    int count = g.counts.y;
    if (count <= 0) return 1.0;
    int c = count - 1;
    for (int i = 0; i < count; ++i)
        if (viewDepth < g.cascadeSplit[i]) { c = i; break; }

    float v = sampleCascade(c, worldPos, N);
    if (c + 1 < count) {
        float splitFar = g.cascadeSplit[c];
        float splitNear = (c == 0) ? 0.0 : g.cascadeSplit[c - 1];
        float bandStart = mix(splitFar, splitNear, g.shadowBand.x);   // (ADR-0582: the casters' cull uses it too)
        if (viewDepth > bandStart) {
            float t = clamp((viewDepth - bandStart) / (splitFar - bandStart), 0.0, 1.0);
            v = mix(v, sampleCascade(c + 1, worldPos, N), t);
        }
    } else {
        float farSplit = g.cascadeSplit[count - 1];
        float fadeStart = farSplit * 0.8;
        if (viewDepth > fadeStart) {
            float t = clamp((viewDepth - fadeStart) / (farSplit - fadeStart), 0.0, 1.0);
            v = mix(v, 1.0, t);
        }
    }
    return v;
}

// THE SUN THROUGH GLASS (ADR-0658): what of the sun the panes between here and the sun let through -- 1 with none. A
// transparent pane casts no depth shadow; the glass map (mesh_shadow_glass.frag) holds, per cascade texel, the depth of
// the pane nearest the sun and its transmittance, and a point farther from the sun than that pane takes the sun times
// it. Read at the cascade computeShadow reads (the same lookup point, shadowLookup), 2x2 texels, each its own depth
// test; a little behind the pane before it counts (3e-4 of the cascade's depth, and the pane's own slope, which
// mesh_shadow_glass.frag adds), so a pane at a low sun does not stripe itself.
vec3 glassSunShadow(vec3 worldPos, vec3 N, float viewDepth) {
    int count = g.counts.y;
    if (count <= 0) return vec3(1.0);
    int c = count - 1;
    for (int i = 0; i < count; ++i)
        if (viewDepth < g.cascadeSplit[i]) { c = i; break; }
    vec4 clip = g.cascadeVP[c] * vec4(shadowLookup(c, worldPos, N), 1.0);
    vec3 ndc = clip.xyz / clip.w;
    vec2 uv = ndc.xy * 0.5 + 0.5;
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || ndc.z < 0.0 || ndc.z > 1.0) return vec3(1.0);
    const ivec2 size = textureSize(glassShadowMap, 0).xy;
    const vec2 p = uv * vec2(size) - 0.5;
    const ivec2 i0 = ivec2(floor(p));
    const vec2 f = p - vec2(i0);
    vec3 t[4];
    for (int k = 0; k < 4; ++k) {
        const ivec2 q = clamp(i0 + ivec2(k & 1, k >> 1), ivec2(0), size - 1);
        const uvec2 e = texelFetch(glassShadowMap, ivec3(q, c), 0).xy;
        t[k] = ndc.z > uintBitsToFloat(e.x) + 3e-4 ? unpackUnorm4x8(e.y).rgb : vec3(1.0);
    }
    return mix(mix(t[0], t[1], f.x), mix(t[2], t[3], f.x), f.y);
}

// ---- main ------------------------------------------------------------------
// A room's light (ADR-0365) reaches only inside its room's box: 1 inside, 0 past its walls -- its own walls' inner
// faces lit, the next room's not -- and under its ceiling (ADR-0657): the box's height rides in the type word's
// fraction (roomLightType, renderer.h), so a ceiling light does not shine up through the slab onto the walls above
float roomLightInside(Light light, vec3 worldPos) {
    vec2 d = worldPos.xz - light.directionInner.xy;
    vec2 u = light.directionInner.zw;
    float out_ = max(max(abs(dot(d, u)) - light.typeRange.z, abs(dot(d, vec2(-u.y, u.x))) - light.typeRange.w),
                     light.colorOuter.w - 0.05 - worldPos.y);
    const float h = fract(light.typeRange.x) * 64.0;
    if (h > 0.0) out_ = max(out_, worldPos.y - (light.colorOuter.w + h + 0.05));
    return 1.0 - smoothstep(0.02, 0.12, out_);
}

// THE LAMPS' SHADOWS AT THIS PIXEL (ADR-0667): the mask words lamp_shadow.comp wrote for it, set by the scene pass for a
// surface the prepass drew; the clustered loop below takes each listed lamp's light times what its ray let through.
// Every other caller (a probe's relight, a ray's hit, a surface the prepass did not draw) leaves them empty: unshadowed
uvec2 lampShadowWords = uvec2(0xFFFFFFFFu);

// THE LIGHTS ROUND THE CAMERA FIRST (ADR-0640): set by a caller shading a ray's hit (rt_hit.glsl's rtShade) -- the world
// boxes' lists before the froxels', so a lamp behind the camera lights what the rays and the light probes reach
bool lightWorldFirst = false;

// THE ROOM'S BOUNCE (Glenn, 2026-11-08: "lights in the interior at night are too dim"): a room's light reaches the
// ceiling and the walls beside it mostly off the floor and the other walls -- in a pale room about as much again as
// it gives directly. Each room light's irradiance at a distance softened by the room's height (the bounce comes from
// everywhere round it), facing no way, at half (a room's average reflectance), kept to its room. Irradiance: the
// caller takes albedo / pi of it.
vec3 roomBounce(Light light, vec3 worldPos) {
    if (int(light.typeRange.x) != 3) return vec3(0.0);
    float dist = length(light.positionIntensity.xyz - worldPos);
    float ratio2 = (dist * dist) / max(light.typeRange.y * light.typeRange.y, 1e-4);
    float window = clamp(1.0 - ratio2 * ratio2, 0.0, 1.0);
    const float kSoften2 = 2.5 * 2.5, kReflectance = 0.5;
    return light.colorOuter.rgb * (light.positionIntensity.w * kReflectance * window * window / (dist * dist + kSoften2)) *
           roomLightInside(light, worldPos);
}

// One light's direct contribution (the GGX specular + Lambert diffuse, the sun's shadow on the sun only).
// HOW MUCH OF A LIGHT REACHES A POINT, and from where: its illuminance there (times its colour) and the direction
// toward it -- the falloff, a spot's cone, a room light's box. Shared by a surface's shading (shadeLight) and the
// light a raindrop scatters (rain.glsl rainLight, ADR-0668). `widen` opens a spot's cone edge outward (in cosine):
// 0 for a surface; rain widens it, since the drops scatter a beam's edge into a soft fringe, not a cut-out shape
float lightReach(Light light, vec3 worldPos, float widen, out vec3 L) {
    int type = int(light.typeRange.x);
    if (type == 1) {                       // directional
        L = normalize(light.directionInner.xyz);
        return light.positionIntensity.w;
    }
    L = light.positionIntensity.xyz - worldPos;
    float dist = length(L);
    L = L / max(dist, 1e-6);
    float attenuation = light.positionIntensity.w * distanceAttenuation(dist, light.typeRange.y);
    if (type == 2) {                       // spot
        float theta = dot(-L, normalize(light.directionInner.xyz));
        attenuation *= smoothstep(light.colorOuter.w - widen, light.directionInner.w, theta);
    } else if (type == 3) {                // a room's light (ADR-0365): only inside its room's box
        attenuation *= roomLightInside(light, worldPos);
    }
    return attenuation;
}

vec3 shadeLight(Light light, vec3 worldPos, vec3 N, vec3 V, vec3 albedo, float metallic, vec3 f0, float a2,
                float NdotV, vec3 sunShadow) {
    int type = int(light.typeRange.x);
    vec3 L;
    float attenuation = lightReach(light, worldPos, 0.0, L);
    float NdotL = max(dot(N, L), 0.0);
    if (NdotL <= 0.0 || attenuation <= 0.0) return vec3(0.0);

    vec3 H = normalize(L + V);
    float NdotH = max(dot(N, H), 0.0);
    float VdotH = max(dot(V, H), 0.0);
    float D = distributionGGX(NdotH, a2);
    float Vis = visibilitySmithGGX(NdotV, NdotL, a2);
    vec3 F = fresnelSchlickVec(VdotH, f0);
#ifdef SHADE_DIFFUSE_ONLY
    // a probe's relight (ADR-0374): a highlight is where the eye stands, and the probe's eye is not the viewer's --
    // baked in, the sun's glint off a far window smeared over every rough surface that reads the probe
    vec3 specular = vec3(0.0);
#else
    vec3 specular = D * Vis * F;
#endif
    vec3 diffuse = (1.0 - F) * (1.0 - metallic) * albedo / PI;
    vec3 sh = (type == 1) ? sunShadow : vec3(1.0);   // only the sun casts shadows
    return (diffuse + specular) * light.colorOuter.rgb * (attenuation * NdotL) * sh;
}

// THE FRAME'S LIGHTS ON A SURFACE: the one light loop of the scene pass, a probe's relight (ADR-0373) and a reflection
// ray's hit (ADR-0376). Clustered (ADR-0361), the sun and the moon come from the 32 and every other light from the
// point's froxel; a point the camera does not see (a probe texel behind it, a ray's hit off screen) has no froxel and
// takes the 32 instead -- the sun and the first 31 published. (Until 2026-11-09 the probes and the rays always took the
// 32, so a car's headlamps and the player's torch, published after the street's lamps, never showed in a reflection.)
// `roomBounceShare`: how much of its room lights' guessed bounce (roomBounce) a surface takes -- 0 outdoors, 1 for a
// room's surface, and (1 - the light probes' coverage) for a room's surface the probes reach (ADR-0628): there the
// probes carry the bounce they gather, and the guess gives way to it.
vec3 evaluateLighting(vec3 worldPos, vec3 N, vec3 V, vec3 albedo,
                      float metallic, float roughness, vec3 f0, vec3 sunShadow, float roomBounceShare) {
    const bool indoor = roomBounceShare > 0.0;
    vec3 directLight = vec3(0.0);
    vec3 bounce = vec3(0.0);
    float a = max(roughness * roughness, 0.002);
    float a2 = a * a;
    float NdotV = max(dot(N, V), 1e-4);

    int count = min(g.counts.x, 32);
    uint off, n;
    // (a ray's hit or a light probe reads the lights in the world boxes round the camera first, ADR-0640: lightWorldFirst)
    if ((lightWorldFirst && worldLightCellAt(worldPos, off, n)) || clusterCellAt(worldPos, off, n)) {
        for (int i = 0; i < count; ++i)
            if (int(g.lights[i].typeRange.x) == 1)
                directLight += shadeLight(g.lights[i], worldPos, N, V, albedo, metallic, f0, a2, NdotV, sunShadow);
        for (uint k = 0u; k < n; ++k) {
            const uint index = clusterIndices[off + k];
            Light light = clusterLights[index];
            directLight += shadeLight(light, worldPos, N, V, albedo, metallic, f0, a2, NdotV, sunShadow) *
                           lampShadowLookup(lampShadowWords.x, lampShadowWords.y, index);
            if (indoor) bounce += roomBounce(light, worldPos);
        }
        return directLight + bounce * (roomBounceShare * (1.0 - metallic) / PI) * albedo;
    }
    for (int i = 0; i < count; ++i) {
        directLight += shadeLight(g.lights[i], worldPos, N, V, albedo, metallic, f0, a2, NdotV, sunShadow);
        if (indoor) bounce += roomBounce(g.lights[i], worldPos);
    }
    return directLight + bounce * (roomBounceShare * (1.0 - metallic) / PI) * albedo;
}
