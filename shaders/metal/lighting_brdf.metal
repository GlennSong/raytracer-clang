// --- Direct lighting (Cook-Torrance GGX, ADR-0017 Phase 1) ---
//
// Light units, so direct and image-based lighting share one energy scale:
//  - directional: `color * intensity` is the illuminance arriving from the
//    light's direction. A white, albedo-1 surface at normal incidence under
//    intensity π reflects radiance 1.0 (the Lambert 1/π).
//  - point/spot: `color * intensity` is the illuminance at 1 m; falloff is
//    inverse-square, windowed to reach exactly zero at `range`.
// Roughness is perceptual (squared into GGX alpha), matching the split-sum
// prefilter and BRDF LUT used by the environment paths.

float distributionGGX(float NdotH, float a2) {
    float d = NdotH * NdotH * (a2 - 1.0) + 1.0;
    return a2 / max(M_PI_F * d * d, 1e-6);
}

// Height-correlated Smith visibility — includes the 1/(4 NdotL NdotV) term.
float visibilitySmithGGX(float NdotV, float NdotL, float a2) {
    float gv = NdotL * sqrt(NdotV * NdotV * (1.0 - a2) + a2);
    float gl = NdotV * sqrt(NdotL * NdotL * (1.0 - a2) + a2);
    return 0.5 / max(gv + gl, 1e-5);
}

// Inverse-square falloff windowed to zero at `range` (UE-style smooth window),
// so lights have a finite, artist-controlled reach instead of an infinite tail.
float distanceAttenuation(float dist, float range, float nearest = 0.0) {
    float ratio2 = (dist * dist) / max(range * range, 1e-4);
    float window = saturate(1.0 - ratio2 * ratio2);
    const float d = max(dist, nearest);
    return window * window / max(d * d, 1e-4);
}

// What a surface mirrors of the light from all round, by its roughness; the rest is there to scatter
float3 fresnelSchlickRoughness(float cosTheta, float3 f0, float roughness) {
    return f0 + (max(float3(1.0 - roughness), f0) - f0) * pow(saturate(1.0 - cosTheta), 5.0);
}

// --- The lamps that reach a point (clustered lights, ADR-0361) ---
//
// The rest of this file follows shaders/vulkan/lighting_common.glsl at ea0bca24 and globals.glsl's clusterCellAt.

// Every lamp of the frame, and each froxel's list of those that reach it
struct LampLists {
    constant ClusterUniforms* info;
    device const GPUClusterLight* lights;
    device const uint* cells;     // where a froxel's list starts (low 24 bits) and how many it holds (high 8)
    device const uint* indices;
    uint2 shadows = uint2(0xFFFFFFFFu);   // this pixel's of the lamps' shadow mask (lamp_shadow.metal): none traced
    bool aroundCamera = false;            // a ray's hit: the world boxes' list first (ADR-0640), where it lies in one
    float nearest = 0.0;                  // ...and lit as if no lamp were nearer than this (m)
    bool matte = false;                   // ...and without highlights
};

int clusterSliceOf(constant ClusterUniforms& c, float depth) {
    return depth <= c.zNear ? 0 : clamp(int(log(depth / c.zNear) * c.slicesPerLog), 0, c.slices - 1);
}

// The list for a world point. False: the lights are not clustered, or the camera does not see it, and the caller takes
// the frame's 32. (From the view and its angles, as the lists are made, and not from the picture's own projection as on
// Vulkan: that one carries the temporal jitter.)
bool clusterCellAt(LampLists lamps, float3 worldPos, thread uint& first, thread uint& count) {
    first = count = 0u;
    constant ClusterUniforms& c = *lamps.info;
    if (c.on == 0) return false;
    if (lamps.aroundCamera && c.boxCount.w != 0) {
        const int3 at = int3(floor((worldPos - c.boxes.xyz) / c.boxes.w)), n = c.boxCount.xyz;
        if (all(at >= 0) && all(at < n)) {
            const uint cell = lamps.cells[c.tilesX * c.tilesY * c.slices + (at.z * n.y + at.y) * n.x + at.x];
            first = cell & 0xFFFFFFu;
            count = cell >> 24;
            return true;
        }
    }
    const float3 p = (c.view * float4(worldPos, 1.0)).xyz;
    const float depth = -p.z;
    if (depth <= 1e-4) return false;
    const float2 uv = p.xy / (depth * float2(c.tanHalfX, c.tanHalfY)) * 0.5 + 0.5;   // y up, as the tiles are
    if (any(uv < -0.001) || any(uv > 1.001)) return false;
    const int2 tiles = int2(c.tilesX, c.tilesY);
    const int2 tile = clamp(int2(uv * float2(tiles)), int2(0), tiles - 1);
    const uint cell = lamps.cells[(clusterSliceOf(c, depth) * tiles.y + tile.y) * tiles.x + tile.x];
    first = cell & 0xFFFFFFu;
    count = cell >> 24;
    return true;
}

// A room's light reaches only inside its room's box (ADR-0365): 1 inside, 0 past its walls, and under its ceiling
// (ADR-0657), so that it does not shine up through the slab onto the walls above
float roomLightInside(GPUClusterLight lamp, float3 worldPos) {
    const float2 d = worldPos.xz - lamp.directionInner.xy, u = lamp.directionInner.zw;
    const float floorY = lamp.colorOuter.w, height = fract(lamp.typeRange.x) * 64.0;
    float past = max3(abs(dot(d, u)) - lamp.typeRange.z, abs(dot(d, float2(-u.y, u.x))) - lamp.typeRange.w,
                      floorY - 0.05 - worldPos.y);
    if (height > 0.0) past = max(past, worldPos.y - (floorY + height + 0.05));
    return 1.0 - smoothstep(0.02, 0.12, past);
}

// THE ROOM'S BOUNCE: a room's light reaches the ceiling and the walls beside it mostly off the floor and the other walls.
// Its irradiance at a distance softened by the room's height, facing no way, at a room's average reflectance.
float3 roomBounce(GPUClusterLight lamp, float3 worldPos) {
    if (int(lamp.typeRange.x) != LightType_Room) return float3(0.0);
    const float dist = length(lamp.positionIntensity.xyz - worldPos);
    const float ratio2 = (dist * dist) / max(lamp.typeRange.y * lamp.typeRange.y, 1e-4);
    const float window = saturate(1.0 - ratio2 * ratio2);
    const float soften2 = 2.5 * 2.5, reflectance = 0.5;
    return lamp.colorOuter.rgb * (lamp.positionIntensity.w * reflectance * window * window / (dist * dist + soften2)) *
           roomLightInside(lamp, worldPos);
}

// A CLEAR COAT over a surface: a thin smooth layer, as lacquer is, with a normal and a roughness of its own. It mirrors 4 %
// head-on and all of it at a grazing angle, and what is under it gets the light that is left.
struct Coat {
    float amount = 0.0;   // 0: none, and nothing below is worked out
    float rough = 1.0;
    float3 normal = float3(0.0);
    float NdotV = 1.0;
    float mirrors(float cosTheta) const { return amount * fresnelSchlick(cosTheta, 0.04); }
};

// STRANDS, as hair has: rough across them and smooth along them, so a highlight is drawn out sideways into the band that
// lies round a head of hair. (GGX with a roughness each way, Burley 2012; how far by the stretch, as glTF's
// KHR_materials_anisotropy has it.)
struct Strands {
    float stretch = 0.0;   // 0: none, and nothing below is used
    float3 along = float3(0.0), across = float3(0.0);
    // the specular term but for its Fresnel; `a` the surface's own roughness, squared
    float lobe(float3 N, float3 V, float3 L, float3 H, float a) const {
        const float wide = mix(a, 1.0, stretch * stretch), NdotL = max(dot(N, L), 0.0), NdotV = max(dot(N, V), 1e-4);
        const float3 h = float3(dot(across, H) / wide, dot(along, H) / a, dot(N, H));
        const float spread = dot(h, h);
        const float gv = NdotL * length(float3(wide * dot(across, V), a * dot(along, V), NdotV));
        const float gl = NdotV * length(float3(wide * dot(across, L), a * dot(along, L), NdotL));
        return 1.0 / max(M_PI_F * wide * a * spread * spread, 1e-6) * 0.5 / max(gv + gl, 1e-5);
    }
    // The normal its reflection of all round is taken by: leaned toward the eye across the strands, which blurs what it
    // mirrors that way (as Filament and the glTF sample viewer do)
    float3 leaned(float3 N, float3 V, float rough) const {
        const float3 facing = cross(along, cross(V, along));   // of the normals a strand has all round it, the one most to the eye
        if (dot(facing, facing) < 1e-6) return N;
        const float keep = 1.0 - stretch * (1.0 - rough);
        return normalize(mix(normalize(facing), N, keep * keep * keep * keep));
    }
};

// LIGHT INSIDE THE SURFACE, as in skin: it goes in, spreads and comes out further on, red the furthest. On a curved surface
// that carries light past the edge of shade: by an angle, the distance over the curve's radius (Penner 2011,
// "pre-integrated skin", worked out here and not read from a table). Bumps smaller than the distance are blurred away, so
// each colour has a normal of its own.
struct Scatter {
    bool on = false;
    float3 angle = float3(0.0);              // how far round the curve each colour gets (radians)
    float3 red = float3(0.0), green = float3(0.0), blue = float3(0.0);   // the normal each colour is lit by
    // max(cos, 0) blurred by the angle: right at the edge of shade (0.4 of the angle), and a cosine again away from it
    float3 lit(float3 L) const {
        const float3 c = float3(dot(red, L), dot(green, L), dot(blue, L)), edge = 0.8 * angle;
        return 0.5 * (c + sqrt(c * c + edge * edge));
    }
    float past() const { return on ? max3(angle.x, angle.y, angle.z) : 0.0; }   // how far behind a light still counts
};

// The surface being lit, as every light sees it
struct LitPoint {
    float3 worldPos, normal, viewDir, albedo, f0;
    float metallic, a2, NdotV, shine;
    Coat coat;
    Strands strands;
    Scatter scatter;
};

// Light arriving from L, `radiance` its colour times how much of it gets here: GGX specular and Lambert diffuse
float3 shadeFrom(LitPoint p, float3 L, float3 radiance) {
    const float NdotL = max(dot(p.normal, L), 0.0);
    const float3 H = normalize(L + p.viewDir);
    const float3 F = fresnelSchlickVec(max(dot(p.viewDir, H), 0.0), p.f0);
    const float lobe = p.strands.stretch > 0.0
                           ? p.strands.lobe(p.normal, p.viewDir, L, H, sqrt(p.a2))
                           : distributionGGX(max(dot(p.normal, H), 0.0), p.a2) * visibilitySmithGGX(p.NdotV, NdotL, p.a2);
    const float3 specular = lobe * F * p.shine;
    // Energy balance: light reflected specularly (F) doesn't also diffuse.
    const float3 diffuse = (1.0 - F) * (1.0 - p.metallic) * p.albedo * (1.0 / M_PI_F);
    const float3 lit = p.scatter.on ? (diffuse * p.scatter.lit(L) + specular * NdotL) * radiance
                                    : (diffuse + specular) * radiance * NdotL;
    if (p.coat.amount <= 0.0) return lit;
    const float mirrored = p.coat.mirrors(max(dot(p.viewDir, H), 0.0));
    const float ca = max(p.coat.rough * p.coat.rough, 0.002), coatNdotL = max(dot(p.coat.normal, L), 0.0);
    const float glint = distributionGGX(max(dot(p.coat.normal, H), 0.0), ca * ca) *
                        visibilitySmithGGX(p.coat.NdotV, coatNdotL, ca * ca) * coatNdotL * p.shine;
    return lit * (1.0 - mirrored) + radiance * (mirrored * glint);
}

// One lamp's light on the surface: its falloff, a spot's cone, a room light's box
float3 shadeLamp(LitPoint p, GPUClusterLight lamp, float nearest) {
    const float3 to = lamp.positionIntensity.xyz - p.worldPos;
    const float dist = length(to);
    const float3 L = to / max(dist, 1e-6);
    if (dist >= lamp.typeRange.y || dot(p.normal, L) <= -p.scatter.past()) return float3(0.0);   // out of reach, or behind
    float reach = lamp.positionIntensity.w * distanceAttenuation(dist, lamp.typeRange.y, nearest);
    const int type = int(lamp.typeRange.x);
    if (type == LightType_Spot)
        reach *= smoothstep(lamp.colorOuter.w, lamp.directionInner.w, dot(-L, lamp.directionInner.xyz));
    else if (type == LightType_Room)
        reach *= roomLightInside(lamp, p.worldPos);
    return reach > 0.0 ? shadeFrom(p, L, lamp.colorOuter.rgb * reach) : float3(0.0);
}

// THE FRAME'S LIGHTS ON A SURFACE. The sun comes from the frame's 32; the lamps from the point's own list, or from the
// 32 where it has none. `directShadow` is the sun's visibility-as-color (ADR-0017 Phase 2): white where lit, lerped
// toward the artistic shadow tint where occluded. `bounceShare`: how much of its room lights' guessed bounce the surface
// takes, 0 outdoors.
float3 evaluateLighting(float3 worldPos, float3 normal, float3 viewDir,
                         float3 albedo, float metallic, float roughness,
                         float3 f0, device const LightUniforms& lightData, LampLists lamps,
                         float3 directShadow, float bounceShare, Coat coat = Coat{}, Strands strands = Strands{},
                         Scatter scatter = Scatter{}) {
    // Alpha floor keeps the GGX highlight finite on perfectly smooth surfaces.
    const float a = max(roughness * roughness, 0.002);
    const LitPoint p = {worldPos, normal, viewDir, albedo, f0, metallic, a * a, max(dot(normal, viewDir), 1e-4),
                        lamps.matte ? 0.0 : 1.0, coat, strands, scatter};
    float3 light = float3(0.0), bounce = float3(0.0);

    uint first, count;
    const bool listed = clusterCellAt(lamps, worldPos, first, count);
    LampSlots slots;
    for (int i = 0; i < lightData.lightCount && i < RT_MAX_LIGHTS; i++) {
        device const GPULight& l = lightData.lights[i];
        if (l.type == LightType_Directional) {
            light += shadeFrom(p, l.direction, l.color * l.intensity * (l.shadowMapIndex >= 0 ? directShadow : float3(1.0)));
        } else if (listed) {
            break;   // (the sun comes first; the rest are lamps, and in the list)
        } else {
            light += shadeLamp(p, l.lamp, lamps.nearest);
            if (bounceShare > 0.0) bounce += roomBounce(l.lamp, worldPos);
        }
    }
    for (uint k = 0u; k < count; ++k) {
        const uint index = lamps.indices[first + k];
        const GPUClusterLight lamp = lamps.lights[index];
        light += shadeLamp(p, lamp, lamps.nearest) * slots.lampShadowLookup(lamps.shadows.x, lamps.shadows.y, index);
        if (bounceShare > 0.0) bounce += roomBounce(lamp, worldPos);
    }
    return light + bounce * (bounceShare * (1.0 - metallic) / M_PI_F) * albedo;
}
