// --- Vertex/fragment entry points ---

// The ground's and the instances' vertex stages are plain functions with an entry point each for the lit pass and for the
// depth prepass (lighting_prepass.metal): one body, so the two passes put every point at exactly the same depth.
vertex VertexOut vertexMain(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& camera [[buffer(1)]],
    constant ModelUniforms& model [[buffer(2)]],
    uint vid [[vertex_id]]
) {
    const Vertex v = vertexAt(vertices, vertexFloats, vid);
    VertexOut out;
    float4 worldPos = model.model * float4(v.position, 1.0);
    out.position = camera.viewProjection * worldPos;
    out.worldPosition = worldPos.xyz;
    out.worldNormal = normalize((model.normalMatrix * float4(v.normal, 0.0)).xyz);
    out.worldTangent = normalize((model.model * float4(float3(v.tangent), 0.0)).xyz);
    out.texcoord = v.texcoord;
    out.vertexColor = v.color;
    out.origin = model.model[3].xyz;
    return out;
}

// CDLOD terrain (ADR-0036). The node mesh is world-space (identity model); its
// `tangent` holds the morph target — y the height this vertex collapses to on the next-coarser grid, x and z that
// grid's normal (ADR-0204). Morph by camera distance so a node has already matched
// the coarser silhouette by the time its parent takes over (no pop, no crack). The
// output is the same VertexOut as vertexMain, so it feeds the shared lit fragment.
VertexOut terrainVertex(const device float* vertices, uint vertexFloats, constant CameraUniforms& camera, constant TerrainUniforms& terrain,
                        uint vid) {
    const Vertex v = vertexAt(vertices, vertexFloats, vid);
    float3 pos = float3(v.position);
    float3 morphTarget = float3(v.tangent);
    float dist = distance(camera.cameraPosition, pos);
    float k = saturate((dist - terrain.morphStart) /
                       max(terrain.morphEnd - terrain.morphStart, 1e-3));
    float3 worldPos = float3(pos.x, mix(pos.y, morphTarget.y, k), pos.z);
    worldPos.y += snowRise(v.texcoord[0], terrain.snowRises);
    float3 coarseN = float3(morphTarget.x, sqrt(max(0.0, 1.0 - morphTarget.x * morphTarget.x - morphTarget.z * morphTarget.z)), morphTarget.z);

    VertexOut out;
    out.position = camera.viewProjection * float4(worldPos, 1.0);
    out.worldPosition = worldPos;
    out.worldNormal = normalize(mix(normalize(float3(v.normal)), coarseN, k));
    out.worldTangent = float3(1.0, 0.0, 0.0);   // unused: the ground's normal map is in world space
    out.texcoord = v.texcoord;
    out.vertexColor = v.color;
    out.origin = float3(0.0);
    return out;
}

vertex VertexOut terrainVertexMain(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& camera [[buffer(1)]],
    constant TerrainUniforms& terrain [[buffer(2)]],
    uint vid [[vertex_id]]
) {
    return terrainVertex(vertices, vertexFloats, camera, terrain, vid);
}

// WATER: the sea, a pool, a river, a lake. Its tangent goes on as it is (a river's is the way it flows, and may be
// nothing). The sea's rings move with the camera and rise and fall by the waves the swimmer rides (sea_waves.glsl).
// Follows shaders/vulkan/mesh.vert at cc84070.
vertex VertexOut vertexWater(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& camera [[buffer(1)]],
    constant ModelUniforms& model [[buffer(2)]],
    constant DrawUniforms& draw [[buffer(3)]],
    texture2d<float> seaMap [[texture(0)]],
    texture2d<float> seaOuterMap [[texture(1)]],
    texture2d<float> seaStateMap [[texture(2)]],
    uint vid [[vertex_id]]
) {
    const Vertex v = vertexAt(vertices, vertexFloats, vid);
    const float3 local = float3(v.position);
    float4 world = model.model * float4(local, 1.0);
    float3 normal = normalize((model.normalMatrix * float4(v.normal, 0.0)).xyz);
    const bool rings = draw.seaRings.x > 0.0;
    if (rings) {
        // each vertex moves by the camera's place floored to ITS step, the cell of the coarsest ring it belongs to
        // (engine seaRingSnap is the same rule): it stays on its ring's world grid, and no seam opens between rings
        const float cell = draw.seaRings.x, width0 = draw.seaRings.y * cell;
        const int levels = int(draw.seaRings.z + 0.5);
        const float d = max(abs(local.x), abs(local.z)) + 0.5 * cell;
        float ringStep = cell;
        for (int k = 0; k < levels - 1 && d >= width0 * exp2(float(k)); ++k) ringStep *= 2.0;
        world.xz += floor(camera.cameraPosition.xz / ringStep) * ringStep;
        if (draw.seaMap.z > 0.0 && draw.seaRings.w > 0.0) {
            bool dry;
            const float depth = seaMapAt(draw, seaMap, seaOuterMap, world.xz, dry).r;
            const float open = seaStateAt(draw, seaMap, seaStateMap, world.xz).b;
            // (past about a kilometre the waves are too small to see and the rings too coarse to carry them)
            const float fade = 1.0 - smoothstep(700.0, 1400.0, distance(world.xz, camera.cameraPosition.xz));
            const float amp = seaWaveAmp(open, depth) * fade;
            if (amp > 0.0) {
                const float2 wind = normalize(camera.windDir.xz + float2(1e-5, 0.0));
                const float3 h = seaWavesOnGrid(world.xz, draw.seaClock.x, wind, amp, ringStep);
                world.y += h.x;
                normal = normalize(float3(-h.y, 1.0, -h.z));
            }
        }
    }
    VertexOut out;
    out.position = camera.viewProjection * world;
    // past the far plane the rings are held on it (reverse-Z: depth 0), so the sea runs into the haze, not to a line
    if (rings && out.position.w > 0.0) out.position.z = max(out.position.z, 0.0);
    out.worldPosition = world.xyz;
    out.worldNormal = normal;
    out.worldTangent = (model.model * float4(float3(v.tangent), 0.0)).xyz;
    out.texcoord = v.texcoord;
    out.vertexColor = v.color;
    out.origin = model.model[3].xyz;
    return out;
}

// How far the wind pushes a point (xz), its model's base at `baseY`: a lean downwind that flutters back toward upright,
// never past it into the wind, rippling downwind and stronger where a gust crosses (ADR-0337).
// Follows shaders/vulkan/mesh.vert windSway at 3a19d8b.
float2 windSway(float3 w, float baseY, bool grass, constant CameraUniforms& camera) {
    const float swayHeight = grass ? 0.6 : 2.5;   // (grass over its own half-metre, not a tree's height)
    float weight = saturate((w.y - baseY) / swayHeight);
    weight *= weight;
    const float beat = 1.6 * clamp(sqrt(camera.windSpeed / 6.0), 0.6, 1.8);
    const float2 dir = camera.windDir.xz;
    const float phase = camera.windTime * beat - 0.18 * dot(w.xz, dir);
    const float flutter = sin(phase) + 0.3 * sin(phase * 2.3 + 1.7);
    const float push = windGustFactor(w.xz, camera.windDrift, camera.windGust);
    return dir * (camera.windAmplitude * weight * push * (0.9 + 0.38 * flutter));
}

// The instanced stage. Its grass, wind, signal and lamp rules follow shaders/vulkan/mesh.vert at 3a19d8b.
FragmentData instancedVertex(Vertex v, constant CameraUniforms& camera, GPUInstanceData inst,
                             constant DrawUniforms& draw) {
    FragmentData out;
    const float3 local = float3(v.position);
    const float3 origin = inst.model[3].xyz;
    float4 worldPos = inst.model * float4(local, 1.0);

    // GROUND COVER (GrassSystem): each clump's bottom row carries its random rank and its ground's normal (x, z)
    const bool grass = (inst.flags & MaterialFlag_Grass) != 0u;
    const bool clutter = (inst.flags & MaterialFlag_Clutter) != 0u;   // (stones and twigs: planted alike, but solid)
    const float rank = grass ? inst.rowData[0] : 0.0;
    const float2 groundXZ = grass ? float2(inst.rowData[1], inst.rowData[2]) : float2(0.0);
    // a far card is one quad turned about its planted origin to face the camera (ADR-0329), half of them mirrored
    if (grass && !clutter && (inst.flags & MaterialFlag_AlphaTest)) {
        float2 toCam = camera.cameraPosition.xz - origin.xz;
        toCam = dot(toCam, toCam) > 1e-6 ? normalize(toCam) : float2(0.0, 1.0);
        const float3 right = float3(toCam.y, 0.0, -toCam.x) * (fract(rank * 7.31) < 0.5 ? -1.0 : 1.0);
        worldPos.xyz = origin + right * (local.x * length(inst.model[0].xyz)) +
                       float3(0.0, local.y * length(inst.model[1].xyz), 0.0);
    }
    // it shrinks into its root across the fade band, and across the thinning band the higher ranks go first while the
    // rest grow a little: the field thins away instead of ending at a line
    if (grass) {
        const float d = distance(origin, camera.cameraPosition);
        float k = 1.0 - smoothstep(draw.grassFade.x, draw.grassFade.y, d);
        if (draw.grassFade.w > draw.grassFade.z) k *= smoothstep(draw.grassFade.z, draw.grassFade.w, d);
        if (draw.grassThin.y > draw.grassThin.x) {
            const float t = smoothstep(draw.grassThin.x, draw.grassThin.y, d);
            const float keep = mix(1.0, draw.grassThin.z, t);
            k *= (1.0 - smoothstep(keep - 0.1, keep, rank)) * mix(1.0, draw.grassThin.w, t);
        }
        worldPos.xyz = origin + (worldPos.xyz - origin) * k;
    }
    if (inst.flags & MaterialFlag_Wind) worldPos.xz += windSway(worldPos.xyz, origin.y, grass, camera);
    // on a slope every blade stands on the ground under it, not on a level plane through the origin
    if (grass && !clutter) {
        const float ny = sqrt(max(1.0 - dot(groundXZ, groundXZ), 0.05));
        worldPos.y -= dot(groundXZ, worldPos.xz - origin.xz) / ny;
    }

    out.position = camera.viewProjection * worldPos;
    out.worldPosition = worldPos.xyz;
    out.worldNormal = normalize((inst.normalMatrix * float4(v.normal, 0.0)).xyz);
    out.worldTangent = (inst.flags & MaterialFlag_UvBlend)
                           ? float3(v.tangent)
                           : normalize((inst.model * float4(float3(v.tangent), 0.0)).xyz);
    out.texcoord = v.texcoord;
    out.vertexColor = v.color;
    out.origin = origin;
    out.albedo = inst.albedo.xyz;
    out.metallic = inst.metallic;
    out.roughness = inst.roughness;
    out.opacity = inst.opacity;
    out.flags = inst.flags;
    out.emission = inst.emission.xyz;
    out.textureFlags = inst.textureFlags;
    out.groundXZ = groundXZ;
    out.wet = grass ? 0.0 : saturate(inst.rowData[2]);
    // FLAG_SIGNAL_STATE: a traffic signal's state rides the bottom row (0 none, 1 green, 2 amber, 3 red). The lens of
    // that colour glows; the others are dark glass. The colours are street_kit::emitTrafficSignal's.
    if (inst.flags & MaterialFlag_SignalState) {
        const float3 kLens[3] = {float3(0.12, 0.72, 0.28), float3(0.85, 0.62, 0.10), float3(0.85, 0.12, 0.10)};
        const int state = int(inst.rowData[0] + 0.5);
        const float3 paint = float3(v.color);
        for (int lens = 0; lens < 3; ++lens) {
            if (any(abs(paint - kLens[lens]) >= 0.03)) continue;
            if (state == lens + 1) out.emission = paint * 6.0;
            else out.vertexColor = paint * 0.06;
        }
    }
    // FLAG_LAMP_STATE (ADR-0342; mesh.vert's twin): a vehicle's lamps are lenses in its body, tagged by role in their u
    // (u = -1000 - role: 1 head, 2 tail, 3 indicator, 4 marker), and the lamps lit ride the bottom row as a mask (1
    // head, 2 brake, 4 left indicator lit, 8 right). +x is the left.
    const uint mask = (inst.flags & MaterialFlag_LampState) ? uint(inst.rowData[0] + 0.5) : 0u;
    const float u = v.texcoord[0];
    if (mask != 0u && u < -1000.5) {
        const int role = int(-1000.0 - u + 0.5);
        const float x = v.position[0];
        const bool blink = (x > 0.05 && (mask & 4u) != 0u) || (x < -0.05 && (mask & 8u) != 0u);
        const float3 amber = float3(1.0, 0.52, 0.04), red = float3(1.0, 0.05, 0.03);
        float3 c = float3(0.0);
        float gain = 0.0;
        if (role == 1) {
            if (blink) { c = amber; gain = 2.2; }
            else if ((mask & 1u) != 0u) { c = float3(1.0, 0.97, 0.86); gain = 2.2; }
        } else if (role == 2) {
            if (blink) { c = amber; gain = 2.2; }
            else if ((mask & 2u) != 0u) { c = red; gain = 2.4; }
            else if ((mask & 1u) != 0u) { c = red; gain = 0.6; }
        } else if (role == 3) {
            if (blink) { c = amber; gain = 2.2; }
        } else if (role == 4) {
            if ((mask & 1u) != 0u) { c = amber; gain = 1.0; }
        }
        if (gain > 0.0) { out.vertexColor = c * 0.12; out.emission = c * gain; }
    }
    // FLAG_IMPOSTOR_VIEWS (forest.h appendImpostorViews): one card a tree, turned to the camera about the tree's centre --
    // upright while the camera is near the horizon, tipping back as it climbs. Its vertex carries data in every slot:
    // the corner in the uv, the window and yaw in the tangent, its pictures' place in the normal and the colour's g.
    // Follows shaders/vulkan/mesh.vert at cc84070.
    if (inst.flags & MaterialFlag_ImpostorViews) {
        const float2 corner = v.texcoord;
        const float3 window = float3(v.tangent), place = float3(v.normal);
        const float3 shade = float3(v.color);
        const float3 reach = float3(corner.x * window.x, corner.y * window.y, corner.x * window.x);
        const float3 centre = (inst.model * float4(local - reach, 1.0)).xyz;
        const float3 toCam = normalize(camera.cameraPosition - centre);
        float3 right = cross(float3(0.0, 1.0, 0.0), toCam);
        right = dot(right, right) > 1e-6 ? normalize(right)
                                         : float3(camera.view[0][0], camera.view[1][0], camera.view[2][0]);
        const float3 up = cross(toCam, right);
        out.worldPosition = centre + right * (corner.x * window.x) + up * (corner.y * window.y);
        out.position = camera.viewProjection * float4(out.worldPosition, 1.0);
        out.worldNormal = toCam;
        out.worldTangent = window;
        out.texcoord = place.xy;
        out.groundXZ = float2(place.z, shade.y);
        out.origin = centre;
        out.vertexColor = float3(shade.x);
    }
    return out;
}

vertex FragmentData vertexMainInstanced(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& camera [[buffer(1)]],
    const device GPUInstanceData* instances [[buffer(2)]],
    constant DrawUniforms& draw [[buffer(3)]],
    uint vid [[vertex_id]],
    uint iid [[instance_id]]
) {
    return instancedVertex(vertexAt(vertices, vertexFloats, vid), camera, instances[iid], draw);
}

// A crowd body (crowd.metal): the kind's material, at the row the GPU gave it.
vertex FragmentData vertexCrowd(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& camera [[buffer(1)]],
    constant GPUInstanceData& kind [[buffer(2)]],
    constant DrawUniforms& draw [[buffer(3)]],
    device const float4x4* rows [[buffer(6)]],
    constant CrowdBody& body [[buffer(7)]],
    uint vid [[vertex_id]],
    uint row [[instance_id]]
) {
    return instancedVertex(crowdVertex(vertexAt(vertices, vertexFloats, vid), body, rows, row), camera, crowdInstance(kind, rows, row), draw);
}

// What every lit fragment stage is bound, whatever it draws, and the same handed on to shadeSurface.
#define LIT_BINDINGS                                      \
    constant CameraUniforms& camera [[buffer(1)]],        \
    device const LightUniforms& lightData [[buffer(4)]],  \
    constant ShadowUniforms& shadowData [[buffer(5)]],    \
    constant ProbeUniforms& probeParams [[buffer(6)]],    \
    device const GPUReflectionProbe* probes [[buffer(7)]],\
    constant EnvUniforms& env [[buffer(8)]],              \
    constant DrawUniforms& draw [[buffer(9)]],            \
    constant GroundUniforms& ground [[buffer(10)]],       \
    constant ClusterUniforms& clusters [[buffer(11)]],    \
    device const GPUClusterLight* lamps [[buffer(12)]],   \
    device const uint* lampCells [[buffer(13)]],          \
    device const uint* lampIndices [[buffer(14)]],        \
    constant RainUniforms& rainState [[buffer(15)]],      \
    device const GiState& giState [[buffer(16)]],         \
    device const float4* giSlots [[buffer(17)]],          \
    device const ReflectProbes& reflectProbes [[buffer(18)]], \
    texturecube_array<float> reflectLight [[texture(26)]], \
    depth2d_array<float> shadowMap [[texture(0)]],        \
    texturecube_array<float> cubemapArray [[texture(1)]], \
    texture2d<float> brdfLUT [[texture(2)]],              \
    texture2d<float> albedoMap [[texture(3)]],            \
    texture2d<float> metalRoughMap [[texture(4)]],        \
    texture2d<float> normalMap [[texture(5)]],            \
    texture2d<float> aoMap [[texture(6)]],                \
    texture2d<float> emissiveMap [[texture(7)]],          \
    texturecube<float> prefilteredEnv [[texture(8)]],     \
    texturecube<float> irradianceEnv [[texture(9)]],      \
    texture2d<float> giLight [[texture(24)]],             \
    texture2d<float> giReach [[texture(25)]],             \
    texture2d<float> groundNormalMap [[texture(12)]],     \
    texture2d<float> groundCoverMap [[texture(13)]],      \
    texture2d<float> groundMacroMap [[texture(14)]],      \
    texture3d<float> airLight [[texture(15)]],            \
    texture3d<float> airThrough [[texture(16)]],          \
    texture2d<float> cloudMap [[texture(17)]],            \
    texture2d<float> occlusionMap [[texture(18)]],        \
    depth2d<float> rainMap [[texture(19)]],               \
    texture2d<float> rainLight [[texture(20)]],           \
    texture2d<float> groundHorizonMap [[texture(21)]],    \
    texture2d_array<uint> glassMap [[texture(22)]],       \
    sampler shadowSampler [[sampler(0)]],                 \
    sampler envSampler [[sampler(1)]],                    \
    sampler texSampler [[sampler(2)]]
// (what a lit stage reads over the depth prepass alone: the lamps' shadows there, a block of 2x2 pixels a texel)
#define PREPASSED_BINDINGS LIT_BINDINGS, texture2d<uint> lampShadowMask [[texture(23)]]
#define LIT_ARGUMENTS LIT_ARGUMENTS_WITH(uint2(0xFFFFFFFFu))
#define PREPASSED_ARGUMENTS LIT_ARGUMENTS_WITH(lampShadowsAt(lampShadowMask, in.position.xy))
#define LIT_ARGUMENTS_WITH(shadows)                                                                                     \
    draw, camera, lightData, LampLists{&clusters, lamps, lampCells, lampIndices, shadows},                       \
    Rain{rainState, rainMap, shadowSampler, sampler2D{rainLight}, lightData,                                     \
         LampLists{&clusters, lamps, lampCells, lampIndices}, GiProbes{&giState, giSlots, giLight, giReach}},    \
    GiProbes{&giState, giSlots, giLight, giReach}, shadowData, probeParams,                                      \
    probes, env, ground, groundNormalMap, groundCoverMap, groundMacroMap, groundHorizonMap,                      \
    shadowMap, glassMap, cubemapArray, brdfLUT, albedoMap, metalRoughMap, normalMap, aoMap, emissiveMap,   \
    prefilteredEnv, irradianceEnv, airLight, airThrough, cloudMap, occlusionMap, shadowSampler, envSampler, texSampler, \
    StreetProbes{reflectProbes, reflectLight}

// (where none were traced the mask is a single texel that says so)
uint2 lampShadowsAt(texture2d<uint> mask, float2 pixel) {
    return mask.read(min(uint2(pixel) >> 1u, uint2(mask.get_width(), mask.get_height()) - 1u)).xy;
}

// Wireframe lines bypass shading and draw the flat override colour.
GBufferOut wireLine(constant CameraUniforms& camera) {
    GBufferOut wf;
    wf.color = float4(camera.wireColor.rgb, 1.0);
    wf.gbuffer = gbufNothing();
    return wf;
}

SurfaceGeometry geometryOf(VertexOut in) {
    return SurfaceGeometry{in.worldPosition, in.worldNormal, in.worldTangent, in.texcoord, in.vertexColor,
                           in.position.xy, float2(0.0), in.origin, 0.0};
}
SurfaceMaterial materialOf(VertexOut in, constant MaterialUniforms& material) {
    // Per-vertex tint (default white) modulates the material albedo — this is
    // the procedural coloration channel (e.g. terrain grass/rock by height/slope).
    // (a river's vertex colour is its speed, fade and depth, not a tint)
    const bool untinted = (material.flags & MaterialFlag_EmissiveVertexTint) != 0u ||
                          ((material.flags >> 8) & 0xFFu) == SURF_RIVER;
    return SurfaceMaterial{untinted ? material.albedo : material.albedo * in.vertexColor, material.metallic,
                           material.roughness, material.opacity, material.flags, material.emission,
                           material.textureFlags};
}
SurfaceGeometry geometryOf(FragmentData in) {
    return SurfaceGeometry{in.worldPosition, in.worldNormal, in.worldTangent, in.texcoord, in.vertexColor,
                           in.position.xy, in.groundXZ, in.origin, in.wet};
}
SurfaceMaterial materialOf(FragmentData in) {
    const bool untinted = (in.flags & MaterialFlag_EmissiveVertexTint) != 0u;
    return SurfaceMaterial{untinted ? in.albedo : in.albedo * in.vertexColor, in.metallic, in.roughness,
                           in.opacity, in.flags, in.emission, in.textureFlags};
}

fragment GBufferOut fragmentMain(VertexOut in [[stage_in]], constant MaterialUniforms& material [[buffer(3)]],
                                 LIT_BINDINGS) {
    if (camera.wireColor.w > 0.5) return wireLine(camera);
    return shadeSurface(geometryOf(in), materialOf(in, material), LIT_ARGUMENTS);
}

fragment GBufferOut fragmentMainInstanced(FragmentData in [[stage_in]], LIT_BINDINGS) {
    if (camera.wireColor.w > 0.5) return wireLine(camera);
    return shadeSurface(geometryOf(in), materialOf(in), LIT_ARGUMENTS);
}

// A REFLECTION PROBE'S FACE (ADR-0372): the same surfaces, kept unlit. The ground and water, then everything else.
fragment ProbeTexel fragmentProbeCapture(VertexOut in [[stage_in]], constant MaterialUniforms& material [[buffer(3)]],
                                         LIT_BINDINGS) {
    ProbeTexel texel;
    shadeSurface(geometryOf(in), materialOf(in, material), LIT_ARGUMENTS, &texel);
    return texel;
}
fragment ProbeTexel fragmentProbeCaptureInstanced(FragmentData in [[stage_in]], LIT_BINDINGS) {
    ProbeTexel texel;
    shadeSurface(geometryOf(in), materialOf(in), LIT_ARGUMENTS, &texel);
    return texel;
}

// THE LIT PASS OVER A DEPTH PREPASS: the same two, but [[early_fragment_tests]] runs the Equal depth test BEFORE this
// expensive shader, so each pixel is shaded once, by the surface that won the prepass. (shadeSurface can discard, which
// otherwise puts the test after it.) These draws write no depth, so testing first is safe: what the prepass kept, it
// kept by the same cuts.
[[early_fragment_tests]]
fragment GBufferOut fragmentMainPrepassed(VertexOut in [[stage_in]], constant MaterialUniforms& material [[buffer(3)]],
                                          PREPASSED_BINDINGS) {
    return shadeSurface(geometryOf(in), materialOf(in, material), PREPASSED_ARGUMENTS);
}

[[early_fragment_tests]]
fragment GBufferOut fragmentMainInstancedPrepassed(FragmentData in [[stage_in]], PREPASSED_BINDINGS) {
    if (camera.wireColor.w > 0.5) return wireLine(camera);
    return shadeSurface(geometryOf(in), materialOf(in), PREPASSED_ARGUMENTS);
}

// ...and the same for a plain thing (shadeSurface), nearly everything in a city
[[early_fragment_tests]]
fragment GBufferOut fragmentPlainInstancedPrepassed(FragmentData in [[stage_in]], PREPASSED_BINDINGS) {
    if (camera.wireColor.w > 0.5) return wireLine(camera);
    return shadeSurface<true>(geometryOf(in), materialOf(in), PREPASSED_ARGUMENTS);
}
