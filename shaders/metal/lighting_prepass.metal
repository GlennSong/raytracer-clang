// THE DEPTH PREPASS (ADR-0651): the near opaque scene drawn once before the lit pass, writing its depth, its normals (for
// the ambient occlusion) and how far each point has moved on the screen (for the temporal passes, ADR-0662). The lit pass
// then draws the same things where the depth is EQUAL, so each pixel is shaded once.
// Follows shaders/vulkan/mesh.vert and the DEPTH_PREPASS part of mesh.frag at cc84070.

// THE CUTS, for every pass that draws depth alone: the same ones the lit pass makes, by the same functions. A pixel cut
// in one and not the other is a hole. (FLAG_FRONT_ONLY is cut by the lit pass's own bumped normal, which is not worked
// out here: the renderer leaves those draws out of the prepass.)
bool cutAway(uint flags, uint textureFlags, float3 worldPosition, float3 worldNormal, float3 worldTangent,
             float2 texcoord, float3 origin, float2 groundXZ, float2 pixel, constant DrawUniforms& draw,
             constant CameraUniforms& camera, texture2d<float> albedoMap, texture2d<float> normalMap, sampler s) {
    const float3 posDx = dfdx(worldPosition), posDy = dfdy(worldPosition);
    const float3 toEye = camera.cameraPosition - worldPosition;
    // (kept for the end: the pictures below are read by their slope over the whole 2x2 of pixels, so none may leave early)
    const bool faded = outsideLodBand(flags, draw.lodBand, length(toEye), pixel);
    if (flags & MaterialFlag_ImpostorViews) {
        const ImpostorCard card = impostorCard(origin, worldTangent, texcoord, groundXZ);
        return faded || impostorCut(impostorSample(card, albedoMap, normalMap, s, worldPosition, posDx, posDy,
                                                   camera.cameraPosition, false)) < 0.5;
    }
    // (a triplanar material's picture is no outline: featureTriplanar takes it before the cut is asked)
    if (!(textureFlags & 1u) || !(flags & MaterialFlag_AlphaTest) || (flags & MaterialFlag_InteriorMap) ||
        draw.featureMap.x > 0.0) return faded;
    const float mip = albedoMap.calculate_clamped_lod(s, texcoord);
    float a = albedoMap.sample(s, texcoord).a;
    if (flags & MaterialFlag_UvBlend)
        a = mix(a, albedoMap.sample(s, worldTangent.xy).a, clamp(worldTangent.z, 0.0, 1.0));
    return faded || leafCut(a, mip, flags, textureFlags, worldNormal, cross(posDx, posDy), toEye) < 0.5;
}

// Depth alone, for the alpha-cut things the prepass left out (grass, far leaves): drawn just before they are lit, inside
// the lit pass, for the same reason.
fragment void fragmentFoliageDepthInstanced(
    FragmentData in [[stage_in]],
    constant CameraUniforms& camera [[buffer(1)]],
    constant DrawUniforms& draw [[buffer(9)]],
    texture2d<float> albedoMap [[texture(3)]],
    texture2d<float> normalMap [[texture(5)]],
    sampler texSampler [[sampler(2)]]
) {
    if (cutAway(in.flags, in.textureFlags, in.worldPosition, in.worldNormal, in.worldTangent, in.texcoord, in.origin,
                in.groundXZ, in.position.xy, draw, camera, albedoMap, normalMap, texSampler)) discard_fragment();
}

// --- The vertex stages: the lit pass's own, and where the point stood last frame ---

// (the ground stands still. A node's morph with the camera's distance is not counted: it is slow, and mostly level)
vertex PrepassData prepassVertexTerrain(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& camera [[buffer(1)]],
    constant TerrainUniforms& terrain [[buffer(2)]],
    uint vid [[vertex_id]]
) {
    const VertexOut at = terrainVertex(vertices, vertexFloats, camera, terrain, vid);
    return PrepassData{at.position, at.worldPosition, float3(0.0), at.worldNormal, at.worldTangent, at.texcoord,
                       at.origin, float2(0.0), 0u, 0u};
}

vertex PrepassData prepassVertexInstanced(
    const device float* vertices [[buffer(0)]],
    constant uint& vertexFloats [[buffer(RT_VERTEX_FLOATS_SLOT)]],
    constant CameraUniforms& camera [[buffer(1)]],
    const device GPUInstanceData* instances [[buffer(2)]],
    constant DrawUniforms& draw [[buffer(3)]],
    constant CameraUniforms& last [[buffer(4)]],
    const device float4x4* lastModels [[buffer(5)]],
    constant uint& lastPointsAt [[buffer(6)]],   // a mesh that follows bones: where last frame's points are in `vertices`; 0: none
    uint vid [[vertex_id]],
    uint iid [[instance_id]]
) {
    const GPUInstanceData inst = instances[iid];
    const FragmentData at = instancedVertex(vertexAt(vertices, vertexFloats, vid), camera, inst, draw);
    // It has moved if its model has, its bones have moved it, or the wind has. (a far tree's card turns with the camera,
    // about a tree that stands still)
    float3 moved = float3(0.0);
    const bool windy = (inst.flags & MaterialFlag_Wind) != 0u;
    if ((inst.lastModel != 0u || windy || lastPointsAt != 0u) && !(inst.flags & MaterialFlag_ImpostorViews)) {
        const float4x4 lastModel = inst.lastModel != 0u ? lastModels[inst.lastModel - 1u] : inst.model;
        const float3 point = lastPointsAt != 0u ? positionAt(vertices + lastPointsAt, 3u, vid) : positionAt(vertices, vertexFloats, vid);
        float3 before = (lastModel * float4(point, 1.0)).xyz;
        if (windy) before.xz += windSway(before, lastModel[3].y, (inst.flags & MaterialFlag_Grass) != 0u, last);
        moved = before - at.worldPosition;
    }
    return PrepassData{at.position, at.worldPosition, moved, at.worldNormal, at.worldTangent, at.texcoord, at.origin,
                       at.groundXZ, inst.flags, inst.textureFlags};
}

// A crowd body: where it was is its last row, and its pose then.
vertex PrepassData prepassVertexCrowd(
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
    const Vertex v = vertexAt(vertices, vertexFloats, vid);
    const FragmentData at = instancedVertex(crowdVertex(v, body, rows, row), camera, crowdInstance(kind, rows, row), draw);
    float4 was = float4(float3(v.position), 1.0);
    if (body.skinned != 0u) was = crowdSkin(rows, crowdPoseOf(body, row, true), v.texcoord) * was;
    const float3 before = (crowdModel(rows, body.runRows + row) * float4(was.xyz, 1.0)).xyz;
    return PrepassData{at.position, at.worldPosition, before - at.worldPosition, at.worldNormal, at.worldTangent, at.texcoord,
                       at.origin, at.groundXZ, at.flags, at.textureFlags};
}

// --- The fragment stages: one that cuts, and one for what is solid (nothing to cut lets the GPU skip hidden pixels) ---

PrepassOut prepassSurface(PrepassData in, constant CameraUniforms& camera, constant CameraUniforms& last) {
    PrepassOut out;
    // the surface's own normal, turned to the viewer (a leaf shows both its faces)
    float3 n = normalize(in.worldNormal);
    if (dot(n, camera.cameraPosition - in.worldPosition) < 0.0) n = -n;
    out.surface = prepassEncode(n, (in.textureFlags & 8u) != 0u, in.origin);
    // How far this point moved on the screen since last frame: the camera's motion and its own. With both still, the two
    // are worked from equal matrices and one point, so it is exactly zero.
    const float4 now = camera.viewProjectionNoJitter * float4(in.worldPosition, 1.0);
    const float4 before = last.viewProjectionNoJitter * float4(in.worldPosition + in.moved, 1.0);
    const float2 here = now.xy / now.w, there = before.w > 1e-6 ? before.xy / before.w : here;
    out.motion = (here - there) * float2(0.5, -0.5);
    return out;
}

fragment PrepassOut fragmentPrepass(
    PrepassData in [[stage_in]],
    constant CameraUniforms& camera [[buffer(1)]],
    constant CameraUniforms& last [[buffer(2)]]
) {
    return prepassSurface(in, camera, last);
}

fragment PrepassOut fragmentPrepassCut(
    PrepassData in [[stage_in]],
    constant CameraUniforms& camera [[buffer(1)]],
    constant CameraUniforms& last [[buffer(2)]],
    constant DrawUniforms& draw [[buffer(9)]],
    texture2d<float> albedoMap [[texture(3)]],
    texture2d<float> normalMap [[texture(5)]],
    sampler texSampler [[sampler(2)]]
) {
    if (cutAway(in.flags, in.textureFlags, in.worldPosition, in.worldNormal, in.worldTangent, in.texcoord, in.origin,
                in.groundXZ, in.position.xy, draw, camera, albedoMap, normalMap, texSampler)) discard_fragment();
    return prepassSurface(in, camera, last);
}
