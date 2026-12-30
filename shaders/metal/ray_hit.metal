// WHAT A RAY MEETS IN THE NEAR SCENE, SHADED (ADR-0376): the triangle's own colour and material and its geometric normal,
// lit by the frame's lights as the lit pass lights a surface, the sun's shadow by another ray through the same scene, and
// the light from all round given by the caller.
// Follows shaders/vulkan/rt_hit.glsl at bda3be99. What differs: a front-only pane is culled by the hardware (ray_scene.h),
// and the pane nearest the sun is found by tracing from the sun's end, where it is the first one met.

// One an instance, in the top level's order (RaySurface, shader_types.h). Masks: RayScene::SOLID, GLASS, CUTOUT.
constant uint RAY_GLASS = 0x02u, RAY_CUTOUT = 0x04u;
constant uint RAY_OPAQUE = RAY_SOLID | RAY_CUTOUT;   // (a leaf card is solid to every ray but a lamp's)

using SceneTracer = raytracing::intersector<raytracing::triangle_data, raytracing::instancing, raytracing::world_space_data>;
using SceneHit = SceneTracer::result_type;

SceneTracer sceneTracer(bool any, raytracing::triangle_cull_mode cull) {
    SceneTracer tracer;
    tracer.accept_any_intersection(any);
    tracer.assume_geometry_type(raytracing::geometry_type::triangle);
    tracer.force_opacity(raytracing::forced_opacity::opaque);
    tracer.set_triangle_front_facing_winding(winding::clockwise);
    tracer.set_triangle_cull_mode(cull);
    return tracer;
}

// The hit's surface: where it is, its normal toward the ray, its albedo, material and glow
struct HitSurface {
    float3 P, N, albedo, emission;
    float metallic, rough;
    bool back;     // the ray met the face's back
    bool indoor;   // a room's surface: the sky that reaches it is the rooms'
};

struct RayWorld {
    raytracing::instance_acceleration_structure scene;
    device const RaySurface* surfaces;
    device const LightUniforms& lightData;
    LampLists lamps;       // (the ones round the camera, whatever way it faces: `aroundCamera`)
    thread Rain& rain;
    texture2d<float> cloudMap;

    // Does a hit take this of the scene pass's look? (LightUniforms::glass; `overlay hitlook`, ADR-0640)
    bool takes(uint bit) const { return (uint(lightData.glass.w) & bit) != 0u; }

    // A picture's colour over a patch `wide` across, in its own 0..1
    static float3 pictureAt(texture2d<float> picture, float2 uv, float wide) {
        constexpr sampler tiled(filter::linear, mip_filter::linear, address::repeat);
        const float texels = wide * float(max(picture.get_width(), picture.get_height()));
        return picture.sample(tiled, uv, level(log2(max(texels, 1.0)))).rgb;
    }


    // WHAT OF THE SUN REACHES p: nothing past anything solid; through glass, the outermost pane's share of it less what
    // its face mirrors at that angle -- the glass map's rule (shadows.metal), so that a hit and the screen agree
    float3 sunThrough(float3 p, float3 n, float3 toSun) const {
        const float reach = 2000.0;
        const float3 from = p + n * 0.05;
        const SceneTracer solid = sceneTracer(true, raytracing::triangle_cull_mode::back);
        if (solid.intersect(raytracing::ray(from, toSun, 0.01, reach), scene, RAY_OPAQUE).type != raytracing::intersection_type::none)
            return float3(0.0);
        const SceneTracer panes = sceneTracer(false, raytracing::triangle_cull_mode::front);   // (it runs the other way)
        const SceneHit pane = panes.intersect(raytracing::ray(from + toSun * reach, -toSun, 0.0, reach - 0.01), scene, RAY_GLASS);
        if (pane.type == raytracing::intersection_type::none) return float3(1.0);
        device const RaySurface& s = surfaces[pane.instance_id];
        const uint t = pane.primitive_id * 3u;
        const float3 p0 = positionAt(s.vertices, s.vertexFloats, s.indices[t]);
        const float3 e1 = positionAt(s.vertices, s.vertexFloats, s.indices[t + 1u]) - p0, e2 = positionAt(s.vertices, s.vertexFloats, s.indices[t + 2u]) - p0;
        const float3 facing = cross(pane.object_to_world_transform * float4(e1, 0.0), pane.object_to_world_transform * float4(e2, 0.0));
        const float size = length(facing);
        const float cosine = size > 1e-12 ? abs(dot(facing / size, toSun)) : 1.0;
        const float mirrored = 0.04 + 0.96 * metal::pow(1.0 - saturate(cosine), 5.0);
        return float3(saturate((1.0 - 0.4 * saturate(s.opacity)) * (1.0 - mirrored)));
    }

    // `spread`: how much wider what the ray stands for grows with each metre it goes, which is how blurred a picture it reads
    HitSurface surfaceAt(SceneHit hit, float3 dir, float spread) const {
        device const RaySurface& s = surfaces[hit.instance_id];
        const uint t = hit.primitive_id * 3u;
        const uint i[3] = {s.indices[t], s.indices[t + 1u], s.indices[t + 2u]};
        const float2 bc = hit.triangle_barycentric_coord;
        const float w[3] = {1.0 - bc.x - bc.y, bc.x, bc.y};
        float3 at[3], tint = float3(0.0);
        float2 uv = float2(0.0), uvs[3];
        for (int k = 0; k < 3; ++k) {
            const Vertex v = vertexAt(s.vertices, s.vertexFloats, i[k]);
            at[k] = hit.object_to_world_transform * float4(float3(v.position), 1.0);
            uvs[k] = float2(v.texcoord);
            uv += uvs[k] * w[k];
            tint += float3(v.color) * w[k];
        }
        HitSurface h;
        h.P = at[0] * w[0] + at[1] * w[1] + at[2] * w[2];
        // (front faces wind clockwise seen from their normal's side, so this cross points into the surface)
        const float3 across = cross(at[1] - at[0], at[2] - at[0]);
        const float3 into = normalize(across);
        h.back = dot(into, dir) < 0.0;
        h.N = h.back ? into : -into;
        h.albedo = s.albedoRough.rgb * tint;
        h.emission = s.emissionMetal.rgb * ((s.flags & MaterialFlag_EmissiveVertexTint) ? tint : float3(1.0)) * lightData.skyPhysical3.y;
        h.metallic = saturate(s.emissionMetal.w);
        h.rough = clamp(s.albedoRough.w, 0.04, 1.0);
        h.indoor = (s.flags & MaterialFlag_Indoor) != 0u;
        const uint id = (s.flags >> 8u) & 0xFFu;
        const bool pictures = takes(8u);
        if (pictures) {
            // As wide as the ray has grown, and no wider than the triangle: past it, a picture that holds a whole model's
            // parts side by side would blend one into the next
            const float2 u = uvs[1] - uvs[0], v = uvs[2] - uvs[0];
            const float area = max(length(across), 1e-12);
            const float wide = min(spread * hit.distance, sqrt(area)) * sqrt(abs(u.x * v.y - u.y * v.x) / area);
            if (!is_null_texture(s.color)) h.albedo *= pictureAt(s.color, uv, wide);
            if (!is_null_texture(s.finish)) {   // (as shadeSurface takes it)
                const float3 finish = pictureAt(s.finish, uv, wide);
                h.rough = clamp(h.rough * mix(1.0, finish.g, h.indoor ? 0.25 : 1.0), 0.04, 1.0);
                h.metallic = saturate(h.metallic * finish.b);
            }
            if (!is_null_texture(s.glow)) h.emission *= pictureAt(s.glow, uv, wide);
        }
        if (takes(1u) && SURF_IS_ANALYTIC(id) && !(pictures && !is_null_texture(s.color))) h.albedo = hit_surfaces::surfaceAlbedo(id, h.albedo, h.P, h.N, uv);
        // the wet darkens it, as on the screen (not the film nor the puddles)
        if (takes(2u) && rain.g.wet.x > 0.0 && !h.indoor && id != RT_SURFACE_WATER && id != RT_SURFACE_RIVER) {
            const float wet = rain.g.wet.x * rain.rainOpen(h.P, h.N);
            if (wet > 0.001)
                h.albedo *= mix(1.0, rain.g.wet.y, smoothstep(0.0, rain.g.wet.z, wet) * rain.porosityOf(id, s.flags, h.metallic, h.rough).x);
        }
        return h;
    }

    // The sky's light on it: the open sky's outdoors, the rooms' indoors
    float3 skyFill(HitSurface h) const { return h.indoor ? indoorSkyFill(lightData) : skyIrradianceSH(lightData, h.N); }

    // Lit: the frame's lights, `indirect` on its diffuse part, and its glow
    float3 shade(HitSurface h, float3 dir, float3 indirect) const {
        float3 sun = float3(1.0);
        if (lightData.lightCount > 0 && lightData.lights[0].type == LightType_Directional) {
            const float3 toSun = normalize(lightData.lights[0].direction);
            if (dot(h.N, toSun) > 0.0)
                sun = sunThrough(h.P, h.N, toSun) * cloudShadowOn(sampler2D{cloudMap}, lightData.cloudShadow, lightData.cloudShadow2,
                                                                  lightData.cloudTypeBase, lightData.cloudTypeMid, h.P, toSun);
        }
        const float3 f0 = mix(float3(0.04), h.albedo, h.metallic);
        return evaluateLighting(h.P, h.N, -dir, h.albedo, h.metallic, h.rough, f0, lightData, lamps, sun, 0.0) +
               h.albedo * (1.0 - h.metallic) * indirect + h.emission;
    }
};
