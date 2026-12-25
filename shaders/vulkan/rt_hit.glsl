// A RAY'S HIT IN THE NEAR SCENE, SHADED (ADR-0376; shared since ADR-0627 by the reflection rays, rt_reflect.comp, and
// the light probes' rays, gi_update.comp): the surface's own triangle -- its vertex colour and material, its geometric
// normal -- lit by the frame's lights as the scene pass lights a surface (evaluateLighting), the sun's shadow by a ray
// through the same scene and the clouds', and its indirect light from `indirect` (the sky's harmonics, or the probes').
// The includer #defines RT_SCENE_BINDING and RT_INSTS_BINDING (set 1) before including this: the top level and the
// instances' rows are declared here.

layout(buffer_reference, std430, buffer_reference_align = 4) readonly buffer Words { uint w[]; };

// (a hit has no screen footprint: the ground's layers and the procedural surfaces are read at their averages)
#ifndef TERRAIN_NO_DERIVATIVES
#define TERRAIN_NO_DERIVATIVES
#endif
#define SURF_NO_DERIVATIVES
#include "terrain_albedo.glsl"
#include "surface_ids.glsl"
#include "surfaces.glsl"

// WHAT A HIT TAKES OF THE SCENE PASS'S LOOK (ADR-0640; the caller sets it, as lightMinDist): bit 1 its procedural
// surface's colour (surfaces.glsl: brick red, asphalt grey), 2 the wet's darkening (lighting_common's one rule), 4 the
// lights round the camera by the world grid. All on unless an A/B (RT_GI_HIT_SURFACES=0, RT_GI_HIT_WET=0,
// RT_GI_HIT_WORLD_LIGHTS=0) turns one off.
uint rtHitLook = 7u;

// one per top-level instance (its custom index): the mesh's buffers and the instance's material
struct RtInst {
    vec4 albedoRough;     // rgb albedo, a roughness
    vec4 emissionMetal;   // rgb emission, a metallic
    uvec2 vertices;       // device addresses
    uvec2 indices;
    uint strideWords;     // 8: the 32-byte packed vertex, 14: the 56-byte full one
    uint packed;
    uint flags;           // RenderMaterial flags (32: emission tinted by the vertex colour)
    uint opacityBits;     // the material's opacity, a float's bits (ADR-0648: below 1, glass)
};
// THE RAY MASK BITS (ADR-0648; RtScene::kSolid / kGlass / kCutout): every ray but a light probe's traces the solid ones
// only, so a reflection and the sun see through glass; a probe's ray stops at glass too (gi_update.comp). The alpha-cut
// parts (leaf cards) are solid to every ray but a lamp's shadow ray (ADR-0667): no ray cuts a card to its leaves, and a
// whole card's quad is too much shadow under a lamp a few metres away; RT_MASK_OPAQUE is "solid" as it always was
const uint RT_MASK_SOLID = 0x01u, RT_MASK_GLASS = 0x02u, RT_MASK_CUTOUT = 0x04u;
const uint RT_MASK_OPAQUE = RT_MASK_SOLID | RT_MASK_CUTOUT;

layout(set = 1, binding = RT_SCENE_BINDING) uniform accelerationStructureEXT nearScene;
layout(std430, set = 1, binding = RT_INSTS_BINDING) readonly buffer RtInsts { RtInst inst[]; };

vec3 rtVertexPos(Words vb, uint stride, uint v) {
    uint b = v * stride;
    return vec3(uintBitsToFloat(vb.w[b]), uintBitsToFloat(vb.w[b + 1]), uintBitsToFloat(vb.w[b + 2]));
}

// A FRONT-FACE-ONLY PANE (RenderMaterial::FLAG_FRONT_ONLY: a facade's exterior window) is not there from behind, for a
// ray as for the eye -- from inside a room the facade's pane is skipped and the room's own clear pane shows out. Such
// instances are built non-opaque (RtScene::Instance::frontOnly), so the trace hands each of their triangles here: kept
// when the ray meets its front (the engine's front faces wind clockwise from their normal's side, as rtSurfaceAt reads
// them). Every trace runs its loop through RT_TRACE. (Before, a probe's ray from a room met the pane's back and took it
// for the inside of a wall: no daylight through any window -- the black office ceilings, 2026-12-05.)
bool rtCandidateFacesRay(rayQueryEXT q, vec3 dir) {
    const int id = rayQueryGetIntersectionInstanceCustomIndexEXT(q, false);
    const int prim = rayQueryGetIntersectionPrimitiveIndexEXT(q, false);
    const mat4x3 o2w = rayQueryGetIntersectionObjectToWorldEXT(q, false);
    RtInst I = inst[id];
    Words ib = Words(I.indices);
    Words vb = Words(I.vertices);
    uint i0 = ib.w[prim * 3], i1 = ib.w[prim * 3 + 1], i2 = ib.w[prim * 3 + 2];
    vec3 w0 = o2w * vec4(rtVertexPos(vb, I.strideWords, i0), 1.0), w1 = o2w * vec4(rtVertexPos(vb, I.strideWords, i1), 1.0),
         w2 = o2w * vec4(rtVertexPos(vb, I.strideWords, i2), 1.0);
    return dot(cross(w1 - w0, w2 - w0), dir) > 0.0;
}
#define RT_TRACE(q, dir) \
    while (rayQueryProceedEXT(q)) \
        if (rayQueryGetIntersectionTypeEXT(q, false) == gl_RayQueryCandidateIntersectionTriangleEXT && rtCandidateFacesRay(q, dir)) \
            rayQueryConfirmIntersectionEXT(q)
// ...its texture coordinates (the packed vertex's at bytes 20-27, the full one's at 36-43)
vec2 rtVertexUV(Words vb, uint stride, uint packed, uint v) {
    uint b = v * stride + (packed != 0u ? 5u : 9u);
    return vec2(uintBitsToFloat(vb.w[b]), uintBitsToFloat(vb.w[b + 1]));
}
vec3 rtVertexColor(Words vb, uint stride, uint packed, uint v) {
    uint b = v * stride;
    if (packed != 0u) return unpackUnorm4x8(vb.w[b + 7]).rgb;   // byte 28: unorm8 tint
    return vec3(uintBitsToFloat(vb.w[b + 11]), uintBitsToFloat(vb.w[b + 12]), uintBitsToFloat(vb.w[b + 13]));
}

// WHAT OF THE SUN REACHES p: 0 behind anything solid in the near scene (beyond it, the cascades' word is not available
// here); through glass, the pane nearest the sun's transmittance less what its face reflects at the sun's angle --
// mesh_shadow_glass.frag's rule for the screen's sun (ADR-0658), so a probe and the screen agree on a sun patch behind
// a window (ADR-0660; until then the rays' sun passed every pane undimmed). One pane, as the glass map keeps one; a
// facade's front-only pane counts only met from its front, as every ray takes it (rtCandidateFacesRay)
vec3 rtSunThrough(vec3 p, vec3 n, vec3 toSun) {
    const vec3 o = p + n * 0.05;
    rayQueryEXT q;
    rayQueryInitializeEXT(q, nearScene, gl_RayFlagsTerminateOnFirstHitEXT, RT_MASK_OPAQUE, o, 0.01, toSun, 2000.0);
    RT_TRACE(q, toSun);
    if (rayQueryGetIntersectionTypeEXT(q, true) != gl_RayQueryCommittedIntersectionNoneEXT) return vec3(0.0);
    rayQueryEXT gq;
    rayQueryInitializeEXT(gq, nearScene, gl_RayFlagsNoOpaqueEXT, RT_MASK_GLASS, o, 0.01, toSun, 2000.0);
    float far = -1.0;
    vec3 t = vec3(1.0);
    while (rayQueryProceedEXT(gq)) {
        if (rayQueryGetIntersectionTypeEXT(gq, false) != gl_RayQueryCandidateIntersectionTriangleEXT) continue;
        const int id = rayQueryGetIntersectionInstanceCustomIndexEXT(gq, false);
        if ((inst[id].flags & 128u) != 0u && !rtCandidateFacesRay(gq, toSun)) continue;   // (FLAG_FRONT_ONLY, from behind)
        const float d = rayQueryGetIntersectionTEXT(gq, false);
        if (d <= far) continue;
        far = d;
        // (the face's cosine to the sun, either side; Schlick from glass's 4 % head-on)
        RtInst I = inst[id];
        Words ib = Words(I.indices);
        Words vb = Words(I.vertices);
        const int prim = rayQueryGetIntersectionPrimitiveIndexEXT(gq, false);
        const mat4x3 o2w = rayQueryGetIntersectionObjectToWorldEXT(gq, false);
        const uint i0 = ib.w[prim * 3], i1 = ib.w[prim * 3 + 1], i2 = ib.w[prim * 3 + 2];
        const vec3 w0 = o2w * vec4(rtVertexPos(vb, I.strideWords, i0), 1.0), w1 = o2w * vec4(rtVertexPos(vb, I.strideWords, i1), 1.0),
                   w2 = o2w * vec4(rtVertexPos(vb, I.strideWords, i2), 1.0);
        const vec3 fn = cross(w1 - w0, w2 - w0);
        const float len = length(fn);
        const float c = len > 1e-12 ? abs(dot(fn / len, toSun)) : 1.0;
        const float F = 0.04 + 0.96 * pow(1.0 - clamp(c, 0.0, 1.0), 5.0);
        t = vec3(clamp((1.0 - 0.4 * clamp(uintBitsToFloat(I.opacityBits), 0.0, 1.0)) * (1.0 - F), 0.0, 1.0));
    }
    return t;
}

// The hit's surface: where it is, its normal toward the ray, its albedo, material and glow
struct RtSurface {
    vec3 P, N, albedo, emission;
    float metallic, rough;
    bool back;   // the ray met the face's back (a probe inside geometry sees mostly these)
    bool indoor; // a room's surface (RenderMaterial::FLAG_INDOOR): its fill is the rooms' sky, not the open sky's
};
RtSurface rtSurfaceAt(int id, int prim, vec2 bc, mat4x3 o2w, vec3 dir) {
    RtInst I = inst[id];
    Words ib = Words(I.indices);
    Words vb = Words(I.vertices);
    uint i0 = ib.w[prim * 3], i1 = ib.w[prim * 3 + 1], i2 = ib.w[prim * 3 + 2];
    vec3 p0 = rtVertexPos(vb, I.strideWords, i0), p1 = rtVertexPos(vb, I.strideWords, i1), p2 = rtVertexPos(vb, I.strideWords, i2);
    vec3 w0 = o2w * vec4(p0, 1.0), w1 = o2w * vec4(p1, 1.0), w2 = o2w * vec4(p2, 1.0);
    RtSurface s;
    s.P = w0 * (1.0 - bc.x - bc.y) + w1 * bc.x + w2 * bc.y;
    // (the engine's front faces wind clockwise seen from their normal's side, MeshBuilder::emitQuad: this cross points
    // INTO the surface, so a ray meeting the front runs along it -- dot > 0 -- and one meeting the back against it)
    s.N = normalize(cross(w1 - w0, w2 - w0));
    s.back = dot(s.N, dir) < 0.0;
    if (dot(s.N, dir) > 0.0) s.N = -s.N;                       // the face the ray met
    vec3 tint = rtVertexColor(vb, I.strideWords, I.packed, i0) * (1.0 - bc.x - bc.y) +
                rtVertexColor(vb, I.strideWords, I.packed, i1) * bc.x + rtVertexColor(vb, I.strideWords, I.packed, i2) * bc.y;
    s.albedo = I.albedoRough.rgb * tint;
    // (in the physical sky's units, as the scene pass draws a glow: without the glows' scale, 0.004, every lit
    // window in a reflection was ~250x the window itself -- Glenn, 2026-11-08: "the nighttime reflections of other
    // buildings still seems really bright")
    s.emission = I.emissionMetal.rgb * ((I.flags & 32u) != 0u ? tint : vec3(1.0)) * (skyIsPhysical() ? g.skyPhysical3.z : 1.0);
    s.metallic = clamp(I.emissionMetal.a, 0.0, 1.0);
    s.rough = clamp(I.albedoRough.a, 0.04, 1.0);
    s.indoor = (I.flags & (1u << 28)) != 0u;
    // ITS PROCEDURAL SURFACE (ADR-0640): what mesh.frag paints by the surface id -- the road's markings by its road-local
    // coordinates, read off the triangle as mesh.frag's are; water and the terrain's grain stay the scene pass's
    const uint sid = (I.flags >> 8u) & 0xFFu;
    if ((rtHitLook & 1u) != 0u && SURF_IS_ANALYTIC(sid)) {
        vec2 uv = vec2(0.0);
        if (SURF_BY_MESH_UV(sid)) uv = rtVertexUV(vb, I.strideWords, I.packed, i0) * (1.0 - bc.x - bc.y) +
                             rtVertexUV(vb, I.strideWords, I.packed, i1) * bc.x + rtVertexUV(vb, I.strideWords, I.packed, i2) * bc.y;
        s.albedo = surfaceAlbedo(sid, s.albedo, s.P, s.N, uv);
    }
    // ...AND THE WET (ADR-0640: lighting_common's one rule): out under the open sky while the ground is wet, darkened as
    // the scene pass darkens it (not the film, the puddles or a person's wetness: a bounce is diffuse, ADR-0640)
    if ((rtHitLook & 2u) != 0u && g.wet.x > 0.0 && !s.indoor && sid != 12u && sid != 20u) {
        const float wet = g.wet.x * rainOpen(s.P, s.N);
        if (wet > 0.001) {
            float por, keep;
            wetPorosity(sid, I.flags, s.metallic, s.rough, por, keep);
            s.albedo *= mix(1.0, g.wet.y, wetSoak(wet, por));
        }
    }
    return s;
}

// THE SKY'S FILL at a hit, before the light probes' (ADR-0628): the open sky's light outdoors, the rooms' indoors
vec3 rtSkyFill(RtSurface s) {
    if (!skyIsPhysical()) return g.skyHorizon.rgb * 0.5;
    return s.indoor ? indoorSkyFill() : skyIrradianceSH(s.N);
}

// ...lit: the frame's lights (the sun's shadow by a ray), `indirect` (E / pi at the hit, ambient-scaled by the caller)
// on its diffuse part, and its glow
vec3 rtShade(RtSurface s, vec3 dir, vec3 indirect) {
    vec3 Vh = -dir;
    vec3 f0 = mix(vec3(0.04), s.albedo, s.metallic);
    vec3 sunShadow = vec3(1.0);
    if (g.counts.x > 0 && int(g.lights[0].typeRange.x) == 1 && dot(s.N, g.lights[0].directionInner.xyz) > 0.0)
        sunShadow = rtSunThrough(s.P, s.N, normalize(g.lights[0].directionInner.xyz)) *
                    cloudShadow(s.P, normalize(g.lights[0].directionInner.xyz));   // (ADR-0387)
    lightMinDist = 0.3;   // (a lamp head's size: a ray's hit is lit from no nearer, the reflections' and the probes' alike)
    lightWorldFirst = (rtHitLook & 4u) != 0u;   // (the lamps round the camera, whatever way it faces: ADR-0640)
    vec3 direct = evaluateLighting(s.P, s.N, Vh, s.albedo, s.metallic, s.rough, f0, sunShadow, 0.0);
    lightMinDist = 0.0;
    lightWorldFirst = false;
    return direct + s.albedo * (1.0 - s.metallic) * indirect + s.emission;
}
