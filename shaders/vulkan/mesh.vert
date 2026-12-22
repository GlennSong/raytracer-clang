#version 450
#extension GL_GOOGLE_include_directive : require
// Phase 1 forward mesh vertex stage (ADR-0057). Ported from the Metal
// vertexMain (shaders/metal/lighting_entry.metal) + the Vertex layout in common.metal.
// The viewProjection is uploaded already carrying the Vulkan clip-space Y-flip
// (the C++ side negates clip row 1), so this stage needs no convention fix-ups.

// Two vertex layouts, one shader (ADR-0096). The full layout feeds float3 normal/tangent/colour
// (the missing .w reads as 1); the 32-byte standard one feeds octahedral snorm16 pairs in .xy
// and an 8-bit colour, and its pipeline twin turns kPackedVertex on.
layout(constant_id = 0) const bool kPackedVertex = false;
// THE MOTION (ADR-0662): on in the depth prepass's pipelines only -- there each vertex is also placed where it was LAST
// FRAME (a moving draw's previous pose, the crowd's, the sway at last frame's wind, the sea at last frame's clock), and
// both clip positions go to mesh.frag, which writes the pixel's motion for the temporal resolve
layout(constant_id = 1) const bool kMotion = false;
layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec4 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inTexcoord;
layout(location = 4) in vec4 inColor;
// The model matrix, per instance (binding 1, a column per location; ADR-0097). A plain
// drawMesh is a one-instance draw, so every mesh reads it here, not from the push block.
layout(location = 5) in mat4 inModel;

// Octahedral pair -> unit vector (the inverse of octEncode() in vulkan_renderer.cpp).
vec3 octDecode(vec2 e) {
    vec3 n = vec3(e, 1.0 - abs(e.x) - abs(e.y));
    float t = max(-n.z, 0.0);
    n.x += n.x >= 0.0 ? -t : t;
    n.y += n.y >= 0.0 ? -t : t;
    return normalize(n);
}

#include "hash.glsl"
#define SEA_INLINE
#include "sea_waves.glsl"   // THE SEA'S HEIGHT: the one wave function the CPU runs too (ADR-0632)

// Must match the block layout in mesh.frag and GlobalsUBO in vulkan_renderer.cpp.
#include "globals_block.glsl"   // (the one globals block: never a copy)

layout(push_constant) uniform Push {
    vec4  features[4];     // the material features (ADR-0098); the model is per instance
    vec4  albedoMetallic;
    vec4  emissionRough;
    uvec4 surfaceFlags;
    float morphStart;      // FLAG_GRASS: the fade band (terrain.vert: its morph band)
    float morphEnd;
} pc;

// The material's maps (set 1), for the sea's rings: the sea map (AO slot), its open-ocean twin (metallic-roughness)
// and the sea state map (emissive) -- the waves' height comes from them here (ADR-0632)
layout(set = 1, binding = 1) uniform sampler2D seaOuterMap;
layout(set = 1, binding = 3) uniform sampler2D seaMap;
layout(set = 1, binding = 4) uniform sampler2D seaStateMap;

layout(location = 0) out vec3 outWorldPos;
layout(location = 1) out vec3 outWorldNormal;
layout(location = 2) out vec2 outTexcoord;
layout(location = 3) out vec3 outColor;
layout(location = 4) out vec3 outWorldTangent;
layout(location = 5) flat out vec3 outInstanceOrigin;   // per-instance variation (ADR-0098)
layout(location = 6) out vec3 outUvBlend;   // FLAG_UV_BLEND (bit 23): the tangent slot's data -- a second UV and its weight
layout(location = 7) flat out vec4 outImpA;   // FLAG_IMPOSTOR_VIEWS (bit 24): the tree's centre and yaw; FLAG_GRASS: its ground's normal xz
layout(location = 8) flat out vec4 outImpB;   // ...its window half extents Rb, Hh and its block's corner in the atlas
layout(location = 9) flat out float outWet;   // how wet a person is (ADR-0616): the model's bottom row, its third place
layout(location = 10) out vec4 outCurClip;    // (kMotion) this frame's clip position, not jittered (ADR-0662)
layout(location = 11) out vec4 outPrevClip;   // (kMotion) last frame's
// the previous poses (ADR-0662): a moving draw's (binding 24: the instance rows, its own after the frame's) and the
// crowd's (binding 25: crowd.comp's rows, last frame's after this frame's)
layout(std430, set = 0, binding = 24) readonly buffer PrevRows { mat4 prevRows[]; };
layout(std430, set = 0, binding = 25) readonly buffer CrowdRows { mat4 crowdRows[]; };

// THE SKINNED CROWD (ADR-0691): a near walker's body is its bind pose, each vertex carrying its four joints (5 bits each,
// texcoord x) and its first three weights (8 bits each, texcoord y; the fourth makes them one) -- packSkinInfluences --
// posed by the joint palette crowd.comp wrote for its row: kCrowdJoints matrices a row, after the rows and their
// previous poses (g.motionRows.y rows each), last frame's palettes after this frame's; g.motionRows.w the first row
// that has one
const uint kCrowdJoints = 24u;
mat4 skinOf(uint at, vec2 packedSkin) {
    const uint jw = uint(packedSkin.x + 0.5), ww = uint(packedSkin.y + 0.5);
    const float w0 = float(ww & 255u) / 255.0, w1 = float((ww >> 8u) & 255u) / 255.0, w2 = float((ww >> 16u) & 255u) / 255.0;
    const float w3 = max(1.0 - w0 - w1 - w2, 0.0);
    return crowdRows[at + (jw & 31u)] * w0 + crowdRows[at + ((jw >> 5u) & 31u)] * w1 +
           crowdRows[at + ((jw >> 10u) & 31u)] * w2 + crowdRows[at + ((jw >> 15u) & 31u)] * w3;
}

// THE SWAY (FLAG_WIND): how far the wind pushes a point at `w` (xz), its model's base at `baseY`, under the wind `w1`,
// `w2` (globals wind1/wind2: this frame's, or last frame's for the motion)
vec2 windSway(vec3 w, float baseY, bool grass, vec4 w1, vec4 w2) {
    // grass sways over its own half-metre height, not a tree's
    float swayHeight = grass ? 0.6 : 2.5;
    float weight = clamp((w.y - baseY) / max(swayHeight, 0.001), 0.0, 1.0);
    weight *= weight;
    const float beat = 1.6 * clamp(sqrt(w2.w / 6.0), 0.6, 1.8);   // faster in a stronger wind
    // THE RIPPLE runs DOWNWIND: its crests are lines across the wind, travelling with it (0.18 rad/m, about a 35 m
    // wave). It used to run along one fixed world axis, crossing or meeting the wind it was meant to show.
    const vec2 wdir = w1.xz;
    float phase = w1.w * beat - 0.18 * dot(w.xz, wdir);
    float flutter = sin(phase) + 0.3 * sin(phase * 2.3 + 1.7);   // -1.3..1.3
    // THE GUSTS (ADR-0337): the wind's own patches of stronger air (engine/wind.h windGustFactor, hash.glsl), carried
    // downwind as the air goes -- a field bows as a gust crosses it, and it is the gust a glider then meets. The
    // bend is a LEAN downwind that flutters back toward upright (0.4..1.4 of the lean), never past it into the wind.
    const float push = windGustFactor(w.xz, w2.xy, w1.y);
    return wdir * (w2.z * weight * push * (0.9 + 0.38 * flutter));
}
// (the depth prepass and the scene pass run this stage in two pipelines and the scene pass tests depth-EQUAL against
// the prepass: the position must come out bit for bit the same in both, ADR-0651)
invariant gl_Position;

void main() {
    const bool grass = (pc.surfaceFlags.y & (1u << 17)) != 0u;   // FLAG_GRASS
    // Grass clumps carry their random rank in the transform's bottom row (GrassSystem), and their ground's normal
    // (its x and z); every other mesh's is (0, 0, 0, 1).
    mat4 M = inModel;
    float rank = 0.0;
    vec2 groundXZ = vec2(0.0);
    if (grass) { rank = M[0][3]; groundXZ = vec2(M[1][3], M[2][3]); M[0][3] = 0.0; M[1][3] = 0.0; M[2][3] = 0.0; }
    // HOW WET A PERSON IS (ADR-0616) rides every other mesh's bottom row in its third place (0 for all but people)
    outWet = grass ? 0.0 : clamp(M[2][3], 0.0, 1.0);
    if (!grass) M[2][3] = 0.0;
    // FLAG_SIGNAL_STATE (bit 20): a traffic signal whose STATE rides the bottom row (0 none, 1 green, 2 amber,
    // 3 red): the lamp of that colour glows (outColor pushed past 1: mesh.frag reads it as emission). One static
    // model per signal -- nothing about it is rebuilt but that number.
    const bool signalState = (pc.surfaceFlags.y & (1u << 20)) != 0u;
    float signalLit = 0.0;
    if (signalState) {
        const int st = int(M[0][3] + 0.5);
        M[0][3] = 0.0;
        // the lamp colours street_kit::emitTrafficSignal paints (8-bit in the packed layout: a tolerance)
        const vec3 lamp = st == 1 ? vec3(0.12, 0.72, 0.28) : st == 2 ? vec3(0.85, 0.62, 0.10) : vec3(0.85, 0.12, 0.10);
        if (st > 0 && all(lessThan(abs(inColor.rgb - lamp), vec3(0.03)))) signalLit = 1.0;
        // the other two lamps are dark lenses, not painted ones (in daylight they read as lit too)
        else if (all(lessThan(abs(inColor.rgb - vec3(0.12, 0.72, 0.28)), vec3(0.03))) ||
                 all(lessThan(abs(inColor.rgb - vec3(0.85, 0.62, 0.10)), vec3(0.03))) ||
                 all(lessThan(abs(inColor.rgb - vec3(0.85, 0.12, 0.10)), vec3(0.03))))
            signalLit = -1.0;
    }
    // FLAG_LAMP_STATE (bit 27, ADR-0342): a vehicle's lamps are lenses in its own body, tagged by role in their u
    // (engine/vehicle_lamps.h: u = -1000 - role), and the lamps lit this step ride the bottom row as a mask (1 head,
    // 2 brake, 4 left indicator lit, 8 right). A lit lens's colour (its brightest channel 1) goes out as colour x
    // (2 + its emission): past 1.5, as a lit signal's, and mesh.frag takes the two apart.
    float lampGain = 0.0;
    vec3 lampColor = inColor.rgb;
    if ((pc.surfaceFlags.y & (1u << 27)) != 0u) {
        const uint mask = uint(M[0][3] + 0.5);
        M[0][3] = 0.0;
        // (from -1010 on it is a part's finish, not a lamp: vehicle_lamps.h kFinishTagBase, read by mesh.frag)
        const int role = inTexcoord.x < -1000.5 && inTexcoord.x > -1009.5 ? int(-1000.0 - inTexcoord.x + 0.5) : 0;
        if (role > 0) {
            // the lens's side of the body: +x is the driver's left (a lens on the centre line is neither)
            const bool blink = (inPosition.x > 0.05 && (mask & 4u) != 0u) || (inPosition.x < -0.05 && (mask & 8u) != 0u);
            const vec3 amber = vec3(1.0, 0.52, 0.04);
            if (role == 1) {                                  // head
                if (blink) { lampColor = amber; lampGain = 2.2; }
                else if ((mask & 1u) != 0u) { lampColor = vec3(1.0, 0.97, 0.86); lampGain = 2.2; }
            } else if (role == 2) {                           // tail: dim at night, bright braking
                if (blink) { lampColor = amber; lampGain = 2.2; }
                else if ((mask & 2u) != 0u) { lampColor = vec3(1.0, 0.05, 0.03); lampGain = 2.4; }
                else if ((mask & 1u) != 0u) { lampColor = vec3(1.0, 0.05, 0.03); lampGain = 0.6; }
            } else if (role == 3) {                           // indicator
                if (blink) { lampColor = amber; lampGain = 2.2; }
            } else if (role == 4) {                           // marker / clearance
                if ((mask & 1u) != 0u) { lampColor = amber; lampGain = 1.0; }
            }
        }
    }
    // A SKINNED CROWD BODY (ADR-0691, morphEnd's bits 3): posed by its row's palette, then placed by its row
    const bool skinned = !grass && floatBitsToUint(pc.morphEnd) == 3u;
    vec3 objPos = inPosition;
    mat4 S = mat4(1.0);
    uint palette = 0u, prevPalette = 0u;
    if (skinned) {
        const uint runRows = g.motionRows.y, skinStart = g.motionRows.w;
        const uint slot = uint(gl_InstanceIndex) - skinStart;
        palette = 2u * runRows + slot * kCrowdJoints;
        prevPalette = 2u * runRows + (runRows - skinStart + slot) * kCrowdJoints;
        S = skinOf(palette, inTexcoord);
        objPos = (S * vec4(inPosition, 1.0)).xyz;
    }
    vec4 world = M * vec4(objPos, 1.0);
    float seaPrevDy = 0.0;      // (kMotion: the sea's height last frame less now)
    vec2 swayPrevDxz = vec2(0.0);   // (kMotion: the sway last frame less now)
    // FLAG_CAMERA_GRID (bit 31, ADR-0620): the sea's rings, laid about the origin, move with the camera -- each vertex
    // by the camera's x and z floored to ITS step, the cell of the coarsest ring it belongs to (features[2].yzw: ring
    // 0's cell, its half-width in cells, the rings; engine seaRingSnap is the same rule). So every vertex stays on its
    // own ring's world grid, and where a fine ring's outer row meets a coarser ring it only stretches or shrinks by a
    // cell, never folds or opens.
    const bool cameraGrid = (pc.surfaceFlags.y & (1u << 31)) != 0u;
    float ringStep = 0.0;   // (the vertex's ring's cell: the waves below keep only the trains it can carry)
    if (cameraGrid) {
        const float cell = pc.features[2].y, half0 = pc.features[2].z * cell;
        const int levels = int(pc.features[2].w + 0.5);
        const float d = max(abs(inPosition.x), abs(inPosition.z)) + 0.5 * cell;
        ringStep = cell;
        for (int k = 0; k < levels - 1 && d >= half0 * exp2(float(k)); ++k) ringStep *= 2.0;
        world.xz += floor(g.cameraPosition.xz / ringStep) * ringStep;
    }
    vec3 normal = kPackedVertex ? octDecode(inNormal.xy) : inNormal.xyz;
    if (skinned) normal = normalize(mat3(S) * normal);
    // THE SEA'S WAVES (ADR-0632): a ring vertex of the sea (surface 12) rises and falls by the shared wave function --
    // the open sea's height from the state map, carried into the depth here (shoaling, then breaking), the clock and
    // heading as the CPU's -- so the drawn surface is the one a swimmer rides. Past about a kilometre the waves are
    // too small to see and the rings too coarse to carry them: they fade flat (the sim keeps them; nobody sees it).
    if (cameraGrid && pc.surfaceFlags.x == 12u && (pc.surfaceFlags.z & 24u) == 24u) {
        const vec2 size = vec2(textureSize(seaMap, 0));
        const vec2 tRaw = (world.xz - pc.features[3].xy) / pc.features[3].z;
        const vec2 t = clamp(tRaw, vec2(0.5), size - 0.5);
        float depth;
        const bool beyond = (pc.surfaceFlags.z & 2u) != 0u && pc.features[2].x > 0.0 &&
                            (any(lessThan(tRaw, vec2(0.5))) || any(greaterThan(tRaw, size - 0.5)));
        if (beyond) {
            const vec2 osize = vec2(textureSize(seaOuterMap, 0));
            const vec2 oorigin = pc.features[3].xy + size * pc.features[3].z * 0.5 - osize * pc.features[2].x * 0.5;
            depth = textureLod(seaOuterMap, clamp((world.xz - oorigin) / pc.features[2].x, vec2(0.5), osize - 0.5) / osize, 0.0).r;
        } else {
            depth = textureLod(seaMap, t / size, 0.0).r;
        }
        const float open = textureLod(seaStateMap, t / size, 0.0).b;
        const float fade = 1.0 - smoothstep(700.0, 1400.0, distance(world.xz, g.cameraPosition.xz));
        const float amp = seaWaveAmp(open, depth) * fade;
        if (amp > 0.0) {
            const vec3 h = seaWavesOnGrid(world.xz, pc.features[1].w, normalize(g.wind1.xz + vec2(1e-5, 0.0)), amp, ringStep);
            if (kMotion)   // (the surface last frame: the same point at last frame's wave clock)
                seaPrevDy = seaWavesOnGrid(world.xz, pc.features[1].w - uintBitsToFloat(g.motionRows.z),
                                           normalize(g.prevWind1.xz + vec2(1e-5, 0.0)), amp, ringStep).x - h.x;
            world.y += h.x;
            normal = normalize(vec3(-h.y, 1.0, -h.z));
        }
    }
    vec3 tangent = kPackedVertex ? octDecode(inTangent.xy) : inTangent.xyz;
    if (skinned) tangent = normalize(mat3(S) * tangent);
    // GRASS CARDS (FLAG_GRASS with FLAG_ALPHA_TEST, not clutter; ADR-0329): one quad, turned about its planted
    // origin's vertical to face the camera -- three crossed quads read as six-pointed stars from above. Half of
    // them (by rank) are mirrored, so a field of the one texture does not repeat its silhouette.
    const bool clutter = (pc.surfaceFlags.y & (1u << 26)) != 0u;
    if (grass && !clutter && (pc.surfaceFlags.y & 2u) != 0u) {
        const vec3 o = M[3].xyz;
        vec2 toCam = g.cameraPosition.xz - o.xz;
        toCam = dot(toCam, toCam) > 1e-6 ? normalize(toCam) : vec2(0.0, 1.0);
        const vec3 right = vec3(toCam.y, 0.0, -toCam.x) * (fract(rank * 7.31) < 0.5 ? -1.0 : 1.0);
        world.xyz = o + right * (inPosition.x * length(M[0].xyz)) + vec3(0.0, inPosition.y * length(M[1].xyz), 0.0);
    }

    // Wind sway (FLAG_WIND = bit 2): displace in the wind direction, weighted by
    // height above the model's base (planted root, moving tips) and phase-offset
    // by world XZ so a field doesn't sway in unison. Ports lighting_entry.metal.
    // Ground cover shrinks to nothing about its planted origin across the fade band, so the
    // field thins away with distance instead of ending at a line; and across the thinning band
    // (features[3]) the higher-ranked clumps shrink away first while the rest grow a little, so
    // density falls CONTINUOUSLY and the sparse outer tiles (the survivors) swap in unseen.
    if (grass) {
        vec3 origin = M[3].xyz;
        float d = distance(origin, g.cameraPosition.xyz);
        float k = 1.0 - smoothstep(pc.morphStart, pc.morphEnd, d);
        vec2 grow = pc.features[2].yz;   // the grow-in band (cards arriving as the clumps leave)
        if (grow.y > grow.x) k *= smoothstep(grow.x, grow.y, d);
        vec4 thin = pc.features[3];
        if (thin.y > thin.x) {
            float t = smoothstep(thin.x, thin.y, d);
            float keep = mix(1.0, thin.z, t);
            k *= (1.0 - smoothstep(keep - 0.1, keep, rank)) * mix(1.0, thin.w, t);
        }
        world.xyz = origin + (world.xyz - origin) * k;
    }
    if ((pc.surfaceFlags.y & 4u) != 0u) {
        const vec2 sway = windSway(world.xyz, M[3].y, grass, g.wind1, g.wind2);
        if (kMotion) swayPrevDxz = windSway(world.xyz, M[3].y, grass, g.prevWind1, g.prevWind2) - sway;
        world.xz += sway;
    }
    // ON A SLOPE every blade stands up from the ground under IT, not from a level plane through the planted origin:
    // a shear by the ground's gradient (its normal rides the bottom row), so a card's foot follows the hill instead
    // of floating at one side and sinking at the other. (Clutter is already turned to the ground.)
    if (grass && !clutter) {
        const float ny = sqrt(max(1.0 - dot(groundXZ, groundXZ), 0.05));
        world.y -= dot(groundXZ, world.xz - M[3].xz) / ny;
    }

    // FLAG_IMPOSTOR_VIEWS (bit 24, forest.h appendImpostorViews): ONE card a tree, turned to the camera about the
    // tree's centre -- upright while the camera is near the horizon, tipping back as it climbs (its up stays in the
    // plane of the world's up and the view); mesh.frag works out which baked views it shows
    outImpA = vec4(groundXZ, 0.0, 0.0);   // (grass: its ground's normal, x and z -- mesh.frag bends the blades to it)
    outImpB = vec4(0.0);
    if ((pc.surfaceFlags.y & (1u << 24)) != 0u) {
        const vec2 corner = inTexcoord;
        const float rb = inTangent.x, hh = inTangent.y;
        const vec3 c = (M * vec4(inPosition - vec3(corner.x * rb, corner.y * hh, corner.x * rb), 1.0)).xyz;
        const vec3 toCam = normalize(g.cameraPosition.xyz - c);
        vec3 right = cross(vec3(0.0, 1.0, 0.0), toCam);
        right = dot(right, right) > 1e-6 ? normalize(right) : vec3(g.view[0][0], g.view[1][0], g.view[2][0]);
        const vec3 up = cross(toCam, right);
        world = vec4(c + right * (corner.x * rb) + up * (corner.y * hh), 1.0);
        outImpA = vec4(c, inTangent.z);
        outImpB = vec4(rb, hh, inNormal.x, inNormal.y);
        normal = toCam;
        tangent = right;
    }

    outWorldPos = world.xyz;
    outInstanceOrigin = M[3].xyz;
    // Inverse-transpose so non-uniform scale keeps normals perpendicular.
    mat3 normalMatrix = mat3(transpose(inverse(M)));
    outWorldNormal = normalize(normalMatrix * normal);
    // Tangent in world space for normal mapping (matches Metal's model*tangent).
    outWorldTangent = normalize((M * vec4(tangent, 0.0)).xyz);
    outTexcoord = skinned ? vec2(0.0) : inTexcoord;   // (a skinned body's texcoord is its joints, not a place on a map)
    outUvBlend = (pc.surfaceFlags.y & (1u << 23)) != 0u ? inTangent.xyz : vec3(0.0);
    if ((pc.surfaceFlags.y & (1u << 24)) != 0u) outUvBlend = vec3(inNormal.z, inColor.g, 0.0);   // (the cell's size)
    outColor = signalLit > 0.5 ? inColor.rgb * 8.0 : signalLit < -0.5 ? inColor.rgb * 0.06 : inColor.rgb;   // (a lit signal lamp: see mesh.frag)
    if (lampGain > 0.0) outColor = lampColor * (2.0 + lampGain);   // (a lit vehicle lamp: see mesh.frag)
    if ((pc.surfaceFlags.y & (1u << 24)) != 0u) outColor = vec3(inColor.r);   // (an impostor's shade; g carries its cell)
    // (a debug overlay, FLAG_OVERLAY, is drawn after the temporal resolve with the camera as it is, not jittered:
    // ADR-0661)
    gl_Position = ((pc.surfaceFlags.y & 8u) != 0u ? g.viewProjectionNoJitter : g.viewProjection) * world;
    // ...and past the far plane the rings are held ON it (reverse-Z: the far plane is depth 0, which the depth test
    // passes and every later pass reads as sky), so the sea runs on into the haze instead of ending in a line; the
    // haze itself reads the true distance (outWorldPos)
    if (cameraGrid && gl_Position.w > 0.0) gl_Position.z = max(gl_Position.z, 0.0);

    // THE MOTION (ADR-0662): where this vertex was last frame. A moving draw (morphEnd's bits 1: its previous pose in
    // the instance rows; 2: the crowd's, in crowd.comp's) is placed by its pose then -- the effects above are for still
    // things -- a still one is where it is now, moved by the sway and the sea's waves at last frame's clocks; camera
    // cards (grass, impostors) turned to the camera count as still: the camera's motion alone moves them
    outCurClip = vec4(0.0);
    outPrevClip = vec4(0.0);
    if (kMotion) {
        vec3 prevPos = world.xyz + vec3(swayPrevDxz.x, seaPrevDy, swayPrevDxz.y);
        const uint source = grass ? 0u : floatBitsToUint(pc.morphEnd);
        if (source != 0u) {
            mat4 P = source >= 2u ? crowdRows[g.motionRows.y + uint(gl_InstanceIndex)]
                                  : prevRows[g.motionRows.x + uint(gl_InstanceIndex + floatBitsToInt(pc.morphStart))];
            P[0][3] = 0.0; P[1][3] = 0.0; P[2][3] = 0.0; P[3][3] = 1.0;   // (the bottom row is data)
            // (a skinned body as it was posed last frame, ADR-0691)
            const vec3 prevObj = skinned ? (skinOf(prevPalette, inTexcoord) * vec4(inPosition, 1.0)).xyz : inPosition;
            prevPos = (P * vec4(prevObj, 1.0)).xyz;
        }
        outCurClip = g.viewProjectionNoJitter * world;
        outPrevClip = g.prevViewProjection * vec4(prevPos, 1.0);
    }
}
