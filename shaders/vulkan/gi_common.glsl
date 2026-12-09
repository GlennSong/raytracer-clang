// THE LIGHT PROBES (ADR-0627; Glenn, 2026-12-03: global illumination, a probe grid updated by rays): points round the
// camera that each record the light arriving from every direction -- gathered by rays against the near scene, a few
// probes a frame (gi_update.comp) -- so a surface's shady side is lit by what is round it (a sunlit wall, a lamp's
// pool, a room's floor) and not by the open sky alone.
//
// Words:
// - CASCADE: one box of probes centred on the camera, `counts` probes along each axis, `spacing` metres apart; the
//   second is coarser and wider. Past the last, the sky's harmonics light a surface as before.
// - GRID INDEX: a probe's integer place in the world (its position / spacing). The boxes scroll with the camera a
//   probe at a time; a probe's STORAGE SLOT is its grid index modulo the counts, so a probe keeps its slot (and what it
//   has gathered) while the camera moves, and only the slab the box newly takes in starts afresh.
// - OCTAHEDRAL TILE: a probe's directions folded onto a small square (octEncode); the irradiance tile is 8 x 8 texels
//   (6 x 6 inside a one-texel border, so the hardware filter never mixes two probes), the distance tile 16 x 16 (14).
// - IRRADIANCE here is E / pi -- the cosine-weighted mean radiance over the hemisphere round a normal -- what
//   mesh.frag's `irradiance` already is (skyIrradianceSH): a surface takes albedo times it.
// - VISIBILITY: each distance texel holds the mean distance its rays went in that direction and the mean of its
//   square; a surface point a probe's rays could not reach (behind a wall) gets almost no weight from it
//   (Chebyshev's bound) -- what keeps the light from leaking through walls.
//
// Set 0, as the scene's shaders see it (globals.glsl): binding 20 the probes' state, 21 the irradiance atlas, 22 the
// distance atlas. Off (the level has no `render.gi` block, or the backend is not Vulkan): giOn() is false and nothing
// here is read.

#include "int_math.glsl"   // floorMod: the slots wrap negative grid indices too

const int GI_CASCADES = 2;
const int GI_IRR_TILE = 8, GI_IRR_IN = 6;     // texels a probe's irradiance tile, and inside its border
const int GI_DIST_TILE = 16, GI_DIST_IN = 14; // ...its distance tile

#ifdef GI_STATE_WRITABLE
layout(std430, set = 0, binding = 20) buffer GiState {          // (gi_update.comp writes the slots)
#else
layout(std430, set = 0, binding = 20) readonly buffer GiState { // (the fragment stage only reads)
#endif
    vec4 giOrigin[GI_CASCADES];   // xyz the grid index of the box's first probe (its low corner), w spacing (m)
    ivec4 giCounts[GI_CASCADES];  // xyz probes along each axis, w the first storage slot of this cascade
    vec4 giParams;                // x 1: on, y the outer cascade's fade (in probes), z the normal bias (m), w the view bias (m)
    ivec4 giAtlas;                // x probes along an atlas row, y the atlas's probe rows, z frame number, w probes in all
    vec4 giGround[GI_CASCADES];   // each box's ground columns: xy the first's x and z, z the spacing, w columns along x (0: none)
    ivec4 giRooms;                // THE ROOM PROBES (room-probes plan): x their first slot (after the boxes'), y how many grid
                                  // points, z the inset (mm), w how many grids; a room probe's slot holds its position (xyz), not
                                  // a grid index (w -2: a grid point that is no probe)
    vec4 giRoomGrid[128 * 4];     // each grid: (centre x z, u x z) (probes' half span u, across, lowest y, highest y)
                                  // (counts u, up, across, first point -- int bits) (x its ready weight: 0..1 over its
                                  // first half second gathered, and back to 0 over its last when it is let go -- step 5)
    float giGroundH[GI_CASCADES * 4096];   // ...their heights, x fastest (the engine's terrain, terrain_ground.h)
    vec4 giSlotData[];            // a slot: xyz its probe's grid index (as floats), w 1: live, 0: inside geometry
};

// THE GROUND'S HEIGHT under xz, from box c's columns (bilinear; clamped to the box): the terrain, which is not in the
// near scene (ADR-0627). False when the box has no columns.
bool giGroundAt(int c, vec2 xz, out float h) {
    h = 0.0;
    const int nx = int(giGround[c].w), nz = giCounts[c].z;
    if (nx <= 0 || giGround[c].z <= 0.0) return false;
    vec2 t = clamp((xz - giGround[c].xy) / giGround[c].z, vec2(0.0), vec2(float(nx - 1), float(nz - 1)) - 1e-3);
    ivec2 i = ivec2(floor(t));
    vec2 f = t - vec2(i);
    int base = c * 4096;
    float a = giGroundH[base + i.y * nx + i.x], b = giGroundH[base + i.y * nx + i.x + 1];
    float d = giGroundH[base + (i.y + 1) * nx + i.x], e = giGroundH[base + (i.y + 1) * nx + i.x + 1];
    h = mix(mix(a, b, f.x), mix(d, e, f.x), f.y);
    return true;
}
#ifdef GI_READS_PREV
// (the update, gi_update.comp: last frame's atlases and slots, copied aside -- ADR-0646 -- not the ones it is writing)
layout(set = 1, binding = 8) uniform sampler2D giIrradianceAtlas;
layout(set = 1, binding = 9) uniform sampler2D giDistanceAtlas;
layout(std430, set = 1, binding = 10) readonly buffer GiPrevSlots { vec4 giPrevSlotData[]; };
#define GI_SLOT(s) giPrevSlotData[s]
#else
layout(set = 0, binding = 21) uniform sampler2D giIrradianceAtlas;   // rgb E / pi
layout(set = 0, binding = 22) uniform sampler2D giDistanceAtlas;     // r mean distance, g mean of its square
#define GI_SLOT(s) giSlotData[s]
#endif

bool giOn() { return giParams.x > 0.5; }                              // (the probes gather)
bool giSurfacesUse() { return giParams.x > 0.5 && giParams.x < 1.5; }   // (...and surfaces take their light: not `overlay gi off`)

// directions <-> the octahedral square [-1, 1]^2
vec2 giOctWrap(vec2 v) { return (1.0 - abs(v.yx)) * vec2(v.x >= 0.0 ? 1.0 : -1.0, v.y >= 0.0 ? 1.0 : -1.0); }
vec2 giOctEncode(vec3 n) {
    n /= (abs(n.x) + abs(n.y) + abs(n.z));
    vec2 p = n.y >= 0.0 ? n.xz : giOctWrap(n.xz);
    return p;
}
vec3 giOctDecode(vec2 p) {
    vec3 n = vec3(p.x, 1.0 - abs(p.x) - abs(p.y), p.y);
    if (n.y < 0.0) n.xz = giOctWrap(n.xz);
    return normalize(n);
}

// the storage slot of grid index `gi` in cascade `c` (any index: callers keep to the box)
int giSlot(int c, ivec3 gi) {
    ivec3 n = giCounts[c].xyz;
    ivec3 s = floorMod(gi, n);
    return giCounts[c].w + (s.y * n.z + s.z) * n.x + s.x;
}

// a slot's tile corner in the atlases (texels)
ivec2 giTileCorner(int slot, int tile) { return ivec2(slot % giAtlas.x, slot / giAtlas.x) * tile; }

// the atlas UV of direction `dir` in a slot's tile
vec2 giTileUV(int slot, vec3 dir, int tile, int inner, vec2 atlasSize) {
    vec2 o = (giOctEncode(dir) * 0.5 + 0.5) * float(inner) + 1.0;   // inside the border
    return (vec2(giTileCorner(slot, tile)) + o) / atlasSize;
}

// THE ROOM'S OWN LIGHT (room-probes plan step 3): the room grid holding P -- the point stepped a little off the surface
// into its room, so a wall between two rooms is lit by the room it faces -- and its eight probes round P, by distance
// and by which side of the surface each is on; a dead probe (in furniture) or a grid point that is no probe counts
// nothing. `weight`: how far the caller takes this light over its cheap fill -- the grid's ready weight (no pop as a
// grid fills or is let go: room-probes step 5); 0 when no grid holds P (another storey, another building) or none of
// its probes there is live.
// (which grid holds a surface point: P stepped 0.15 m off it along N, inside one grid's box; -1 none -- view 13 too)
int giRoomGridAt(vec3 P, vec3 N) {
    const float ins = float(giRooms.z) * 0.001;
    const vec3 Pb = P + N * 0.15;
    for (int i = 0; i < giRooms.w; ++i) {
        const vec4 a = giRoomGrid[i * 4], b = giRoomGrid[i * 4 + 1];
        const vec2 u = a.zw, d = Pb.xz - a.xy;
        if (abs(dot(d, u)) <= b.x + ins && abs(dot(d, vec2(-u.y, u.x))) <= b.y + ins && Pb.y >= b.z - ins && Pb.y <= b.w + ins)
            return i;
    }
    return -1;
}
vec3 giRoomIrradiance(vec3 P, vec3 N, out float weight) {
    weight = 0.0;
    const int i = giRooms.w > 0 ? giRoomGridAt(P, N) : -1;
    if (i < 0) return vec3(0.0);
    const vec3 Pb = P + N * 0.15;
    const vec4 a = giRoomGrid[i * 4], b = giRoomGrid[i * 4 + 1];
    const ivec4 n = floatBitsToInt(giRoomGrid[i * 4 + 2]);
    const vec2 u = a.zw, d = Pb.xz - a.xy;
    const float su = dot(d, u), sv = dot(d, vec2(-u.y, u.x));
    // (where P falls among the grid's points: 0..count-1 along each axis)
    const vec3 g = clamp(vec3(n.x > 1 ? (su + b.x) / max(2.0 * b.x, 1e-4) * float(n.x - 1) : 0.0,
                              n.y > 1 ? (Pb.y - b.z) / max(b.w - b.z, 1e-4) * float(n.y - 1) : 0.0,
                              n.z > 1 ? (sv + b.y) / max(2.0 * b.y, 1e-4) * float(n.z - 1) : 0.0),
                         vec3(0.0), vec3(n.xyz - 1));
    const ivec3 base = min(ivec3(floor(g)), max(n.xyz - 2, ivec3(0)));
    const vec3 t = g - vec3(base);
    const vec2 irrSize = vec2(textureSize(giIrradianceAtlas, 0));
    vec3 sum = vec3(0.0);
    float wsum = 0.0;
    for (int k = 0; k < 8; ++k) {
        const ivec3 o = ivec3(k & 1, (k >> 1) & 1, (k >> 2) & 1);
        const ivec3 c = min(base + o, n.xyz - 1);
        const int slot = giRooms.x + n.w + (c.x * n.z + c.z) * n.y + c.y;
        const vec4 sd = GI_SLOT(slot);   // (the update reads last frame's copy: other groups write these slots)
        if (sd.w < 0.5) continue;   // (dead, not yet gathered, or no probe)
        const vec3 tri = mix(1.0 - t, t, vec3(o));
        const vec3 toProbe = sd.xyz - Pb;
        const float side = (dot(normalize(toProbe + N * 1e-3), N) + 1.0) * 0.5;
        const float w = tri.x * tri.y * tri.z * (side * side + 0.05);
        sum += textureLod(giIrradianceAtlas, giTileUV(slot, N, GI_IRR_TILE, GI_IRR_IN, irrSize), 0.0).rgb * w;
        wsum += w;
    }
    if (wsum <= 1e-5) return vec3(0.0);
    weight = clamp(giRoomGrid[i * 4 + 3].x, 0.0, 1.0);
    return sum / wsum;
}


// THE PROBES' LIGHT AT A SURFACE POINT: the eight probes round P in the finest cascade holding it, each weighted by its
// distance (trilinear), by which side of the surface it is on, and by whether its rays could reach P (the distance
// tile). `coverage`: 1 well inside the cascades, falling to 0 over the outer one's last probes (the caller blends to
// the sky's light by it). (Outdoor surfaces only: a room's surface reads its room's grid, giRoomIrradiance.)

// ONE BOX's light at P (ADR-0627): false when P is outside it or every probe round P is ruled out; `fade` its edge's
// fade, 1 well inside, 0 at its last probes
bool giCascadeAt(int c, vec3 P, vec3 N, vec3 V, vec2 irrSize, vec2 distSize, out vec3 irr, out float fade) {
    irr = vec3(0.0);
    fade = 0.0;
    float sp = giOrigin[c].w;
    if (sp <= 0.0) return false;
    vec3 Pb = P + N * giParams.z + V * giParams.w;          // (off the surface, toward the eye: no self-shadow)
    vec3 lo = giOrigin[c].xyz;                               // the box's first probe, in grid units
    vec3 g = Pb / sp - lo;                                   // P in the box, probes
    vec3 n = vec3(giCounts[c].xyz);
    if (any(lessThan(g, vec3(0.0))) || any(greaterThanEqual(g, n - 1.0))) return false;   // (outside: the next cascade)
    // the fade toward the box's edge: the outer cascade fades to the sky, the inner one to the outer
    vec3 edge = min(g, n - 1.0 - g);
    fade = clamp(min(min(edge.x, edge.y), edge.z) / max(giParams.y, 0.5), 0.0, 1.0);
    ivec3 base = ivec3(floor(g));
    vec3 t = g - vec3(base);
    // (the coarse box blends four probes, not eight: its nearest layer of them, not two -- far off, the eight-probe
    // blend over every lit pixel was most of the probes' cost, ADR-0627)
    const bool coarse = c == GI_CASCADES - 1;
    if (coarse) { base.y += t.y >= 0.5 ? 1 : 0; t.y = 0.0; }
    vec3 sum = vec3(0.0);
    float wsum = 0.0;
    for (int k = 0; k < (coarse ? 4 : 8); ++k) {
        ivec3 o = ivec3(k & 1, coarse ? 0 : (k >> 1) & 1, coarse ? (k >> 1) & 1 : (k >> 2) & 1);
        ivec3 gi = ivec3(lo) + base + o;                     // the probe's grid index
        int slot = giSlot(c, gi);
        vec4 sd = GI_SLOT(slot);
        if (sd.w < 0.5 || any(notEqual(ivec3(sd.xyz), gi))) continue;   // inside geometry, or not yet gathered here
        vec3 probeP = vec3(gi) * sp;
        vec3 toProbe = probeP - Pb;
        float d = length(toProbe);
        vec3 dirToProbe = toProbe / max(d, 1e-4);
        vec3 tri = mix(1.0 - t, t, vec3(o));
        float w = tri.x * tri.y * tri.z;
        // which side: a probe behind the surface counts for little (wrapped, so a corner keeps some). The floor is
        // only a hair (ADR-0645): at 0.2 a probe on the roof lit a top floor's ceiling through it
        float side = (dot(dirToProbe, N) + 1.0) * 0.5;
        w *= side * side + 0.02;
        // could the probe's rays reach P? (the distance it saw toward P, against P's distance from it)
        vec2 m = textureLod(giDistanceAtlas, giTileUV(slot, -dirToProbe, GI_DIST_TILE, GI_DIST_IN, distSize), 0.0).rg;
        if (d > m.x) {
            float variance = abs(m.y - m.x * m.x);
            float dd = d - m.x;
            float cheb = variance / (variance + dd * dd);
            w *= max(cheb * cheb * cheb, 0.0);
        }
        w = max(w, 1e-5) * (w > 1e-5 ? 1.0 : 0.0);
        vec3 pe = textureLod(giIrradianceAtlas, giTileUV(slot, N, GI_IRR_TILE, GI_IRR_IN, irrSize), 0.0).rgb;
        sum += pe * w;
        wsum += w;
    }
    if (wsum <= 1e-5) return false;
    irr = sum / wsum;
    return true;
}

vec3 giIrradiance(vec3 P, vec3 N, vec3 V, out float coverage) {
    coverage = 0.0;
    if (!giOn()) return vec3(0.0);
    vec2 irrSize = vec2(textureSize(giIrradianceAtlas, 0)), distSize = vec2(textureSize(giDistanceAtlas, 0));
    // THE FINE BOX, BLENDED INTO THE COARSE ONE over its edge (ADR-0646; review of ADR-0627): no seam where the fine box
    // ends. (Outdoor surfaces only: a room's surface reads its own room's probes, giRoomIrradiance -- room-probes plan)
    vec3 fineE, coarseE;
    float fineFade, coarseFade;
    const bool fineOk = GI_CASCADES > 1 && giCascadeAt(0, P, N, V, irrSize, distSize, fineE, fineFade);
    if (fineOk && fineFade >= 1.0) { coverage = 1.0; return fineE; }   // (well inside the fine box: the coarse one not read)
    const bool coarseOk = giCascadeAt(GI_CASCADES - 1, P, N, V, irrSize, distSize, coarseE, coarseFade);
    if (fineOk) {
        if (!coarseOk) { coverage = 1.0; return fineE; }
        coverage = mix(coarseFade, 1.0, fineFade);
        return mix(coarseE, fineE, fineFade);
    }
    if (!coarseOk) return vec3(0.0);
    coverage = coarseFade;
    return coarseE;
}

