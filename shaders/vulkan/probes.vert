#version 450
#extension GL_GOOGLE_include_directive : require
// THE LIGHT PROBES, SHOWN (debug overlay `overlay probes on`, room-probes plan step 0): one small camera-facing disc per
// probe slot, one instanced draw straight from the probes' own state buffer -- no work a probe on the CPU. A slot not yet
// gathered is not drawn. The fragment shades the disc as a ball lit by the probe's stored light (probes.frag).
#include "globals_block.glsl"
#include "gi_common.glsl"

layout(push_constant) uniform ProbesPush {
    vec4 look;   // x the disc's radius (m: one size whatever the box, Glenn), y 1: only the probes round `pick`, z 1: shaded by
                 // the stored light (0: flat state colours)
    vec4 pick;   // xyz a world point (`overlay probes at x y z`), w 1: set
} pc;

layout(location = 0) out vec2 outDisc;           // the disc's own coordinates, -1..1
layout(location = 1) flat out int outSlot;
layout(location = 2) flat out vec4 outState;     // x cascade, y 1: dead (inside geometry), z 1: one the picked point uses
layout(location = 3) out vec3 outRight;
layout(location = 4) out vec3 outUp;

void main() {
    const int slot = gl_InstanceIndex;
    outSlot = slot;
    const vec2 corner[6] = vec2[6](vec2(-1, -1), vec2(1, -1), vec2(1, 1), vec2(-1, -1), vec2(1, 1), vec2(-1, 1));
    const vec2 q = corner[gl_VertexIndex % 6];
    outDisc = q;
    gl_Position = vec4(0.0, 0.0, -2.0, 1.0);   // (culled: a slot not drawn)
    outState = vec4(0.0);
    outRight = vec3(1, 0, 0);
    outUp = vec3(0, 1, 0);
    if (!giOn()) return;
    const vec4 sd = giSlotData[slot];
    if (sd.w < 0.0) return;                    // not yet gathered
    // (a room probe's slot -- after the boxes' -- holds its position; it is drawn whatever the boxes say)
    const bool room = slot >= giRooms.x && slot < giRooms.x + giRooms.y;
    if (slot >= giRooms.x && !room) return;   // (the pool's unused slots)
    const int c = room ? 2 : (GI_CASCADES > 1 && slot >= giCounts[GI_CASCADES - 1].w) ? GI_CASCADES - 1 : 0;
    const float sp = giOrigin[min(c, GI_CASCADES - 1)].w;
    const vec3 P = room ? sd.xyz : sd.xyz * sp;
    // (a coarse probe inside the fine box is not drawn: the fine box's own answer there, and the picture uncrowded)
    if (c == GI_CASCADES - 1 && GI_CASCADES > 1 && giOrigin[0].w > 0.0) {
        const vec3 f = P / giOrigin[0].w - giOrigin[0].xyz;
        if (all(greaterThanEqual(f, vec3(0.0))) && all(lessThanEqual(f, vec3(giCounts[0].xyz) - 1.0))) return;
    }
    // the picked point's own probes: the eight of its fine-box cell (the four of the coarse box's nearest layer)
    bool used = false;
    if (pc.pick.w > 0.5 && !room) {
        const vec3 gp = pc.pick.xyz / sp;
        const vec3 d = sd.xyz - floor(gp);
        used = all(greaterThanEqual(d, vec3(-0.01))) && all(lessThanEqual(d, vec3(1.01)));
        if (pc.look.y > 0.5 && !used) return;
    } else if (pc.pick.w > 0.5 && pc.look.y > 0.5) {
        return;
    }
    const vec3 toCam = normalize(g.cameraPosition.xyz - P);
    vec3 right = normalize(cross(vec3(0.0, 1.0, 0.0), toCam));
    if (any(isnan(right))) right = vec3(1.0, 0.0, 0.0);
    const vec3 up = cross(toCam, right);
    const float r = pc.look.x * (used ? 1.6 : 1.0);
    gl_Position = g.viewProjection * vec4(P + (right * q.x + up * q.y) * r, 1.0);
    outState = vec4(float(c), sd.w < 0.5 ? 1.0 : 0.0, used ? 1.0 : 0.0, 0.0);
    outRight = right;
    outUp = up;
}
