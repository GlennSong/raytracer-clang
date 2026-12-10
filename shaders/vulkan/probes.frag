#version 450
#extension GL_GOOGLE_include_directive : require
// THE LIGHT PROBES, SHOWN (probes.vert): each disc a ball lit by what its probe stored -- the irradiance its atlas tile
// holds toward the ball's normal there, pre-exposed as view 12 shows a surface's -- inside a ring of its state's colour:
// cyan the fine box, yellow the coarse box, (the room grids', when they come: orange); magenta filled a dead probe (inside
// geometry); white the ring of one the picked point uses.
#include "globals.glsl"
#include "gi_common.glsl"
#include "gbuffer.glsl"

layout(push_constant) uniform ProbesPush {
    vec4 look;
    vec4 pick;
} pc;

layout(location = 0) in vec2 inDisc;
layout(location = 1) flat in int inSlot;
layout(location = 2) flat in vec4 inState;
layout(location = 3) in vec3 inRight;
layout(location = 4) in vec3 inUp;

layout(location = 0) out vec4 outColor;
layout(location = 1) out vec4 outNormal;

void main() {
    const float r2 = dot(inDisc, inDisc);
    if (r2 > 1.0) discard;
    const vec3 toCam = cross(inRight, inUp);
    const vec3 n = normalize(inRight * inDisc.x + inUp * inDisc.y + toCam * sqrt(max(0.0, 1.0 - r2)));
    const vec3 ring = inState.z > 0.5   ? vec3(1.0)
                    : inState.x > 1.5 ? vec3(1.0, 0.5, 0.1)    // a room probe (room-probes plan step 2)
                    : inState.x > 0.5 ? vec3(1.0, 0.85, 0.1)
                                      : vec3(0.1, 0.9, 1.0);
    vec3 col;
    if (inState.y > 0.5) {
        col = vec3(1.0, 0.0, 1.0);
    } else if (pc.look.z > 0.5) {
        const vec2 irrSize = vec2(textureSize(giIrradianceAtlas, 0));
        const vec3 e = textureLod(giIrradianceAtlas, giTileUV(inSlot, n, GI_IRR_TILE, GI_IRR_IN, irrSize), 0.0).rgb;
        col = e * g.ambient.rgb * g.cameraPosition.w;   // (pre-exposed, as debug view 12)
    } else {
        col = ring * 0.5;
    }
    if (r2 > 0.7) col = ring;   // (the ring unlit: the scene target is pre-exposed, so a plain colour reads as itself)
    outColor = vec4(col, 1.0);
    outNormal = gbufEncode(n, 1.0, 0.0);
}
