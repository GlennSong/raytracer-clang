#version 450
#extension GL_GOOGLE_include_directive : require
// Procedural-sky skybox (ADR-0057, Phase 4). Fullscreen triangle, no vertex
// buffer; reconstructs the world-space view ray via the inverse of the flipped
// clip transform (so it matches the geometry pass exactly). Drawn first with
// depth test/write off, so it fills the background. Do NOT normalize the ray
// here — far-plane offsets are affine in NDC; the fragment normalizes per pixel.

#include "globals_block.glsl"   // (the one globals block: never a copy)

layout(location = 0) out vec3 outViewDir;

void main() {
    vec2 uv = vec2(float((gl_VertexIndex << 1) & 2), float(gl_VertexIndex & 2));
    vec2 clip = uv * 2.0 - 1.0;
    gl_Position = vec4(clip, 1.0, 1.0);
    vec4 world = g.invViewProjection * vec4(clip, 1.0, 1.0);
    outViewDir = world.xyz / world.w - g.cameraPosition.xyz;
}
