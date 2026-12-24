// THE CAMERA'S MOTION ALONE (ADR-0661), one function for the temporal resolve (taa.frag), FSR 2's inputs
// (fsr2_inputs.comp, ADR-0664) and MetalFX's (post_upscale.metal, which loads this file as it is): where the point this
// pixel shows was on screen last frame, if only the camera moved.
// uv: the pixel's centre; depth: reverse-Z (0 = sky, which reprojects as a direction); jitter: this frame's camera
// nudge in device units (taken out, so the answer is the un-jittered point's); reproject: this frame's un-jittered clip
// to last frame's (g.taaReproject, worked out on the CPU in double). Device y runs down the screen, as Vulkan's does.
// Returns xy the uv last frame, z 1 where that point was behind last frame's camera (xy then means nothing), else 0.
vec3 cameraPrevUv(vec2 uv, float depth, mat4 reproject, vec2 jitter) {
    const vec2 ndc = uv * 2.0 - 1.0 - jitter;
    const vec4 prevClip = reproject * vec4(ndc, depth, 1.0);
    return vec3(uv - (ndc - prevClip.xy / prevClip.w) * 0.5, prevClip.w <= 0.0 ? 1.0 : 0.0);
}
