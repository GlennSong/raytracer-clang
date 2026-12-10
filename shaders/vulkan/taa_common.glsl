// THE CAMERA'S MOTION ALONE (ADR-0661), one function for the temporal resolve (taa.frag) and FSR 2's inputs
// (fsr2_inputs.comp, ADR-0664): where the point this pixel shows was on screen last frame, if only the camera moved.
// uv: the pixel's centre; depth: reverse-Z (0 = sky, which reprojects as a direction); jitter: this frame's camera
// nudge in device units (taken out, so the answer is the un-jittered point's); reproject: this frame's un-jittered clip
// to last frame's (g.taaReproject, worked out on the CPU in double). behind: that point was behind last frame's camera.
vec2 cameraPrevUv(vec2 uv, float depth, mat4 reproject, vec2 jitter, out bool behind) {
    const vec2 ndc = uv * 2.0 - 1.0 - jitter;
    const vec4 prevClip = reproject * vec4(ndc, depth, 1.0);
    behind = prevClip.w <= 0.0;
    return uv - (ndc - prevClip.xy / prevClip.w) * 0.5;
}
