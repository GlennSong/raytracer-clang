// THE REAL ROOM IN THE NEAREST PANES (ADR-0649): a window of the viewer's own building or cabin, near enough
// (CameraUniforms::window), mirrors the room itself. shadeSurface fades the worked-out room out of such a pane; these draw
// the panes once more, for which way each faces, how much it mirrors and how deep it lies, and ray_reflect.metal's kernels
// then run on that as they do on the scene's own. (Only shadeSurface's G-buffer value is read, so the compiler drops the
// lighting.)
// Follows shaders/vulkan/mesh.frag's GLASS_GBUF at 501e0209.

struct PaneOut {
    float4 gbuffer [[color(0)]];
    float depth [[color(1)]];
};

// The nearest pane of a pixel stays: what the pixel holds is read back as it is drawn over
PaneOut paneOf(float4 gbuffer, float depth, float held) {
    if (gbufSpecular(gbuffer) <= 0.0 || depth <= held) discard_fragment();
    if (!gbufIndoor(gbuffer)) gbuffer.b += 128.0 / 255.0;   // (a ray that meets nothing takes the room's light)
    return {gbuffer, depth};
}

fragment PaneOut fragmentWindow(VertexOut in [[stage_in]], constant MaterialUniforms& material [[buffer(3)]], LIT_BINDINGS,
                                float held [[color(1)]]) {
    return paneOf(shadeSurface(geometryOf(in), materialOf(in, material), LIT_ARGUMENTS).gbuffer, in.position.z, held);
}

fragment PaneOut fragmentWindowInstanced(FragmentData in [[stage_in]], LIT_BINDINGS, float held [[color(1)]]) {
    return paneOf(shadeSurface(geometryOf(in), materialOf(in), LIT_ARGUMENTS).gbuffer, in.position.z, held);
}
