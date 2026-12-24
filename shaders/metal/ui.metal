// The game's own UI over the finished picture: textured quads in pixels (Renderer::submitUi). Follows
// shaders/vulkan/ui.vert and ui.frag at 4f3a599b. The colours are display values, straight alpha, and pass as they are.

struct UiVertex {
    float4 position [[position]];
    float2 uv;
    float4 tint [[flat]];
};

vertex UiVertex vertexUi(constant UiQuadData* quads [[buffer(0)]], constant float2& pictureSize [[buffer(1)]],
                         uint corner [[vertex_id]], uint quad [[instance_id]]) {
    const uint at[6] = {0, 1, 2, 0, 2, 3};   // top left, top right, bottom right, bottom left
    constant UiQuadData& q = quads[quad];
    const float2 p = q.corners[at[corner]].xy / pictureSize;
    return UiVertex{float4(p.x * 2.0 - 1.0, 1.0 - p.y * 2.0, 0.0, 1.0), q.corners[at[corner]].zw, q.tint};
}

fragment float4 fragmentUi(UiVertex in [[stage_in]], texture2d<float> picture [[texture(0)]],
                           sampler s [[sampler(0)]]) {
    return picture.sample(s, in.uv) * in.tint;
}
