// OCCLUSION DEPTH (engine/occlusion.h): the scene's depth reduced to one number per tile of about 16 x 16 pixels, the
// FARTHEST thing drawn there (reverse-Z, so the smallest depth). The CPU reads it a frame or two later: a box whose
// nearest point is farther than every tile it covers was hidden, and is not drawn.
//
// Follows shaders/vulkan/occlusion_reduce.comp at a5e18463, but for where the tiles lie. The CPU's test takes the picture to be
// evenly cut into `tiles`, so here it is: Vulkan's are 16 pixels exactly, and drift from the test's by up to a tile's
// width at the right and bottom edges when the picture is not a whole number of them. Each tile also takes in a pixel
// more all round, for the anti-aliasing's nudge (under a pixel), which the CPU's matrix leaves out.
kernel void occlusionReduce(
    depth2d<float> depth [[texture(0)]],
    device float* farthestIn [[buffer(0)]],
    constant uint2& tiles [[buffer(1)]],
    uint2 tile [[thread_position_in_grid]]
) {
    if (any(tile >= tiles)) return;
    const uint2 size = uint2(depth.get_width(), depth.get_height());
    const uint2 from = max(tile * size / tiles, 1u) - 1u;
    const uint2 to = min(((tile + 1u) * size + tiles - 1u) / tiles + 1u, size);   // (one past the last)
    // Four pixels a fetch, taken where they meet: one at a time cost 2 ms a frame on an M3.
    constexpr sampler edge(coord::normalized, address::clamp_to_edge, filter::nearest);
    float farthest = 1.0;
    for (uint y = from.y; y < to.y; y += 2u)
        for (uint x = from.x; x < to.x; x += 2u) {
            const float4 four = depth.gather(edge, (float2(x, y) + 1.0) / float2(size));
            farthest = min(farthest, min(min(four.x, four.y), min(four.z, four.w)));
        }
    farthestIn[tile.y * tiles.x + tile.x] = farthest;
}
