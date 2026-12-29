// THE LOCAL EXPOSURE'S GRID (ADR-0812; the rule is shaders/vulkan/local_exposure.glsl): the drawn scene in LOCAL_GRID_W x
// LOCAL_GRID_H tiles, each a column of brightnesses: r the sum of log2 luminance, g the count.
kernel void localGridFill(texture2d<float, access::read> scene [[texture(0)]],
                          texture3d<float, access::write> grid [[texture(1)]],
                          uint2 tile [[thread_position_in_grid]]) {
    constexpr int kAcross = 12;   // samples each way in a tile
    float2 column[LOCAL_GRID_D];
    for (int k = 0; k < LOCAL_GRID_D; ++k) column[k] = float2(0.0);
    const float2 size = float2(scene.get_width(), scene.get_height());
    const float2 step = size / float2(LOCAL_GRID_W, LOCAL_GRID_H);
    for (int j = 0; j < kAcross; ++j)
        for (int i = 0; i < kAcross; ++i) {
            const float2 at = (float2(tile) + (float2(i, j) + 0.5) / float(kAcross)) * step;
            const float l = dot(scene.read(uint2(min(at, size - 1.0))).rgb, float3(0.2126, 0.7152, 0.0722));
            const float lg = clamp(log2(max(l, 1e-9)), LOCAL_LOG2_MIN, LOCAL_LOG2_MIN + LOCAL_LOG2_RANGE);
            // (shared between the two slices it lies between, so a slow change of brightness makes no step)
            const float z = localSlice(lg) * float(LOCAL_GRID_D) - 0.5;
            const int k = int(floor(z));
            const float f = z - float(k);
            column[clamp(k, 0, LOCAL_GRID_D - 1)] += float2(lg, 1.0) * (1.0 - f);
            column[clamp(k + 1, 0, LOCAL_GRID_D - 1)] += float2(lg, 1.0) * f;
        }
    for (int k = 0; k < LOCAL_GRID_D; ++k)
        grid.write(float4(column[k] / float(kAcross * kAcross), 0.0, 0.0), uint3(tile, uint(k)));
}

// ...spread over the neighbouring tiles and brightnesses
kernel void localGridBlur(texture3d<float, access::read> from [[texture(0)]],
                          texture3d<float, access::write> to [[texture(1)]],
                          uint3 at [[thread_position_in_grid]]) {
    constexpr int kWide = 3, kDeep = 2;
    const int3 last = int3(LOCAL_GRID_W, LOCAL_GRID_H, LOCAL_GRID_D) - 1;
    float2 sum = float2(0.0);
    for (int z = -kDeep; z <= kDeep; ++z)
        for (int y = -kWide; y <= kWide; ++y)
            for (int x = -kWide; x <= kWide; ++x) {
                const float w = exp(-float(x * x + y * y) / 5.0 - float(z * z) / 2.0);
                sum += from.read(uint3(clamp(int3(at) + int3(x, y, z), int3(0), last))).rg * w;
            }
    to.write(float4(sum, 0.0, 0.0), at);
}

// What the pixel at `uv`, this bright, is multiplied by
static float localExposureGain(texture3d<float> grid, float2 uv, float3 colour, float3 amount) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const float lg = log2(max(dot(colour, float3(0.2126, 0.7152, 0.0722)), 1e-9));
    const float2 g = grid.sample(smooth, float3(uv, localSlice(lg))).rg;
    // (a brightness nothing near shares, a lamp's own: its own surroundings)
    const float around = g.y > 1e-4 ? g.x / g.y : clamp(lg, LOCAL_LOG2_MIN, LOCAL_LOG2_MIN + LOCAL_LOG2_RANGE);
    return localGain(around, amount);
}
