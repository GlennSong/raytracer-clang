// THE RAIN IN METAL is mostly Vulkan's own text, shaders/vulkan/rain.glsl -- the far rain's streaks and veil, the light on
// a drop, the rings on water -- loaded between this file and rain.metal. As with the clouds (clouds_open.metal), GLSL's
// functions reach their settings and pictures by name, as globals, which Metal has none of: so they become the functions
// of a struct that holds those same names. This file opens the struct; rain.metal adds what is written for Metal and
// closes it.

// The rain map asked at one point: 1 where the rain reaches it. Four reads 0.75 texel off it, each a 2x2 of its own.
inline float rainMapOpen(depth2d<float> map, sampler compare, float4x4 rainVP, float bias, float3 p) {
    const float4 clip = rainVP * float4(p, 1.0);
    const float3 ndc = clip.xyz / clip.w;
    const float2 uv = float2(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    if (any(uv < 0.0) || any(uv > 1.0) || ndc.z < 0.0 || ndc.z > 1.0) return 1.0;   // (past the map: open)
    const float o = 0.75 / float(map.get_width()), d = ndc.z - bias;
    return 0.25 * (map.sample_compare(compare, uv + float2(-o, -o), d) + map.sample_compare(compare, uv + float2(o, -o), d) +
                   map.sample_compare(compare, uv + float2(-o, o), d) + map.sample_compare(compare, uv + float2(o, o), d));
}

struct Rain {
    constant RainUniforms& g;
    depth2d<float> map;           // THE RAIN MAP (ADR-0612): what the rain, falling straight down, meets first
    sampler mapCompare;
    sampler2D rainLightTex;       // the far rain's near light, made small (rainLightKernel)
    device const LightUniforms& lightData;
    LampLists lamps;
    GiProbes probes;              // (GiProbes{}: none, where only the map is asked)

    // GLSL's words for things Metal spells another way
    static float atan(float y, float x) { return atan2(y, x); }
    static float pow(float x, float y) { return metal::pow(abs(x), y); }   // (a ring's profile squares a signed distance)
    static int2 textureSize(sampler2D s, int) { return int2(s.picture.get_width(), s.picture.get_height()); }

    // The sky round a drop: its colours and the sun's glow alone. (environment.metal's sampleEnvironment has the stars, the
    // moon and the city's glow in it too, and a drop asks along the horizon whatever its height: a star there stood as a
    // bright line from the ground to the top of the picture.)
    // Follows shaders/vulkan/mesh.frag sampleEnvironment at 501e0209.
    float3 sampleEnvironment(float3 dir) {
        const float3 horizon = skyHorizonToward(dir, lightData.skyHorizon, lightData.skyZenith, g.skySunDir.xyz);
        const float3 sky = mix(horizon, lightData.skyZenith, sqrt(saturate(dir.y)));
        const float3 below = mix(horizon, lightData.skyGround, smoothstep(0.0, -0.4, dir.y));
        const float toSun = max(dot(dir, g.skySunDir.xyz), 0.0);
        return mix(below, sky, smoothstep(-0.05, 0.05, dir.y)) +
               g.skySunColor.rgb * (g.skySunDir.w * (8.0 * pow(toSun, 256.0) + pow(toSun, 32.0) + 0.15 * pow(toSun, 4.0)));
    }
