#version 450
// THE AMBIENT OCCLUSION'S DENOISE (ADR-0651): gtao.frag takes few samples, turned differently at each pixel, which
// reads as speckle; this blurs it along one axis (run twice: across, then down), weighting each neighbour by how near
// its depth is to the centre's, so the occlusion of a wall never bleeds onto the street in front of it. Half
// resolution, in and out: r the visibility, g the view depth (passed through). There is no temporal filter yet; when
// there is, its history takes this pass's place.
layout(set = 0, binding = 0) uniform sampler2D aoTex;

layout(push_constant) uniform Push {
    vec2 step;   // one texel along the blur's axis, in uv
} pc;

layout(location = 0) in vec2 inUV;
layout(location = 0) out vec2 outAO;

void main() {
    const vec2 c = texture(aoTex, inUV).rg;
    if (c.y <= 0.0) {   // the sky
        outAO = c;
        return;
    }
    float sum = c.x, wsum = 1.0;
    for (int i = -4; i <= 4; ++i) {
        if (i == 0) continue;
        const vec2 s = texture(aoTex, inUV + pc.step * float(i)).rg;
        // (a relative depth gate: 3% of the distance, as Metal's bilateral blur)
        const float wd = s.y > 0.0 ? max(0.0, 1.0 - abs(s.y - c.y) / (0.03 * c.y)) : 0.0;
        const float w = exp(-float(i * i) / 8.0) * wd;
        sum += s.x * w;
        wsum += w;
    }
    outAO = vec2(sum / wsum, c.y);
}
