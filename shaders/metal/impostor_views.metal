// --- Far trees seen from many sides (FLAG_IMPOSTOR_VIEWS) ---
// A far tree is ONE card turned to the camera, and its picture is put together from views baked all round it: 8 round
// the trunk by 3 heights, 35 degrees apart (forest.h). The four nearest the camera's direction are blended, each read
// where this pixel's point falls in that view, so the outline holds as the views change.
// Follows shaders/vulkan/mesh.frag's impostorSample and impostorSelfShadow at cc84070.

constant int IMPOSTOR_AZIMUTHS = 8, IMPOSTOR_ELEVATIONS = 3;
constant float IMPOSTOR_ELEVATION_STEP = 0.6108652;   // 35 deg
// The depth is read no coarser than this mip (20 x 40 pixels a view): below it a view blurs into its neighbours
constant float IMPOSTOR_DEPTH_LOD = 2.0;

// One card, as vertexMainInstanced passes it on: the same at every corner
struct ImpostorCard {
    float3 centre;
    float  yaw;
    float  halfWidth, halfHeight;   // of the window every view is framed in (m)
    float2 corner, cell;            // its block of views in the atlas, and one view's size there
};
ImpostorCard impostorCard(float3 origin, float3 tangent, float2 texcoord, float2 viewSize) {
    return {origin, tangent.z, tangent.x, tangent.y, texcoord, viewSize};
}

// A world direction or offset in the tree's own frame, and back
float3 toTree(ImpostorCard card, float3 w) {
    const float c = cos(card.yaw), s = sin(card.yaw);
    return float3(w.x * c + w.z * s, w.y, -w.x * s + w.z * c);
}
float3 fromTree(ImpostorCard card, float3 t) {
    const float c = cos(card.yaw), s = sin(card.yaw);
    return float3(t.x * c - t.z * s, t.y, t.x * s + t.z * c);
}

// The four views about a direction (the tree's frame), and each one's share
struct ImpostorPick {
    int a0, a1, e0, e1;
    float wa, we;
};
ImpostorPick impostorPick(float3 direction) {
    ImpostorPick p;
    float fa = atan2(direction.x, direction.z) / 6.2831853 * float(IMPOSTOR_AZIMUTHS);
    fa = fa < 0.0 ? fa + float(IMPOSTOR_AZIMUTHS) : fa;
    p.a0 = int(floor(fa)) % IMPOSTOR_AZIMUTHS;
    p.a1 = (p.a0 + 1) % IMPOSTOR_AZIMUTHS;
    p.wa = fract(fa);
    const float fe = clamp(asin(clamp(direction.y, -1.0, 1.0)) / IMPOSTOR_ELEVATION_STEP, 0.0,
                           float(IMPOSTOR_ELEVATIONS - 1));
    p.e0 = min(int(floor(fe)), IMPOSTOR_ELEVATIONS - 1);
    p.e1 = min(p.e0 + 1, IMPOSTOR_ELEVATIONS - 1);
    p.we = fe - float(p.e0);
    return p;
}
struct ImpostorView {
    float3 d, r, u;   // toward its eye, its right, its up
    float2 cell;      // which one: round, and up
    float  weight;
};
ImpostorView impostorView(ImpostorPick p, int k) {
    ImpostorView v;
    const int a = (k & 1) == 0 ? p.a0 : p.a1, e = (k & 2) == 0 ? p.e0 : p.e1;
    v.weight = ((k & 1) == 0 ? 1.0 - p.wa : p.wa) * ((k & 2) == 0 ? 1.0 - p.we : p.we);
    const float az = float(a) * 6.2831853 / float(IMPOSTOR_AZIMUTHS), el = float(e) * IMPOSTOR_ELEVATION_STEP;
    v.d = float3(sin(az) * cos(el), sin(el), cos(az) * cos(el));
    v.r = float3(cos(az), 0.0, -sin(az));
    v.u = cross(v.d, v.r);
    v.cell = float2(float(a), float(e));
    return v;
}
// Where a point (the tree's frame) falls in a view: -1..1 inside its window; and there in the atlas
float2 impostorWindow(ImpostorCard card, ImpostorView v, float3 p) {
    return float2(dot(p, v.r) / card.halfWidth, dot(p, v.u) / card.halfHeight);
}
float2 impostorUv(ImpostorCard card, ImpostorView v, float2 xy) {
    return card.corner + (v.cell + float2(xy.x * 0.5 + 0.5, 0.5 - xy.y * 0.5)) * card.cell;
}

struct ImpostorSample {
    float4 colour;   // and how much of the pixel the tree covers
    float  lod;      // the mip the picture was read at
    float3 normal;   // the world's
    float3 front;    // the tree's nearest part under this pixel (the tree's frame)
};
// `posDx`, `posDy`: the world position's screen derivatives. Each view's own are worked out from them: a view is flat, so
// they are exact, and a pixel whose neighbour picked another view does not see a jump.
// `lit` false reads the outline alone (colour.a and lod): the depth pass's half.
ImpostorSample impostorSample(ImpostorCard card, texture2d<float> albedoMap, texture2d<float> normalMap, sampler s,
                              float3 worldPos, float3 posDx, float3 posDy, float3 eye, bool lit) {
    const float3 toEye = normalize(toTree(card, eye - card.centre));
    const float3 p = toTree(card, worldPos - card.centre);
    const float3 pDx = toTree(card, posDx), pDy = toTree(card, posDy);
    const ImpostorPick pick = impostorPick(toEye);
    const float2 size = float2(albedoMap.get_width(), albedoMap.get_height());
    const float2 perWindow = float2(0.5, -0.5) * card.cell;
    ImpostorSample o = {float4(0.0), 0.0, float3(0.0), float3(0.0)};
    float3 n = float3(0.0);
    for (int k = 0; k < 4; ++k) {
        const ImpostorView v = impostorView(pick, k);
        const float2 xy = impostorWindow(card, v, p);
        const float2 uv = impostorUv(card, v, xy);
        const float2 dx = impostorWindow(card, v, pDx) * perWindow, dy = impostorWindow(card, v, pDy) * perWindow;
        const float2 tx = dx * size, ty = dy * size;
        const float lod = clamp(0.5 * log2(max(max(dot(tx, tx), dot(ty, ty)), 1e-12)), 0.0,
                                float(albedoMap.get_num_mip_levels() - 1));
        if (k == 0) o.lod = lod;
        if (any(abs(xy) >= 1.0)) continue;   // (outside a view's window is nothing, not the next view's tree)
        const float4 picture = albedoMap.sample(s, uv, level(lod));
        const float w = v.weight * picture.a;
        o.colour += float4(picture.rgb * w, w);
        if (!lit || w <= 0.0) continue;
        const float3 tn = normalMap.sample(s, uv, level(lod)).xyz * 2.0 - 1.0;
        n += (v.r * tn.x + v.u * tn.y + v.d * tn.z) * w;
        const float z = normalMap.sample(s, uv, level(min(lod, IMPOSTOR_DEPTH_LOD))).a;   // (its alpha is the depth)
        o.front += (v.r * dot(p, v.r) + v.u * dot(p, v.u) +
                    v.d * ((z * 2.0 - 1.0) * (card.halfWidth + card.halfHeight))) * w;
    }
    const float cover = max(o.colour.a, 1e-4);
    o.colour = float4(o.colour.rgb / cover, o.colour.a);
    o.front = o.front / cover;
    o.normal = fromTree(card, dot(n, n) > 1e-8 ? normalize(n) : toEye);
    return o;
}
// The alpha it is cut by: thin twigs average away down the mips, so the coverage is given back (as leafCut's)
float impostorCut(ImpostorSample seen) { return seen.colour.a * (1.0 + seen.lod * 0.3); }

// THE CROWN'S SHADOW ON ITSELF: a card is one flat plane, so the shadow map sees no depth in it and a far tree against
// the sun glowed all over. The views nearest the SUN stand in for its shadow map: the deeper `front` lies under the
// leaves the sun meets first, the less sun it gets. 1 lit .. 0 under the whole crown.
float impostorSelfShadow(ImpostorCard card, texture2d<float> albedoMap, texture2d<float> normalMap, sampler s,
                         ImpostorSample seen, float3 toSun) {
    const ImpostorPick pick = impostorPick(toTree(card, toSun));
    const float fall = 0.15 * card.halfWidth + 0.5, bias = 0.25 + 0.05 * card.halfWidth;
    const float lod = min(seen.lod + 1.0, IMPOSTOR_DEPTH_LOD);
    float lit = 0.0;
    for (int k = 0; k < 4; ++k) {
        const ImpostorView v = impostorView(pick, k);
        const float2 xy = impostorWindow(card, v, seen.front);
        float l = 1.0;
        if (all(abs(xy) < 1.0)) {
            const float2 uv = impostorUv(card, v, xy);
            const float a = albedoMap.sample(s, uv, level(lod)).a;
            const float under = (normalMap.sample(s, uv, level(lod)).a * 2.0 - 1.0) * (card.halfWidth + card.halfHeight) -
                                dot(seen.front, v.d);
            l = mix(1.0, exp(-max(under - bias, 0.0) / fall), clamp(a * 2.0, 0.0, 1.0));
        }
        lit += l * v.weight;
    }
    return lit;
}
