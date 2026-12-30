// WHAT THE SKY DOES TO THE GROUND, shared by the shaders that need it and by Metal, which loads this file as it is.
#ifndef SKY_COMMON_GLSL
#define SKY_COMMON_GLSL

// THE SKY'S HORIZON, BY DIRECTION (ADR-0339): shared by sky.frag (the sky you see) and mesh.frag (the light it casts), so
// the two agree. The day model's horizon colour (day_night_cycle.cpp) is one colour all round; at a low sun the real sky
// is warm only toward the sun and a cooler, dimmer blue-grey away from it. With one colour every wall facing away
// from the sun was filled as warm as the wall facing it -- buildings "illuminated all around" at sunset (Glenn,
// 2026-11-05). The tint grows as the sun nears the horizon and is gone by mid-morning.
//   dir    -- the direction looked or lit toward (unit)
//   horizon, zenith -- the day model's colours
//   sunDir -- toward the sun (unit)
vec3 skyHorizonToward(vec3 dir, vec3 horizon, vec3 zenith, vec3 sunDir) {
    const float dusk = (1.0 - smoothstep(0.02, 0.35, sunDir.y)) * smoothstep(-0.18, 0.0, sunDir.y);
    if (dusk <= 0.0) return horizon;
    const vec2 d = dir.xz, s = sunDir.xz;
    const float az = dot(d, s) / (length(d) * length(s) + 1e-5);        // -1 away .. 1 toward the sun
    const float toward = pow(0.5 + 0.5 * az, 1.6);
    const float lum = dot(horizon, vec3(0.2126, 0.7152, 0.0722));
    const vec3 away = mix(zenith, vec3(lum) * vec3(0.68, 0.73, 0.95), 0.5) * 0.8;   // the anti-twilight: cool, dimmer
    return mix(horizon, mix(away, horizon * 1.2, toward), dusk);
}

// THE CLOUDS' SHADOW (ADR-0387; Glenn, 2026-11-08, the weather plan's part B): the light's line from this point read
// against the weather map where it crosses each cloud type's middle -- a cloud's footprint there takes up to `rect.w` of
// the sun (a heart ~85 %: the rest comes through and round it, scattered), less for a small shallow cell. Soft, as a
// cloud's shadow on the ground is (the footprint's own edge, ~100 m). Above the deck, or past the map: none.
// Each type at its own height: read at the whole deck's middle, a fair-weather cumulus at 1.5 km under a storm's
// range (the deck to 12 km) was read at ~5 km and cast its shadow kilometres along the sun (until 2026-11-09). A read
// counts only where the map's cell is that type (G: the slot), so a type's line never borrows another's footprint. A cell
// between two types, where one passes into the other, counts whole for both: the two heights are read at different places,
// and with the nearer type alone a cloud could be neither's at its own, a hole in its shadow with a hard edge (2026-12-29).
//   rect  -- xy the map's corner in the air, z 1 / its extent, w how much of the sun a cloud's heart takes (0: off)
//   drift -- xy the clouds' drift, z the height read at where no types are given
//   typeBase, typeMid -- each type's base and middle height (middle <= base: not given)
// The map at `height` along the light's line: x the shade, y the cell's type slot there.
vec2 cloudShadowAt(sampler2D cloudMap, vec4 rect, vec4 drift, vec3 worldPos, vec3 L, float height) {
    const float t = (height - worldPos.y) / L.y;
    if (t <= 0.0) return vec2(0.0);
    const vec2 uv = (worldPos.xz + L.xz * t + drift.xy - rect.xy) * rect.z;
    if (uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0) return vec2(0.0);
    const vec4 m = textureLod(cloudMap, uv, 0.0);
    const float depth = 0.55 + 0.45 * clamp(m.b + m.g * 0.5, 0.0, 1.0);   // a deep or severe cell shades more
    return vec2(smoothstep(0.2, 0.7, m.r) * depth, m.g);
}
// How much of the light toward L (unit) reaches worldPos past the clouds.
float cloudShadowOn(sampler2D cloudMap, vec4 rect, vec4 drift, vec4 typeBase, vec4 typeMid, vec3 worldPos, vec3 L) {
    if (rect.w <= 0.0 || L.y <= 0.02) return 1.0;
    float shade = 0.0;
    bool typed = false;
    for (int k = 0; k < 4; ++k) {
        if (typeMid[k] <= typeBase[k]) continue;
        typed = true;
        const vec2 s = cloudShadowAt(cloudMap, rect, drift, worldPos, L, typeMid[k]);
        shade = max(shade, s.x * (1.0 - smoothstep(0.5, 1.0, abs(s.y * 3.0 - float(k)))));
    }
    if (!typed) shade = cloudShadowAt(cloudMap, rect, drift, worldPos, L, drift.z).x;   // (the deck's middle, as before)
    return 1.0 - rect.w * shade;
}
#endif
