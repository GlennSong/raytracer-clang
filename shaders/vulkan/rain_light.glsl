// THE NEAR LIGHT ON A RAINDROP (ADR-0668, #391), the costly part of rain.glsl's rainLight: shared by mesh.frag (the near
// drops and splashes, a pixel each, and the sheets when rain_light.comp did not run) and rain_light.comp (the sheets'
// small picture). Included after globals.glsl, lighting_common.glsl and gi_common.glsl.
//
// What a drop at p sends toward the eye (toEye: unit, from p to the camera), from what is near it:
// - the light probes' light arriving from BEHIND it (the side away from the eye: what a drop throws on toward you), so
//   a drop in front of lit windows or a bright street takes their light;
// - the lamps of its froxel (street lamps, headlights: the clustered lights, rooms' lights left out -- no rain falls in
//   a room), each through a drop's forward-throwing phase (Henyey-Greenstein, g 0.6, 1 for an even spread): a lamp
//   behind the rain lights it about ten times as much as one behind you -- the bright rain in a headlight's beam or
//   round a street lamp.
// Returns rgb: the probes' light times their coverage plus the lamps' (a white drop's radiance), a: the probes'
// coverage (rain.glsl takes the sky for the rest)
vec4 rainNearLight(vec3 p, vec3 toEye) {
    float coverage;
    const vec3 probes = giIrradiance(p, -toEye, toEye, coverage);   // (E / pi: a white drop's radiance)
    vec3 lamps = vec3(0.0);
    uint off, n;
    if (clusterCellAt(p, off, n)) {
        const float gH = 0.6;
        for (uint k = 0u; k < n; ++k) {
            const Light L = clusterLights[clusterIndices[off + k]];
            const int type = int(L.typeRange.x);
            if (type == 1 || type == 3) continue;
            vec3 toL;
            // (a spot's cone opened right out, 1.0 in cosine, so it fades smoothly from its axis to behind it: the veil's
            // rings each cut a narrower cone's outline as a hard lit shape before a headlight. In rain a beam has no
            // edge -- the drops round the lamp glare -- and the phase below still sends most of it along the beam)
            const float reach = lightReach(L, p, 1.0, toL);
            if (reach <= 0.0) continue;
            const float c = dot(-toL, toEye);   // (the light's way on, against the way to the eye: 1 straight through)
            const float phase = (1.0 - gH * gH) / pow(1.0 + gH * gH - 2.0 * gH * c, 1.5);
            lamps += L.colorOuter.rgb * (reach * phase);
        }
    }
    return vec4(probes * coverage + lamps * (1.0 / PI), coverage);
}
