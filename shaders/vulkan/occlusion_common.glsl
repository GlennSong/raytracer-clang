// WHAT AN OCCLUDED POINT LOSES (ADR-0651): one text for Vulkan (mesh.frag) and Metal (lighting_surface.metal), which
// loads this file as it is. `visibility` is the share of the sky a point can see, 1 all of it.

// MULTI-BOUNCE (Jimenez et al. 2016): a corner's walls send some light back into it, more when they are bright -- the
// occlusion a surface of this albedo really sees, fitted to ray-traced references (a white corner darkens far less than
// a black one)
vec3 occlusionMultiBounce(float visibility, vec3 albedo) {
    const vec3 a = 2.0404 * albedo - 0.3324;
    const vec3 b = -4.7951 * albedo + 0.6417;
    const vec3 c = 2.7552 * albedo + 0.6903;
    return max(vec3(visibility), ((visibility * a + b) * visibility + c) * visibility);
}

// SPECULAR OCCLUSION (Lagarde & de Rousiers, "Moving Frostbite to PBR", 2014): what an occluded point loses of its
// reflection -- the same visibility, but a glossy lobe seen head-on looks out past a crevice's walls more than a matte
// one does, so the loss grows with the roughness and the grazing view
float specularOcclusion(float NdotV, float visibility, float roughness) {
    const float alpha = roughness * roughness;   // (the paper's roughness is the GGX alpha)
    return clamp(pow(NdotV + visibility, exp2(-16.0 * alpha - 1.0)) - 1.0 + visibility, 0.0, 1.0);
}
