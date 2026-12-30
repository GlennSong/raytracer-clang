# Renderer Parity Matrix — Vulkan ↔ Metal ↔ WebGPU

The project ships three render backends behind the `Renderer` seam (ADR-0001):
**Vulkan** (Linux + Windows, ADR-0057), **Metal** (macOS / visionOS) and
**WebGPU** (the browser build, ADR-0058, `docs/webgpu-renderer-plan.md`). The
stated goal is graphical parity — the viewport should look the same on any
platform. This document is the running ledger of that parity, plus a
verification log, because development happens on one machine at a time and a
feature added (or checked) on one backend can silently lag on the others.

**Vulkan is now the reference backend.** Since August 2026 development happens
on Linux (RTX 3080), and most rendering features since then landed in Vulkan
only. Metal was the reference before that; the rows written then still read
that way. The owner's position (2026-11-07): Metal and WebGPU not having parity
is fine for now — this ledger is the list of what they lack.

## How to maintain this (the process)

**Whenever you add or change a renderer feature, update this file in the same
change.** Concretely:

1. Add or edit the feature's row. Set the status for the backend you touched.
2. If you implemented a feature on only one backend, mark the others ❌/⚠️ so
   the gap is visible — don't leave it blank.
3. Status is two things: *implemented?* and *verified on real hardware?* Code
   written blind (no device to run it on — e.g. Metal edits made on Linux, or
   any WebGPU change) is 🟡 until someone runs it on the device and confirms it
   matches. Flip 🟡 → ✅ only after a device check, and add a dated line to the
   Verification Log below.
4. If a backend approximates another (e.g. analytic IBL vs a baked cube), use
   ⚠️ and say how it differs in Notes.
5. When you close a gap, also strike it from the Parity backlog below the
   matrix.

This is deliberately tech-debt accounting: ⚠️/❌/🟡 cells are the backlog.

## Legend

| Symbol | Meaning |
| --- | --- |
| ✅ | Implemented **and** verified on device |
| 🟡 | Implemented, **not yet** verified on device (written blind / awaiting a run) |
| ⚠️ | Partial or approximated — renders, but not 1:1 with the reference backend |
| ❌ | Not implemented |
| — | Not applicable |

How to read the columns:

- **Vulkan** reflects `src/renderer/vulkan/` + `shaders/vulkan/`. Rows added in
  the 2026-11-07 re-survey are ✅ where the feature was developed and shot on the
  RTX 3080 (per its ADR/commit); older rows keep their logged status.
- **Metal** reflects `src/renderer/metal/` + `shaders/metal/`. Features from
  before August 2026 are ✅ (developed on the author's Mac). Metal shader edits
  made since then were written on Linux with no Mac in the loop, so they are 🟡.
- **WebGPU** reflects `src/renderer/webgpu/webgpu_renderer.cpp` +
  `shaders/webgpu/`. It compiles and links (emsdk 6.0.1) but **has never been
  checked in a real GPU browser** (headless SwiftShader does not composite the
  canvas), so nothing on it is ✅. Only WGSL modules the renderer embeds
  (`kMeshWgsl`, `kSsaoWgsl`, `kSsrWgsl`, `kBloomWgsl`, `kCompositeWgsl`,
  `kBrdfWgsl`, `kBlitWgsl`, `kAtmosphereWgsl`) run at all; `clouds.wgsl`,
  `water.wgsl` and `star.wgsl` exist but are not wired.

## Matrix

### Forward shading & materials
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| PBR (albedo/metallic/roughness/emission) | ✅ | ✅ | 🟡 | Cook-Torrance GGX; verified rendering `arena.json` (Vulkan). WebGPU `mesh.wgsl` is a port. |
| Texture maps: albedo / MR / AO / emissive | ✅ | ✅ | 🟡 | glTF MR convention. |
| Normal mapping (TBN) | ✅ | ✅ | 🟡 | Vulkan `mesh.vert` passes world tangent; `mesh.frag` builds the TBN and perturbs N on texFlags bit 2 (ported from `lighting.metal`). WebGPU: only with a map and a real tangent. |
| Per-vertex tint | ✅ | ✅ | 🟡 | |
| Analytic procedural surface library | ⚠️ | ✅ | ⚠️ | 2026-12-24: ids 1 to 11 (brick to road paint) are one text, `shaders/vulkan/surfaces.glsl`, which Metal loads too; `surfaces_facade.metal` is gone, and WebGPU still has the older, darker asphalt. Asphalt's stones, relief and wear (id 26, ADR-0792), the sidewalks (27) and the road's paint (28, ADR-0793), and freeways, their shoulders and car parks (29, 30, 31, ADR-0795) are in that text as well, their ids in `surface_ids.glsl`: seen on Metal, not yet on Vulkan; WebGPU draws 26 and 29 to 31 as its plain asphalt (a car park with plain lines), 27 as its older paving, 28 flat. Before that, 2026-08-23: the Vulkan port had drifted — `surfTerrain` (13), `surfWater` (12) and the whole `applySurfaceRelief` layer (road/terrain/water normal+roughness) were missing from `mesh.frag`, and the road tilt still used the pre-c5fe504 0.6. All ported to current Metal; water albedo+waves device-verified (RTX 3080), terrain grain/relief and the 0.35 road tilt await a Metal-side A/B (same-pose `shot` captures both backends now). Originally ported byte-for-byte from the Metal library, which since 2026-07-29 is one module per material: `surfaces_facade.metal` (the ten tiling patterns) + `surface_{road,water,terrain}.metal` (each holding that material's albedo **and** its normal/roughness relief) + `surfaces.metal` (the `applySurface` / `applySurfaceRelief` dispatchers). The primitives they build on (`hash21`/`vnoise2`/`fbm2`/`tile1`/`surfUV`) stay in `common.metal`. **WebGPU:** ids 1–11 only (facade patterns + road markings) and the road relief; no `surfTerrain`/`surfWater` and no terrain/water relief. |
| A street's kerb map (Surface::Carriageway) | 🟡 | ✅ | ❌ | ADR-0805, 2026-12-29: the distance from the kerb by world position, from an 8-bit map in the occlusion slot (`kerbDistance`); the wear and the repairs (`streetRepairSpot`, `streetRepairAway`) are shared text in `surfaces.glsl`. Metal: `surface_road.metal`, seen on an M3. Vulkan: `mesh.frag` and `features[3].xyz`, written on a Mac, not compiled or run. |
| Directional / point / spot lights | ✅ | ✅ | 🟡 | ADR-0017 physical units. WebGPU loops 32 lights a frame; Vulkan and Metal light from clusters (see Clustered lights). |
| Room lights kept to their rooms, and their bounce (ADR-0365, 0657) | ✅ | ✅ | ❌ | A room's light stops at its walls and ceiling (`roomLightInside`), and gives the room about half as much again off its surfaces (`roomBounce`). Metal since 2026-12-24 (`lighting_brdf.metal`); where a room's light probes reach, they take the guess's place, as on Vulkan. |
| Fog | ✅ | ✅ | ⚠️ | Aerial-perspective fog in `mesh.frag` (1-exp(-density·dist)), params via the globals UBO `fog` field. Vulkan fades toward the **sky** the surface occludes (d9003dd7; Metal's scattering sky does the same). WebGPU still fades toward the fixed `fog.rgb` — the old Vulkan behaviour that turned night distances white. |
| Underwater (#58): absorption, caustics, Snell's window | ✅ | 🟡 | ❌ | 2026-09-28, Vulkan only (`composite.frag` `underwaterScene`, driven by `SceneLighting::underwater` from UnderwaterSystem): per-channel absorption along each ray's underwater path, iterated-warp caustics on up-facing bed, the surface from below (sky disc inside ~48.6 deg, the depths mirrored outside). Device-verified on the RTX 3080 in river_valley's sea. Metal and WebGPU ignore the params (surface-level scenes unchanged). Metal since 2026-12-24 (`post_composite.metal`), seen in `river_valley` by day and at night, with no Vulkan picture beside it. |
| Transparency / alpha blending | 🟡 | ✅ | ❌ | Material `opacity < 1` routes to a blended pipeline (Vulkan: premultiplied, no depth write, normal G-buffer masked), drawn back-to-front after opaque. Vulkan has been in daily use through the glass work (Sept–Oct) but no formal device check is logged. **WebGPU has no transparent pass**: `opacity` is ignored, so glass, water panes and sprites draw opaque. |
| Alpha-tested foliage + depth prepass | ✅ | 🟡 | 🟡 | `mesh.frag` discards under the albedo alpha mask (FLAG_ALPHA_TEST) — the visual cutout. Vulkan (ADR-0651): ONE depth + normal prepass for the whole near opaque scene and the terrain (350 m), `mesh.frag` with DEPTH_PREPASS so its cuts match, the scene pass depth-equal over it; it feeds the ambient occlusion. Metal has the same (`lighting_prepass.metal`, 2026-12-24), but at any distance and not to 350 m (ADR-0804: far ground and walls hidden behind others were shaded in full; the picture is the same; not tried on Vulkan); grass and what is seen only from the front stay out of it. WebGPU none. |

### Shadows
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| Cascaded shadow maps + PCF | ✅ | ✅ | 🟡 | Device-verified on Vulkan (Phase 3). WebGPU uses a comparison sampler (hardware 2x2). |
| Shadow strength | ✅ | ✅ | ❌ | WebGPU's shadow term is on/off; no strength uniform. |
| Shadow artistic tint / ambientStrength | 🟡 | ✅ | ❌ | Occluded direct + ambient lerp toward `shadowTint` (globals); `ambientStrength` darkens IBL separately. Ported from `lighting.metal`. Not in `mesh.wgsl`. |

### Environment & IBL
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| Procedural sky + day/night + FBM clouds | ✅ | ✅ | ⚠️ | `sky.frag`; part of the verified arena render. WebGPU's `fs_sky` draws the gradient, sun, moon, stars and city glow but **no 2D cloud layer**. |
| Terrain horizon shadows (mountains) | ✅ | 🟡 | ❌ | 2026-08-26: `terrainShadow` in mesh.frag — an R8 horizon map (set 0 binding 4; `setTerrainHorizon`) of sin(horizon elevation) toward light 0, marched on the CPU from a 256² raster of the analytic terrain (`engine/procgen/terrain_horizon.*`, job-pool rows) whenever the light moves > 2°; multiplies the cascade visibility. The camera-side disc occlusion is backend-agnostic (CPU). Metal/WebGPU: the `setTerrainHorizon` seam is a no-op — bind the texture and port the 12-line lookup. Metal since 2026-12-24 (`terrainShadow` in `surface_terrain.metal`, fragment texture 21), seen in `river_valley` before sunset. |
| Stars + Milky Way (celestial sphere) | ✅ | 🟡 | 🟡 | 2026-08-26: `starField` — procedural field hashed on a seamless 3-D LATTICE over the EQUATORIAL frame (`skyCelX/Y/Z` globals, rotated by sidereal time on the CPU; one candidate per voxel, 27-neighbour lookup), power-law brightness, blue-white..warm tint, Milky Way band on the real galactic pole; gated by `skyStars.x` (day / moon wash), horizon extinction, under the clouds. Vulkan device-run on the metro; `environment.metal` (both paths; the stars seen on an M3 2026-12-24) and `mesh.wgsl` (uncompiled here) mirror it. |
| Moon disc with phases (the month) | ✅ | 🟡 | 🟡 | 2026-08-26: `moonDisc` — a sphere disc lit from the TRUE sun (`skyMoonDir`/`skyMoonSun` globals), crescent/quarter/full by construction, earthshine floor, glow ∝ lit fraction. Vulkan device-run on the metro (reference); `environment.metal` (both the procedural and scattering paths) (a half moon seen on an M3 2026-12-24) and `mesh.wgsl` (uncompiled here) mirror it. |
| HDR equirectangular environment | 🟡 | ✅ | 🟡 | Vulkan and WebGPU sample the equirect directly (`uploadTextureHDR`); unverified. |
| Texture without smaller copies (`uploadTextureSharp`, the far city's lit windows, ADR-0801) | 🟡 | ✅ | ❌ | Vulkan written on the Mac, neither compiled nor run; WebGPU uses its ordinary upload. |
| IBL: irradiance + GGX-prefilter + BRDF LUT | ⚠️ | ✅ | ⚠️ | **BRDF LUT done** on Vulkan (🟡, baked split-sum at set 0 binding 3, used by `mesh.frag`) and WebGPU (`brdf_lut.wgsl`). Irradiance + GGX-prefilter still use the analytic sky/equirect approximation on both (WebGPU blurs by a crude `mix` toward irradiance) — the baked prefiltered + irradiance cubes are Metal-only. |
| Reflection probes (parallax) | ✅ | 🟡 | ❌ | 2026-11 (ADR-0372..0375, 0380): ProbeSystem places them along the streets and indoors, the renderer captures a few faces a frame (G-buffer cube array), relights them each frame (`probe_relight.comp`), prefilters their mips (`probe_prefilter.comp`) and `mesh.frag` reads them by a plan grid with a parallax box; near the camera the reflection rays replace them (ADR-0376). Read only under the physical sky (the default since ADR-0505). Metal since 2026-12-24 (`reflect_probes.metal`, `reflect_probes_relight.metal`, `reflect_probes.h`), by the same rules. Its ✅ here had stood for older probes of its own, which draw only under the classic sky, so until then Metal's surfaces mirrored open sky alone. 🟡: not compared side by side with Vulkan. WebGPU: `setReflectionProbes` is a no-op. |
| Reflections by rays near the camera (`RT_RT_REFLECT=0` the A/B) | ✅ | 🟡 | ❌ | ADR-0376: smooth surfaces within 150 m mirror what stands round them, traced at half size and filtered; the probes or the sky further off. Metal since 2026-12-24 (`ray_reflect.metal`, `ray_hit.metal`; an M3 or later, as the lamps' shadows): the buildings opposite stand in a tower's glass by day, their lit windows by night. A hit takes the street's lamps from the boxes round the camera (ADR-0640), as on Vulkan. A ray that meets nothing takes the street's probe. 🟡: the viewer's own window glass still mirrors the worked-out room (ADR-0649). Measured: the last entry of the log below. Not looked at from low over water. Since 2026-12-30, on Metal only: a metal reflects in its own colour (gold was silver by rays), smooth metal up to roughness 0.225 takes all its reflection from the rays, a ray starts mm off the surface close up instead of 3 cm, and a metal met by a ray mirrors the sky instead of being black. |
| Light probes round the camera and in the rooms (`render.gi`; `RT_GI=0` or `1`, `overlay gi off` the A/B) | ✅ | 🟡 | ❌ | ADR-0627, 0628, 0640, 0644 to 0648, 0654: two boxes of probes round the camera, and a grid in each room near it, gather the light round them by rays, 1,024 probes a frame; a surface in the shade then takes the light of what stands round it in place of the open sky's. Metal since 2026-12-24 (`gi_probes.metal`, `gi_update.metal`, `light_probes.h`; an M3 or later): the same rules and the same `gi?` and `view 12` to `16`. `overlay probes on` draws the probes themselves (`probes_shown.metal`). 🟡: not compared side by side with Vulkan. Measured: the last entry of the log below. |
| The real room in the viewer's own panes (`RT_GLASS_RAYS=0` the A/B) | ✅ | 🟡 | ❌ | ADR-0649: from inside a building or a cabin, glass within 30 m mirrors the room itself, by rays, fading over 5 m into the worked-out room beyond. Metal since 2026-12-24 (`window.metal`, then `ray_reflect.metal`'s kernels a second time; an M3 or later). 🟡: not compared side by side with Vulkan; a car's cabin not looked at. |
| Physically-based scattering sky (transmittance + sky-view LUTs) | ✅ | ✅ | ❌ | Vulkan since 2026-11 (ADR-0366..0371): the CPU's transmittance and multiple-scattering tables (`engine/sky/sky_atmosphere.h`), the sky view each frame (`sky_view.comp`), the aerial-perspective volume, the sky cube with GGX mips and the sky's light as harmonics; the clouds' sun tinted by the air above them (ADR-0369). The default since ADR-0505 (2026-11-25); `RT_SKY=classic`, the Debug window's Day / Night box or `daynight sky classic` draw the analytic day model instead. Metal's ✅ is its older scattering sky (Piedmont P5, 50b92739, 2026-07-25), opt-in per level; Vulkan's own is the next row. |
| The physical sky as the day (ADR-0366..0371) | ✅ | 🟡 | ❌ | Vulkan's, in the row above. Metal, written 2026-12-23, seen on an M3 2026-12-24 by day, at sunset and by night: `sky_physical_bake.metal` draws the sky view, the cubemap blurred for each roughness and the aerial volume every frame; `sky_physical.metal` reads them, with the ambient as harmonics, the indoor share of the sky and the real-units emission scale. The air's formulas are not a port: Metal loads Vulkan's `atmosphere_common.glsl`, and what each pass is given comes from `src/renderer/physical_sky_params.h`, which both read. Metal's once-baked reflection probes are not used while it is on (their light would be another hour's); surfaces reflect the sky's cubemap. WebGPU: the classic day. |
| Auto exposure (ADR-0368) | ✅ | 🟡 | ❌ | The scene's pixels counted by brightness each frame, and the exposure led by the middle and the bright end of the count. The bins and the reading are `src/renderer/luminance_meter.h`, one for both backends (`tests/test_luminance_meter.cpp`). Metal (2026-12-23; seen on an M3 2026-12-24): `luminanceHistogram`, and the scene passes draw with the exposure already in (`LightUniforms::preExposure`, `RT_PREEXPOSE=0` to compare). Small lights at night (`measuredSceneLights`, ADR-0802): seen on Metal; Vulkan written on the Mac, neither compiled nor run. |
| Local exposure (ADR-0812) | ❌ | ✅ | ❌ | By day, wide dark parts of the picture are turned up and wide bright ones a little down, by a 40 x 24 x 32 grid of place and brightness. The rule is `shaders/vulkan/local_exposure.glsl`; Metal fills and blurs the grid in `local_exposure.metal` and reads it in `fragmentComposite` (2026-12-29, about 0.35 ms). Vulkan still needs the two compute passes and the read in `composite.frag`. `RT_LOCAL_EXPOSURE=0` to compare. |
| Sky horizon by direction (ADR-0339) | ✅ | 🟡 | ❌ | 2026-11-05 (0a429b55): `skyHorizonToward` in `sky_common.glsl`, shared by `sky.frag` and the ambient in `mesh.frag` — at a low sun the horizon is warm only toward the sun, so walls facing away are no longer filled warm. Metal loads the same file since 2026-12-23 (a sunset seen on an M3 2026-12-24). WebGPU uses one horizon colour all round. |
| Light pollution (city sky glow, stars fade) | ✅ | 🟡 | 🟡 | dc05c3cb: a warm horizon dome toward the city (`skyCity`), the faint stars and the Milky Way fading with pollution. Ported to `environment.metal` and `mesh.wgsl`. On Metal the warm glow behind the town and the thinned stars were seen on an M3 on 2026-12-24; WebGPU's is uncompiled and unrun. |
| Ambient strength scales sky light, not its reflection | ✅ | ✅ | 🟡 | 5b269793 (2026-10-16): Vulkan and WebGPU brought in line with Metal — mirrors (glass towers) show the sky at its own brightness. |
| Planetary atmosphere (single scattering) | ❌ | 🟡 | 🟡 | Fullscreen Rayleigh+Mie raymarch (procedural-planet-plan P3), a port of the tested CPU reference `engine/procgen/atmosphere.cpp`. Shaders authored for Metal and WebGPU (the Vulkan GLSL copy, never wired, was deleted in #117 wave 0; it is in git history): `shaders/metal/atmosphere.metal`, `shaders/webgpu/atmosphere.wgsl` (**naga-validated WGSL**; Metal compile-unverified). **Pipeline wiring done on Metal AND WebGPU** as an ADDITIVE glow (loadOp Load, blend One+One): the raymarch runs after the scene / before post so the limb halo blooms, driven by `setAtmosphere(AtmosphereRenderParams)` from the level's top-level `atmosphere` block; the WGSL variant drops the scene fetch / view-transmittance term (the blend composites). Metal: `metal_renderer.mm endFrame`. WebGPU: `webgpu_renderer.cpp recordAtmosphere` (couldn't compile on-device — the emdawnwebgpu port host is blocked by egress policy). **Vulkan: none** (status corrected from 🟡 to ❌ in the 2026-11-07 survey: no shader, no `setAtmosphere`). No device run yet on any backend. Multiple scattering (Hillaire) is the follow-up. |
| Volumetric clouds (slab + shell) | 🟡 | ✅ | ❌ | 2026-08-23: VULKAN WIRED — half-res march + depth-guided bilateral composite onto HDR before post, the shared cloud_noise.h Perlin-Worley bake uploaded as two 3D textures, CloudUniforms in a per-frame UBO ring; clouds.frag rewritten to the CURRENT clouds.metal (weather map, stratified 2x2 dither + IGN, two step sizes, zero-run stretch + entry refinement, analytic in-scatter, aerial fade). Device-run on the metro: deck renders over the city, 2D overlay retired while active. Slice-banding on far undersides + top stipple need a Metal same-pose A/B; the scattering-sky sun-transmittance tint is skipped (no scattering sky on Vulkan yet). Vulkan then moved well past Metal; since 2026-12-23 the march is one text, `clouds_march.glsl`, that both load (Metal inside a struct, `clouds_open.metal`), and what it is given comes from one header, `src/renderer/cloud_march_params.h`. That side of Metal was seen on an M3 2026-12-24: see the cloud rows below. **WebGPU:** `clouds.wgsl` (an inline hash-fbm port) exists but the renderer never embeds or runs it. |
| Cloud weather map (formations, gaps) | ✅ | 🟡 | ❌ | 2c87bb4a (Metal, 2026-08-20), carried into the Vulkan rewrite. Metal's was seen on a device as it was then; since 2026-12-23 it reads the map baked with the noise, as Vulkan does; seen on an M3 2026-12-24. |
| The live weather map places the clouds (ADR-0386, `setCloudMap`) | ✅ | 🟡 | ❌ | The simulated weather's map says where each cloud stands, its kind and its height. Metal since 2026-12-23, seen on an M3 2026-12-24 (`island_8_nature`, `ci_town`). WebGPU ignores the call. |
| Clouds' shadows on the ground (ADR-0387) | ✅ | 🟡 | ❌ | The sun's line from each point read against the weather map: `cloudShadowOn` in `sky_common.glsl`, which Metal loads too, taking the sun's direct light only. Metal since 2026-12-23, seen on an M3 on 2026-12-24. `RT_CLOUD_SHADOW=0` A/B on both. Needs the live map. |
| Wisps, and lightning inside a cloud (ADR-0384, 0635) | ✅ | 🟡 | ❌ | Part of the shared march, so Metal has them since 2026-12-23; the lightning seen on an M3 on 2026-12-24. `RT_CLOUD_WISPS=0` A/B on both. |
| High clouds: cirrus, veil, ripples (ADR-0797) | 🟡 | ✅ | ❌ | In the shared march, patterns from `src/renderer/high_cloud_noise.h`. Seen on an M3 on 2026-12-28; written for Vulkan at the same time (the march set's binding 4) but not yet run there. |
| The sun's rays and the mist (ADR-0798) | 🟡 | ✅ | ❌ | In the shared march (`clSunRays`), reading the clouds' shadow and the sun's shadow maps. Seen on an M3 on 2026-12-28; written for Vulkan at the same time (the march set's binding 6) but not yet run there. `RT_SUN_RAYS=0` A/B on both. |
| Lens flare (ADR-0799) | 🟡 | ✅ | ❌ | `lens_flare.glsl`, in the composite, for both. Seen on an M3 on 2026-12-28; not yet run on Vulkan. |
| Cloud history: reprojected temporal resolve | ✅ | 🟡 | ❌ | ADR-0328 / 0334 / 0335 (#187, 2026-11-05): `clouds_resolve.frag` blends the half-res march with last frame's clouds, reprojected by each pixel's cloud depth, camera-relative in double; clamped to the 3x3 neighbourhood. `RT_CLOUD_HISTORY` / `RT_CLOUD_DEPTH` A/B. Metal since 2026-12-23 (`fragmentCloudsResolve`), seen on an M3 2026-12-24; off in a headset, whose two eyes would read each other's. |
| Cloud march: finds the face, short steps inside, shades itself | 🟡 | 🟡 | ❌ | ADR-0796 (2026-12-28), over ADR-0332 / 0333 (#187): the ray searches for a cloud, halves its last step to find the face, then takes short steps inside; the light looks 1.6 km toward the sun. One text for both (`clouds_march.glsl`). Drawn on an M3; not yet seen on Vulkan, and not timed. |
| Cloud types per weather | ✅ | 🟡 | ❌ | ADR-0336 (91ef1d97): the weather map's G channel is a cloud-type field; each weather its own clouds. The shared `cloud_noise.h` bakes the map and the shared march reads the types; Metal since 2026-12-23, seen on an M3 2026-12-24. `RT_CLOUD_TYPES=0` A/B. |
| Water surface (glint / Fresnel / depth-tint) | ❌ | 🟡 | 🟡 | A separate water SURFACE shader (procedural-planet-plan P2): animated ripple normals, GGX sun glint, Schlick-Fresnel sky reflection, depth-tinted transmission + shoreline foam. Reads the existing `Surface::Water` UV convention (uv.x depth, uv.y shore). `shaders/metal/water.metal`, `shaders/webgpu/water.wgsl` (**naga-validated WGSL**). **Pipeline wiring not done** on either. No Vulkan shader (its unwired GLSL copy was deleted in #117 wave 0; status corrected from 🟡 to ❌) — Vulkan shades water in `mesh.frag` instead (see the Water rows under Materials), and since 2026-12-23 Metal does the same in `surface_water.metal`, so `water.metal` has no job left. |
| Star / sun disc (blackbody + limb darkening) | ❌ | 🟡 | 🟡 | Fullscreen star pass (procedural-planet-plan P6): a bright HDR disc with limb darkening + a Planckian blackbody colour from temperature, plus a bloom-friendly glow, gated on the reverse-Z far plane. `shaders/metal/star.metal`, `shaders/webgpu/star.wgsl` (**naga-validated WGSL**). No Vulkan shader (status corrected from 🟡 to ❌). **Pipeline wiring not done** anywhere. No device run. |

### Lighting (new since August)
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| Clustered lights (default on Vulkan and Metal; `RT_CLUSTERED=0` is the forward A/B) | ✅ | ✅ | ❌ | ADR-0361 (723b3d77) built it; ADR-0363 made it the default. A froxel grid binned on the GPU (`cluster_bin.comp`, ADR-0364; `RT_GPU_CLUSTERS=0` bins on the CPU with `light_clusters.cpp`), three SSBOs at set 0 bindings 8–10; `mesh.frag` loops only its froxel's lights, the sun from the 32. `Renderer::lightCapacity()` tells LightSystem (ADR-0362) how many it may hand over: 4,096 on these two, 31 on WebGPU and in a headset, where the picked set is trimmed by importance. Metal since 2026-12-24: `cluster_bin.metal` makes the same lists, always on the GPU, and `RT_CLUSTER_CHECK=1` holds them against the CPU's. Its world boxes for the rays' hits (ADR-0640) and the lamps' shadows (ADR-0667) wait for ray tracing. |
| Shadow caster culling per cascade | ✅ | ✅ | 🟡 | Vulkan fcbdb2bf (each cascade drew the whole frame; `RT_NO_SHADOW_CULL` A/B). Metal has its own per-cascade test (`RT_OLD_SHADOW_CULL` A/B). WebGPU carries per-cascade cull data, unrun. Since 2026-12-24 Metal takes its cascades from `cascade_fit.h` like the others. |
| Big meshes drawn in pieces, only those in view (ADR-0807) | ❌ | ✅ | ❌ | `mesh_clusters.h` cuts a mesh of 4,096 triangles or more into boxed groups; Metal skips those outside the camera's view or a shadow map (`RT_NO_CLUSTERS=1` the A/B). Vulkan has the groups in `PreparedMesh::clusters` and does not read them yet. |
| Buildings and cars cast by simple forms in the widest shadow map (ADR-0808) | ✅ | ✅ | ❌ | The near/far shadow pair's flags, set by the engine (`FLAG_SHADOW_NEAR_HALF`, `FLAG_SHADOW_FAR_HALF`); `RT_FAR_SHADOWS=0` the buildings' A/B. Not yet run on Vulkan. |
| Shadows from what the camera does not see (ADR-0581) | ✅ | ✅ | ❌ | `shadowCascades` tells the engine where the shadow boxes are, and what stands in one is drawn for its shadow alone. Metal since 2026-12-24; before, a post behind the camera cast none. `RT_NO_SHADOW_REACH=1` A/B on both. |
| Sun through glass: the glass map (ADR-0657, 0658) | ✅ | ✅ | ❌ | A pane casts no depth shadow; a second map holds the pane nearest the sun and how much light it lets through, and the sun behind it is dimmed by that. Vulkan `mesh_shadow_glass.frag`, `glassSunShadow`; Metal since 2026-12-24 (`shadows.metal`), about 0.3 ms in `ci_town`: sun patches on a floor behind 0.75-opaque panes keep about 0.6 of their light. |
| Under the physical sky a shadow takes all of the sun (ADR-0653) | ✅ | ✅ | ❌ | The artistic strength let 5 % of the sun through walls. Metal since 2026-12-24. |
| What stands past the light's near plane still casts (depth clamp) | ✅ | ✅ | ❌ | Tall towers toward a low sun. Metal since 2026-12-24 (`setDepthClipMode`). |
| Steady highlights on bumpy surfaces (specular anti-aliasing, ADR-0377) | ✅ | ✅ | ❌ | `mesh.frag`, `lighting_surface.metal` (2026-12-24): a normal that turns within one pixel widens the highlight, and an indoor finish takes a twelfth of its relief. Without it wooden floors glittered. |

### Materials & surfaces (new since August)
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| Material features: triplanar, per-instance variation, top layer | ✅ | 🟡 | ❌ | ADR-0098 (9d2249a9): world-space triplanar albedo/normal, brightness/hue hashed per instance, moss/snow/dust on up-facing faces. Metal: `material_features.metal`. Rocks and other kit meshes look flat/untextured without it. |
| Colour pictures in model files, decoded from sRGB (`uploadColorTexture`) | ⚠️ | ✅ | ⚠️ | 2026-12-29: Metal leaves it to the GPU. Vulkan and WebGPU use the shared version, which decodes in 8 bits before the upload and so rounds the darkest colours; not yet compiled or run there. |
| A ray's hit reads the material's pictures: colour, roughness and metalness, glow (`RT_GI_HIT_PICTURES=0` the A/B) | ❌ | ✅ | ❌ | ADR-0820, 2026-12-29: `RaySurface` names them, `surfaceAt` in `ray_hit.metal` reads them, for reflections and the light probes. Vulkan's `rt_hit.glsl` takes the flat values. |
| A character's materials: clear coat, highlight stretched across strands, light inside skin | ❌ | ✅ | ❌ | 2026-12-29: `Coat`, `Strands` and `Scatter` in `lighting_brdf.metal`, options of the one lighting function; amounts in `RenderMaterial`. Vulkan and WebGPU draw the plain material. How each works: `docs/catherine-import-plan.md`. |
| UV blend (bark crossfade, FLAG_UV_BLEND) | ✅ | 🟡 | ❌ | ADR-0183: the tangent slot carries a second UV + weight; albedo and normal are sampled at both and mixed. Metal: `shadeSurface`, `derivedNormal`; until 2026-12-29 its bumps were dents, the frame being backwards (measured on a model with tangents). Vulkan's `derivedNormal` has the same formula and has not been checked. WebGPU reads the first UV and treats the data as a tangent, so tree normal maps are wrong where it is set. |
| Terrain layers (textured ground: grass/dirt/sand/rock, hex tiling, rock sub-layers) | ✅ | 🟡 | ❌ | 40768737, ADR-0209 / 0210 (`terrainLayers`, `texHex`, `layerRock` in `terrain_albedo.glsl`; Metal: `surface_terrain.metal`, 2026-12-23). Before it, Metal took the layers for an ordinary material and drew the ground dark maroon. WebGPU shades the ground with the vertex colour. |
| Terrain normal map + cover / macro maps (FLAG_TERRAIN) | ✅ | 🟡 | ❌ | ADR-0205 / 0208 (a1aace05, 8c5e07e2): far ground lit by a baked normal map, cover weights and macro shading (gullies darker, ridges paler) per texel; set 0 bindings 5–7 (Metal: fragment textures 12–14). `setTerrainNormalMap` / `setTerrainSurfaceMaps` are no-ops on WebGPU. The CDLOD coarse-normal morph (ADR-0204) is on all three. |
| Ground surface relief, crags, stains | ✅ | 🟡 | ❌ | ADR-0207 (layer heights + hummock field), ADR-0120 (rock crags, snow ripple), ADR-0213 (streak stains under ledges), and the ground raised under deep snow (ADR-0210). Vulkan `mesh.frag`, Metal `terrainRelief`. `RT_TERRAIN_DETAIL=0` A/B on both. |
| Rivers and lakes: one water mesh with a flow map (Surface::River, id 20) | ✅ | 🟡 | ❌ | ADR-0099 (d0818ed8): flow direction in the tangent, speed/fade in colour; two-phase advected noise (Vlachos). Metal since 2026-12-23 (`riverAt`, `riverColour`, `riverNormal` in `surface_water.metal`), seen on an M3 on 2026-12-24. WebGPU has no id 20 and draws the base colour. |
| Water composite: depth opacity, Fresnel sky, sparkle, shore foam | ✅ | 🟡 | ❌ | ADR-0099 (3fdcce6a): Beer-Lambert depth over the bed, Fresnel sky, per-cell sun sparkle, shore foam, SSR mirror. Metal since 2026-12-23 (`waterOverBed`; water has its own pass between the ground and the glass), seen on an M3 on 2026-12-28, distant glints softened as on Vulkan. WebGPU has none of it. |
| The sea: rings that follow the camera, depth and state maps, waves, whitecaps, dark deep floor | ✅ | 🟡 | ❌ | ADR-0620, 0621, 0630 to 0632. Metal since 2026-12-23 (`vertexWater`, `seaMapAt`), seen on an M3 on 2026-12-28. It loads `sea_waves.glsl` and `sea_caps.glsl` themselves, so the wave heights and whitecaps have one text for Vulkan, Metal and the CPU. WebGPU draws the rings where they were built, with the depth baked into them. |
| Surf: breakers on a signed waterline distance | ✅ | 🟡 | ❌ | ADR-0330 (92bc4f73). Metal since 2026-12-23 (`surfWater`), seen on an M3 on 2026-12-28. |
| SSAO fades with camera distance | ✅ | 🟡 | ❌ | ADR-0128: AO fades out over 120–350 m (`SSAOParams::FADE_NEAR`, `FADE_FAR`) so the far kernel stops darkening whole hillsides (Vulkan: `gtao.frag` since ADR-0651; Metal: `gtaoCompute`). `ssao.wgsl` has no distance fade. |

### Foliage & impostors (new since August)
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| Grass field: fade, continuous thinning, no shadow (FLAG_GRASS) | ✅ | 🟡 | ⚠️ | 7ee76ef8, 56c0ce9a: clumps shrink away over a fade band by their rank (the transform's bottom row). Metal since 2026-12-23 (`vertexMainInstanced`, skipped in the shadow pass). WebGPU zeroes the bottom row (83127571) and draws it whole. |
| Far grass: camera-facing cards, slope shear, flowers | ✅ | 🟡 | ❌ | ADR-0097 (5f06d691) far field, reworked by ADR-0329 (247d99e6): one card turned to the camera in `mesh.vert`, sheared to the ground's slope; Metal's `vertexMainInstanced` does the same. On WebGPU the cards stand still. |
| Grass transmission + ground-normal shading | ✅ | 🟡 | ❌ | cef1b397 (sun through the blades, halved in 46d8d4a3), ADR-0202 (grass shades with its ground's slope, `RT_GRASS_GROUND=0` A/B on Vulkan). Metal: `shadeSurface`. |
| Ground clutter (FLAG_CLUTTER) | ✅ | 🟡 | ⚠️ | ADR-0212: stones and twigs planted like grass, lit as solids. On WebGPU drawn as plain meshes without the grass fade. |
| Foliage card lighting (FLAG_FOLIAGE, banded crowns) | ✅ | 🟡 | ❌ | ac6efb65: the card normal faces the viewer and bends part way to the sky, so a crown has no dark card backs. WebGPU lights cards by their flat normal. |
| Leaf transmission | ✅ | 🟡 | ❌ | ADR-0129 / 0130: sun through the leaves at the crown's lit rim, tinted by the leaf colour. |
| Tree cards fade edge-on; alpha coverage kept down the mips | ✅ | 🟡 | ❌ | ADR-0190 (81a81ef9) + the Golus coverage fix for grass and banded tree cards (Metal: `leafCut`, one function for the prepass and the lit pass). On WebGPU edge-on cards show as slivers and far cards thin away. |
| LOD band: dithered per-pixel crossfade (FLAG_LOD_BAND) | ✅ | 🟡 | ❌ | ADR-0129, 331d136f (complementary Bayer edges). Metal: `outsideLodBand`, and a solid thing casts its shadow whole or not at all by its origin, as on Vulkan. `supportsLodBand()` is false on WebGPU, but the forest still flags its near models and impostors with the band, so there **both draw at once** inside the band. |
| City tier crossfade | ✅ | 🟡 | ❌ | ADR-0226 (6419faea): a city cell crossfades between its LOD tiers through FLAG_LOD_BAND. `render_system.cpp` checks `supportsLodBand()`, so WebGPU falls back to a hard swap (graceful). |
| Many-view impostors (FLAG_IMPOSTOR_VIEWS) | ✅ | 🟡 | ❌ | ADR-0193 (c8708759): one card per far tree, turned to the camera in `mesh.vert`; `mesh.frag` blends the 4 nearest of 8x3 baked views. On by default (`RT_IMPOSTOR_VIEWS=0` turns it off). Metal: `impostor_views.metal`; seen in `ci_town`'s wood 2026-12-24: the same trees either side of the switch at 150 m. Without `supportsImpostorViews()` (WebGPU) the forest draws the plain crossed cards instead (ADR-0790). |
| Impostor self-shadow | ✅ | 🟡 | ❌ | ADR-0202 (9966d6f3): a far crown shadows itself from its sun-side views' depth. `RT_IMPOSTOR_SELF_SHADOW=0` A/B (Vulkan only). Metal: 2026-12-23, unrun. |
| Alpha-cut shadow casters | ✅ | 🟡 | ❌ | ADR-0129 (0759b53f): `mesh_shadow_alpha.vert/.frag` discards under the leaf mask in the shadow pass; Metal's twin is `fragmentShadowCut`. WebGPU's shadow pipeline is depth-only (no fragment stage), so leaf cards cast solid quad shadows. |
| Wind from the weather, gust fronts | ✅ | 🟡 | ⚠️ | ADR-0337 (34143f25): one weather wind for everything; travelling gust bands and a mean downwind lean in `mesh.vert` (Metal: `windSway`, with the same noise bit for bit). WebGPU has the basic FLAG_WIND sway only. `RT_WIND_TIME=<s>` pins the clock on Metal for comparing pictures. |

### City: windows, glass, lamps (new since August)
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| Lit panes: per-window tint + glass colour packed in the vertex colour | ✅ | 🟡 | 🟡 | be24391d, 77121514 (FLAG_EMISSIVE_VERTEX_TINT + the packed glass/lit-index decode). Mirrored in `lighting_surface.metal` (b0ecc01c fixed its vertex colour plumbing) and `mesh.wgsl`. |
| Interior-mapped rooms behind lit panes (FLAG_INTERIOR_MAP) | ✅ | 🟡 | ❌ | 71ae65b1, d17af92a: a virtual 3 m x storey x 4 m room per pane, 16 rooms in an atlas, blinds on 3 in 10; each room its own light, from a desk lamp to full (ADR-0378). Metal has the port (d17af92a "the Metal pane shader"), and the rooms' own light since 2026-12-24. WebGPU decodes the pane colour but shows no room. |
| Front-only facade panes (FLAG_FRONT_ONLY) | ✅ | 🟡 | ❌ | 6b39d4b9: the exterior pane is gone from inside, so the interior's own pane shows the city. |
| Facade glass reflects like coated glass (`RT_GLASS_REFLECT`, 2x) | ✅ | 🟡 | ❌ | b8ec6b32: F0 of metallic-0.9/roughness-0.08 glass scaled by `ambient.w`. Metal: `LightUniforms::glass`, 2026-12-23, seen on an M3 2026-12-24 (`ci_town`). WebGPU uses `ambient.w` for wind time. |
| Glass as a filter (`RT_GLASS`) | ✅ | 🟡 | ❌ | 22b4dfad: clear glass passes the view (absorbing 0.4 of its opacity) and adds its reflection, instead of laying a grey veil. Metal: `glass.metal`, 2026-12-23, seen on an M3 2026-12-24 (`brick_loft_lab`); both backends take the settings from `glass_look.h`. WebGPU has no transparent pass. |
| The viewer's own glass: room reflection, ceiling panels, double glazing | ✅ | 🟡 | ❌ | 22b4dfad, 6d98e22f, e5faa0ed: inside `SceneLighting::viewerBox`, windows reflect the lit room (`roomRadiance`) and the office ceiling panels (`ceilingPanels`) at ~15 %. Metal: seen 2026-12-24 from an office at night (`ci_town`, `teleport 50 19 50 0 180`): the ceiling's lamps stand in the glass over the city. |
| Emission follows paint (FLAG_EMISSION_FOLLOWS_PAINT) | ✅ | 🟡 | 🟡 | 2a3f4499: a room's faint self-light scales with its paint (a dark bar stays dark). |
| Traffic signal state (FLAG_SIGNAL_STATE) | ✅ | 🟡 | ❌ | fe9726d4: one static signal model; the state in the instance's bottom row lights the green/amber/red lens in `mesh.vert` (Metal: `vertexMainInstanced`). On WebGPU all three lenses stay dark. |
| Vehicle lamps lit by a mask (FLAG_LAMP_STATE) | ✅ | 🟡 | ❌ | ADR-0342 (ecc43987, 2026-11-06): lenses tagged by role in their u; head/brake/indicator/marker mask in the bottom row. Metal carries that row as `GPUInstanceData::rowData`. WebGPU zeroes the bottom row, so no lamps light. |
| Vehicle part finishes and tyre tread | ✅ | 🟡 | ❌ | ADR-0762 / 0763: rubber, chrome and black trim in the one body mesh, told apart by tags in their u; the tread drawn by formula, its grooves in relief. |
| Sprites: particles, beacon glows (FLAG_ALPHA_FROM_MAP) | ✅ | 🟡 | ❌ | 6ded9757, ADR-0239: the albedo map's alpha shapes a billboard in the transparent pass; sprites leave the glass path. Metal honours the flag in `lighting_surface.metal`. WebGPU has no transparent pass. |
| Sprites cast no shadow | ✅ | 🟡 | ❌ | ADR-0328 addendum (ae23e3b2): the dust's square shadows. Metal's shadow pass skips them by flag. |

### Screen-space post
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| Bloom | ✅ | ✅ | 🟡 | Device-verified on Vulkan. Metal the same since 2026-12-24 (half size, one blur, added); its own wide pyramid, mixed in, is gone. WebGPU: bright pass + separable blur. |
| SSAO | ✅ | 🟡 | 🟡 | Vulkan (ADR-0651): GTAO (`gtao.frag`, multi-bounce + specular occlusion, baked-map objects not self-occluded) from the depth prepass, before the scene pass, applied in `mesh.frag` to the indirect light only; depth-aware blur `gtao_blur.frag`. Metal runs the same GTAO and blur since 2026-12-24 (`post_ao.metal`; the older one darkened open ground and whole walls), before the lit pass, with one text for the multi-bounce and specular occlusion (`occlusion_common.glsl`); WebGPU a hemisphere kernel that multiplies the whole frame (`aoFloor`), and owes the indirect-only apply. |
| AO on indirect light only (not sun, moon, lamps) | ✅ | 🟡 | ❌ | ADR-0651. Needs the occlusion before the lit pass (a depth prepass). |
| SSAO temporal reprojection | ❌ | ✅ | ❌ | Vulkan is spatial-only (blur). Needs motion vectors + history. Quality refinement, not a hard gap. |
| Temporal anti-aliasing (TAA: sub-pixel jitter + history resolve) | ✅ | 🟡 | ❌ | ADR-0661 (2026-12-07): Halton jitter in `setCamera`, `taa.frag` after SSR (SSR mixed there), camera-motion reprojection, YCoCg variance clip, clamped sharpen in the composite, overlays after it un-jittered. Metal: MetalFX at the window's size, its overlays drawn before it; a GPU without MetalFX has no anti-aliasing. WebGPU: none. |
| Motion vectors (per-pixel motion for the TAA history) | ✅ | 🟡 | ❌ | ADR-0662 (2026-12-07): RG16F motion target from the depth prepass; `drawMeshMoving` / `drawMeshInstancedMoving` carry last frame's pose (render system derives it from the step poses); GPU crowd, wind sway and sea from last frame's clocks; debug `view 19`. Metal: the same from its prepass (the GPU crowd too, since 2026-12-24), without the debug view. WebGPU: the moving draws fall back to `drawMesh` (still). |
| DLSS upscaling and DLAA (`upscale dlss-quality|dlss-balanced|dlss-performance|dlaa`) | ✅ (NVIDIA RTX, with the fetched SDK) | ❌ | ❌ | ADR-0665 (2026-12-08): NGX behind the same switch as FSR 2, the same inputs; the SDK fetched by `tools/fetch_dlss.sh`, never committed; falls back to FSR 2 (DLAA to native) where NGX cannot start. |
| Render size apart from display size; FSR 2 upscaling (presets native/quality/balanced/performance) | ✅ | 🟡 | ❌ | ADR-0664 (2026-12-08): scene passes at render size, post at display size via `postImage`; FSR 2 v2.2.1 submodule, its GLSL built by our shader build; LOD bias on the material sampler; `upscale <name>`, `RT_UPSCALE`. Metal: MetalFX at the same sizes, whatever preset is named; the LOD bias needs macOS 26 (softer textures before it). WebGPU stays native. |
| TAA guards (reactive mask, open sky, disocclusion) | ✅ | 🟡 | ❌ | ADR-0663 (2026-12-07): the transparent pipeline's alpha blend makes `1 - HDR alpha` the reactive mask (water a fixed 0.35); the resolve stores each pixel's own motion in the history alpha and takes the new frame where it disagrees; debug `view 20`; `overlay taaguards <0-7>`. Metal: the first two go to MetalFX as its reactive mask (macOS 14.4 on); disocclusion is MetalFX's own affair, so bit 4 does nothing there, and there is no debug view. |
| Lamp shadows (one shadow ray a lamp, top 4 lamps a froxel) | ✅ | ✅ | ❌ | ADR-0667 (2026-12-08): `lamp_shadow.comp` after the prepass and AO, a quarter of the pixels a frame into a half-size mask, `lampShadowLookup` in the scene pass; lights.lua kinds' `shadow`/`size`, `raytrace.lamps`; `RT_LAMP_SHADOWS=0`, `view 21`. Metal since 2026-12-24 (`lamp_shadow.metal`, `ray_scene.h`), on an M3 or later, or anywhere that can trace with `RT_RAYS=1` (`RT_RAYS=0`: no rays): the same rays, then a pass that averages them over the surface and over the frames before, because MetalFX leaves a lone dark pixel standing where Vulkan's temporal resolve smooths it (without the frames before, an office ceiling was blotched round its lamps; `RT_LAMP_SHADOW_HISTORY=0` is the A/B; a moving bus's shadow looked at 2026-12-24). People cast none on either backend: they are not in the near scene. Only with MetalFX running, and nothing is built or traced while no lamp shines. `ci_town` at 22:00 on an M3: 3.3 ms, and 1.4 ms to place the scene; 283 MB. WebGPU: lamps unshadowed. |
| Rain: the rain map, wet ground and people, puddles, rings on water, drops, splashes and the far rain, who is under cover (ADR-0612 to 0619, 0633, 0634) | ✅ | 🟡 | ❌ | Vulkan `rain.glsl`, `mesh.frag`, `rain_cover.comp`. Metal since 2026-12-24: it loads `rain.glsl` as it is, and `rain.metal` holds the rest (`rainOpen`, `onGround`, `onPerson`, `onOpenWater`, the kernel `rainCover`). The rain map is a depth picture of its own there, not a layer of the sun's. `view 11` shows it on both. Seen in `ci_town` at noon and at 22:00, with no Vulkan picture beside it. |
| Night rain lit by the light near it (probes from behind, froxel lamps through a forward phase) | ✅ | 🟡 | ❌ | ADR-0668 (2026-12-08): `rain_light.glsl` rainNearLight for the near drops per pixel, `rain_light.comp`'s eighth-size picture for the sheets (pre-exposed, set 0 binding 27); `RT_RAIN_LIGHT_PASS=0` lights the sheets per pixel. Metal has both since 2026-12-24 (`rain.metal`: `rainNearLight`, `rainLightKernel`), and the light probes where a level has them. WebGPU: not done. |
| SSR | 🟡 | ✅ | 🟡 | Base verified; the binary-search refinement is recent/unverified. Metal walks the same ray since 2026-12-24, with still water's long reach and Vulkan's rule for how far to believe a hit; it no longer blurs the result. Since 2026-12-30 Metal also scales a hit by how much the surface mirrors; Vulkan does not yet, so a dark glossy surface there can still show grey patches of a pale floor. |
| Tonemap (ACES / AgX) + grade | ✅ | ✅ | 🟡 | Device-verified on Vulkan. |
| Lens (distortion / CA / vignette) | ✅ | ✅ | ❌ | Folded into composite; device-verified on Vulkan. Not in `composite.wgsl`. |
| Depth of field | 🟡 | ✅ | ❌ | `dof.frag` golden-angle gather; written blind, unverified. No WebGPU pass. |

### Geometry paths
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| Instanced rendering (correctness) | ✅ | ✅ | 🟡 | Vulkan: real GPU instancing since ADR-0097 (3d20f028, the per-instance model at vertex binding 1; `RT_NO_INSTANCING=1` A/B) — the old "CPU `drawMesh` fallback" note is obsolete. Metal batches into instanced pipelines. WebGPU: hardware instancing, ~8x fewer draw calls (structural check, no browser run). |
| Per-draw material sets at scale | ✅ | — | — | 2026-08-23: the per-frame material descriptor pool was CAPPED at 2048 sets and silently SKIPPED every draw past it — at metro scale (~6k visible draws) whole buildings, the beach, the ocean and terrain nodes vanished view-dependently as the frustum-visible set crossed the cap. Now a grow-on-demand pool chain (2048-set links, appended on exhaustion, whole chain reset per frame); a draw drops only on true OOM, logged. Metal has no equivalent quota (encoder-bound textures), which is why the failure mode was invisible on the reference. WebGPU uses a 256-byte dynamic-uniform slot per draw. Device-verified: the same metro pose went from a brown void to beach+ocean+full city; zero pool warnings over a full run. |
| Vegetation wind sway | ✅ | ✅ | 🟡 | `mesh.vert` applies the FLAG_WIND sway (height-weighted, phase-offset; same constants as Metal) from the model base, so the per-instance fallback sways. Vulkan's gusts: see Foliage. |
| CDLOD terrain morph | ✅ | ✅ | 🟡 | `drawTerrain` override + `terrain.vert` morph each vertex toward its coarser-LOD position (tangent slot) over the [start,end] camera-distance band. Device-verified on Vulkan (stable after the reverse-Z fix). Since ADR-0204 all three also morph the normal toward the coarser level's. |
| Mipmaps | ✅ | ✅ | 🟡 | `createImageRGBA8` generates the full chain via a blit downsample; sampler already mip-aware (LINEAR, unclamped LOD). WebGPU: a blit-shader downsample (`blit.wgsl`). |
| Back-face culling + FLAG_TWO_SIDED | ✅ | ✅ | ❌ | 2026-08-23: Vulkan rendered EVERYTHING two-sided (the "Phase 1: cull nothing" deferral) — harmless until the flat-facade middle LOD (823986c) shipped coplanar front/back geometry that self-z-fights when both faces rasterize: buildings/vehicles dissolved view-dependently at distance on metro-scale levels (the "disappearing geometry" report). Metal never saw it (culls Back per batch, FLAG_TWO_SIDED opts out). Vulkan now mirrors that via a back-culled opaque pipeline variant (API 1.0, so a variant rather than dynamic cull state); terrain culls Back unconditionally like Metal's encoder default. Device-verified A/B at the reporter's exact camera pose. **WebGPU still culls nothing** (`cullMode None` on every pipeline), so it has the same flat-facade z-fight Vulkan had. |
| Reverse-Z depth | ✅ | ✅ | ❌ | Vulkan switched 2026-06-28 (the distant terrain flicker). WebGPU uses Depth24Plus with forward `LessEqual`, so the far-terrain flicker is expected there. |

### Geometry & performance (new since August)
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| GPU memory: one allocator (VMA), one upload queue, deferred destruction | ✅ | — | — | ADR-0094 (979a1f16). Backend-internal; Metal and WebGPU manage memory their own way. Part of the 9.6 → 3.6 GB metro peak. |
| 32-byte packed vertex | ✅ | ✅ | ❌ | ADR-0096 (04d4d5fb): octahedral snorm16 normal/tangent + 8-bit colour, the full layout only where data needs it (`RT_VERTEX_FULL=1` A/B). Metal since 2026-12-29 (ADR-0806), from the same `gpu_vertex.h`. WebGPU uploads the full float vertex (56 bytes). Memory, not looks. |
| Two-phase mesh upload (pack on a worker) | ✅ | ✅ | ❌ | 8749dba4: `prepareMesh` on a residency worker, `uploadPrepared` on the render thread. Metal the same since 2026-12-29. WebGPU uses the default raw path (hitches, not looks). |
| Occlusion culling against a recent frame's depth | ✅ | ✅ | ❌ | ADR-0100 (a5e18463): `occlusion_reduce.comp` reduces depth, the CPU tests boxes; hidden objects still cast shadows via FLAG_SHADOW_ONLY. Metal: `occlusion_depth.metal` (2026-12-23), the same test and switches; not in a headset. `occlusionDepth()` is null on WebGPU, so it simply draws everything (graceful). |
| FLAG_SHADOW_ONLY honoured | ✅ | 🟡 | ❌ | Shadow-map-only draws: occlusion (Vulkan and Metal) and the shadow cards of the forest and the recipe trees. Metal drops them after the cascades (ADR-0790), not yet A/B'd by eye; WebGPU draws them visibly. |
| GPU crowd (far travellers placed by compute, near walkers slid and posed: ADR-0495, 0528, 0691) | ✅ | ✅ | ⚠️ | 92308af3 (`crowd.comp`): far people placed from their route and clock on the GPU (100k–515k agents). Without `supportsGpuCrowd()` near walkers fall back to entities, and `CityRenderSystem::placeFarCrowd` places the same far records on the CPU each frame (ADR-0790; WebGPU not run; a headset takes this path too). `RT_NO_GPU_CROWD=1` is the A/B. Metal since 2026-12-24 (`crowd.metal`). How wet a person is comes with each row, but nothing on Metal draws it until the rain does. |
| A close character moved by its bones (compute, ADR-0821) | ❌ | ✅ | ❌ | Metal: `posed.metal` (2026-12-29). Without `supportsPosedMeshes()` the character is posed once on the CPU as the level loads and stands still, with a line in the log. |
| GPU erosion bake (compute) | ✅ | ✅ | ❌ | ADR-0122 / 0123: `erosion.comp` + `erosion_water.comp`, the Linux twin of the Metal bake. A bake, not a frame pass. |
| Present sync off for benchmarks (`RT_VSYNC=0`) | ✅ | ✅ | — | `setPresentSync`. The browser owns WebGPU's present. |

### Debug & tooling
| Feature | Vulkan | Metal | WebGPU | Notes |
| --- | --- | --- | --- | --- |
| Debug views (AO/SSR/depth/normals/shadow/albedo/facing/cascades) | 🟡 | ✅ | ⚠️ | Full set implemented on Vulkan; albedo/depth fixes recent, unverified (2026-08-23: albedo view showed near-camera CDLOD terrain black on device — suspect, see log). WebGPU writes depth/normals/shadow/albedo/facing/cascades in `mesh.wgsl` and AO in the composite; an SSR view is unclear from code. |
| Headless frame capture (`shot` / RT_FRAME_DUMP) | ✅ | ✅ | ❌ | Vulkan `requestFrameDump` lands 2026-08-23: swapchain built with TRANSFER_SRC, armed frame copies the composited image to a host buffer, fence + `stbi_write_png` — same two arms and semantics as Metal. Device-verified (RTX 3080). This was the missing parity *instrument*: without it only Metal could be screenshot-compared. WebGPU has no capture (and SwiftShader can't composite the canvas). |
| The drawn world in a box as a glTF file (`scene_glb`) | ✅ | ✅ | ❌ | ADR-0656. Metal since 2026-12-24 (`scene_capture.h`): a block of `ci_town` opened in Blender stands where the viewer's picture has it. |
| Wireframe (modes 1 & 2) | ✅ | ✅ | ❌ | LINE-mode pipeline; device-verified on Vulkan. |
| Dear ImGui overlay | ✅ | ✅ | — | Vulkan backend (1.92 API) device-verified. The web build uses an HTML debug panel (`web/viewer.html`) instead. |
| Editor viewport (hosted window) | ✅ | ✅ | — | Vulkan surface from the Qt viewport; device-verified on Windows. |
| Gamepad | ✅ | ✅ | ⚠️ | Standalone viewer uses GLFW's joystick path off-Apple; the hosted editor's GCController poll is macOS-only. The web page feeds a virtual pad through `rt_web_axis` / `rt_web_button`. |
| GPU pass timing (`RT_GPU_TIMES`) | ✅ | ✅ | ❌ | fcbdb2bf: per-pass timestamp queries. Metal since 2026-12-23, run on an M3: stamps at each pass's vertex and pixel work, shared out by `src/renderer/gpu_pass_times.h` because they overlap there (`docs/profiling.md`). |
| GPU memory report (`mem?`) | ✅ | ✅ | ❌ | 533c3213: `memoryReport()`, what is on the GPU by kind. |
| Game UI layer (map tool, UI text, wrist watch) | ✅ | 🟡 | ❌ | ADR-0088 (4f3a599b), ADR-0248..0251: `submitUi` + `ui.vert/.frag`. Metal since 2026-12-24 (`ui.metal`): the map has been seen in `ci_town`, the watch and the prompts not yet; not in a headset. A no-op on WebGPU. |
| XR stereo rendering (visionOS) | — | ✅ | — | Aug 2026 (57a43664 and on): per-eye rendering through the compositor's drawables, hand skeletons, gaze-pinch teleport. Metal-only by design. |

## Parity backlog

The gaps, by backend, roughly most visible first. Strike an item when its row
goes ✅/🟡.

### Metal
1. ~~Many-view forest impostors (FLAG_IMPOSTOR_VIEWS), and their self-shadow~~ (seen 2026-12-24).
2. ~~LOD band crossfade~~ (written 2026-12-23, unrun).
3. ~~Terrain layers, terrain normal/cover/macro maps, surface relief, crags, stains~~ (written 2026-12-23, unrun).
4. ~~Rivers/lakes flow-map water (id 20) and the water composite (depth opacity, Fresnel, sparkle, foam), surf, the sea's rings and waves~~ (written 2026-12-23, unrun).
5. ~~Grass: fade/thinning, far camera-facing cards, transmission, ground-normal shading~~ (written 2026-12-23, unrun).
6. ~~Foliage card lighting, leaf transmission, edge-on card fade, alpha-cut shadow casters~~ (written 2026-12-23, unrun).
7. ~~Traffic signal state~~ (written 2026-12-23, unrun).
8. ~~Glass: filter model, 2x facade reflectance, the viewer's own glass room/ceiling panels~~ (seen 2026-12-24).
9. ~~Clouds: history reprojection, per-pixel march offsets/sun cone, cloud types, the live weather map, their shadows on the ground~~ (written 2026-12-23, unrun).
10. ~~Terrain horizon shadows (mountains at sunset)~~ (2026-12-24).
11. ~~Sky horizon by direction (ADR-0339); the physical sky, its light and its air; auto exposure~~ (written 2026-12-23, unrun).
12. ~~Underwater~~ (2026-12-24).
13. ~~Material features (triplanar, variation, top layer) and UV blend~~ (written 2026-12-23, unrun).
14. ~~Game UI layer (map tool, UI text, watch)~~ (2026-12-24).
15. ~~SSAO distance fade; emission follows paint; gust wind~~ (written 2026-12-23, unrun).
16. Run the blind Metal ports once on a Mac: everything struck out above, vehicle finishes, lamp mask, interior map, front-only panes, lit-pane decode, sprites, stars/moon/light pollution.
17. Perf only: ~~occlusion culling~~, ~~GPU crowd~~, ~~packed vertex~~, ~~two-phase upload~~, ~~clustered lights~~, ~~per-pass GPU timing~~, ~~`mem?`~~.
18. ~~Depth prepass for the whole near scene; occlusion on indirect light only; motion; anti-aliasing and upscaling~~ (written 2026-12-24, MetalFX unrun).

### WebGPU
1. Never run in a real GPU browser — do that first; everything below is from code.
2. No transparent pass: glass, sprites, water panes draw opaque.
3. No back-face culling: the flat-facade LOD z-fights (the Aug "disappearing geometry" bug).
4. Forward-Z Depth24: far terrain flicker (reverse-Z missing).
5. FLAG_SHADOW_ONLY cards drawn visibly; LOD band draws both. (Many-view impostors: the crossed cards stand in.)
6. Ground: no terrain surfaces at all (no `surfTerrain`, layers, maps, relief) — vertex colour only.
7. Water: no `surfWater`, no flow map, no composite; `water.wgsl` unwired.
8. No volumetric clouds (`clouds.wgsl` unwired) and no 2D sky cloud layer.
9. Fog fades to `fog.rgb` (white night distances).
10. Instance bottom row zeroed: no signal state, lamp mask or grass rank.
11. Grass/foliage: fade, far cards, transmission, foliage lighting, edge-on fade, alpha-cut shadows.
12. City glass: interior-mapped rooms, front-only panes, glass filter, viewer's glass, facade reflectance.
13. Terrain horizon shadows; sky horizon by direction; underwater.
14. Shadow strength and tint; lens; DOF; SSAO temporal.
15. Reflection probes; frame capture; wireframe; game UI layer; GPU timing.

## Verification Log

Dated record of what was confirmed on real hardware, so 🟡→✅ flips are auditable.

- **2026-06-27/28 (Windows / RTX 3060):** Phases 0–3 render `arena.json`
  (forward PBR, textures, lights, CSM, procedural sky). Default post stack runs
  validation-clean: bloom, SSAO, SSR, lens, ACES/AgX tonemap + grade
  (`independentBlend` fix confirmed needed). ImGui-on-Vulkan overlay works
  (1.92 `PipelineInfoMain` API). Editor viewport renders through the Vulkan
  backend via the Qt surface.
- **2026-06-28 (Windows / RTX 3060, 2nd pass):** confirmed working — mipmaps
  (smooth distant textures), normal mapping (surface detail), fog, vegetation
  wind + alpha-cut foliage, wireframe, SSAO (blur). Diagnosed + fixed: distant
  terrain flicker was forward-Z precision → switched to **reverse-Z** (confirmed:
  terrain no longer flickers; CDLOD renders stable).
  Clarified (not bugs): brick/checkerboard "speed lines" are procedural-surface
  aliasing (shared with Metal); DOF needs the camera panel + a low f-stop
  (f/8 gives sub-pixel CoC).
- **2026-08-23 (Linux / RTX 3080, first Linux device pass):** Vulkan frame
  capture implemented + verified (`shot` via the control channel; arena and
  metro captures). Scene-pass `deps[0]` gained explicit `FRAGMENT_SHADER` +
  `LATE_FRAGMENT_TESTS` in `srcStageMask` — matching the post passes' explicit
  style, but on scrutiny this is documentation, not a fix: a `srcStageMask`
  scope includes all logically EARLIER stages, so `COLOR_ATTACHMENT_OUTPUT`
  already covered the prior frame's fragment-shader reads. Machine-checked on
  device: sync validation (`validate_sync` + `syncval_submit_time_validation`,
  VVL 1.4.341) reports ZERO hazards on arena, both pre- and post-change — the
  frames-in-flight sharing of the scene targets is correctly ordered, and the
  "shared depth target" debt note is softer than feared. The view-dependent
  vanishing-geometry report is therefore STILL UNDIAGNOSED — it is not an
  attachment race. Surface library gaps ported (see the
  matrix row): water albedo + wave relief confirmed on device; terrain grain
  unconfirmed — inside the city the visible ground is citysim lot fill, not
  CDLOD terrain, so judge terrain against Metal same-pose captures. Albedo
  debug view showed near CDLOD terrain black at close range — untrusted as an
  instrument until re-checked.
- **2026-08-23 (Linux / RTX 3080, 2nd pass — the vanishing-geometry hunt):**
  Reproduced live via the new capture seam at the reporter's held camera pose.
  The facing debug view showed far flat-facade-LOD towers striped front/back —
  coplanar self-z-fighting — and geometry losing depth entirely (sky ground
  colour showing through). Root cause: Vulkan drew everything two-sided while
  Metal culls back faces; the flat-facade middle LOD (823986c, Metal-authored)
  made the divergence fatal. Fixed with the back-culled pipeline variant +
  FLAG_TWO_SIDED routing (see the matrix row); before/after verified at the
  same pose. The earlier sync-race theory for this symptom is retracted (see
  the 1st-pass entry — sync-val clean). SECOND mechanism found the same day
  behind the same symptom: the 2048-set material pool cap silently skipping
  draws (see the new Geometry-paths row) — the reporter's "faces/buildings/
  terrain still disappear by angle" after the culling fix was this, not
  winding. Both fixes verified at the reporter's exact camera pose.
- **Pending device check (Vulkan):** transparency; shadow tint; HDR equirect IBL (4b) + BRDF
  LUT; debug views (albedo/depth); depth of field (with a low f-stop); SSR
  binary-search refinement.
- **2026-11-07 (code survey, not a device check):** the ledger re-surveyed
  from code — `git log` of `shaders/` + `src/renderer/` since 2026-08-01, the
  rendering ADRs, and the Vulkan shaders diffed against `shaders/metal/` and
  `shaders/webgpu/`. Added the WebGPU column and the rows for features since
  August, with Vulkan as the reference. Vulkan ✅ on the new rows means the
  feature was developed and shot on the RTX 3080 per its ADR/commit, not a fresh
  pass. Corrections from code: Vulkan instancing is real GPU instancing
  (ADR-0097), and Vulkan has no atmosphere, water-surface or star-disc shader
  (🟡 → ❌). Nothing was flipped to ✅ on Metal or WebGPU.
- **2026-12-07 (Linux / RTX 3080):** the depth prepass + GTAO + indirect-only AO
  (ADR-0651) run validation-clean of new errors (`VK_INSTANCE_LAYERS=VK_LAYER_KHRONOS_validation`
  on prefab_street; the four message kinds left — terrain.vert's location 9, the
  horizon map's first frames, GENERAL layouts at start — were there before).
  Shots in ~/Pictures/Raytracer/gtao/.
- **2026-12-07 (Linux / RTX 3080):** temporal anti-aliasing (ADR-0661) shot on prefab_street and the Saltwood
  start (island_8_nature), TAA on/off with `overlay taa`, still and moving; debug gizmos after the resolve.
  Shots in ~/Pictures/Raytracer/taa/.
- **2026-12-07 (Linux / RTX 3080):** motion vectors (ADR-0662) on prefab_street (view 19 still and strafing,
  validation layers) and the Saltwood start: `overlay motion off|on` bursts of the street and of walkers at 15 m,
  view 19, RT_GPU_TIMES on/off. Shots in ~/Pictures/Raytracer/taa/ (near*, ghost_*, motion_view19_*).
- **2026-12-07 (Linux / RTX 3080):** TAA guards (ADR-0663) at the Saltwood start in a storm: `overlay taaguards 0|7`
  bursts at the far street and the walkers at 15 m, view 20, RT_GPU_TIMES. Shots far_*, near_*, crop_*guards*.
- **2026-12-08 (Linux / RTX 3080):** FSR 2 (ADR-0664) on prefab_street and at the Saltwood start: `upscale native |
  quality | balanced | performance` with a still camera, RT_GPU_TIMES (Saltwood 12.67 / 10.24 / 9.56 / 8.75 ms), the
  validation layers. Shots in ~/Pictures/Raytracer/taa/ (pf_*, saltwood_*, crop_pf_*, crop_saltwood_*).
- **2026-12-08 (Linux / RTX 3080, driver 615.71):** DLSS (ADR-0665) on prefab_street and at the Saltwood start:
  `upscale native | quality | dlss-quality | dlaa | dlss-balanced | dlss-performance`, still camera, RT_GPU_TIMES,
  the validation layers, `RT_DLSS=0` for the fallback. Shots pf_dlss-*, pf_dlaa, saltwood_dlss-*, saltwood_dlaa,
  crop_*_native_fsrq_dlssq_dlaa.png.
- **2026-12-08 (Linux / RTX 3080):** ADR-0666 on prefab_street (and the Saltwood start for frame times): DLSS
  presets K/M by `RT_DLSS_PRESET`; reflections before vs after the upscale (`RT_SSR_AFTER_UPSCALE=1`), the wet road
  over 8 still frames; the detail bias vs `RT_FSR_LODBIAS=0`. Shots crop_pf_dlssperf_M_vs_K,
  crop_pf_ssr_shimmer_std_dlssq_fsrq_old_new, crop_pf_ssr_dlssq_old_new, crop_pf_grain_native_fsrq_bias0_bias.

- **2026-12-22 (macOS 26.6 / Apple M3):** the Metal viewer builds and runs `prefab_street`, `ci_town` and `forest`.
  Under the default physical sky night is pure white (`RT_SKY=classic` is fine); `river_town` aborts on a texture wider
  than Metal's 16,384. Features with no row here, the route test and an order of work:
  [metal-parity-audit.md](metal-parity-audit.md). No row was flipped to ✅.
- **2026-12-22, later (same Mac):** step 0 of the audit's order of work (ADR-0790). `ci_town` and `river_town` run at
  noon and 22:00: no crash, no white night, far walkers on their pavements, far trees with their cut-outs, a blue sea.
  Not compared with Vulkan. Seen and left for the lit pass (step 2): the ground's colour is a dark maroon.
- **2026-12-23 (Linux, no Mac):** written blind for Metal: the material flags as a whole number, the instance's data
  row, LOD bands, grass and clutter, foliage lighting and cuts, leaf shadows, the weather's wind, signals, emission
  following paint, vehicle finishes, ambient occlusion fading with distance. Nobody has looked at any of it on a Mac,
  so every row it touched is 🟡.
- **2026-12-23, later (GitHub's Mac runner, run 51323047863):** the above compiles, renderer and shaders both, and the
  tests fail in the same 13 cases as before it. Not drawn yet. The renderer from before it did draw there
  (`metal-frames.yml`, run 51315555285): `prefab_street` came out at mean brightness 68 at noon and 69 at 22:00.
- **2026-12-23, later still (Linux, no Mac):** the ground's textures written blind for Metal. This is the cause of the
  dark maroon ground seen on the 22nd: the ground's vertex colour says how much grass, dirt and sand lies there, and
  its four textures are those layers, but Metal painted the ground with the first and read the sand as a normal map.
  It compiles on GitHub's Mac, renderer and shaders both (run 51340796782). Not drawn: no Mac was free for
  `metal-frames.yml`, which now draws `ci_town` too, for its ground.
- **2026-12-23, last of the day (Linux, no Mac):** bark and rock written blind for Metal: the bark's two mappings
  crossfaded, and the material features (textures laid from three sides, each copy its own, moss on top).
- **2026-12-23, water (Linux, no Mac):** the sea, rivers and lakes written blind for Metal. Until now the sea stayed
  where it was built while the camera moved on, and rivers and lakes were flat paint. Checked without a Mac by building
  the Metal and the Vulkan text of the water's colour, foam, ripples and roughness as C++ and comparing them at 400,000
  random points: no difference. The laying of water over its bed, the rings' movement and the renderer's own code are
  not covered by that. Neither this nor bark and rock has been compiled on a Mac yet: no machine was free (run
  51406937890, cancelled).
- **2026-12-23, far trees and glass (Linux, no Mac):** the last two pieces of the lit surface written blind for Metal.
  A far tree is one card showing the baked views nearest the camera, in place of the crossed cards, and shadows itself.
  A pane lets the view through and adds its reflection, where it used to lay its own grey over the view; the viewer's
  own windows mirror the room; a facade's glass reflects twice its tint. Panes also stop writing their normal, as on
  Vulkan. Checked as the water was: the Metal and the Vulkan text of both, built as C++, agree at 300,000 random cards
  and rooms. The turning of the card, the blending of the pane and the renderer's own code are not covered by that.
  Still different from Vulkan: the traced room in near panes, the sun through tinted glass, and
  `RT_IMPOSTOR_SELF_SHADOW=0`, which Metal ignores.
- **2026-12-23, the first pictures (GitHub's Mac runner, run 51423790075, `ea74c5d`):** everything written blind above
  compiles, bark, rock, water, far trees and glass included, and Metal's own checking (`MTL_DEBUG_LAYER`) reported
  nothing. `prefab_street` at noon and at 22:00 and `ci_town` at noon were drawn and looked at: the street, its leafy
  trees with light in their crowns, lit windows, lamps, stars, and a cafe seen through its window with no grey veil.
  Noon is dim and the road nearly black, which is expected until the sky and exposure step. None of the three pictures
  shows the sea, a river, rock, layered ground or a far tree, so those are compiled and still unseen; the rows stay 🟡.
- **2026-12-23 (written on Linux, not run on a Mac):** Metal's physical sky and auto exposure. The Metal shader text was
  compiled as C++ here and its numbers compared with the engine's own atmosphere (`sky_atmosphere.h`), sun at 60, 20, 3
  and -4 degrees: the dome within 0.3% under the sun alone and 1.3% with a moon up, the ambient the same, the air at 120 km
  within 5% of the open sky by day (33% at -4 degrees, where the light left is beyond the volume's far end; the volume's
  text and size are Vulkan's). That checks the formulas, not the pictures or the Metal calls round them.
- **2026-12-23, clouds (written on Linux, not run on a Mac):** Metal's clouds had stayed as they were in August while
  Vulkan's gained kinds, a live weather map, a history and shadows on the ground. Rather than copy all that across, the
  march and the shadow became text both backends load, and the code that fills in their numbers one header. Vulkan's
  shader from before the move and the text as Metal gets it were both compiled as C++ here and run on 9,000 rays, over
  six settings (with and without a map, a storm, inside the deck, the old march): every result was the same to the last
  bit. `tests/test_cloud_march_params.cpp` covers the header. The Metal calls and the history pass are unrun.
- **2026-12-24, the sky, exposure and clouds drawn (GitHub's Mac runner, run 51467380478, `ea0bca2`):** they compile and
  run, and Metal's own checking reported nothing. The same three pictures were looked at. `prefab_street` at noon has a
  deep blue sky, paler at the horizon, with white, shaded clouds; at 22:00 it is dark away from the lamps, where it used
  to be about as bright as noon. `ci_town` at noon went from an average brightness of 36 to 59 of 255. There was no
  Vulkan picture to hold beside them, cloud shadows on the ground cannot be made out in them, and a still picture says
  nothing about how the clouds or the exposure behave in motion, so the rows stay 🟡.
- **2026-12-24, the black road (written on Linux):** the noon road was still nearly black (22 of 255). Not the exposure:
  Metal's own copy of the asphalt was older than ADR-0378, which made Vulkan's a weathered grey, about twice as bright,
  with stone flecks, repairs and cracks. Metal now loads Vulkan's `surfaces.glsl` for ids 1 to 11 and its copy is
  deleted. The other ten were the same in both. The road's roughness floor (0.8) and the relief on plain asphalt follow
  Vulkan too. (Corrected the same day: the old copy was real, but it was not why the road is black. See the last entry.)
- **2026-12-24, depth first, motion and MetalFX (written on Linux, not run on a real Mac):** Metal draws the near scene's
  depth before lighting it, takes the ambient occlusion from the sky's light alone, and hands the picture to MetalFX to
  smooth or enlarge. The shared arithmetic (the jitter, the sizes, a still camera meaning no motion) has tests, and they
  pass. How it looks in motion (ghosts behind cars, shimmering leaves, the sea) can only be judged on a Mac. Found on the
  way: groups of instances never reached Metal with their own data, so a lawn's thinning and slope, and the lamps
  and signals drawn as groups, had been missing since the port. They arrive now.
- **2026-12-24, depth first and the occlusion drawn (GitHub's Mac runner, run 51482978571, `c1cd9ad`):** they compile and
  run, Metal's own checking reported nothing, and nothing is missing or broken in the three pictures. That Mac has no
  MetalFX, so the smoothing, the upscaling and anything about motion are still unseen, and the rows stay 🟡.
- **2026-12-24, rain (Apple M3, `ci_town`):** the ground gets wet, puddles stand on the pavement and beside the kerbs with rings in them,
  drops fall and splash, and at night the lamps and headlights light the rain. Dry pictures are the same as before (at
  most 0.02% of pixels differ, at three views) and cost the same. At 22:00 in heavy rain a frame
  is 2 to 6 ms longer (46 ms dry, 49 to 52 ms wet, `RT_UPSCALE=performance`, two runs each), nearly all of it in the scene
  pass; without the small picture that lights the far rain (`RT_RAIN_LIGHT_PASS=0`) it was 56 and 62 ms.
  A fault found on the way: Metal's own sky function has stars in it, and a raindrop asks it for the sky along the
  horizon, so a star there stood as a bright line from the ground to the top of the picture. Drops now read the sky as
  Vulkan's do, without the stars. Not seen: rain on the sea, a storm's lightning, a person soaked through.
- **2026-12-24, shadows, highlights and underwater (Apple M3):** five gaps closed. Things behind the camera now cast their
  shadows into the picture. Valleys fall into the mountains' shade before sunset. Wooden floors no longer glitter. A
  shadow is looked up further off a wall the sun skims, as on Vulkan. Under water the view is blue-green, with moving light
  on the bed and the bright disc of sky overhead. Metal's own checking reported nothing.
  The first one is dear: in `ci_town` at 17:00, looking away from the sun, the shadow passes went from 6.8 to 19.5 ms and the
  frame from 44 to 55 ms (`RT_UPSCALE=performance`; `RT_NO_SHADOW_REACH=1` is the old way). Nearly all of it is vertices.
  It is what Vulkan draws too, so it stays, and it comes first when Metal is tuned.
- **2026-12-24, why the road is black (worked out from the code and the picture, not from a Vulkan picture):** it is
  not Metal. The roads' meshes carry their colour twice: `deck_mesh.cpp` paints it on every vertex, and
  `lanes_builder.cpp` also gives it to the material. Every backend multiplies the two, so each road colour is squared.
  Asphalt's 0.085 becomes 0.007, a tenth of what was meant, while the pavement's 0.6 only drops to 0.36. The noon
  picture agrees: the road measures 29 of 255 beside a pavement at 148, about 36 times darker as light, and the squared
  colours predict about 31 times (once each would be about 4.5). Vulkan has the same arithmetic, so it should look the same there. Left alone, because
  putting it right brightens every road, pavement and parapet on every backend: Glenn's call. (Done the same day: ADR-0792.)
- **2026-12-23, evening, the first run on a real Mac (Apple M3, 2056 x 1302, `53aae9d`):** `prefab_street` and `ci_town`
  at noon and at 22:00 draw with MetalFX on, and Metal's own checking reported nothing. Looked at, but with no Vulkan
  picture beside them, so the rows stay 🟡. To check against Vulkan: the road under headlights breaks into large black
  and white blotches, `ci_town` at 22:00 has a black sky with no stars, and a tower's sign there reads backwards (it may be
  its back). With the new pass timing, plugged in: 21 ms of GPU work a frame in `prefab_street` (scene 8.3, MetalFX 6.1,
  occlusion 1.9, clouds 1.5) and 35 ms in `ci_town` (scene 16.5, MetalFX 8.5), or 24 ms there with `RT_UPSCALE=performance`.
  The town draws 3.6 million triangles, and its scene pass is half vertices. (Commit `c6bd2635` says 46 and 79 ms: those
  were taken on battery, in Low Power Mode, which more than halves the GPU's speed.)
- **2026-12-23, what lighting the street costs (same Mac, plugged in, shaders with one part off at a time):** of the scene
  pass's 8.3 ms the asphalt's pattern is 1.9 and the sun's shadow about 0.9; lamps beyond the first cost nothing at noon.
  With no lighting at all the pass takes 0.9. No single part is broken; the rest is spread through the one large shader.
- **2026-12-23, the three odd things of that first run looked into: none points to a Metal fault.** No Vulkan picture was
  taken, so what follows about Vulkan comes from its code and the notes.
  - *The blotchy road under headlights* is the road's bumps (`surfaceReliefRoad`, the same text in both renderers): with
    them off the blotches go. The asphalt as a whole is #450 (done 2026-12-24: ADR-0792).
  - *The black night sky* is the physical sky's, already open as #343 and noted when that sky became the default
    (ADR-0505). Metal's star and glow code reads the same as `sky.frag`. In `ci_town` at 22:00, with the exposure
    settled, the stars are there but almost too faint to see; MetalFX off changes nothing; and after
    `daynight sky classic` the same view is full of stars. Their brightness is set in shared code
    (`celestialScale`, day_night_system.cpp).
  - *The backwards sign* ("Sutherland's") is seen from behind; from its own street it reads correctly. The board stands at
    the edge of the tower's ground floor (`towerSignsOf`), but this tower is a stack of shifted boxes, so the upper
    storeys leave part of it standing free. The board is drawn from both sides, so its back shows the letters reversed.
- **2026-12-23, occlusion culling on Metal (M3, plugged in, `ci_town` at noon, 2056 x 1302):** what stands hidden behind
  buildings is no longer drawn.
  - *Nothing goes missing.* On and off give the same picture from a street, from a roof and just after a 0.6 m step. Just
    after a 2 degree turn, 0.21% of pixels differ, all thin edges.
  - *It saves less than hoped.* From two street views the triangles fall from 4.0 to 2.9 million and from 5.3 to 4.3. The
    GPU's frame is about 1 ms shorter in the first (67 to 66) and no better in the second, where two runs of the same
    thing differ by 7 to 9 ms. The pass itself costs 0.8 to 0.9.
  - *What is left* in the first view, 2.7 million triangles at `RT_UPSCALE=performance`: buildings about 0.95, trees and
    plants 0.8, roads 0.24, the rest 0.7. Instance groups are hidden whole or not at all, all but the sim's bodies.
  - *Those street views cost 66 to 82 ms of GPU work a frame,* about twice the 35 ms noted above from the player's start.
  - *For Vulkan, from its code:* `occlusion_reduce.comp` cuts tiles of exactly 16 pixels, but `occludedBox` takes the
    picture to be a whole number of them. When it is not (1080 rows are 67.5), the test reads up to a tile too far toward
    the right and bottom edges, and could hide something in view there. Metal cuts the tiles evenly instead. Left alone.
- **2026-12-24, clustered lights on Metal (M3, plugged in, `ci_town` at 22:00, 2056 x 1302):** the whole town is lit, not
  the 31 lamps that matter most.
  - *The lists are right.* The GPU's and the CPU's are equal in all 3,456 froxels at three views (902, 673 and 706 lights),
    and at a fourth where a froxel is over its cap of 64.
  - *They cost nothing that can be measured.* Making them takes 0.05 ms or less. The scene pass with every lamp, against
    the old 31: 44.7 ms to 45.9 on a street, 48.4 to 48.3 on another, 60.0 to 63.1 from above, each a single run.
  - *What changed in the picture.* From above, the streets are lit to the end of the view, and red beacons stand on the
    towers. Shop rooms are lit from their ceilings instead of an even grey. At noon, and in `arena`, which bakes
    reflection probes, the pictures are the same (at most 0.02% of pixels differ).
- **2026-12-24, where the street view's 40 ms go (same Mac, `ci_town` at noon from `20 3 60`):** looked into, not settled.
  - *This Mac slows as it works.* The same frame went from 60 ms to 80 within two minutes, so only runs that go back and
    forth between two settings can be compared, and only large differences mean anything.
  - *The lit shader is about half of it.* Without lighting the scene pass falls from about 40 ms to 21. The sun's shadow and
    the sky's reflections take most of the rest; the lamps take little.
  - *Not the cause:* what each corner carries to the pixels (a much thinner set saved about 2 ms), and the heaviest trees or
    the big merged buildings alone (hiding them saves triangle work, and the pixels behind them take it back).
  - *Found on the way:* the parks' big trees keep nearly all their triangles far away, on every backend (issue #451).
- **2026-12-24, the GPU crowd on Metal (M3, `ci_town`):** the GPU places, poses and draws the people, one draw a kind.
  - *They stand where the CPU puts them.* The shader was run by itself on 20,000 random trips and 5,000 walkers and held
    against the CPU's rules (`far_traveller.h`, `tick_slide.h`): the same 8,044 people are drawn, and no number in their
    matrices, this frame's or last frame's, is more than 0.0001 out.
  - *They look the same.* Side by side with `RT_NO_GPU_CROWD=1` at noon, sitting, standing and with their shadows, 0.08%
    of pixels differ. Metal's own checking reports nothing.
  - *Smoother poses.* The GPU blends between a clip's frames; the CPU has a few fixed poses for each clip.
  - *Cost.* Placing them takes 0.1 ms. Few people are out in `ci_town` (43 drawn), so there is no gain to see there: 50 to
    51 ms of GPU work a frame against 52 to 54 on the CPU's way. The two near shadow maps cost about 1 ms more each,
    because every walker in view is drawn into every one, as on Vulkan. A town with thousands out was not timed.
  - *Found on the way, in shared code:* without the GPU crowd, a walker posed from its plan never gets its own height
    (`driveWalkers` sets its place but not its scale), so a child can stand as tall as an adult. Seen here; from the code, WebGPU has it too.
- **2026-12-24, reflections by rays on Metal (M3, plugged in, 2056 x 1302):** a glass front mirrors its street.
  - *Cost, on and off by turns.* `ci_town` by day: 3.5 ms at `16 4 70 -15 90`, 6.2 ms facing a glass front that fills the
    picture; 1.3 to 1.9 ms on a wet night. Placing the scene takes 1 ms more by day, which the lamps' shadows already paid
    by night. In `river_valley`, 0.4 ms in all. The rest of the frame moved more than that between runs.
  - *Metal's own checking* reports nothing.
  - *A glass tower seen in another is nearly black,* as a hit has no reflection of its own. Vulkan's shader does the same.
- **2026-12-24, light probes on Metal (M3, plugged in, 2056 x 1302):** the shade is lit by what stands round it.
  - *Seen, on and off.* In `brick_loft_lab` a shopfront in the shade takes warm light off the paving, and inside, sunlight
    from the floor climbs walls that were one flat grey. With `RT_GI=1` in `ci_town`, the walls of a narrow street are
    darker by day, and by night they take the lamps' light off the pavement. No seams and no light through walls seen.
  - *Cost, on and off by turns,* `ci_town` at 17:00: 2.5 ms to gather and about 2.7 ms more in the scene pass to read
    them. Only a level with a `render.gi` block pays it: today the island and three small test levels.
  - *Metal's own checking* reports nothing.
  - *Nothing solid near the camera, nothing gathered:* on a bare beach the sky's light stands, by the same rule as Vulkan's.
  - ***Open: twice the probes held wrong colours,*** in `ci_town` at 16:00 with `RT_GI=1` (camera `16 3 70 -20 90`). `view 12`
    showed blue and black patches on the road and a black car, for the 35 s it was watched; the other time one patch of
    road was magenta. Red or green light below zero would look like that. It has not come back in some 60 launches, 30 of
    them with every ray, mesh colour and material checked for values out of range. Not the cause: NaN getting past the
    shader's test, light kept over a skip of the clock, the clouds' shadow (off in both), or a buffer written while it was
    read (forced on purpose, the probes stayed right). If you see it: `view 12`, `gi? x y z`, and note what stands near.
- **2026-12-24, Metal waits for the frame three back** before it writes that frame's buffers again. It had counted on the
  window system to hold it back. That failed once while a level loaded on a busy machine: four frames were unfinished with
  three sets of buffers. Six busy launches since had two at most, so as a rule there is nothing to wait for.
- **2026-12-24, the real room in the nearest panes on Metal (M3, plugged in, 2056 x 1302):** `brick_loft_lab` at 22:00,
  behind the shop window.
  - *Seen, on and off.* The glass shows the room's far walls and the lit corridor with a dark box before it, where the
    worked-out room was near black. Metal's own checking reports nothing.
  - *Cost, on and off by turns, three times:* the three passes take 5.1 ms and the scene pass comes out 3 to 5 ms
    shorter (why was not looked into), so the frame is no longer with it than without.
  - *Tried first and dropped:* one ray a pixel at full size as the panes were drawn, 16 ms for the same picture.
- **2026-12-24, reflection probes along the streets on Metal (M3, 2056 x 1302):** `ci_town`, from `16 6 62 12 -120`.
  - *Seen, on and off* (`RT_PROBES=0`), the rays off: a tower's glass was one flat blue-green and now holds the dark shapes
    of the houses opposite, where the rays show them too. Vulkan's own pair of 2026-11 (`web/engine/img/reflections/
    street-probes-day-night.webp`) changes the same way. At night it is faint. Inside a shop, no difference to see: its
    surfaces are matt.
  - *Cost:* about 6 ms in a frame that draws two faces, nearly all of it the vertices of big meshes; each probe is drawn
    once, when the camera comes near. Leaving out what is smaller than a face's pixel saved nothing. Relighting, under 1 ms.
  - *Put right with it.* A rough surface now mirrors nearer its normal, as on Vulkan. The light from all round loses what
    the surface mirrors (Fresnel). A pane's reflection is no longer dimmed by the occlusion of what stands behind it.
  - *Debug views* 9, 10 and 17 to 20 now draw on Metal, and 3, 4 and 8 use Vulkan's colours. 20 has no blue: what comes out
    from behind something is MetalFX's own affair. Its sky is green, as the command's help says; Vulkan's code would leave it
    black (`composite.frag` blanks the sky in every debug view).
  - *Metal's own checking* reports nothing, in `ci_town`, `river_town` and `brick_loft_lab`.
- **2026-12-24, to look for in the side by side with Vulkan.** Both come from text or tables the two share, so neither was
  changed on Metal alone:
  - `ci_town` at 12:00, camera `16 6 62 0 -90`: a very tall cloud stood as a wall with upright streaks. (Changed on both,
    2026-12-28: ADR-0796.)
  - `river_valley` at 23:00, camera `0 60 0 35 0`: the night sky shows stepped bands, five display levels a step. Likely
    cause: the sky view is kept unscaled in 16-bit floats, whose smallest step (6e-8) is coarse for a night's light.
  - `ci_town` at 13:00, camera `30 20 235 -30 0`: flat blue-grey blocks with straight edges lay at the foot of the river
    bank. They were what was left of the river: the level's height map already holds the river's bed, which lies below the
    sea, so the sea's map called the middle of the river ocean and the river's water was cut away there. (Fixed for both
    renderers, 2026-12-28: `Hydrology::seaExtent`.)
  - `ci_town` at 22:00, camera `60 40 200 4 0`: many a lit window shows bands of two or three different rooms. The room is
    picked by its corner at the storey's floor, which needs the storey's height. The city's builder puts that height in the
    tangent's length (`shape_grammar.cpp` `roomUV`), and both vertex stages make the tangent one long (`mesh.vert`,
    `instancedVertex`), so every storey counts as 1 m and the corner climbs with the pixel. Left alone on both.
- **2026-12-24, Vulkan's surface shader read against Metal's, line by line (`mesh.frag` from the lit panes down, and
  `mesh.vert`).** Two things were missing on Metal, and are there now:
  - *Each room its own light* (ADR-0378). Every lit window was at full, and a tower at night was one harsh white. Now some
    rooms are dim, some part-lit, and warm and cold ones keep their colour.
  - *Indoor floors* take a quarter of the baked roughness pattern (ADR-0377), not all of it: its pores glittered under lamps.
    Not looked at indoors since.

## Known non-goals (all backends)
Per ADR-0057: unifying the viewer with the offline path tracer and hardware ray
tracing are out of scope and not tracked here. (ADR-0057 also ruled out compute
shaders; Vulkan now uses them — `crowd.comp`, `occlusion_reduce.comp`, the
erosion bake — so those are tracked as rows above.)
