# `src/renderer/metal/` — Agent Guide

The Metal backend (macOS), the reference implementation of the `Renderer` seam
(`../AGENTS.md`). Forward rendering + cascaded shadows + IBL + reflection probes
+ a screen-space post stack. This guide is the map so you don't re-read
~3000 lines of `.mm` + `.metal` to find one thing. Symbol names are greppable;
line numbers drift, so grep the name.

Files: `metal_renderer.h` (thin), `metal_renderer.mm` (everything, pimpl'd as
`MetalRenderer::Impl`), and the shaders in `shaders/metal/`.

## How shaders are built (important, differs from Vulkan)

At `initialize`, the `.metal` modules are **read from disk and concatenated** in
dependency order — see the `shaderFiles` array in `initialize` (grep it), which is
the authoritative list — with `#line N "file"` directives between them, then
compiled in one `newLibraryWithSource:` call. So:
- **The order is load-bearing.** Concatenation is textual with no forward
  declarations, so a module must follow everything it calls. `shaderFiles` is
  therefore both the build order *and* the dependency documentation. One module
  per effect (not one giant `post.metal`) also means a backend can **subset** the
  list to skip effects it never runs — these compile at runtime on every launch.
- **Shaders compile at runtime from source** (no offline step). Edit a `.metal`
  file, rerun — no rebuild. Errors report the right file via the `#line` pragmas.
- Paths are **relative to the working directory** → run the viewer from the repo
  root (or the shader reads fail).
- Pipelines are `MTLRenderPipelineState`/`MTLComputePipelineState` built from
  `newFunctionWithName:` lookups. Adding a shader entry point = add the function
  in the `.metal` file *and* build its pipeline in `initialize`.

(Vulkan instead compiles GLSL→SPIR-V offline at build time — see
`../vulkan/AGENTS.md`. The shaders are ported per-backend; only `shader_types.h`
layout is shared in spirit.)

## Per-frame pass graph (`endFrame`)

Everything is queued during the frame (`drawMesh`/`drawTerrain` push to
`opaqueDrawCalls` / `transparentDrawCalls` / `terrainDrawCalls`); `endFrame` runs
the whole graph in one command buffer:

1. **Reflection-probe bake** (`bakeProbes`) — once, when draw calls first exist.
   6 faces/probe → `probeCubemapArray`. *Forward-Z, counterclockwise* (the
   X-mirrored cube-face projection flips winding) — the one place that differs
   from the main pass.
2. **Shadow pass** — per cascade (`activeCascadeCount`, ≤ `RT_MAX_CASCADES`),
   depth-only into `shadowMap` (Depth32Float 2D array, 2048²×4). The boxes are `cascade_fit.h`'s, and
   `shadowCascades` hands them to the engine, which queues what stands in one but out of view as
   `FLAG_SHADOW_ONLY`. Each cascade then draws only what can cast into it; `shadowInstancedPipeline` + `terrainShadowPipeline`,
   and `shadowCutPipeline` (the only one with a fragment stage) for leaf cards. Then, while it rains or the ground is
   wet, the **rain map** (`rainMap`, 2048² of its own): what stands round the camera seen straight down, by the same two
   caster loops. Drawn only when due (`rainHere`, from `setLights`); `askRainCover` and `lightTheFarRain` read it.
3. **Depth prepass** (`drawPrepass`) — every opaque batch but grass, and the terrain, at any distance (ADR-0804): depth, `viewNormalTexture` and
   `motionTexture` (RG16Float, how far each pixel moved since last frame). Then **ambient occlusion**
   (`drawAmbientOcclusion`: GTAO → blur → temporal), which the lit pass reads at texture 18.
4. **Main color pass** — single encoder, MRT into `sceneColorTexture`
   (RGBA16Float HDR) + `viewNormalTexture` (`GBUFFER_FORMAT`: `gbuffer.metal`), depth
   `depthTexture` (**reverse-Z**, far 0, test Greater), kept from the prepass. Sub-stages in order: skybox → what the
   prepass drew (depth Equal, no write) → the rest of the opaque batches and terrain → the holed ones left over (grass,
   far leaves: depth, then lit where Equal) → water → transparent (back-to-front) → overlays → wireframe.
   After it, the clouds, the exposure's count, and `reduceOcclusion`: the depth in 16 px tiles, which `readOcclusion`
   hands to the CPU's culling at the start of a later frame (`occlusionDepth()`; not in a headset).
5. **Post at the drawn size** — SSR, the reflections by rays (`traceReflections`), then
   `upscaleInputs`.
6. **MetalFX** (`encodeScaler`) → `upscaledTexture`, the window's size. Skipped in debug views and wireframe, and where
   the GPU has none; `postImage` is then `sceneColorTexture`.
7. **Post compute at the window's size** — bloom (bright pass → blur across, down) → DOF, both of `postImage`.
8. **Composite** (`fragmentComposite`) → drawable (BGRA8Unorm): tone map
   (ACES/AgX) + grade, apply SSR (unless MetalFX already had it) and bloom, draw sky for far-plane pixels, debug
   views.
9. **Lens warp** (`fragmentLensWarp`) → drawable, if lens effects active: Brown
   distortion + chromatic aberration + vignette over `postLDRTexture`.
10. **The game's UI** (`drawUi`: the quads of `submitUi`, in pixels), then **ImGui** render (if `RT_ENABLE_IMGUI`), then `presentDrawable` + `commit`.

## Pipelines (built in `initialize`)

Geometry (render): `opaquePipeline`, `terrainPipeline`, `transparentPipeline`,
`opaqueInstancedPipeline`, `transparentInstancedPipeline`, `foliageDepthPipeline`
(no color), `prepassSolidPipeline`/`prepassCutPipeline`/`prepassTerrainPipeline`, `litInstancedPipeline`/
`litTerrainPipeline` (over a depth already there: early-Z, Equal), `skyboxPipeline`,
`equirectBakePipeline`, `compositePipeline`, `lensWarpPipeline`, `shadowPipeline`,
`shadowInstancedPipeline`, `shadowCutPipeline`, `terrainShadowPipeline`.
Compute: `irradiancePipeline`, `brdfLUTPipeline`, `prefilterPipeline`,
`ssrPipeline`, `aoPipeline`+`aoBlurPipeline`+`aoTemporalPipeline`,
`upscaleInputsPipeline`, `bloomBrightPipeline`+`bloomBlurPipeline`, `dofPipeline`.

## Resources & handles

- `meshes` is a `SlotMap<GPUMesh, MeshTag>` (vertex+index `MTLBuffer`, indexCount,
  materialIndex, bounds). `textures` is a `SlotMap<id<MTLTexture>, TextureTag>`.
  `MeshHandle`/`TextureHandle` index these (stale-handle safe).
- `uploadMesh` packs `Vertex` → `GPUVertex`; `uploadTexture` (RGBA8Unorm+mips),
  `uploadTextureHDR` (RGBA16Float `__fp16`+mips).
- **Environment (ADR-0016):** `setEnvironmentMap` → `bakeEnvironmentCubemap`
  (equirect → 1024² cube) → `bakeEnvironmentIBL` (prefiltered 128²×5 mips +
  irradiance 32²). `brdfLUT` (256² RG16Float) is computed once at init.
- **Instancing** uses 3-deep ring buffers (`instanceBuffers`,
  `shadowInstanceBuffers`, `lastModelBuffers`) indexed by `frameIndex`.
  `layOutOpaque` writes the opaque instances ONCE a frame, at the ring's start; the prepass and the lit pass draw the
  same `opaqueBatches`, and glass and overlays follow in the ring. The first ring grows to the frame; a shadow
  overflow drops casters and says so. `beginFrame` waits for the frame that last used the slot (`frameCommands`): index a
  buffer the CPU writes by `frameIndex`, and write it only after `beginFrame`.
- **Two sizes.** `framebufferWidth/Height` is what the scene is drawn at, `displayWidth/Height` the window's. They differ
  only while MetalFX enlarges. A pass that reads depth or normals beside `postImage` goes by uv, not by pixel.

## Uniform binding map (the GPU data flow)

GPU structs live in `shaders/metal/shader_types.h` (shared C++/MSL). Bound via
`setVertex/FragmentBytes` except `LightUniforms` (a `lightBuffer`, exceeds the
4 KB `setBytes` limit). Fragment buffer/texture slots are **shared between the
shadow setup and the skybox** — the skybox clobbers texture 0 / sampler 0 /
fragment buffer 5, so they are **restored after the skybox** or the lit pass
reads garbage (a 0 `shadowMapSize` → NaN). This is the #1 footgun in the file.

- **`DrawUniforms`** (one batch's distance bands, material features and sea): vertex buffer
  3 in the instanced stage, fragment buffer 9 in every lit fragment stage. A pass that
  draws with one of those and does not bind it reads garbage. Draws batch only where mesh
  **and** these match (`DrawCall::batchesWith`), so they are bound once a batch.
- **Water** (`Surface::Water`, `Surface::River`) never enters the opaque or transparent lists. `drawMesh` puts it in
  `waterDrawCalls`, drawn one mesh at a time after the ground and foliage and before the glass, through `waterPipeline`
  (`vertexWater`): blended over its bed, but writing depth and its normal, which reflections start from. Its depth test
  is GreaterEqual because the far sea is held on the far plane, where the cleared depth is also 0. The sea's three maps
  sit in the material's occlusion, metallic-roughness and emissive slots; the vertex stage reads them as well (vertex
  textures 0 to 2) to lift the waves. `DrawUniforms::sea*` say where they lie. The older reflection probes (`bakeProbes`) do not draw water.
- **The lamps** (`binLights`, ADR-0361): every point and spot is in `clusterLightRing`, up to 4,096, and the first thing in
  the frame's command buffer lists them by froxel. A lit fragment stage reads its own froxel's list at fragment buffers 11
  to 14, so an encoder that draws with one calls `bindLampLists`; with `use` false (the reflection probes) or in a headset
  it takes the 32 of `LightUniforms` instead. Those 32 hold the sun and the first 31 lamps, always.
- **The crowd** (`placeCrowd`, `drawCrowd`): people the game hands over as routes and records, never as draw calls. A kernel
  at the head of the frame writes each one's matrix and pose into `Crowd::rows` and counts them into an indirect draw a
  kind; the prepass, the lit pass and the shadow maps draw from those with their own vertex stages (`vertexCrowd` and its
  two twins, vertex buffers 6 and 7), where `instance_id` is the row. A kind's rows are reserved from the CPU's own count,
  so they cannot overflow. They are culled to the frame's one camera, so a headset has the CPU place them.
- **The jitter** (`jitterCamera`, at the top of `endFrame`) is in `CameraUniforms::viewProjection`, `projection` and
  their inverses, and nowhere else. Whatever compares two frames, or must not swim (shadows, clouds, the occlusion's
  history), uses `viewProjectionNoJitter` or the `steady*` matrices.
- **The scene's alpha is MetalFX's reactive mask:** 1 is "trust the history", less is glass, water or a sprite over it.
  A new blended pipeline must blend alpha as `transparentPipeline` does (source Zero, destination OneMinusSourceAlpha).
- **Eight Vulkan files are Metal's too:** `surfaces.glsl`, `sea_waves.glsl`, `sea_caps.glsl`, `atmosphere_common.glsl`,
  `sky_common.glsl`, `clouds_march.glsl`, `occlusion_common.glsl`, `taa_common.glsl` and `lens_flare.glsl` (the composite's, ADR-0799) are in the module list as they are, after `glsl_shared.metal`. Do not copy a
  function out of them; the CPU's swimmer reads the sea's text as well.
- **The clouds** (`Impl::drawClouds`): `clouds_open.metal` opens a struct, `clouds_march.glsl` fills it and the first line
  of `clouds.metal` closes it, so the three stay together and in that order. Their numbers come from
  `../cloud_march_params.h`, which Vulkan reads too. The weather map (`setCloudMap`) can arrive after `setLights`, so
  their shadow on the ground is written into the lights at the top of `endFrame`; every lit fragment stage reads the map
  at texture 17, so an encoder that draws with one binds it, or `defaultWhiteTexture`.
  The march's shader also takes the sun's light out of the haze a cloud or a building shades (`clSunRays`, ADR-0798), so it
  reads the sun's shadow maps (texture 5): the shadow pass must have run.
- **The physical sky** (`physicalOn`, ADR-0367): `drawPhysicalSky` once a frame and `drawPhysicalAir` once a view, before
  the main pass. Every lit fragment stage names the air's two volumes (textures 15 and 16), so an encoder that draws
  with one binds them, or `defaultVolume`. `EnvUniforms.skyModel` and `LightUniforms.skyModel` are 2 while it is on.
- **The exposure is already in the scene** (`LightUniforms::preExposure`, ADR-0366). A pass that adds light to
  `sceneColorTexture` multiplies by it, and one that compares the scene with a fixed brightness (bloom's threshold)
  scales that too. The composite's own `exposure` is then 1. Reflection probes are baked without it.
- **Auto exposure** (`meterLuminance`, ADR-0368) counts the scene after the clouds and before the post stack; the GPU's
  count is read when the frame completes, so the exposure follows a frame or two behind.
- **A bark mesh's tangent is not a tangent** (`FLAG_UV_BLEND`): it is a second UV and its
  weight. The instanced vertex stage passes it through as it is; `vertexMain`, which does
  not know the flags, would normalise it, so the flag is in `kInstancedOnlyFlags`.
- **A far tree's card** (`FLAG_IMPOSTOR_VIEWS`) is data in every vertex slot, and only `vertexMainInstanced` can turn it
  into a card. A pass that draws with plain `vertexMain` (reflection probes, the wireframe overlay) must skip it. The
  depth pass and the lit pass cut its outline through the same `impostorSample` and `impostorCut`.
- **Glass** is what is left in the transparent list once water and sprites (`FLAG_ALPHA_FROM_MAP`) are set aside. It
  writes neither depth nor normal, so reflections and occlusion belong to what is behind the pane. Its settings and the
  viewer's box come from `../glass_look.h`, which Vulkan reads too.
- **The near scene for rays** (`ray_scene.h`, `buildRayScene`; ADR-0376): one acceleration structure a mesh, built from
  the mesh's own buffers a few a frame, and a top level that places them, built again when something moved. The engine
  picks what is in it (`setRayScene`) once `supportsRayQuery` says the GPU traces in hardware. A kernel binds it with
  `RayScene::bind`, culls back faces and masks by `RayScene::SOLID` and the rest. A new vertex layout must keep the
  position first.
- **A mesh that follows bones** (`uploadPosedMesh`, `poseMeshesNow`; ADR-0821) is an ordinary mesh whose vertex buffer a
  compute pass writes over, first thing in `endFrame`, so no other pass knows. After its vertices the buffer holds last
  frame's points, which `prepassVertexInstanced` reads for the motion. Its ray structure is refitted when `Posed::shape`
  changes. It has no clusters: their boxes would be the resting body's. `RT_POSE_CHECK=1` compares its points with the CPU's.
- **Two vertex layouts** (`../gpu_vertex.h`, which Vulkan uses too; ADR-0096, 0806): 32 bytes, or 56 where a mesh needs it.
  Shaders fetch their own vertices, so there are no pipeline twins: `bindVertices` binds a mesh's buffer and its vertex's length
  in floats, and a stage reads through `vertexAt`, or `positionAt` where that is all it wants (common.metal). Never index
  the buffer as `Vertex` directly. `RT_VERTEX_FULL=1` keeps every mesh full. `prepareMesh` packs on a worker's thread.
- **Reflections by rays** (`traceReflections`; ADR-0376): the lit pass takes `rayShare` of the sky's reflection out of a
  smooth pixel near the camera and the rays put exactly that back. The G-buffer says how much the pixel mirrors and in
  what colour (`mirrors`; read it by `gbufSpecular` and `gbufTint`, never by channel), for the rays and for the screen-space
  reflections, so whatever changes `envSpecular` must change it too. `CameraUniforms::rays` carries the rules, w 1 only when
  they are traced this frame. A hit is shaded from a `RaySurface` an instance, which names its mesh's buffers and its material's
  pictures (ADR-0820) by address: `RayScene::bindSurfaces` makes them readable. A material that keeps something else in a
  picture's slot must be left out in `rayPicturesOf`.
- **Big meshes in pieces** (`mesh_clusters.h`; ADR-0807): `GPUMesh::clusters` are boxed stretches of the index buffer.
  `layOutOpaque` picks those in view once a frame (`opaqueRuns`), so the prepass and the lit pass draw the same; `drawCasters`
  picks them again per cascade. `RT_NO_CLUSTERS=1` draws meshes whole. `RT_SHADOW_STATS=1` logs what each cascade draws.
- **The light probes** (`gatherProbes`, `light_probes.h`; ADR-0627): gathered once the sky is drawn and before the prepass,
  a threadgroup a probe and a thread a ray, reading last frame's copy of what they write. Every lit encoder calls
  `bindProbes` (fragment buffers 16 and 17, textures 24 and 25; 10 and 11 are the skybox's, in the same pass);
  `noProbes`, all zero, stands in when none were gathered. The rooms' slots are `../room_probe_pool.h`'s, which has no
  Metal in it and a test. `overlay probes on` draws them, `gi? x y z` prints what those round a point hold, and `view 12`
  to `16` show it on surfaces.
- **The reflection probes** (`captureProbeFaces`, `relightProbes`, `reflect_probes.h`; ADR-0372 to 0375): what is drawn
  between `beginProbeFace` and `endProbeFace` goes to that face's list, not the frame's. The faces are drawn unlit once the
  sky is, mirrored left to right (so counterclockwise in front), then four probes a frame are lit. Every lit encoder calls
  `bindStreetProbes` (fragment buffer 18, texture 26). `setReflectionProbes` with an `influenceRadius` is the older kind, a
  level's own, for the classic sky. `RT_PROBES=0` turns the streets' off, `view 10` shows reflections alone.
- **`scene_glb`** (`captureScene`, `scene_capture.h`; ADR-0656): while it runs, `endFrame` hands it the frame's draw lists
  before anything is sorted or dropped, and `occlusionDepth` answers nothing, so hidden buildings are drawn too.
- **The panes that mirror the real room** (`windowsDue`, `windowPass`; ADR-0649): the viewer's own near panes are drawn a
  second time into a G-buffer and depth of their own, and `traceReflections` runs again on those. After the clouds, which
  would cover it. Their rules go in `CameraUniforms::rays` of a copy, w 2.
- **`viewNormalTexture` holds two things in turn,** both with world normals: the prepass's `prepassEncode` (the ambient
  occlusion and the lamps' shadows read that), then the lit pass's `gbufEncode` (SSR, the rays, the composite).
- **The lamps' shadows** (`traceLampShadows`, `lamp_shadow.metal`; ADR-0667): a half-size mask between the prepass and
  the lit pass, up to 4 lamps a texel by their place in the clustered list. Only the prepassed lit stages read it
  (fragment texture 23); `noLampShadows`, one texel, stands in when nothing was traced. `view 21` shows it.
  `lampShadowSmooth` keeps each lamp's share for the next frame (`lampShadowKept`), by a name made from where the lamp
  stands: its place in the list changes as the camera moves. The old share is held close to the average round the point,
  not to its range: in a soft edge that range is 0 to 1, and a moving bus left ragged edges.
- **The sun through glass** (`drawPanes`, `glassSunShadow`; ADR-0658): each cascade has a second layer, `sunGlass`, with
  the depth of the pane nearest the sun and what it lets through, both as a float's bits; fragment texture 22, bound in
  `bindRain` because every lit encoder calls it. Do not write what `pack_float_to_unorm4x8` gives to an integer target:
  on an M3 (macOS 26) that channel silently keeps its clear value.
- **`GroundUniforms`** and the level's ground maps: fragment buffer 10, textures 12 to
  14 (normal, cover, macro). Every lit fragment stage names them, so every encoder that
  draws with one calls `bindGroundMaps` once, ground in it or not.
- **The layered ground** (`Surface::TerrainLayers`) uses the material's texture slots for
  its layers: albedo is grass, metallic-roughness dirt, normal sand, AO the rock atlas.
- **`GPUInstanceData::rowData`** is the engine transform's bottom row, which carries
  data (lamp mask, signal state, grass rank and ground). Only the instanced vertex
  stage reads it, so a lone draw with a flag in `kInstancedOnlyFlags` goes through it.
- **Material flags** are the engine's own bits (`MaterialFlag_*`, asserted in the
  `.mm`). A new one: add it to the enum and its assert.

## Conventions you must not break

- **Open every pass of the frame with `renderPass`, `computePass` or `blitPass`**, which name it. Made straight from
  `currentCommandBuffer`, it is missing from `RT_GPU_TIMES` and its time looks like idling.
- **Reverse-Z** main pass: projection via `Mat4::reverseZ()`, depth clears to 0,
  test Greater. Linear-depth reconstruction (SSR/SSAO/temporal/DOF) assumes it.
  The probe bake is the exception (forward-Z, self-contained).
- **Winding:** clockwise front faces, back-cull — except the probe bake
  (counterclockwise, see above).
- **Render-target formats:** scene HDR RGBA16Float; view-normals RGBA16Unorm (`GBUFFER_FORMAT`);
  depth Depth32Float; LDR/drawable BGRA8Unorm; shadow Depth32Float array.
- **Material texture flags** (bitmask): albedo / metallic-roughness / normal / AO
  / emissive present-bits drive which maps the fragment samples; absent = default
  white.
- Run from the repo root (runtime shader-file reads). `RT_FRAME_DUMP` captures
  frame ~90 to PNG (headless verification); `RT_DUMP_ENV` dumps baked env faces.

## Shader files

| File | Role / key entry points |
| --- | --- |
| `shader_types.h` | All GPU structs (Camera/Light/Material/Instance/Shadow/Probe/Env/SSAO/SSR/Bloom/Composite/Lens/DOF/Terrain uniforms) |
| `common.metal` | `Vertex`/`VertexOut`/`GBufferOut`, Fresnel/BRDF helpers, and the noise (`hash21`/`vnoise2`/`fbm2`) the surface library below is built from |
| `gbuffer.metal` | `gbufEncode` and its readers: what the lit pass writes beside the colour. `rayShare`: how much of a pixel's reflection the rays answer for |
| `glsl_shared.metal` | The few names GLSL has and Metal lacks, for the `shaders/vulkan/` files that follow it |
| `../vulkan/surface_ids.glsl` | Vulkan's own file: the roads' surface ids (26 to 31), and which plain surface each is under the wet |
| `../vulkan/surfaces.glsl` | Vulkan's own file, loaded as it is: `surfaceAlbedo`, the colours of brick, concrete, asphalt, paving, the road's paint and the rest (ids 1 to 11, 26 to 31), and `tile1`/`surfUV` |
| `surface_road.metal` | `surfaceReliefRoad`: lays Vulkan's `roadRelief` (surfaces.glsl) on the road's normal and roughness; `streetAt`: a street's distance from its kerbs and repairs, off its kerb map (ADR-0805) |
| `surface_water.metal` | The sea: `seaMapAt`, `surfWater` (albedo, foam, surf), `surfaceReliefWater` (ripples). Rivers and lakes: `riverAt`, `riverColour`, `riverNormal`. Both: `waterOverBed`. After the two GLSL files |
| `surface_terrain.metal` | `surfTerrain` (albedo) + `surfaceReliefTerrain` (slope-scaled relief); the layered ground: `terrainLayers`, `terrainRelief`, `terrainMapNormal`, `snowRise`. Before `shadows` and the lighting modules |
| `hit_surfaces_open.metal`, `hit_surfaces_close.metal` | Open and close `namespace hit_surfaces` round a second copy of Vulkan's `surfaces.glsl`, without derivatives: for what a ray hits |
| `surfaces.metal` | `applySurface` (albedo dispatch) + `applySurfaceRelief` (relief dispatch). Follows every `surface_*` module |
| `sky_physical.metal` | The physical sky, read: `skyViewRadiance`, `skyLightDisc`, `skyIrradianceSH`, `indoorSkyFill`, `throughTheAir`. After the two sky GLSL files, before `environment` |
| `sky_physical_bake.metal` | Compute: `physicalSkyView`, `physicalSkyCube`, `physicalSkyPrefilter`, `physicalAerialVolume`, and `luminanceHistogram`. After `environment` |
| `environment.metal` | `vertexSkybox`/`fragmentSkybox`, `fragmentEquirectBake`, compute `integrateBRDF`/`prefilterEnvMap`/`convolveIrradiance` |
| `posed.metal` | Compute: `posePoints`, a close character's points moved to its pose (`movedVertex`, in `common`, is the crowd's too) |
| `crowd.metal` | Compute: `crowdPlace`, the people placed and posed. Then what their vertex stages share: `crowdVertex` (skinning), `crowdInstance` |
| `shadows.metal` | `vertexShadow`(+`Instanced`, `Crowd`), `terrainVertexShadow`, `computeShadow` (cascade select + PCF + cross-fade) |
| `lighting_env.metal` | `envIrradiance`, `envPrefilteredRadiance`, `boxProjectReflection`, `sampleReflectionProbes` |
| `lamp_slots.metal`, `lamp_slots_close.metal` | Open and close `struct LampSlots` round Vulkan's `lamp_shadows.glsl`: what the lamps' shadow mask holds |
| `lamp_shadow.metal` | Compute, by rays: `lampShadows`, then `lampShadowSmooth`. After `post_common` (`ssrViewPos`) |
| `lighting_brdf.metal` | `distributionGGX`, `visibilitySmithGGX`, `distanceAttenuation`; the lamps that reach a point: `LampLists`, `clusterCellAt`, `shadeLamp`, `roomLightInside`, `roomBounce`; `evaluateLighting` (Cook-Torrance) |
| `cluster_bin.metal` | Compute: `clusterBin`, which lamps reach which froxel of the view, and which box of the world round the camera. After `lighting_brdf` (`clusterSliceOf`) |
| `ui.metal` | `vertexUi`/`fragmentUi`: the game's own UI, quads over the finished picture |
| `gi_probes.metal` | `struct GiProbes`: the light probes' light at a point, outdoors (`irradiance`) and in a room (`roomIrradiance`). Before `rain_open` |
| `reflect_probes.metal` | `struct StreetProbes`: what a reflection probe holds in a direction. Before `lighting_surface` |
| `reflect_probes_relight.metal` | Compute: `probeRelight` (a probe's faces, lit), `probePrefilter` (its rougher levels). After `shadows`, `lighting_brdf`, `environment` |
| `rain_open.metal` | `rainMapOpen`, and opens `struct Rain`, whose functions `shaders/vulkan/rain.glsl` (loaded next, as it is) and `rain.metal` are |
| `rain.metal` | The rest of `struct Rain`: `rainOpen` (does the rain reach here), `rainNearLight`, `sheet` (the far rain), `onGround` (wet surfaces and puddles), `onPerson`, `onOpenWater`. Closes it. Then compute: `rainLightKernel`, `rainCover`. After `lighting_brdf` (`clusterCellAt`), before `lighting_surface` |
| `material_features.metal` | `featureTriplanar`, `featureVariation`, `featureTopLayer` (`DrawUniforms::feature*`), `derivedNormal` (bark blend). Before `lighting_surface` |
| `impostor_views.metal` | A far tree from its baked views: `impostorCard`, `impostorSample`, `impostorCut`, `impostorSelfShadow`. Before `lighting_surface` |
| `glass.metal` | `glassPane` (the filter), `glassReflectance`, and what the viewer's own windows mirror: `inViewerBox`, `roomRadiance`, `ceilingPanels`. After `lighting_brdf` |
| `lighting_surface.metal` | `SurfaceMaterial`/`SurfaceGeometry`, `shadeSurface` — the shared body both fragment entry points call. Needs `surfaces.metal` |
| `lighting_entry.metal` | `vertexMain`/`terrainVertexMain`/`vertexWater`/`vertexMainInstanced`; `fragmentMain`(+`Instanced`), and their `Prepassed` twins, which test depth before they shade |
| `lighting_prepass.metal` | `prepassVertexTerrain`/`prepassVertexInstanced`, `fragmentPrepass`(+`Cut`), `fragmentFoliageDepthInstanced`. Their positions come from the lit stages' own bodies, so Equal is exact |
| `post_common.metal` | `ssrViewPos` (unproject), `linearizeReverseZ`, `bilateralDepthWeight` (the clouds'). Shared by the lamps' shadows, AO, DOF **and** composite — must precede them all |
| `post_ssr.metal` | `ssrRayMarch` |
| `post_ao.metal` | `aoCoordToGBuffer`, `gtaoCompute`, `aoBlur`, `aoTemporal`. After `lamp_shadow` (`gradientNoise`) |
| `post_upscale.metal` | `upscaleInputs`: the colour, motion and reactive mask MetalFX is given |
| `post_bloom.metal` | `bloomBright`, `bloomBlur` |
| `local_exposure.metal` | `localGridFill`, `localGridBlur`, `localExposureGain`. After `local_exposure.glsl`, before `post_composite` |
| `post_composite.metal` | `applyGrade`, `tonemapACES`/`tonemapAgX`, `vertexComposite`/`fragmentComposite` |
| `ray_hit.metal` | `RayWorld`: what a ray meets, its colour, glow and light, and how much of the sun gets to it. After `rain`, `lamp_shadow` |
| `probes_shown.metal` | `overlay probes`: a disc a probe |
| `window.metal` | The viewer's own panes' G-buffer and depth, for `ray_reflect`. After `lighting_entry` |
| `gi_update.metal` | Compute `giUpdate`: the light probes, gathered. After `ray_hit` and `surface_terrain` (`terrainLayers`) |
| `ray_reflect.metal` | Compute `rayReflect` and `rayReflectSmooth`, then `fragmentRayReflect`, which adds them to the scene. After `post_composite` (`CompositeOut`) |
| `post_lens.metal` | `dofCocRadius`, `dofGather`, `fragmentLensWarp` |
| `occlusion_depth.metal` | `occlusionReduce`: the farthest depth in each tile, for the CPU's occlusion culling |

## When you change something

- **New post effect / knob:** add the field to `Renderer` (`../renderer.h`),
  read it into the matching `*Uniforms` in `shader_types.h`, build its
  pipeline in `initialize`, slot it into the `endFrame` graph, and mirror it in
  the Vulkan backend (parity, ADR-0057). **Record it in
  `docs/renderer-parity.md`** — the Metal↔Vulkan ledger — so the other backend's
  gap is tracked until it catches up and is device-verified.
- **New geometry feature:** decide which of the 7 geometry pipelines it rides (or
  add one), and whether it needs a shadow-caster variant.
- **Touching shadows or skybox:** re-check the shared-slot restore after skybox.
