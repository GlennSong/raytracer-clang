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
   depth-only into `shadowMap` (Depth32Float 2D array, 2048²×4). Conservative
   sphere cull per cascade; `shadowInstancedPipeline` + `terrainShadowPipeline`,
   and `shadowCutPipeline` (the only one with a fragment stage) for leaf cards.
3. **Main color pass** — single encoder, MRT into `sceneColorTexture`
   (RGBA16Float HDR) + `viewNormalTexture` (RGBA8Unorm, for SSR/SSAO), depth
   `depthTexture` (**reverse-Z**, clear 0, test Greater). Sub-stages in order:
   skybox → opaque (sorted, then mesh-batched/instanced) → terrain (CDLOD morph)
   → foliage (depth prepass then early-Z lit, if `depthPrepassEnabled`) →
   transparent (back-to-front) → wireframe overlay.
4. **Post compute** — one compute encoder: SSAO (GTAO → bilateral blur →
   temporal reproject) → SSR (ray-march → bilateral blur) → bloom (downsample
   pyramid → upsample) → DOF. All half-res RGBA16Float/R16Float targets.
5. **Composite** (`fragmentComposite`) → drawable (BGRA8Unorm): tone map
   (ACES/AgX) + grade, apply AO/SSR/bloom, draw sky for far-plane pixels, debug
   views.
6. **Lens warp** (`fragmentLensWarp`) → drawable, if lens effects active: Brown
   distortion + chromatic aberration + vignette over `postLDRTexture`.
7. **ImGui** render (if `RT_ENABLE_IMGUI`), then `presentDrawable` + `commit`.

## Pipelines (built in `initialize`)

Geometry (render): `opaquePipeline`, `terrainPipeline`, `transparentPipeline`,
`opaqueInstancedPipeline`, `transparentInstancedPipeline`, `foliageDepthPipeline`
(no color), `foliageLitPipeline` (early-Z), `skyboxPipeline`,
`equirectBakePipeline`, `compositePipeline`, `lensWarpPipeline`, `shadowPipeline`,
`shadowInstancedPipeline`, `shadowCutPipeline`, `terrainShadowPipeline`.
Compute: `irradiancePipeline`, `brdfLUTPipeline`, `prefilterPipeline`,
`ssrPipeline`+`ssrBlurH/V`, `aoPipeline`+`aoBlurH/V`+`aoTemporalPipeline`,
`bloomDownsamplePipeline`+`bloomUpsamplePipeline`, `dofPipeline`.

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
  `shadowInstanceBuffers`, `foliageInstanceBuffers`) indexed by `frameIndex`.
  Caps: 4096 opaque / 16384 shadow / 8192 foliage; overflow falls back to
  single-draw.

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
  textures 0 to 2) to lift the waves. `DrawUniforms::sea*` say where they lie. Reflection probes do not draw water.
- **Five Vulkan files are Metal's too:** `sea_waves.glsl`, `sea_caps.glsl`, `atmosphere_common.glsl`,
  `sky_common.glsl` and `clouds_march.glsl` are in the module list as they are, after `glsl_shared.metal`. Do not copy a
  function out of them; the CPU's swimmer reads the sea's text as well.
- **The clouds** (`Impl::drawClouds`): `clouds_open.metal` opens a struct, `clouds_march.glsl` fills it and the first line
  of `clouds.metal` closes it, so the three stay together and in that order. Their numbers come from
  `../cloud_march_params.h`, which Vulkan reads too. The weather map (`setCloudMap`) can arrive after `setLights`, so
  their shadow on the ground is written into the lights at the top of `endFrame`; every lit fragment stage reads the map
  at texture 17, so an encoder that draws with one binds it, or `defaultWhiteTexture`.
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

- **Reverse-Z** main pass: projection via `Mat4::reverseZ()`, depth clears to 0,
  test Greater. Linear-depth reconstruction (SSR/SSAO/temporal/DOF) assumes it.
  The probe bake is the exception (forward-Z, self-contained).
- **Winding:** clockwise front faces, back-cull — except the probe bake
  (counterclockwise, see above).
- **Render-target formats:** scene HDR RGBA16Float; view-normals RGBA8Unorm;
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
| `common.metal` | `Vertex`/`VertexOut`/`GBufferOut`, Fresnel/BRDF helpers, and the surface **primitives** (`hash21`/`vnoise2`/`fbm2`/`tile1`/`surfUV`) the library below is built from |
| `surfaces_facade.metal` | The ten `(base, u, v)` tiling patterns: `surfBrick`, `surfConcrete`, `surfStucco`, `surfRoofTile`, `surfShingle`, `surfCorrugated`, `surfAsphalt`, `surfPavement`, `surfCobble`, `surfWood` |
| `surface_road.metal` | `surfRoadMarkings` (albedo) + `surfaceReliefRoad` (normal/roughness). Must follow `surfaces_facade` — it calls `surfAsphalt` |
| `glsl_shared.metal` | The few names GLSL has and Metal lacks, for `shaders/vulkan/sea_waves.glsl` and `sea_caps.glsl`, which follow it |
| `surface_water.metal` | The sea: `seaMapAt`, `surfWater` (albedo, foam, surf), `surfaceReliefWater` (ripples). Rivers and lakes: `riverAt`, `riverColour`, `riverNormal`. Both: `waterOverBed`. After the two GLSL files |
| `surface_terrain.metal` | `surfTerrain` (albedo) + `surfaceReliefTerrain` (slope-scaled relief); the layered ground: `terrainLayers`, `terrainRelief`, `terrainMapNormal`, `snowRise`. Before `shadows` and the lighting modules |
| `surfaces.metal` | `applySurface` (albedo dispatch) + `applySurfaceRelief` (relief dispatch). Follows every `surface_*` module |
| `sky_physical.metal` | The physical sky, read: `skyViewRadiance`, `skyLightDisc`, `skyIrradianceSH`, `indoorSkyFill`, `throughTheAir`. After the two sky GLSL files, before `environment` |
| `sky_physical_bake.metal` | Compute: `physicalSkyView`, `physicalSkyCube`, `physicalSkyPrefilter`, `physicalAerialVolume`, and `luminanceHistogram`. After `environment` |
| `environment.metal` | `vertexSkybox`/`fragmentSkybox`, `fragmentEquirectBake`, compute `integrateBRDF`/`prefilterEnvMap`/`convolveIrradiance` |
| `shadows.metal` | `vertexShadow`(+`Instanced`), `terrainVertexShadow`, `computeShadow` (cascade select + PCF + cross-fade) |
| `lighting_env.metal` | `envIrradiance`, `envPrefilteredRadiance`, `boxProjectReflection`, `sampleReflectionProbes` |
| `lighting_brdf.metal` | `distributionGGX`, `visibilitySmithGGX`, `distanceAttenuation`, `evaluateLighting` (Cook-Torrance) |
| `material_features.metal` | `featureTriplanar`, `featureVariation`, `featureTopLayer` (`DrawUniforms::feature*`), `derivedNormal` (bark blend). Before `lighting_surface` |
| `impostor_views.metal` | A far tree from its baked views: `impostorCard`, `impostorSample`, `impostorCut`, `impostorSelfShadow`. Before `lighting_surface` |
| `glass.metal` | `glassPane` (the filter), `glassReflectance`, and what the viewer's own windows mirror: `inViewerBox`, `roomRadiance`, `ceilingPanels`. After `lighting_brdf` |
| `lighting_surface.metal` | `SurfaceMaterial`/`SurfaceGeometry`, `shadeSurface` — the shared body both fragment entry points call. Needs `surfaces.metal` |
| `lighting_entry.metal` | `vertexMain`/`terrainVertexMain`/`vertexWater`/`vertexMainInstanced`; `fragmentMain`(+`Instanced`); foliage depth/lit variants |
| `post_common.metal` | `ssrViewPos` (unproject), `linearizeReverseZ`, `bilateralDepthWeight`. Shared by SSR, AO **and** composite — must precede all three |
| `post_ssr.metal` | `ssrRayMarch`, `ssrBlurH`/`ssrBlurV` |
| `post_ao.metal` | `aoCoordToGBuffer`, `gtaoCompute`, `aoBlurH`/`aoBlurV`, `aoTemporal` |
| `post_bloom.metal` | `bloomDownsample`, `bloomUpsample` |
| `post_composite.metal` | `applyGrade`, `tonemapACES`/`tonemapAgX`, `vertexComposite`/`fragmentComposite` |
| `post_lens.metal` | `dofCocRadius`, `dofGather`, `fragmentLensWarp` |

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
