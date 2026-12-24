# Metal parity audit (2026-12-22)

What it takes to bring the Metal backend level with Vulkan. Made on an Apple M3 (24 GB, macOS 26.6.2) at `5737cb7f`,
by running the Metal viewer, reading both backends, and converting every engine Vulkan shader to Metal. Feature by
feature status stays in [renderer-parity.md](renderer-parity.md); this page has what that ledger was missing, the
route decision (#390), and an order of work.

## Summary

- Metal builds and runs, but three things are broken today, one of them a crash. None needs the route decision.
- The gap is structural, not a list of tweaks: Vulkan overrides 47 `Renderer` functions that Metal does not, and
  since 2026-11-07 there are 113 commits to Vulkan's renderer and shaders against 1 to Metal's.
- **Route decided (ADR-0791): native Metal, its shaders written by hand.** The Vulkan GLSL is the reference for the look.
- The simulation is shared code and needs no port. What is missing on the Mac is how the crowd is *drawn*.

## Broken now

**Fixed the same day (step 0, ADR-0790);** kept as found.

| # | What happens | Cause | Fix |
| --- | --- | --- | --- |
| 1 | `river_town` aborts while loading: texture width 16,896, Apple's limit is 16,384 | The forest's crossed-card atlas is one row, 128 px a variant (`level_loader.cpp:2529`), so 129 variants or more overflow. `RT_IMPOSTOR_VIEWS=0` does not avoid it | Wrap the atlas into rows; have `uploadTexture` refuse an oversized texture with a log line instead of aborting. Needed on any route: it is a GPU limit |
| 2 | Night is a pure white screen on `prefab_street` (22:00) | The physical sky has been the default since ADR-0505 and Metal does not read it. The engine sets a real-units night exposure, but Metal does not scale emission by `emissionScale` (0.004) or measure the frame's brightness (`measuredSceneLuminance`). Cause read from code, not isolated by experiment | Until Metal has the physical sky, fall back to the classic one where the renderer lacks it. `RT_SKY=classic` renders night correctly and is the workaround today |
| 3 | Far pedestrians are not drawn at all | The ledger said citysim "draws its CPU band". That band is gone: `farPedGroup_` is created and cleared but nothing fills it. Near walkers do fall back to entities (`city_walkers.cpp:1170`). From code | Port `crowd.comp`, or restore a CPU band |

Also expected from the code, not checked by eye: `FLAG_SHADOW_ONLY` is ignored, so occluder-only cards draw visibly;
`FLAG_IMPOSTOR_VIEWS` and `FLAG_LOD_BAND` are ignored, so far trees draw wrong or twice; the sea's rings do not follow
the camera (#382).

## What ran

| Level | Result |
| --- | --- |
| `tests/prefab_street` | Runs. Day fine but plain; night white (item 2). GPU 14.1 ms at 2056 x 1302 |
| `tests/ci_town` | Runs. Not timed fairly (another viewer was running) |
| `labs/forest` | Runs. GPU about 36 ms, 7.4 M triangles; also overlapped other work, so treat as rough |
| `labs/river_town` | Crashes on load (item 1) |
| `island_8_nature` | Not reached: still on its first-time terrain bake after several minutes, stopped by hand |

14 ms for a small street, before any of the missing features, leaves almost nothing of a 60 fps frame. Rendering below
window size with an upscaler (MetalFX) belongs early in the plan, not at the end.

## Missing from the ledger

Vulkan-only work the ledger had no row for, or only touched in passing:

| Area | What | ADRs |
| --- | --- | --- |
| Exposure | Auto exposure from a luminance histogram; the eye at night | 0368, 0378, 0643 |
| Sky | Aerial-perspective volume; sky cube and spherical-harmonic ambient; soft overcast light; no shadow tint; the moon's look | 0370, 0371, 0642, 0650, 0653 |
| Clouds | Weather map places the clouds; cloud shadows on the ground | 0386, 0387 |
| Ray tracing | ~~Near-scene acceleration structures; reflections; hit shading; light probes round the camera (GI); room probes; the real room in the nearest panes~~ (2026-12-24) | 0376, 0627, 0640, 0649 |
| Glass and rooms | ~~Sun through glass (the glass map); room lights kept inside their room's box and ceiling~~ (2026-12-24) | 0365, 0657, 0658 |
| Rain | ~~Rain map, wet ground and materials, puddles, drops and sheets, rings and spray~~ (2026-12-24); storms and lightning not looked at on Metal | 0612 to 0619, 0633 to 0635 |
| Sea | Camera rings and sea map, wind and fetch, colour from the sky, seabed fill, wave height | 0620, 0621, 0630 to 0632 |
| Crowd | ~~Far walkers on routes; near walkers posed, then skinned, on the GPU~~ (2026-12-24) | 0495, 0528, 0691 |
| Shadows | ~~Per-cascade instance lists; far-form tree casters; casters out of view~~ (2026-12-24) | 0580 to 0584 |

## The route (#390)

**Decided 2026-12-22 (ADR-0791): the hand-port,** for the sake of running natively on each platform's GPU. The audit had
recommended generating the MSL; the comparison and the conversion test below are kept as the record.

| Route | Ray tracing | visionOS | The audit's verdict |
| --- | --- | --- | --- |
| **Native Metal, MSL generated from our GLSL** | Yes: the generated code uses Metal's own ray queries, and this M3 supports them | Yes, keeps the current XR path | **Recommended** |
| Vulkan backend on KosmicKrisp | No | No (macOS 26 on Apple silicon only) | Not the product; useful as a same-machine reference |
| Vulkan backend on MoltenVK | No, none listed up to 1.4.2 | Not assessed | Superseded here by KosmicKrisp |
| Hand-port each feature | Yes | Yes | The gap grows back; two shader trees again |

KosmicKrisp is newer than #390: a conformant Vulkan 1.4 driver over Metal 4. Trying it needs a CMake branch (Apple
always picks Metal), and `fillModeNonSolid` made optional: the backend demands it (`createLogicalDevice`) and the
driver's feature table does not list it, so device creation would fail.

### The conversion test

GLSL to SPIR-V (glslang) to MSL 3.0 (SPIRV-Cross) to compiled Metal (`xcrun metal`), over the engine's shaders with the
build's own variants:

- With `--msl-argument-buffers`: **54 of 54** compile. Without: 52 of 54; `mesh.frag` and its probe variant need more
  than Metal's 16 sampler slots. Argument buffers are therefore required, not a preference.
- `rt_reflect`, `gi_update` and `lamp_shadow` come out using Metal ray tracing.
- FSR 2's shaders were left out: MetalFX would replace them on the Mac. DLSS is NVIDIA only.

This proves the shaders compile, **not** that they draw correctly. Clip-space Y, instance indexing, buffer layouts and
the acceleration-structure binding all still need a device check. `shader-transpile-study.md` had reached the same
conclusion on an older, 500-line `mesh.frag`; it is 1,788 lines now and still converts.

### Where the work really is

The shaders (about 8,400 lines of GLSL against 4,150 of Metal, not all of it needing a port) and, more, the C++ around them. `vulkan_renderer.cpp` is 15,117 lines and `metal_renderer.mm` 5,233. The passes,
targets, resource binding and history buffers have to be written for Metal. Hand-written shaders
keep Metal's current bindings, so the lit pass moves over feature by feature.

## Order of work

Each step ends with same-pose shots against Vulkan (`shot`, prefab_street's saved cameras) and a ledger update.

0. **Stop the breakage (done 2026-12-22).** Items 1 to 3 above, plus honouring `FLAG_SHADOW_ONLY`.
1. **The Metal base (part done, run on a Mac 2026-12-23).** Done: material flags as a uint, the per-draw
   data (`DrawUniforms`, `rowData`), per-pass GPU timing (`RT_GPU_TIMES`). Still to do: memoryless targets
   and fewer full-screen loads and stores.
2. **The lit pass, a feature at a time (all written 2026-12-23 and compiled on a Mac; only a street and a cafe
   have been seen drawn).** Foliage, grass, LOD bands,
   leaf shadows, wind, signals, vehicle finishes, the ground's textures and relief, bark blending and
   the material features (rock), water (the sea, rivers and lakes, and the dark fill of the deep sea floor), far trees
   seen from many sides, glass, and since 2026-12-24 the sun coming through a tinted pane. One part of glass is left
   for later: the real room traced in the nearest panes (step 6).
3. **Sky and exposure (written 2026-12-23, drawn on GitHub's virtual Mac 2026-12-24, not yet on a real one).** Done: the physical sky, its
   cubemap and ambient light, the aerial volume, auto exposure, the moon's look, the horizon by direction. Metal now
   says it has the physical sky, so the classic day is drawn only if one of the sky's passes fails to build, or with
   `RT_SKY=classic`. The clouds, too: their history, the march, the kinds, where the weather map puts them, and their
   shadows on the ground. The march and the shadows are not ports: Metal loads Vulkan's own text.
4. **Depth prepass, motion, MetalFX (written 2026-12-24; all but MetalFX drawn on GitHub's virtual Mac, which has none;
   not yet seen on a real one).** Before the costly effects, given
   the frame time above. The near scene is drawn once for its depth alone, so each pixel is then lit only once; the same
   pass notes how far everything moved since the last frame, and gives the ambient occlusion (the soft darkening in
   corners) early enough to dim only the sky's light, not the sun's. MetalFX, Apple's own upscaler, stands in for both
   the anti-aliasing and FSR 2: it smooths the picture at full size, and at the three `upscale` presets it builds the
   window's picture from a smaller one. A Mac without it draws at full size with no smoothing. Still to measure: what
   all this does to the 14 ms.
5. **Compute.** ~~Clustered lights~~ (2026-12-24: 4,096, as on Vulkan), ~~GPU crowd~~ (2026-12-24), ~~occlusion culling~~ (2026-12-23), ~~rain map~~ (2026-12-24).
6. **Ray tracing (begun 2026-12-24).** ~~Metal's acceleration structures, lamp shadows, reflections, light and room
   probes, the real room in the nearest panes~~. (The reflection probes along the streets, 2026-12-24, need no rays.) Optional: M1 and M2 have no ray-tracing hardware, so rays are on
   from an M3 up.
7. **The rest.** ~~Rain, underwater~~ (2026-12-24), ~~game UI layer, `mem?`~~ (2026-12-24).

The game UI layer (map tool, in-game text, watch) is small and can go earlier if the Mac is used for play.

## Gates

- No macOS CI job ran on the last push: GitHub never assigned it a runner (run 50973633280).
- CI compiles the Metal shaders but never draws, so items 1 and 2 passed unseen. A Mac step that loads a level at noon and at
  night and fails on a crash or a flat frame would have caught both. Written 2026-12-23:
  `.github/workflows/metal-frames.yml` draws `prefab_street` at 12:00 and 22:00 and keeps the pictures with the run.
- #374 lists two lane and driving tests that fail only on macOS. Run afterwards on this Mac, five more
  fail, the same on unmodified code: `tolerance_literals_no_new_bare_tolerance_in_roads_or_driving`,
  `mesh_audit_vehicles_and_people`, `ci_town_pedestrians_walk_and_keep_apart` (4.6 walking, wants over 8), and the
  pinned state hashes of two `level_city_crowd` cases (every count matches). `lanes_tests`, `driving_tests` and the
  labs' level cases were not run.
