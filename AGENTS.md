# Raytracer Project — Agent Guidelines

## Project Overview

A portable C++ raytracer built from scratch using only standard libraries.
Compiled with clang++ targeting C++17. **No *new* third-party dependencies**
without an ADR; the accepted set (Jolt, Dear ImGui + ImGuizmo, Lua — the
scripting VM, ADR-0023 — miniaudio — the audio backend, ADR-0069 — Tracy —
the opt-in profiler, ADR-0068 — tinygltf and the `stb` headers it bundles,
and nlohmann/json) is preferred over hand-rolling equivalents (ADR-0016).

**Dependencies are pulled, never merged (owner decision, ADR-0074).** A
third-party library arrives as a **git submodule under `third_party/`, pinned
to a release tag** — its source is never copied into this repo's history.
This applies regardless of size, single-header libraries included. tinygltf,
nlohmann/json, and the bundled stb headers predate the rule and are
grandfathered as in-tree files until someone migrates them; do not add new
vendored files alongside them.

Significant architectural decisions — with their alternatives, trade-offs, and
revisit triggers — are recorded in `docs/decisions.md`. Add an ADR there when a
decision is hard to reverse or spans multiple modules.

## Architecture

```
src/
  rt_math.h / rt_math.cpp   — Vec3, Mat4, Quat, Ray, all linear algebra (Real scalar)
  handle.h                   — Handle<Tag>: type-safe recyclable IDs
  slot_map.h                 — SlotMap<T>: recycling storage, stale-handle detection
  log.h / log.cpp            — leveled logging (LOG_INFO / LOG_WARN / LOG_ERROR)
  check.h                    — ASSERT (debug-only) / CHECK (always-on) macros
  image.h / image.cpp        — Image buffer and PPM output
  camera.h / camera.cpp      — Camera model and ray generation
  geometry.h / geometry.cpp  — Shapes (Sphere, Triangle), hit records
  material.h / material.cpp  — Materials and BRDFs
  scene.h / scene.cpp        — Scene graph, object list
  triangle_bvh.h / .cpp      — median-split triangle BVH; aabb.h / .cpp — its box
  main.cpp                   — Entry point, render loop
```

The interactive viewer adds a renderer and engine layer on top of the shared
math/core modules:

```
src/
  renderer/
    renderer.h               — RHI: backend-agnostic rendering interface
    event.h                   — Backend-neutral window/input events (incl. gamepad)
    gamepad.h                 — Backend-neutral gamepad types (buttons/axes/state)
    gamepad_gc.h / .mm        — GCController backend (macOS); no-op elsewhere (ADR-0013)
    window.h / window.cpp     — Windowing + input (GLFW), the platform boundary
    settings.h / settings.cpp — Persisted viewer settings
    metal/metal_renderer.mm   — Metal backend implementation (macOS)
    vulkan/vulkan_renderer.cpp — Vulkan backend (Linux/Windows, in progress; ADR-0057)
  profile.h                   — RT_PROFILE_* zone macros (Tracy when RT_ENABLE_PROFILER; else no-ops)
  engine/
    clock.h / clock.cpp       — Fixed-timestep simulation clock
    world.h / world.cpp       — Entity / Transform world model (sparse-set ECS)
    components.h / .cpp       — ECS components (Transform, Renderable, Velocity, etc.)
    application.h / .cpp      — Application spine + system scheduler
    system.h                  — System base class + FrameContext
    event_bus.h / .cpp        — Typed pub/sub (ctx.events, ADR-0066)
    debug_draw.h / .cpp       — Immediate-mode debug lines (ctx.debug, ADR-0067)
    anim/
      skeleton.h / .cpp       — anim::Skeleton/Pose joint hierarchy (ADR-0072;
                                NOT the procgen L-system Skeleton)
      mannequin.h / .cpp      — procedural 17-joint posable biped (ADR-0072)
      skinned_mesh.h / .cpp   — SkinnedMesh + CPU linear-blend skinMesh (ADR-0073)
      skin_import.h / .cpp    — glTF skin -> Skeleton/SkinnedMesh (ADR-0073)
    audio/
      audio_engine.h / .cpp   — miniaudio wrapper (pimpl, ma_*-free header, ADR-0069)
    input/
      input_map.h / .cpp      — Named-action input mapping layer
      player_input.h / .cpp   — Per-player input routing + device assignment
    camera/
      camera_controller.h     — CameraController seam (orbit/fly)
      orbit_camera_controller.h / .cpp
      fly_camera_controller.h / .cpp
    physics/
      physics_world.h / .cpp  — Jolt wrapper (pimpl, Jolt-free header)
    systems/
      camera_system.h / .cpp  — Camera input bindings + controller switching
      dev_control_system.h / .cpp — Pause/quit/time-scale/exposure
      motion_system.h / .cpp  — Kinematic mover (Velocity-driven)
      physics_system.h / .cpp — Jolt-driven rigid body simulation
      render_system.h / .cpp  — ECS → RenderView bridge
      debug_draw_system.h / .cpp — ctx.debug lines → ribbon mesh → overlay draw
      audio_system.h / .cpp   — AudioSource/AudioListener/PlaySound → AudioEngine
      debug_overlay_system.h / .cpp — ImGui overlays (inert without RT_ENABLE_IMGUI)
  viewer_main.cpp             — Interactive viewer entry point
```

Each module is one header + one implementation file. Keep includes minimal —
a module should only include what it directly uses.

**Per-area guides.** Subsystems with non-obvious internals carry their own
`AGENTS.md` — read it before working in that directory rather than re-reading the
source. Current guides: `src/renderer/AGENTS.md` (the RHI/window seams and how
backends plug in), `src/renderer/metal/AGENTS.md` (Metal backend internals — the
parity reference), `src/renderer/vulkan/AGENTS.md` (Vulkan backend spec), and
`src/renderer/webgpu/AGENTS.md` (WebGPU/WASM backend — the browser build). How the
three backends relate, the shader story, and the frame/render-graph are in
`docs/rendering.md`; the web build is spelled out in `docs/web-build.md`.

## Platform Abstraction (Engine Rule)

The engine defines coherent, backend-neutral interfaces; OS-, windowing-, and
graphics-backend specifics are implemented *behind* those interfaces — one
implementation per platform, selected at build time. This rule is load-bearing:
it is what lets new platforms be added by writing an implementation rather than
by threading conditionals through shared code.

- Engine and application code MUST NOT reference a windowing library, OS, or
  graphics-backend symbol directly. No `GLFW_*`, no `NSWindow`/`HWND`, no
  Metal/Vulkan types outside the file that implements that seam.
- The seams are `Renderer` (rendering backend) and `Window` (windowing + input).
  They expose only backend-neutral types.
- Anything crossing a seam must be backend-neutral: events use our own
  `Event` / `KeyCode` / `MouseButton` (never GLFW codes); native window handles
  cross as opaque `void*`; etc.
- Platform-specific code is confined to its own file or a single `#ifdef` branch
  inside the seam's implementation — e.g. `metal/metal_renderer.mm`, or the
  native-handle branch in `window.cpp`. Adding a backend means adding an
  implementation of the seam, not editing call sites.

## Procgen Authoring (Engine Rule)

Everything the engine can generate — meshes, materials, terrain, props,
buildings, whole scenes — MUST eventually be authorable from Lua over a bound
C++ vocabulary (ADR-0042). The script holds the *recipe* and the tunable
parameters; C++ holds the hot *substrate*. This rule is load-bearing: it is what
lets entire procedural scenes be built, tuned, and hot-reloaded as data without
recompiling, and lets one generative vocabulary serve every procgen project.

- **The boundary.** C++ owns the performance-critical, stable substrate — mesh
  ops, grammar/L-system interpreters, solvers (road/parcel, etc.), noise,
  instancing/BLAS/TLAS. Lua owns the recipes: *what* a thing looks like,
  placement/zoning rules, and every tunable number. A solver is an algorithm, not
  a recipe; a "what a street lamp looks like" is a recipe, not C++.
- **Single source of truth.** A Lua binding MUST wrap the *same* C++ builder the
  engine uses, never a fork of its geometry. Exposing a part parametrises the
  existing builder; it does not duplicate it.
- **One pipeline, one divergence.** Generated data flows through the *same*
  engine pipeline regardless of output. The only legitimate divergence between
  the offline path tracer and the realtime renderer is the renderer itself —
  both consume the same meshes, materials, and instances.
- **Composability.** Recipes return a common model value (parts + instances +
  colliders + attach points) that nests, so the same call is valid for an
  individual part, a collection, or a whole scene — or anything in between.
- **Winding goes through the substrate.** The engine winds front faces
  *clockwise* (the Metal viewer culls back faces by this; the path tracer is
  two-sided and silently tolerates the wrong order, so bad winding only shows up
  in the viewer). Builders MUST emit faces through the winding-aware helpers
  (`MeshBuilder::emitTri/emitQuad/gridIndices`) rather than hand-rolling index
  order, so a generator can't ship inside-out geometry. A generated entity that
  must survive the editor's Play save/reload spawns a document entity
  (`spawnDocumentEntity`) carrying its recipe; the render/instance entities are
  runtime companions regenerated from it.

### Model file names (convention; read and written by `engine/procgen/model_file.h`, #191 step 6)

A model made outside the engine (a glTF file from Blender) says what its pieces are by their NAMES. These are this
engine's own conventions (Glenn, 2026-11-19: "let's come up with our own conventions and use those"), not another
engine's. Names are lower case with underscores. A model made by a recipe is written out the same way
(`rt_model_sheet RECIPE.lua --glb model.glb`), so it opens in Blender as the tree it is and reads back as the model
it was.

- **A node:** every object that is not one of the kinds below. Its name is the node's name, and the file's parenting
  is the model's tree. Its mesh is the node's parts, one material slot each.
  - A scale on the object is put into its mesh when the file is read: a node has a position and a turn, no scale.
  - A custom property `motion` says how the node may move: `{ kind = "turn" | "slide", axis = {x, y, z}, min, max }`,
    degrees for a turn and metres for a slide; no `min` and `max` is a turn with no end.
- **The root: one top object named `root`.** It is the model's own space. A file with no such object has its top
  objects hang on a root of the model's own. Its custom property `levels` lists the distance each level of detail is
  drawn from.
- **A collision shape: `col_<kind>_<name>`.** The object is not drawn; it becomes one of the model's collision
  shapes, named `<name>`, on the node it is under. `<kind>` says which simple solid it is, so a box stays a box and
  is not treated as a mesh:
  - `col_box_cabin`: the object's own box (its size and turn);
  - `col_sphere_`, `col_capsule_`: the sphere or capsule that fits it (a capsule's length along the object's own y);
  - `col_hull_`: the convex hull of its points;
  - `col_mesh_`: its triangles as they are (static things only).
- **A level of detail: `<name>_lod<N>`.** `body_lod1` is the next simpler mesh of the node `body`, `body_lod2` the
  one after. The node's own mesh is level 0. The object is not a node.
- **A marker: an empty** (an object with no mesh) **with nothing under it.** Its name is the marker's name and its
  position and turn are the marker's. Custom properties: `role` (seat, lamp, hook; without one the role is `point`)
  and `size` in metres, or a box `[w, h, d]`.
  - **A room: a marker of role `room` with a box.** The box stands on the marker's point, centred across its x and z,
    rising h. A placed copy's room is a room to the light systems like a building's: probes while the camera is in it,
    its lamps kept to it (model_rooms.h, ADR-0652).
  - An empty that has children, or a `motion`, or the custom property `node = true`, is a node: a joint that carries
    no mesh of its own.
- **A copy of a used piece: an object with the custom property `use`** (a number). Every object with the same number
  is a copy of one piece, placed where the object is; the first of them holds the piece (its mesh and everything
  under it), and the others share its meshes. Four wheels are four objects with `use = 1`.
- **A material's custom properties:** `tile` (metres a repeat of its maps), `surface`, `alpha_foliage`, `indoor` (a
  room's own surface: it reads its room's light, ADR-0652), and `emission` when it is brighter than a glTF material
  can say.

The same names mean the same things in a model built by a Lua recipe.

## Playable Scenes (Engine Rule)

This is a game engine: a level is a world you move through, not a diorama you fly
over. Every scene you build is playable by construction.

> **These two bullets are gates, not advice.** `tests/test_levels_playable.cpp`
> (ctest target `level_tests`) loads the levels through the real `LevelLoader` and
> fails on a violation: `assets/levels/tests/` on every push, the scenes in
> `assets/levels/` nightly; `assets/levels/labs/` is benches, never walked (ADR-0671).
> A new test level goes in `tests/` and loads in seconds; a feature to test goes in
> ci_town, not a new big level. Break one and the build goes red — which
> is the only reason to believe a rule survives. See
> `docs/knowledge-retention-plan.md` for why this file grew teeth.

- **Collidable by default.** Anything an actor can stand on, walk into, or drive on
  gets a collider in the *same* recipe that makes its geometry — never bolted on
  later. Terrain and road surfaces take an exact triangle collider
  (`m:collide(mesh, {friction=…})`, or `m:add_solid(mesh)` to render and collide the
  same triangles in one call); props/instances take a primitive
  (`collide={shape=…}`). A bare centerline or floating decal has nothing to collide
  with: collision becomes real only when the *body* (real width/thickness) is built,
  so build the body and its collider together.
  *Gate:* `every_shipped_level_has_a_collider`.
- **Always a player start.** Every playable level has a player. The loader spawns a
  default one (drop-in from above onto the collidable ground) when a level has no
  `"player"` block, but an authored scene SHOULD place the spawn deliberately — on
  the surface, over buildable ground, near the content — not leave it to the default.
  *Gates:* `every_shipped_level_has_exactly_one_player`,
  `every_shipped_level_has_collidable_ground_under_the_spawn` — the second one
  catches a spawn buried inside geometry, not just one over a hole.
- **Recoverable.** Pressing **R** respawns the player at its spawn (`PlayerSystem`).
  Treat that as a safety net, not a substitute for a sane spawn and solid ground.
- **Verify from inside the world.** A scene that only looks right from an overhead
  fly camera is unverified. Confirm the ground is solid and the geometry is walkable
  from a player-height/first-person view before calling a level done — flying over it
  hides that the actor is falling through everything.
- **The Qt editor (`./build/editor_app`) is how scenes are actually looked at.**
  Glenn opens every scene there. `./build/viewer` — both `--play` and `--edit` — is a
  *different host*: different level-loading path, different UI, and it can render a
  scene the editor does not. A frame captured through the viewer therefore proves
  nothing about what the author will see. If a change is meant to be looked at,
  **`editor_app` is the acceptance gate**; verify there, or say plainly that you
  did not. `RT_FRAME_DUMP` works headlessly against the viewer only, so when a
  claim rests on a viewer capture, name that limitation rather than presenting it
  as "verified".
- **Rebuild `editor_app`, not just the fast targets.** `cmake --build build
  --target engine_core viewer run_tests` is the quick loop, and it does *not*
  rebuild `editor_app` — leaving a stale editor binary that silently lacks any new
  Lua binding. The symptom is a scene that loads with most of its entities missing
  and `[ERROR] script entity '…': attempt to call a nil value (field 'x')` in the
  log; the cause is a build, not the recipe. Plain `cmake --build build` covers
  every target. Read the editor's log before debugging a "missing geometry" report.

## Kinds Are Data (Engine Rule)

Glenn (2026-10-31, reviewing #117): "How do we make it more resilient and robust as the engine changes so we don't
have to keep kludging in patches to add yet more one place type to assign or a new road type to consider when it
could be data that is ingested and interpreted by the engine." Before writing code, decide what is DATA and what is
the ENGINE. The engine is general mechanisms; data says what exists. Tomorrow will bring a new kind of place, vehicle,
road, role, activity or building, and adding it must be a data edit, not a new branch in C++. The work to bring the
existing code under this rule is #172.

- **Ask the question.** For every change: "if a new kind of this arrives tomorrow (a train carriage, a boat, a new
  venue, a wider ramp), which files change?" The answer should be one data file. If it is a C++ function with a
  new `case`, `||` or `if (kind == ...)`, the design is wrong; fix the design, not the list.
- **C++ never names a specific kind.** No branching on a kind's name, id or enum value in logic (`isBus(i) ||
  isTaxi(i)`, `p.campus == 1 ? "teaching"`, `role == kRoleStudent`). Kinds carry **properties and tags** in their data
  (`crew = "transit"`, `tags = { "job", "teaching" }`, `staff = { places = ... }`), and the engine asks about the
  property ("does this agent work a vehicle?", "which places are tagged job?"). A fixed set of built-in kinds that C++
  must know is a smell to remove, not a constant to name.
- **General algorithms over special cases.** Write the mechanism once over declared inputs: a matcher that pairs
  demand (what a role or activity needs, declared in data) with supply (places with tags and capacity), a builder
  that builds any road class from its row, a spawner that seats any vehicle from its config. Staff hiring in
  roles.lua (`staff.places`, `per_place`) is the model; a 900-line function of hand-written cases is the anti-model.
- **Where each number lives.**
  - It describes a THING (this car's suspension, this ramp's width, this light's green time): that thing's data.
  - It can be DERIVED from data that already exists (a car's spawn drop from its suspension travel): derive it; never
    a second copy.
  - It is a LAW of the engine (the physics step, gravity): ONE named constant in one header, used everywhere.
  - A bare literal in the middle of logic is none of these and is a bug in waiting.
- **Where data lives.**
  - Tunable tables and recipes: Lua under `assets/scripts/` (roles.lua, activities.lua, vehicles.lua, rules/lab.lua),
    read at load by a small reader in the owning module.
  - Authored, per-level or generated data: JSON (levels, road graphs) or a bake.
  - A C++ copy exists only as the fallback when the file is absent, and a test keeps it EQUAL to the file
    (`roles_lua_is_the_built_in_role_catalog`). Prefer no copy at all.
- **Behaviour is composed, not hard-coded.** C++ exposes verbs (actions, events, queries) as an API; data composes
  them into behaviour, as the goal tables do (ADR-0064: states and transitions in Lua, executed by C++). Per-tick Lua
  is for the few (a possessed agent, a scripted scene), not the 100k crowd; the crowd runs C++ over tables the
  scripts declared at load. Where gameplay code lives in general is #124, and the rule for it is Game Logic In
  Scripts, below.
- **Hot loops may compile data.** Turning Lua tables into flat C++ structs at load for speed is fine; the source of
  truth is still the data, and nothing in the hot loop names a kind.
- **Reviews check it.** A review flags any new kind-specific branch, magic number or C++-only table, and the change
  either moves it to data or says in its ADR why it cannot.

## Game Logic In Scripts (Engine Rule)

Glenn (2026-11-17): "we should be more data driven where possible and maybe even script driven so that we don't bake a
ton of game logic into the C++ engine. This way we could use lua to tune and script aspects of the game faster. It
maybe less performant, but hopefully the harder parts are in C++ and are performant to make up for it."

The C++ engine provides MECHANISMS (fast, general, hard to get right). Lua decides what the game DOES with them, so it
can be tuned and scripted without a rebuild.

- **C++:**
  - hot loops over thousands of things;
  - physics, rendering, routing, perception sweeps;
  - generation algorithms;
  - the brain's machine and the rule evaluator;
  - file and asset formats.
- **Lua:**
  - what exists, and its numbers (Kinds Are Data);
  - rules and decisions (what a driver does about something in its way, when a person drives or walks);
  - behaviour as states and transitions;
  - scenarios, missions, level scripting, recipes.
- **The test.** Would someone tuning or designing the game want to change this without recompiling? Then it is Lua.
  Does it run every tick for thousands of things? Then C++ runs tables that Lua declared at load. Per-tick Lua is for
  the few: a possessed agent, a scripted scene, a mission.
- **The agent brain is the exception that proves the line.** Brain STATES and what they DO may be defined in Lua,
  composed from a brain API of verbs: go to, walk, drive, take or leave a car, wait for an event, start a timer, use a
  spot, look for a place of a kind, and so on.
  - The Lua runs only when something happens to that person: entering or leaving a state, an event, a timer ending.
    It never runs every tick.
  - The per-tick work, the skills and the clock, stays C++. People change state every few minutes, so a 100k crowd
    calls Lua a few hundred times a second.
  - DIRECTORS use the same verbs. The player possessing someone, Laya deciding for a character and a mission script
    are one API, not separate paths (One Model Per Concept).
  - Not built yet: #305. Today a state's actions are C++ functions
    registered under its name (brain_states.cpp).
- **New C++ exposes verbs and queries** that scripts compose, not finished behaviour.
- **Measure before moving logic back into C++.** If Lua shows in a profile, first compile its tables into flat C++
  data at load (Kinds Are Data allows it).
- **Hot reload where the system allows it,** as building uses do (ADR-0259).
- **Reviews check it.** A review flags game logic written in C++ that the test puts in Lua, and the change either
  moves it or says in its ADR why it cannot.

## One Model Per Concept (Engine Rule)

Glenn (2026-11-17): "The idea is to build a source of truth for every concept. There should only ever be an agent
brain, a mesh builder, a physics model, one ECS, etc. Unless there's a good reason to have a different way of doing
something, most systems should have one model especially when it comes to defining procedural generation and the
city's systems. ... This way we don't have strange disagreements, double allocations of memory, and other weird
issues."

Every concept the engine has (roads, people's decisions, meshes, bodies in the world, entities, vehicles, places,
buildings, signals, weather, ...) has ONE model: one place its facts are stated or derived, one set of types, one
allocation of its state. Everything else asks that model.

- **The ones we have.**
  - ONE agent brain: `src/apps/citysim/brain/`. Every person decides through it.
  - ONE mesh builder: the mesh library, ADR-0173 (`MeshBuilder`).
  - ONE physics model: Jolt, behind `PhysicsWorld`. Ropes, cars, ragdolls and boxes are all Jolt bodies.
  - ONE ECS: `engine::World`. A thing in the world is one entity, and changing what it is means adding or removing
    components, never a second object beside it. The ghost car was the anti-model.
  - ONE road model: `src/engine/procgen/city/roads/` (below).
  - ONE renderer.
  - ONE set of math helpers (`rt_math.h`, `hash.h`, `polygon.h`, `polyline.h`; see Engineering Ethos).
  - ONE data source per table: Lua or JSON, with no C++ copy (see Kinds Are Data).
  When you find a second one, it goes on the duplicate-systems list as a bug. Do not build on either half.
- **What counts as a second model.**
  - A type that holds the same facts as another.
  - A private table or derivation of facts the model owns, "for now" or "for speed".
  - A copy that computes something of its own.
  - A second allocation of the same state, kept in step by hand.
  - A parallel path that does the same job a worse way.
  - Test fixtures that build their own version of a concept.
- **What is not a second model.**
  - Several implementations behind ONE interface where the platform demands it. The renderer is one, with Metal,
    Vulkan and WebGPU backends and their shaders.
  - A value copied FROM the model onto the model's own element for speed, holding nothing of its own, never
    computing, and never forming a structure of its own (no second graph, list or index of the same things).
  - A deliberate exception with a good reason, written down in an ADR before it is built.
- **A fact the model lacks is added to the model first,** as the first piece of the task, before anything reads it.
- **Reports and reviews check it.** Every helper's report says which concepts its change touched, and confirms it
  made no second model of any of them. A review checks the diff for it before commit. A change that breaks this rule
  is not committed.

### The road model (the worked example)

Seven descriptions of the same roads (the plan, the road file, the built lanes, the routing twin, the lot twin, the
lane match, the lane graph) were consolidated into ONE road model over 2026-11-13..16 (ADR-0417..0438, docs/road-model-
design.md), at a cost of about 2.4 billion tokens. Two days later a helper began a new one, crosswalks worked out
inside the driving library and the sim, without noticing. Glenn (2026-11-17): "We just consolidated all roads to one
model. Making another new one is unacceptable."

- **Road facts live in `src/engine/procgen/city/roads/` and nowhere else.** A road fact is anything about where the
  roads are or what is on them: junctions, arms, streets, lanes, kerbs, pavements, crosswalks, stop lines, parking,
  controls, signs, ramps, heights, which lane crosses what. Everything else ASKS the model through its query
  functions (`armAt`, `streetOf`, `controlAt`, `drivenLine`, ...); it never works a road fact out for itself from
  geometry, positions, angles or distances.
- **A fact the model lacks is added to the model first.** Check `RoadModel::notStated`: if what you need is listed
  there, stating it (from the road file, or derived ONCE in one function inside the model) is the first piece of
  your task, before any reader uses it. Never a private derivation "for now".
- **No second graph of the roads.** A copy of a model fact for speed is a value attached to the model's own element
  (by its id), never a structure with its own nodes, links or topology. (The street map, the last such second graph,
  was deleted with #306: people route on the model itself.)
- **No new road structure outside the model.** No table mapping one road id to another, no "which crosswalk/arm/kerb
  is this" test, no merging streets by position, in apps, tests or tools. Test fixtures build roads through the
  model too.
- **Every helper's report lists any road fact its change computes outside `roads/`** (expected: none), and every
  reader of any road fact it added. A review checks the diff for it before commit; a change that breaks this rule is
  not committed.

## Engineering Ethos (Engine Rule)

Every system here is a real, load-bearing implementation meant to be an *underlying
system that drives an entirely procedurally generated world* — not a throwaway, not a
demo, not a screenshot prop. Build it to be used by everything that comes after.

- **No smoke and mirrors.** Build the real thing or don't claim it's built. No fakes
  that only look right from one camera, no painted-on overlays standing in for a real
  representation, no hardcoded result dressed up as a generator. If a thing is meant to
  be a spline, it is a real spline — a genuine typed object that round-trips Lua → C++ →
  Lua and is the actual source the mesh derives from — not a polyline pretending, and
  not a polygon decal pretending to be the curve's controls. Real, end to end.
- **Use the technology you already have.** If the capability exists in the codebase,
  USE it — extend it, wire it in, expose it. Do NOT reinvent a worse parallel version
  alongside it (a second mesher, a hand-rolled handle overlay next to the real
  edit/handle system, a forked curve type). Reinventing-but-worse is how a codebase
  rots into competing half-systems. Before writing a new system, search for the one
  that already does it; the bar to add a *parallel* implementation is an explicit,
  justified decision (an ADR), not convenience. What's the point of having the tech if
  we route around it with something flimsier?
- **Build on what exists; one system per job.** Glenn's standing preference
  (2026-10-26): extend a system the engine already has rather than build a new
  one, unless the existing one really cannot do the job, and then say why in an
  ADR. Two systems doing one job is a bug to fix, not a style choice. Examples:
  the grapple rope was written as our own Verlet solver (`ropeStep`, `RopeLine`)
  while Jolt, which already runs every other body, has distance constraints and
  soft bodies, so the rope belongs on Jolt (#118); and several separate 3D
  meshing tools once grew up side by side when there should have been one (the
  mesh library, ADR-0173, is the one). When you find a duplicate, add it to the
  duplicate-systems sweep (#117) instead of building on either half. The rule
  this serves is One Model Per Concept, above.
- **The math is shared; look before you write a helper** (#184, ADR-0316..0321).
  A dozen kinds of small helper had each been written five to twenty-five times.
  Before writing one, look in:
  - `src/rt_math.h`: `PI`, `TAU`, `DEG_TO_RAD`, `RAD_TO_DEG`, `smoothstep`,
    `smoothstep01`, `wrapDegrees`, `wrapRadians`, `bilinearGrid`, `rayTriangle`,
    and the Vec3/Quat basics;
  - `src/hash.h`: `lowbias32`, `hashPair`, `hashCell`, `unit24`. Stateless hashes
    only; the seeded stream is `proc_rng.h`;
  - `src/engine/procgen/city/polygon.h`: `Vec2`, `signedArea`, `area`, `centroid`,
    `bounds`, `pointInPolygon`;
  - `src/engine/procgen/city/polyline.h`: segment distance and closest point,
    `lineCross` and `segmentsCross`, `nearestOnPolyline` and `distToPolyline`,
    `stations`, `distToLine`, `douglasPeucker` and `simplifyRun`.

  A missing variant (a threshold, an end rule) becomes a parameter of the shared
  function, never a private copy. A shared function that changes output is a tag
  bump.
- **One source of truth, wired through.** A generated thing flows through the *same*
  pipeline and the *same* types the engine already uses (procgen recipe → real
  component/asset → real renderer/edit systems). The Lua binding wraps the *same* C++
  builder/type the engine uses, never a fork (see Procgen Authoring). Data that should
  be inspectable/editable is promoted to the real entity that the editor/handle/edit
  tools already operate on — not baked into a dead mesh with the editable structure
  thrown away.
- **Prototype, then build it right.** A prototype exists to prove an idea. Once
  proven, take the time to make it proper — parametric, single-source-of-truth,
  tested, documented (an ADR when it is a real decision) — before moving on. Do
  not leave prototype-quality code in place as if it were finished.
- **Design for extension and reuse.** Prefer interfaces and vocabularies that
  other parts of the engine (and future procgen projects) can build on, over a
  one-off that solves only today's case.
- **Fix the cause, not the symptom.** When something breaks, find *why* before
  changing anything. A fix that makes the symptom disappear without explaining
  the mechanism is a patch, and patches stack into systems nobody can reason
  about. If the cause is architectural, fix the architecture — even when a local
  workaround is available and cheaper. Do the hard thing; the easy thing is how
  you end up with N special cases and no model of the system.
- **Never stack a fix on a fix.** If you are adding a second patch because the
  first one didn't fully work, the first one was wrong. Revert it and fix the
  actual cause rather than layering compensations on top of a bad diagnosis.
  Two fixes for one bug is a signal to stop and re-diagnose, not to add a third.
- **A bug is evidence about the design.** Ask what *let* it exist. If the answer
  is "nothing prevented it", the fix is not complete until something does — a
  type that makes the bad state unrepresentable, an invariant, or a test gate.
  Fixing the instance without closing the class means you will meet it again.
- **Build systematically, in reviewable steps.** Land one coherent change at a
  time, each verified on its own, rather than a pile of half-finished edits that
  can only be judged as a lump. If a step turns out to be wrong, it should be
  revertable without unpicking three others that grew on top of it.

## Working & Communicating (Agent Rule)

How to report progress and make changes so a human who was NOT watching can
follow along and review.

- **Confirm the ask before you build it — don't inflate scope.** When a request
  could be read more than one way, or you're about to build MORE than its
  literal words (extra machinery, persistence, options, a whole system where a
  small thing was asked for), stop and check first: restate in plain terms what
  you think Glenn wants and ask, rather than running off and building your
  interpretation. The failure this exists to prevent: asked for "a way to open
  scenes from the editor", the agent built a most-recently-used list that saves
  to disk on top — Glenn only wanted to open scenes. A one-line question up
  front is far cheaper than building the wrong thing and unwinding it. (Small,
  unambiguous, easily-reversible edits don't need a check; new features, new
  files, or any behavior Glenn didn't name do.)
- **Write in plain language. Explain, don't gesture.** The person reading did
  not see your reasoning or your tool output. Do not use shorthand you invented
  mid-task ("the disc", "the gate", "clipping in") as if it were shared
  vocabulary. Spell terms out the first time. Lead with what a result *means*,
  then the detail. Bad: "the worst gore has 4 zebra verts, a corner clipping
  into the disc, not a band." Good: "no crosswalk stripes end up on the freeway
  — at the busiest ramp merge only 4 stray stripe-points fall near it, which is
  a nearby street crosswalk's corner, not a real crosswalk (a real one is
  dozens of points)."
- **Define domain jargon on first use.** This project has a lot of it. A short
  glossary of terms that keep showing up — say what each means the first time
  per conversation, don't assume it's obvious:
  - **gore** — the paved wedge where an on-ramp splits from / merges into the
    freeway (the "V" between ramp and mainline).
  - **zebra** — the striped pedestrian crosswalk marking.
  - **vert / verts** — vertices; the corner points of a 3D mesh.
  - **gate / test gate** — an automated test that must pass; "adding a gate"
    means adding a test so a bug can't silently come back.
  - **weld / spine / ribbon** — the road mesher's terms: a *spine* is a road
    centreline, a *ribbon* is the flat road surface swept along it, *welding*
    is joining road pieces into one continuous mesh.
  - **conform / flatten** — reshaping the terrain to sit flat under a road.
  - **soak** — running the simulation for a long time to catch rare bugs.
  - When a new term like these is load-bearing in an explanation, gloss it in a
    few words rather than assuming the reader knows it.
- **Documents too: plans, ADRs, issues and docs pages are written for Glenn,
  not for specialists.** (Glenn, 2026-11-11, on the driving plan: "I don't know
  what the Krauss safe speed is ... The jargon makes it impossible to understand
  intuitively what is being said.") A plan that borrows from a field (traffic
  engineering, rendering, physics) will be full of that field's names. Rules:
  - **Say what a thing does before what it's called.** "A speed limit on each
    car: never so fast that it couldn't stop if the car ahead braked as hard as
    it can" — then, if the name matters for looking it up, "(the Krauss safe
    speed)". Never the name alone.
  - **Every acronym and borrowed name is explained where it first appears** in
    that document (IDM, MOBIL, HCM, SUMO...). A document read on its own must
    make sense without the sources.
  - **A long document opens with a short glossary** of the terms it keeps
    using, in plain words.
  - **Prefer the everyday word** over the field's: "the gap between cars", not
    "headway"; "how fast a queue empties at a green", not "saturation flow".
    Keep the field's term only where we'll need it to read the sources, and
    then gloss it.
  - **The test:** could Glenn explain each sentence back without looking
    anything up? If not, rewrite it.
- **Edit source files with the Edit / Write tools, never with shell or Python
  string-replacement.** The editor tools show a reviewable diff, fail safely
  when the target text is missing or ambiguous, and let the harness track file
  state. A `python3 -c "open(f).read().replace(...)"` or `sed -i` edit does none
  of that — it is invisible in review and silently corrupts on a bad match
  (it has caused real bugs here: a literal `\n` written into code, edits that
  no-op on an anchor that changed). Shell is for building, running, grepping,
  and git — not for mutating tracked source.
- **Hand over a viewable example and say exactly what to look at.** A test-pass
  count and a paragraph of measurements are NOT a demonstration — the person
  cannot see a number go from 18 to 0. When a fix or feature is done, produce a
  concrete thing they can open and point them straight at it: the exact command
  to run (`./build/viewer assets/levels/<scene>.json --edit`), *where* to go
  once it loads (which junction / ramp / building — give a landmark or a
  spawn/camera that frames it), and *what they should see* now versus what was
  wrong before. If the change is visual, build or reuse a scene that isolates it
  (a small focused lab level beats "go find it in metropolis"), and when useful
  dump a frame with `RT_FRAME_DUMP` so there's an image in the report. The test
  proves it *stays* fixed; the example is how the human confirms it *is* fixed.
  Never end a visual change with only "verified, suite green" — end it with
  "open X, look at Y, you'll see Z."

## Credits (Agent Rule)

Anything made by someone else that enters the repo, the build or a calibration gets a line in
[CREDITS.md](CREDITS.md) in the same commit, with what it is, what it's for, its author or source,
and its licence. That includes libraries, fonts, data files, CC0 assets, and recordings, photos or
datasets used only to measure against. CC0 is no exception: it doesn't require attribution, but we
record it anyway.

## Bakes (Agent Rule)

A level's city is baked once into `cache/levels/` and reused while its key matches. The key does NOT
see code changes — only tags, the lot format, the level's blocks and a few listed files — so a stale
bake looks exactly like a current one. Full guide: [docs/bakes.md](docs/bakes.md).

- **Changed what the lot / city pass outputs** (sculpting, recipes, lot selection, grading, anything in
  a `LotBuilding` or a part mesh)? Bump `kLotsBuildTag` AND `kCityLotsBuildTag`, noting why in the tag's
  comment. Road output: `kLanesBuildTag`.
- **Changed the lot record's fields?** Bump `kLotsFormatVersion` / `kLotsVersion` and add the field to
  `tests/test_lot_cache.cpp`.
- **The lots stage reads a new file?** Add it to the producer's `identity()`, or edits to it never rebake.
- **No bump** for interiors, furniture placement, the citysim or rendering: they are computed at load.
- **Iterate on looks with `RT_NOCACHE=1`**; bump the tag once, when the change is settled — every bump
  rebakes every level in the suite.
- **Before the level suite after a bump**, pre-bake island_8 and island_8_nature with `rt_bake` (inside
  the test they run out of memory).
- **"My change doesn't show"**: check with `RT_NOCACHE=1`, then `rt_bake <level> --force`, then find the
  missing bump. The recovery ladder is in docs/bakes.md ("When it all goes butts up").

## Branches and Worktrees (Agent Rule)

**Glenn, 2026-09-20: "If we close a branch, even if we haven't deleted it yet, it should
be done. We shouldn't be going back to old branches and continuing work in them. It's
confusing."** He reads the branch name to know what is going on; four rounds of citysim
work committed to a branch called `claude/road-module` — whose roads work had landed hours
earlier — made the repo unreadable to him, and he had to ask three times where we were.

- **A merged branch is CLOSED**, deleted or not, and takes no further commits. Not a
  follow-up, not a fix to the thing it just landed, not "while I'm already in here". More
  work is NEW work.
- **New work, new branch, cut from `main`, named for the work** — what is being built, not
  where the last round happened. A branch called `road-module` carrying citysim changes is a
  lie that costs the next reader ten minutes.
- **`git worktree list` before you commit, every session.** Two worktrees cannot hold the
  same branch, so if `main` (or your intended branch) is checked out elsewhere, git silently
  leaves you on whatever the worktree was already sitting on. That CONSTRAINT, not a
  decision, is what quietly continues an old branch. Cut the new branch anyway.
- **Say the branch out loud** when starting work and when landing it: "working on
  `claude/x`", then "`claude/x` is merged into main and closed".
- **Land, then close, in the same breath.** Fast-forward `main`, say so, delete the branch
  unless Glenn wants it kept. An undeleted branch is not an open one.
- **Glenn pushes.** No GitHub credentials here. State plainly what is unpushed, on which
  branch, and what it contains — he should not have to discover that `main` grew a commit.

Two git behaviours that make this look worse than it is: `git branch -d` tests "merged into
**HEAD**", not into `main`, so it refuses to delete a branch that IS in main while you stand
on an older one; and a checkout is blocked by a locally-modified file the target branch
deletes — save that file aside and restore it after, never stash-and-forget.

## Helpers (Agent Rule)

A helper is a sub-agent the main session hands a task to. Glenn, 2026-11-14, on starting a fresh helper
for every step: "It's like hiring and firing a complete engineer each time you want a new feature."

**Keep the helper that knows the code.**
- One long-lived helper per area of the code (roads, driving, the city-building code). Its next task,
  a fix to its own work, and review comments on it all go to that same helper. Never restart a helper
  whose next task is related to what it was just doing.
- Replace it only when its memory has been compressed too often to trust.
- Each area has a short orientation page in `docs/` (what each file holds, who reads what, the rules
  that apply), written by the helper that knows it, so a new helper starts warm.
- A reviewer is the exception: it starts fresh on purpose, because the author defends its own code.

**Run independent work in parallel.**
- Only when the pieces are independent: no file edited by two helpers. Shared core files (the road
  model, the lane graph headers) have one owner at a time.
- Only one helper at a time may make a change that forces levels to re-bake.
- At most two code-writing helpers at once. Reviewers only read and do not count.

**Where each one works.**
- The area's helper works in Glenn's folder, on the one working branch.
- A parallel helper gets a temporary work tree, `.claude/worktrees/tmp-<task>`, on a local branch
  `tmp/<task>` cut from the working branch's latest commit, with its own build folder on disk. This
  is the one exception to "one working branch". The branch is never pushed.
- A helper in a work tree changes nothing outside it, pushes nothing, and stops only its own
  processes. It bakes only the small test scene and the levels its task names.

**Review, then merge.**
- A fresh reviewer reads each helper's change on its own. The main session builds it and runs the
  tests itself before merging.
- Merges go into the working branch one at a time. After each, the other work trees take the new
  state before their own review.
- Pinned test values (state hashes) are retaken once, in Glenn's folder after the merge, never in a
  work tree.
- A failed review blocks the merge, except for a problem Glenn has already agreed to defer; that is
  written into the commit.
- When two changes collide, the helper that owns the area resolves it and it is reviewed again.

**Afterwards.** The work tree, its branch, its build folder and its bakes are deleted straight after
the merge. Glenn is told when a parallel helper starts (what, where) and when it is merged.

**Keep tasks short.** Split a big step into pieces of about an hour. Iterate on a small test scene
that builds in seconds; run the full levels once at the end.

## Coding Standards

### Naming Conventions
- **Classes / Structs / Enums**: `PascalCase` — `Vec3`, `Ray`, `Material`, `TriangleBVH`
- **Functions / Methods**: `camelCase` — `normalize()`, `intersect()`, `loadObj()`
- **Variables / Parameters**: `camelCase` — `hitPoint`, `lightDir`, `maxDepth`
- **Member variables**: `camelCase`, no prefix — `origin`, `direction`, not `m_origin`
- **Constants / Enum values**: `UPPER_SNAKE_CASE` — `MAX_BOUNCES`, `IMAGE_WIDTH`
- **File names**: `lowercase` — `math.h`, `camera.cpp`

### No Hungarian Notation
Do not prefix variables with type indicators (`fValue`, `pNode`, `iCount`).
Name variables by what they represent, not what type they are.

### Memory Management
- Use `std::unique_ptr` for sole ownership (scene objects, KD-tree nodes).
- Use `std::shared_ptr` only when ownership is genuinely shared.
- Raw `new` / `delete` only inside custom allocators or pool structures.
- Prefer stack allocation for small, short-lived objects (Vec3, Ray, etc.).
- RAII everywhere — no manual cleanup in destructors if smart pointers suffice.

### Code Organization
- Keep modules self-contained: one header + one .cpp per logical unit.
- Minimize header includes; forward-declare where possible.
- All math types and operations live in `math.h` / `math.cpp`.
- Use `Real` (from `math.h`) for engine math scalars rather than raw `double`
  or `float`; the precision choice is centralized there (see ADR-0005).
- No `using namespace std;` in headers. Acceptable in .cpp files.

### Style
- Braces on same line for functions and control flow.
- 4-space indentation, no tabs.
- Keep functions short and focused.
- No comments that restate the code. Comment only when the *why* is non-obvious.
- Const-correct: mark parameters and methods `const` where appropriate.
- Compare two computed numbers with `approxEqual`, `atOrBefore`, `atOrPast`, `strictlyBefore` or `strictlyPast` (`src/rt_math.h`) and a named tolerance (`kSamePoint`, `kWrittenStation`, or one named once beside its reason); a bare tolerance (`< 1e-6`) or an exact `<=`/`==` between two computed distances is a bug, and where two numbers are meant to be the same thing, keep one value or a flag instead of comparing them.
- A test holds one part of that: no bare small number written with an exponent in road or driving files that are not on its list (`tolerance_literals` in `run_tests`).

### Build
- Makefile with clang++, C++17 standard.
- Warnings: `-Wall -Wextra -Wpedantic`
- Debug build: `-g -O0`
- Release build: `-O2`
- Output binary: `raytracer`

## Render Pipeline (Target)

1. Parse scene (OBJ files, camera, lights)
2. Build acceleration structure (KD-tree)
3. For each pixel: generate camera ray → trace → shade → accumulate
4. Path tracing with configurable bounce depth and samples per pixel
5. Write output as square PPM image
