# Raytracer Project — Agent Guidelines

How to build and run is in `CLAUDE.md`. This file is the rules. Reference material (file formats, glossary, plans)
lives in `docs/`; the sections below point to it rather than repeating it. A rule belongs here only if it is enforced
by a test, or is something you cannot work out from the code. Why: `docs/knowledge-retention-plan.md` (prose alone
does not get followed, and every added line lowers the odds that any one line is).

## Project Overview

A portable C++ raytracer and game engine built from scratch. Compiled with clang++ targeting C++17.
**No *new* third-party dependencies** without an ADR; the accepted set (Jolt, Dear ImGui + ImGuizmo, Lua, miniaudio,
Tracy, tinygltf and its bundled `stb` headers, nlohmann/json) is preferred over hand-rolling equivalents (ADR-0016).

**Dependencies are pulled, never merged (ADR-0074).** A third-party library arrives as a git submodule under
`third_party/`, pinned to a release tag. Its source is never copied into this repo's history, whatever its size.
tinygltf, nlohmann/json and the stb headers predate the rule and are grandfathered; add no new vendored files.

Significant decisions, with alternatives, trade-offs and revisit triggers, are recorded in `docs/decisions.md`. Add an
ADR when a decision is hard to reverse or spans modules.

## Where things are

- `src/` core math, scene, path tracer (`rt_math.h`, `hash.h`, `proc_rng.h`, `triangle_bvh.h`, ...).
- `src/renderer/` the renderer seam and its Metal, Vulkan and WebGPU backends (each has its own `AGENTS.md`; read it
  before working there). How the backends relate: `docs/rendering.md`. The web build: `docs/web-build.md`.
- `src/engine/` the ECS, systems, physics (Jolt), audio, animation, scripting (Lua), and `procgen/` (meshes, terrain,
  buildings, `city/`, roads).
- `src/apps/citysim/` (people, the brain) and `src/apps/driving/`; `src/editor_app/` (the Qt editor); `src/game/`.
- `assets/scripts/` Lua recipes and tables; `assets/levels/` levels (`tests/` = every-push tests, `labs/` = benches).
- Per-area orientation pages in `docs/` (`roads-orientation.md`, `driving-orientation.md`,
  `mesh-tools-orientation.md`, ...): read the one for your area first.

Each module is one header plus one implementation file. Keep includes minimal.

## Core policies

These three are the ones Glenn wants honoured above all.

### 1. One source of truth

Every concept (roads, people's decisions, meshes, bodies in the world, entities, vehicles, places, buildings, signals,
weather, ...) has ONE model: one place its facts are stated or derived, one set of types, one allocation of its state.
Everything else asks that model. No redundant systems and no redundant data structures where one will do.

Glenn (2026-11-17): "There should only ever be an agent brain, a mesh builder, a physics model, one ECS, etc. Unless
there's a good reason to have a different way of doing something, most systems should have one model ... This way we
don't have strange disagreements, double allocations of memory, and other weird issues."

- **The ones we have:**
  - ONE agent brain (`src/apps/citysim/brain/`): every person decides through it.
  - ONE mesh builder (the mesh library, ADR-0173, `MeshBuilder`).
  - ONE physics model (Jolt behind `PhysicsWorld`): ropes, cars, ragdolls and boxes are all Jolt bodies.
  - ONE ECS (`engine::World`): a thing in the world is one entity; changing what it is means adding or removing
    components, never a second object beside it.
  - ONE road model (`src/engine/procgen/city/roads/`, below).
  - ONE renderer, ONE set of math helpers, ONE data source per table (Lua or JSON, no C++ copy).
- **Look before you write.** If the engine already does the job, extend and wire it in; do not build a worse parallel
  version. The bar for a parallel implementation is an ADR written first, not convenience. Before writing a helper,
  look in `src/rt_math.h` (`PI`, `TAU`, `smoothstep`, `wrapDegrees`, `bilinearGrid`, `rayTriangle`, ...), `src/hash.h`
  (stateless hashes; the seeded stream is `proc_rng.h`), `engine/procgen/city/polygon.h` and `polyline.h` (areas,
  point-in-polygon, segment and polyline distances, simplification). A missing variant becomes a parameter of the
  shared function, never a private copy. A shared function that changes output is a tag bump.
- **What counts as a second model:** a type that holds the same facts as another; a private table or derivation of
  facts the model owns ("for now", "for speed"); a copy that computes something of its own; a second allocation of the
  same state kept in step by hand; a parallel path doing the same job a worse way; test fixtures that build their own
  version of a concept.
- **What does not:** several implementations behind ONE interface where the platform demands it (the renderer's
  backends); a value copied FROM the model onto the model's own element for speed, holding nothing of its own, never
  computing, never forming a structure of its own; a deliberate exception with an ADR written before it is built.
- **A fact the model lacks is added to the model first,** as the first piece of the task, before anything reads it.
- **When you find a second one,** it goes on the duplicate-systems list (`docs/duplicate-sweep.md`, #117) as a bug.
  Do not build on either half.
- **Reports and reviews check it.** Every report says which concepts the change touched and confirms it made no second
  model of any. A change that breaks this is not committed.

**The road model (the worked example).** Seven descriptions of the same roads were consolidated into one over
2026-11-13..16 (ADR-0417..0438, `docs/road-model-design.md`), at a cost of about 2.4 billion tokens. Two days later a
helper began a new one without noticing. Glenn: "Making another new one is unacceptable."
- Road facts (junctions, arms, streets, lanes, kerbs, crosswalks, stop lines, parking, controls, signs, ramps, heights,
  which lane crosses what) live in `src/engine/procgen/city/roads/` and nowhere else. Everything else ASKS the model
  (`armAt`, `streetOf`, `controlAt`, `drivenLine`, ...); it never works a road fact out from geometry.
- A fact the model lacks (see `RoadModel::notStated`) is stated in the model first, derived ONCE in one function.
- No second graph of the roads, no table mapping one road id to another, no merging streets by position, in apps,
  tests or tools. Test fixtures build roads through the model too.
- Every report lists any road fact its change computes outside `roads/` (expected: none).

### 2. Data-driven: kinds are data, behaviour is script

Glenn (2026-10-31): adding a new kind of place, vehicle, road, role or building "could be data that is ingested and
interpreted by the engine" rather than another patch in C++. Glenn (2026-11-17): "be more data driven where possible
and maybe even script driven so that we don't bake a ton of game logic into the C++ engine." The code does not fully
reflect this yet; new work moves toward it (#172, #124), never away.

- **Ask the question.** "If a new kind of this arrives tomorrow, which files change?" The answer should be one data
  file. A C++ function with a new `case`, `||` or `if (kind == ...)` means the design is wrong.
- **C++ never names a specific kind** in logic. Kinds carry properties and tags in their data; the engine asks about
  the property ("does this agent work a vehicle?").
- **General mechanisms over special cases:** a matcher pairing declared demand with supply, a builder that builds any
  road class from its row. Staff hiring in `roles.lua` is the model; a 900-line function of cases is the anti-model.
- **Where each number lives.** A thing's own number: that thing's data. Derivable from existing data: derive it,
  never a second copy. A law of the engine (the physics step, gravity): ONE named constant in one header. A bare
  literal in the middle of logic is none of these and is a bug in waiting.
- **Where data lives.** Tunable tables and recipes: Lua under `assets/scripts/` (`roles.lua`, `activities.lua`,
  `vehicles.lua`, ...). Authored or generated per-level data: JSON or a bake. Prefer no C++ copy of a table at all.
- **C++ provides mechanisms; Lua decides what the game does with them.** C++: hot loops over thousands of things,
  physics, rendering, routing, generation algorithms, the brain's machine, file and asset formats. Lua: what exists
  and its numbers, rules and decisions, states and transitions, scenarios, missions, recipes. The test: would someone
  tuning or designing the game want to change this without recompiling? Then it is Lua. Does it run every tick for
  thousands of things? Then C++ runs tables Lua declared at load; per-tick Lua is for the few (a possessed agent, a
  scripted scene).
- **New C++ exposes verbs and queries** that scripts compose, not finished behaviour. Hot loops may compile data into
  flat structs at load; the source of truth stays the data. Measure before moving logic back into C++.
- **Procgen is authored from Lua** over a bound C++ vocabulary (ADR-0042). C++ owns the substrate (mesh ops, grammars,
  solvers, noise, instancing); Lua owns the recipes and every tunable number. A Lua binding wraps the SAME C++ builder
  the engine uses, never a fork. Generated data flows through the same pipeline whatever the output; the only
  legitimate divergence is path tracer versus realtime renderer.
- **Reviews check it.** A review flags any new kind-specific branch, magic number, C++-only table, or game logic in
  C++ that the test above puts in Lua; the change moves it to data or says in its ADR why it cannot.

### 3. Real implementations, root causes

Every system is load-bearing, meant to drive an entirely procedurally generated world.
- **No smoke and mirrors.** Build the real thing or do not claim it is built: no fakes that look right from one
  camera, no painted-on overlay standing in for a real representation.
- **Fix the cause, not the symptom.** Find *why* before changing anything. Never stack a fix on a fix: a second patch
  means the first diagnosis was wrong, so revert and re-diagnose.
- **A bug is evidence about the design.** Ask what *let* it exist. The fix is not complete until something prevents
  it: a type that makes the bad state unrepresentable, an invariant, or a test gate.
- **Prototype, then build it right** (parametric, single source of truth, tested, an ADR if it is a decision). Do not
  leave prototype code in place as if finished.
- **Build in small reviewable steps,** each verified alone and revertable without unpicking others.

## Engine rules

### Platform abstraction

The engine defines backend-neutral interfaces (`Renderer`, `Window`); OS, windowing and graphics-backend specifics are
implemented behind them, one implementation per platform, chosen at build time. Engine and application code MUST NOT
reference GLFW, `NSWindow`/`HWND`, or Metal/Vulkan types outside the file implementing that seam. Events, key codes
and native handles cross the seam as our own neutral types or opaque `void*`. Adding a backend means adding an
implementation, not editing call sites.

### Procgen winding

Front faces wind *clockwise* (the viewer culls back faces; the path tracer is two-sided and hides bad winding).
Builders MUST emit faces through `MeshBuilder::emitTri/emitQuad/gridIndices`, never hand-written index order. A
generated entity that must survive the editor's Play save/reload spawns a document entity (`spawnDocumentEntity`)
carrying its recipe. Model file names (how Blender glTF files name nodes, collision shapes, LODs, markers, rooms):
`docs/model-file-names.md`.

### Playable scenes

A level is a world you move through, not a diorama. **These are gates:** `tests/test_levels_playable.cpp` (ctest target
`level_tests`) loads levels through the real `LevelLoader` and fails the build on a violation (`assets/levels/tests/`
every push, `assets/levels/` nightly, `labs/` never walked, ADR-0671). A new test level goes in `tests/` and must load
in seconds; a feature to test goes in `ci_town`, not a new big level.

- **Collidable by default.** Anything an actor can stand on, walk into or drive on gets a collider in the *same* recipe
  that makes its geometry (`m:add_solid(mesh)` renders and collides the same triangles; props use `collide={shape=…}`).
  Gate: `every_shipped_level_has_a_collider`.
- **Always a player start,** placed deliberately on the surface. Gates: `every_shipped_level_has_exactly_one_player`,
  `every_shipped_level_has_collidable_ground_under_the_spawn`.
- **Verify from inside the world.** A scene that only looks right from a fly camera is unverified.
- **`./build-viewer/editor_app` (the Qt editor) is how Glenn looks at scenes, and the acceptance gate.** The viewer is
  a different host and can render what the editor does not. If a claim rests on a viewer capture (`RT_FRAME_DUMP` works
  against the viewer only), say so plainly rather than calling it verified.
- **Rebuild `editor_app`, not just the fast targets,** or it silently lacks new Lua bindings (symptom: entities missing
  and `attempt to call a nil value (field 'x')` in the log). Build into `build-viewer/`, never `build/` (see CLAUDE.md).

### Comparing numbers, credits, bakes

- Compare two computed numbers with `approxEqual`, `atOrBefore`, `atOrPast`, `strictlyBefore`, `strictlyPast`
  (`src/rt_math.h`) and a named tolerance. A bare `< 1e-6` or an exact `<=`/`==` between computed distances is a bug.
  Gate: `tolerance_literals` in `run_tests` (`tests/test_tolerance_literals.cpp`).
- **Credits.** Anything made by someone else that enters the repo, the build or a calibration (libraries, fonts, data,
  CC0 assets, recordings or photos used only to measure against) gets a line in `CREDITS.md` in the same commit.
- **Bakes.** The bake key does not see code changes, so a stale bake looks current. Changed what the lot or city pass
  outputs: bump `kLotsBuildTag` AND `kCityLotsBuildTag` with a reason in the comment; road output: `kLanesBuildTag`;
  lot record fields: `kLotsFormatVersion`/`kLotsVersion` and `tests/test_lot_cache.cpp`; a new file the lots stage
  reads: add it to the producer's `identity()`. No bump for interiors, furniture or rendering. Iterate with
  `RT_NOCACHE=1`; bump once when settled. Everything else (pre-baking, recovery ladder): `docs/bakes.md` and the
  `rt-bake-cleanup` skill.

## Working & Communicating

- **Confirm the ask before you build it; don't inflate scope.** If a request has more than one reading, or you are
  about to build more than its literal words (persistence, options, a whole system for a small thing), restate it in
  plain terms and ask first. (Asked for "a way to open scenes", an agent once built a saved most-recently-used list.)
  Small, unambiguous, reversible edits need no check; new features, files or unnamed behaviour do.
- **Plain language. Explain, don't gesture.** The reader did not see your reasoning or tool output. Do not use
  shorthand you invented mid-task; spell terms out the first time; lead with what a result *means*. Domain terms:
  `docs/glossary.md`.
- **Plans, ADRs, issues and docs are written for Glenn, not specialists.** Say what a thing does before what it is
  called; explain every acronym or borrowed name where it first appears; open a long document with a short glossary;
  prefer the everyday word. The test: could Glenn explain each sentence back without looking anything up?
- **Talk like a person, not a log.** This covers everything you write for Glenn: conversation, documents, designs,
  plans, ADRs, issues and commit messages. It is a conversation between an agent and a human, so write the way a
  thoughtful colleague would talk it through. Glenn (2026-12-14): "use less robotic sounding language ... remain
  detail oriented, but use less jargon, or if you need the jargon, explain it up front."
  - **Keep the detail; lose the jargon.** Be as precise as ever (the numbers, the names, the file and line), but say it
    in everyday words. When a term is the right tool, explain it the first time it appears, in the same breath.
  - **Say why before how.** Open with the problem and why it matters (what Glenn saw, what was wrong, what it costs),
    then what you will do about it, then the mechanics. A list of changes with no reason is hard to judge.
  - **Full sentences over telegraph.** Skip the clipped note-to-self style ("per X, fixed Y, re-pinned Z") and
    private shorthand (internal names, arrows, chains of parentheses). If a sentence only makes sense to someone
    who read the code, rewrite it.
  - **Be straight about uncertainty and mistakes.** Say what you don't know, what you guessed, and what went wrong,
    plainly.
- **Edit source with the Edit/Write tools, never shell or Python string-replacement** (`sed -i`,
  `python -c ... .replace`): they show a reviewable diff and fail safely; shell edits have silently corrupted code
  here. Shell is for building, running, grepping and git.
- **Hand over something to look at.** A test-pass count is not a demonstration. End a visual change with "open X, look
  at Y, you'll see Z": the exact command (`./build-viewer/viewer assets/levels/<scene>.json --edit`), where to go,
  and what was wrong before. Build or reuse a small focused scene to isolate it; dump a frame with `RT_FRAME_DUMP`.

## Branches (one at a time)

Glenn: "we want to have a branch and not work on multiple things at once; that just leads to trouble down the line."
He reads the branch name to know what is going on. (2026-09-20: citysim work committed to `claude/road-module`, whose
roads work had landed hours earlier, made the repo unreadable.)

- **One working branch, one piece of work at a time.** Finish and land it before starting something else. No parallel
  branches, no side worktrees for concurrent work.
- **A merged branch is CLOSED**, deleted or not, and takes no further commits. More work is NEW work: a new branch cut
  from `main`, named for what is being built, not where the last round happened.
- **`git worktree list` before you commit, every session.** Two worktrees cannot hold the same branch, so git can
  silently leave you on whatever a worktree was already on, which quietly continues an old branch. Cut a new one.
- **Say the branch out loud** when starting and when landing: "working on `claude/x`", then "`claude/x` is merged into
  main and closed". Land, then close, in the same breath.
- **Glenn pushes.** No GitHub credentials here. State plainly what is unpushed, on which branch, with what contents.
- **Never use `git stash`** (it sweeps up Glenn's WIP); save a file aside and restore it. `git branch -d` tests
  "merged into HEAD", not main, so it can refuse to delete a branch that is in main.

## Helpers (sub-agents)

Glenn, on starting a fresh helper for every step: "It's like hiring and firing a complete engineer each time you want a
new feature."
- **Keep the helper that knows the code:** one long-lived helper per area; its next task, fixes and review comments
  go to the same helper. Replace it only when its memory has been compressed too often to trust. Each area has an
  orientation page in `docs/`, written by the helper that knows it.
- **A reviewer starts fresh on purpose** (the author defends its own code). A failed review blocks the merge unless
  Glenn agreed to defer the problem, which is written into the commit. The main session builds and runs the tests
  itself before merging.
- **Work happens in Glenn's folder on the one working branch,** one helper changing a given file at a time. Only one
  change at a time may force levels to re-bake. Pinned test values (state hashes) are retaken once after a merge.
- **Keep tasks short** (about an hour); iterate on a small test scene, run the full levels once at the end.

## Coding standards

- Classes/structs/enums `PascalCase`; functions, variables and members `camelCase` (no `m_` prefix, no Hungarian
  notation); constants and enum values `UPPER_SNAKE_CASE`; file names lowercase.
- `std::unique_ptr` for sole ownership, `std::shared_ptr` only when genuinely shared; raw `new`/`delete` only inside
  allocators or pools; RAII everywhere; stack allocation for small short-lived objects.
- One header plus one `.cpp` per logical unit; forward-declare where possible; math types live in `rt_math.h`; use
  `Real` for engine math scalars (ADR-0005); no `using namespace std;` in headers.
- Braces on the same line, 4-space indent, no tabs, short focused functions, const-correct. No comments that restate
  the code; comment only the non-obvious *why*.
- Warnings: `-Wall -Wextra -Wpedantic`. Build commands: `CLAUDE.md`.
