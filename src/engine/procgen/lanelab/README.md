# lanelab — the lane-atomic road generator lab (ADR-0083, Provisional)

**What it is.** An experiment, quarantined by link: its own static library, hosts `lanelab_tool`
and `lanelab_tests`, nothing in `engine_core`/`citysim`/the viewer/the editor links it. It
takes spline roads with a class (the engine's `RoadGraph` shape, lane layout as `RoadSpec`
bands), expands them internally into constant-width lane ribbons, unions the ribbons into the
pavement, runs one constrained Delaunay over every lane outline, gives every deck vertex the
height of its owning lane's spine by projection (with nearest-partner blending at seams), and
conforms a heightfield around the result. Ramps are anchored on a host's outer lane and
compose their own auxiliary and deceleration lanes; pockets are lanes born out of a neighbour;
junction connectors are generated. Nobody authors a lane.

**Why it exists.** `docs/decisions.md` ADR-0083 — the context (what the lattice does, why the
union family was demoted, what the earlier `proto/roadlab` was), the decision, the two points
that need the owner's signature (Clipper2 + CDT as pinned submodules; a parallel mesher while
the experiment runs), the graduation gate and the retirement clause. `docs/capabilities.md`
lists every road capability the engine already has and why lanelab does or does not use it.

**Files** (one header + one `.cpp` per module):

| Module | Role |
|---|---|
| `geom2d` | the only TU that includes Clipper2/CDT: booleans, offsets, closing, point-in-polygon, constrained triangulation |
| `road_graph_spec` | the graph JSON → classes (as `RoadSpec` bands), rules, terrain spec, resolved spines, ramp anchors, pockets, connectors |
| `terrain_recipe` | flat / procedural / stored-grid terrain as an engine `HeightField`; the grid the conform edits |
| `polyline_ops` | frames, projection, crossings, point-in-ring, a segment grid for nearest-distance queries |
| `lane_expand` | roads → lanes from the band slots; ramps recomposed from their anchors; pockets; connectors; derived adjacency |
| `vertical_profile` | terrain smoothing under 80 % of the class grade; node + crossing consistency (iterated, viaducts excluded); ramp hold rules; floor tents |
| `deck_height` | own/deck height fields; nearest-partner blend to the partner's *deck*, recursive through the rank chain |
| `pavement` | footprints, closing (capped fillets where same-level footprints meet), layers, the CDT arrangement, level clustering, welding, mesh checks |
| `terrain_conform` | one owner per grid node (lanes, then road envelopes), skirt + 1:2 slopes, sequential; terrain-vs-deck census |
| `lanelab` | the pipeline, stats, invariants |
| `deck_mesh` / `lanelab_export` | engine `RenderMesh` via `MeshBuilder` (lane-local UVs), GLB / plan SVG / stats JSON |
| `level_import` | a shipped level's recipe + terrain → a lanelab graph; perimeter loop → two-carriageway freeway with diamond ramps onto chosen streets |

**Run it.**

```
cmake --build build-viewer --target lanelab_tool lanelab_tests
./build-viewer/lanelab_tests                                              # 9 cases: geometry seam + the four scenes' invariants
./build-viewer/lanelab_tool build assets/lanelab/ring_city.json --out out/lanelab/ring_city     # summary, PASS/FAIL invariants, .glb/.svg/stats.json
./build-viewer/lanelab_tool from-level assets/levels/metro_v2_test.json --out out/lanelab/metro --diamonds 6
./build-viewer/lanelab_tool build out/lanelab/metro/<name>_lanelab.json --out out/lanelab/metro
```

Open the `.glb` in Blender (File → Import → glTF) to look at it; the `.svg` is the plan.

**Scenes** (`assets/lanelab/`): `grid_city` (flat: blocks, arterials, a boulevard, two freeway
carriageways with a median and two ramps), `valley_viaduct` (a viaduct over a valley, a local road
beneath, a two-lane ramp that dovetails and crosses the valley on its own piers), `hill_junction`
(a divided arterial with a turn pocket and a slip lane over rolling ground, two generated
connectors, an island), `ring_city` (a two-carriageway ring at a design height over two hills,
a grid inside, arterials under it, diamonds at north and east — 56 lanes, one welded deck, ~4 s).

**Invariants** (`lanelab_tool build` prints them; `lanelab_tests` asserts them): decks welded (no
cracks, no non-manifold edges, closed boundary loops); grades within class limits; ramps long
enough for their climb; ramp ends within 2 cm of their hosts' heights; anchored ramp ends within
5 cm of the host lane's centreline; junction heights consistent; multilane roads have derived
adjacency; no terrain above any deck by more than 1 cm.

**Known reds and limits.** `hill_junction` has 3 of 14 032 terrain samples 17 cm above the deck
(under investigation; the Python prototype had 0). Conform is grid nudging, not `TerrainFlatten`
regions. Markings are geometry strips in the lab; the engine paints them from UV. No Lua, no
nav, no level loading — those are the integration ADR's job if the gate is met.

**Is it drivable? Yes, behind an option.** `-DRT_ENABLE_LANELAB=ON` links the lab into `engine_core`
and enables `shape:"lanelab"` in the level loader (`loadLaneLabEntity`, next to `loadRoadEntity`):
the graph is built at load, one entity per material mesh, each with a static `MeshCollider` from the
SAME triangles (the Playable Scenes rule); paint strips are visual only. The authored block round-trips
as a document entity: `{"lanelab": {"graph": "assets/lanelab/ring_city.json"}}` or the inline spec.
`assets/levels/lanelab_ring.json` is the lab level (two sedans and the player on the north gore).
Headless acceptance shots go through the control channel (ADR-0078):
`tools/lanelab_shots.py assets/levels/lanelab_ring.json out/shots --cams out/lanelab/ring_city/stats.json --near`
launches the viewer once in play mode (physics live) and frames every exported gore camera.
OFF (the default) leaves `engine_core` lanelab-free, so the lab stays a separate app until ADR-0083 graduates.

**Blocks and lots: through the engine's own pass.** Alongside the meshes, the loader hook leaves a
`RoadEntity` twin of the lab network in the world (`road_twin.{h,cpp}`: corner-only nodes, class and
paved width per edge, deck heights as absolute elevations on freeway/ramp nodes, the carriageways as
`plan.freewayPlans` for the lot pass's right-of-way band, the STREET subgraph planarised so every
crossing and T is a shared node). A lab level with a `citysim` block (`buildLots: true`) then grows
blocks, lots and grammar buildings exactly as a generated road does, graded on the lab's conformed
terrain (published as the level ground when the level has none). An edge's `lots_range: [s0, s1]` (stations) limits
where the city may build along it — beyond it the street is right-of-way (the twin marks those sub-edges
`baked`, which the lot pass skips as block/lot frontage while keeping the clearance band). The importer
sets it on landing streets (lots stop at the outer frontage road); ring city's arterials carry it by hand. Diagnostics: `lanelab_tool twin
<graph.json>` prints the twin's junction census, the faces `extractBlocks` walks and whether each
survives the sidewalk inset (the failure that once emptied every grid block: a node every 8 m on a
straight edge collapses the miter inset); `RT_LOT_PLAN_SVG=<path>` writes the parceller's blocks,
lots and built plans; `RT_LANELAB_TWIN_SVG=<path>` writes the twin graph with junction dots.

