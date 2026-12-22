#ifndef RAYTRACER_ENGINE_COMPONENTS_H
#define RAYTRACER_ENGINE_COMPONENTS_H

#include "../rt_math.h"
#include "../renderer/renderer.h"
#include "vehicle_damage.h"   // DamageRule (a car's damage tuning)
#include "vehicle_fuel.h"     // FuelRule (its tank)
#include "ai/driver_agent.h"   // DriverCommand / DriverTuning (AgentDriver)
#include "audio/audio_engine.h"
#include "physics/physics_world.h"
#include "player/seat_geometry.h"   // SeatGeometry (Vehicle: where the rider's hands and feet go)
#include "player/seat_motion.h"     // RideJolt, SeatSway (Passenger: what the seat does to its rider)
#include "procgen/city/polygon.h"   // Poly2 (city-plan debug outlines, ADR-0066)
#include "procgen/city/road_network.h"   // RoadGraph (plan §8 P8.4)
#include "procgen/city/road_mesh.h"      // RoadDeckField (RoadDeck)
#include "weather_cycle.h"               // WeatherClimate (DayNightConfig)
#include "procgen/city/rail_track.h"     // RailTrack (RailTracks)
#include "procgen/proc_model.h"         // ProcModel, ProcPose (ModelInstance)
#include "procgen/terrain.h"
#include "procgen/height_pyramid.h"   // TerrainLodConfig::baked (ADR-0095)
#include "procgen/terrain_world_map.h"   // TerrainLodConfig's world maps (ADR-0205, ADR-0208)
#include "world.h"
#include <array>
#include <map>
#include <unordered_map>
#include <cmath>
#include <cstdint>
#include <functional>
#include <string>
#include <memory>
#include <vector>

namespace engine {

// Position / orientation / scale. Compose into a model matrix with matrix().
struct Transform {
    Vec3 position;
    Quat orientation;
    Vec3 scale;

    Transform() : scale(1, 1, 1) {}

    Mat4 matrix() const;
};

// Interpolated for smooth rendering between fixed steps: position/scale linearly,
// orientation via slerp (no Euler wobble — see ADR-0006).
Transform lerp(const Transform& a, const Transform& b, Real t);

// Decompose a model matrix (assumed M = T*R*S) back into a Transform: the
// translation is the last column, scale the rotation columns' lengths, the
// orientation the normalized rotation part. Used to flatten parented
// transforms and to read manipulated gizmo matrices back.
Transform transformFromMatrix(const Mat4& m);

// Previous step's transform, kept so rendering can interpolate to the current
// step. Present on every renderable; only moving entities have it updated.
struct PrevTransform {
    Transform value;
};

// Linear + angular velocity. An entity's presence in this pool means it is
// simulated (integrated each fixed step).
struct Velocity {
    Vec3 linear;
    Vec3 angular;
};

// Scene-wide physics gravity (a singleton the level loader adds from a top-level
// "gravity" field). PhysicsSystem applies it to the Jolt world each step, so a
// space level can set [0,0,0] and the player floats instead of falling. Absent =
// the engine default (Earth). Vec3 is axis·(m/s²).
struct SceneGravity {
    Vec3 value{0.0, -9.81, 0.0};
};

// Opt-in flag (a singleton the level loader adds from a top-level "planetLab":true)
// that turns on the PlanetLabSystem's floating editor window for THAT scene only —
// so the panel doesn't appear over every level. Absent = no lab panel.
struct ScenePlanetLab {};

// Debug render layers (device: "layers for roads, buildings, simulation ... so
// we can turn them on or off"). A bit set on Renderable::renderLayer /
// InstanceGroup::renderLayer; RenderSystem skips the draw when the same bit is
// set in Renderer::hiddenLayers. 0 = untagged (terrain, sky, props) — always
// drawn, so hiding roads/buildings/sim reveals the ground underneath.
enum RenderLayer : uint32_t {
    LayerRoads     = 1u << 0,
    LayerBuildings = 1u << 1,
    LayerSim       = 1u << 2,
    // Trees and scattered greenery. Untagged until now, which put them in the
    // layer-0 residual along with terrain and ground paint — and that residual
    // turned out to be ~3.9 M of piedmont's 8.2 M triangles, larger than the
    // building share, with no way to find out what it was.
    LayerFoliage   = 1u << 3,
};

// WHAT a drawable is, so that DrawPolicy can decide HOW FAR it draws.
//
// Draw distance used to be a bare number set at each creation site, defaulting
// to 0 = "draw to the far plane". That default made forgetting silent, and of
// every drawable in the engine exactly two remembered — vegetation and street
// lamps. Cars, pedestrians, signal lenses and posts, car lamps, road markings
// and a 7964-instance parking-bay paint group all drew to the horizon, and the
// bay group additionally carried a city-wide bounding sphere so even the coarse
// group reject could never fire.
//
// So the class is the thing a site states, and the distance is derived. A site
// that says nothing lands in Unset, which the loader COUNTS AND REPORTS — the
// point of this enum is that the next forgotten site is loud instead of free.
// Unlimited is still available, but it must now be asked for by name.
enum class DrawClass : uint8_t {
    Unset = 0,     // nobody said — reported at load, treated as Unlimited
    Terrain,       // the ground itself; CDLOD does its own selection
    Structure,     // buildings and large static world geometry
    Scenery,       // trees, rocks, props — the bulk of the triangles
    Furniture,     // lamps, signals, signs, benches
    GroundPaint,   // road markings, bay paint — flat, short range, no shadow
    SimBody,       // cars and pedestrians; follows the sim's tier radii
    Effect,        // glows, signal lenses, lamp halos
    Unlimited,     // explicit opt-out: the only way to say "draw forever"
    Count
};

// A class's name in data (a level's drawDistances, lights.lua raytrace hits); null for Unset, Unlimited and Count
inline const char* drawClassName(DrawClass c) {
    switch (c) {
        case DrawClass::Terrain: return "terrain";
        case DrawClass::Structure: return "structure";
        case DrawClass::Scenery: return "scenery";
        case DrawClass::Furniture: return "furniture";
        case DrawClass::GroundPaint: return "groundPaint";
        case DrawClass::SimBody: return "simBody";
        case DrawClass::Effect: return "effect";
        default: return nullptr;
    }
}

// The single owner of draw-distance policy: class -> metres (0 = unlimited).
// One per level (a singleton component the loader stamps), so distances scale
// with the world — 250 m of scenery is right for an 8 km city and absurd for a
// 100 m arena. Absent entirely = every class unlimited, i.e. exactly the old
// behaviour, which is what keeps levels that have not opted in unchanged.
// (A per-class shadow opt-out belongs here too — flat ground paint is invisible
// in a shadow map and is currently cast into all three cascades — but there is
// no per-drawable caster flag to hang it on yet. That arrives with the shadow
// pass's own culling; the field is deliberately absent until something reads it.)
struct DrawPolicy {
    Real distance[static_cast<int>(DrawClass::Count)] = {};

    Real distanceFor(DrawClass c) const {
        return distance[static_cast<int>(c)];
    }
};

// What to draw for an entity.
struct Renderable {
    MeshHandle mesh;   // null until assigned an uploaded mesh (ADR-0007)
    RenderMaterial material;
    uint32_t renderLayer = 0;   // debug layer bits (0 = always visible)
    // Distance policy (HLOD, metropolis-scale-plan P1.2). drawDistance > 0:
    // cull when the camera is farther than this from the mesh bounds — the
    // full-detail city chunks. minDistance > 0: cull when NEARER than this —
    // the chunk's mass-box HLOD proxy, which takes over exactly where the
    // detail chunk fades. 0 = defer to DrawPolicy via drawClass below.
    Real drawDistance = 0;
    Real minDistance = 0;
    // LOCKSTEP TIERS (Glenn, 2026-10-02: "parts of buildings disappear ... then pop in later when I move closer").
    // lodCell > 0: the distance tests above measure to the centre of the lodCell-square the bounds centre falls in
    // (and vertically to the bounds' height span), so every part of a city cell -- walls, glass, trim, crowns, the
    // flat facades, the mass-box proxy -- swaps tiers at the same moment. Measured to each chunk's own centre,
    // a part's detail chunk could be past detailDistance while its flat chunk was still inside it: neither drew.
    Real lodCell = 0;
    // Content class. An explicit drawDistance above still wins (the HLOD chunks
    // compute theirs); this is what everything else resolves through.
    DrawClass drawClass = DrawClass::Unset;
    // ONE MODEL, ONE DISTANCE (#191, step 7). lodAnchored: the distance tests above measure to `lodAnchor`, a world
    // point, not to this mesh's own bounds: every piece of one model instance is given the model's own point, so
    // the whole model changes level of detail at the same moment (and cross-fades as a lodCell does).
    // `lodAnchorReach`: how far this piece's bounds centre is from the anchor, for the draw index.
    bool lodAnchored = false;
    Vec3 lodAnchor;
    Real lodAnchorReach = 0;
    // Per-draw DATA on the model's bottom row (Mat4::m[3][0]), as an instance carries it, for a material flag that
    // reads it -- a vehicle's lit-lamp mask under FLAG_LAMP_STATE (ADR-0342). 0: none.
    float instanceData = 0.0f;
    // ...and how WET what it draws is (a person, ADR-0616), on the bottom row's third place (Mat4::m[3][2]): mesh.vert
    // reads it off every mesh but grass (whose row is its own). 0: dry.
    float instanceWet = 0.0f;
};

// A MODEL INSTANCE (#191, step 7): one copy of a model in the world, made by stamping a prefab (prefab_stamp.h).
// It is the entity's one reference to its model; what draws it and what collides for it find the model through it.
// The entity's Transform is where the model's own space stands in the world.
struct ModelInstance {
    std::string prefab;                      // its line in prefabs.lua
    std::shared_ptr<const ProcModel> model;  // shared with every other copy (the model store's)
    ProcPose pose;                           // THIS copy's value for each moving node (none given: at rest)
    // MOTION (#191, step 8; engine/model_motion.h): where each moving node is headed and how fast (radians or
    // metres a second). A node with no target stays where it is. ModelMotionSystem moves `pose` toward `target`
    // each fixed step, stopping at the model's limits, and the pieces and bodies follow.
    ProcPose target;
    std::map<std::string, Real> speed;
    // The pieces have been put somewhere new since the last fixed step (poseModelPieces sets it, whoever moved
    // them: a target being approached, or a value set at once by a script). ModelMotionSystem brings their previous
    // place up on the next step and clears it; without that the renderer, which draws between the previous place and
    // this one, goes on drawing a part between where it was long ago and where it is.
    bool settle = false;
    // WHAT STANDS ON IT (engine/model_motion.h rideMarker): the copies tied to one of this copy's markers (each has
    // a RidesMarker). Whenever this copy's pieces are put somewhere new, so are they: a mug on a desk that rises.
    std::vector<Entity> riders;
    // ...and the copies IN A BATCH that stand on it (rideMarkerInBatch): one transform of an instance group each,
    // rewritten where its marker now carries it. The copy stays in its batch; only where it is drawn changes.
    struct BatchRider {
        Entity group;          // an entity with an InstanceGroup
        uint32_t index = 0;    // which of its transforms
        std::string marker;
        Mat4 local;            // the copy's matrix in the marker's own frame
    };
    std::vector<BatchRider> batchRiders;
    std::vector<Entity> pieces;              // the entities that draw it (each has a ModelPiece)
    std::vector<Entity> bodies;              // the entities that hold its collision bodies
};

// A copy that stands ON another copy: tied to one of its markers, at the place it had there when it was tied
// (engine/model_motion.h rideMarker). The marker is on a node; when that node moves the rider goes with it.
struct RidesMarker {
    Entity owner;
    std::string marker;
    Vec3 localPosition;   // in the marker's own frame
    Quat localRotation;
};

// One collision body of a model instance that stands for ONE of the model's shapes (a box, sphere or capsule):
// which shape, so it can be put where the shape's node is in the instance's pose. (Mesh shapes merged into one
// static body have none.)
struct ModelShape {
    Entity owner;
    int collider = -1;   // an index into the model's colliders
};

// One drawn piece of a model instance: a part of the model, or a part of one copy of a used piece. Its entity's
// Transform is the owner's times `local`.
struct ModelPiece {
    Entity owner;
    Mat4 local;          // where it stands in the model's space
    Real from = 0;       // the band of distances it is drawn in (ProcModelDraw); until 0: no end
    Real until = 0;
    // WHAT MADE THIS (the model studio): the recipe line that put it there, and what it is in words ("steel on boom,
    // 1,240 triangles"), for whatever shows a clicked piece.
    int line = 0;
    std::string what;
};

// Many instances of one mesh, drawn as a batch (ROADMAP Phase B instancing).
// Replaces "thousands of Renderable entities" for static scatter (the forest):
// one InstanceGroup carries the shared mesh/material and a baked world matrix per
// instance, so RenderSystem iterates a handful of groups instead of every plant,
// culls by the group's bounds, and issues one drawMeshInstanced. No per-instance
// Transform: a group is static unless its owner re-bakes `transforms` each fixed
// step with `ids` (MOVING INSTANCES below -- traffic, riders), which the renderer
// interpolates.
struct InstanceGroup {
    MeshHandle mesh;
    RenderMaterial material;
    std::vector<Mat4> transforms;   // world matrices, one per instance
    Vec3 boundsCenter;              // world-space group bounds (coarse cull)
    Real boundsRadius = 0;
    // Per-instance draw distance (0 = defer to DrawPolicy via drawClass below):
    // instances farther than this from the camera are not drawn. Distant
    // L-system trees/rocks dominate the triangle budget, so a finite radius is
    // the cheapest large fps win in a big world.
    Real drawDistance = 0;
    // ...and nearer than this they are not drawn either: a far level of detail, a nearer one drawing them there
    // (the recipe forest's mid and light trees, tree_lods.h; 0 = none)
    Real minDistance = 0;
    uint32_t renderLayer = 0;   // debug layer bits (0 = always visible)
    DrawClass drawClass = DrawClass::Unset;   // see DrawClass above
    // MOVING INSTANCES (the city's traffic, its riders, their lamps): the owner bakes `transforms` in the fixed step
    // and names each one in `ids`; beginStep() keeps the last step's beside them. The renderer then draws each
    // instance between its last pose and this one by the frame's interpolation -- what PrevTransform does for an
    // entity. Without it a car moved only on frames that ran a fixed step: at 75 fps a fifth of frames froze every
    // car (Glenn: "buses and cars sometimes shake ... Trains actually appear very stable"). Empty `ids`: static.
    std::vector<uint64_t> ids;
    std::vector<Mat4> prevTransforms;
    std::vector<uint64_t> prevIds;
    // This step's bake begins: last step's poses kept, this one's emptied.
    void beginStep() {
        prevTransforms.swap(transforms);
        prevIds.swap(ids);
        transforms.clear();
        ids.clear();
        keptSame = 0;
    }
    // ...all but the first `keep` instances, which stand as they did last step (the city's standing cars, ADR-0569):
    // they are kept in this step's poses and in last step's alike, and only the rest are emptied for the bake. Copied
    // in full only while last step's first `keep` are not yet this step's (the step after they were baked anew).
    void beginStepKeeping(std::size_t keep) {
        if (keep > transforms.size() || keep > ids.size()) keep = 0;
        if (keptSame < keep) {
            prevTransforms = transforms;
            prevIds = ids;
        } else {
            prevTransforms.resize(keep);
            prevIds.resize(keep);
            prevTransforms.insert(prevTransforms.end(), transforms.begin() + static_cast<std::ptrdiff_t>(keep), transforms.end());
            prevIds.insert(prevIds.end(), ids.begin() + static_cast<std::ptrdiff_t>(keep), ids.end());
        }
        transforms.resize(keep);
        ids.resize(keep);
        keptSame = keep;
    }
    std::size_t keptSame = 0;   // (how many first instances last step's poses share with this step's)
    void push(const Mat4& m, uint64_t id) {
        transforms.push_back(m);
        ids.push_back(id);
    }
    // ITS MEMBERS AREA BY AREA (ADR-0587; the city's car groups, each a model's cars across the whole island): when its
    // owner lays the members out an area at a time, each area's run of members -- [begin, end) of `transforms` -- and
    // the sphere round them, so the renderer passes over a run whose sphere it cannot see, as it does a whole group by
    // `boundsCenter`. Empty: the group is tested member by member inside its one sphere. The owner keeps it right
    // whenever it changes `transforms` (the renderer ignores runs past the members' end).
    struct Run {
        uint32_t begin = 0, end = 0;
        Vec3 centre;
        Real radius = 0;
    };
    std::vector<Run> runs;
};

// A GRASS FIELD around the camera (GrassSystem, the flora plan): clumps of geometry blades
// (procgen/grass.h) instanced on a jittered grid in tiles that come and go with the camera --
// full density near, half beyond `nearRadius`, blades shrinking away over [fadeStart,
// fadeEnd] (RenderMaterial::FLAG_GRASS). Where it grows is `density` (0..1); the ground-cover
// map will supply it, and until then the loader's slope rule does.
struct GrassField {
    std::function<double(double, double)> ground;    // the drawn ground height at (x, z)
    // How much grass grows at (x, z), 0..1, given the ground's height y there and the cosine of its
    // slope (the caller has both from its own ground samples: density must not re-sample the ground).
    // Called from worker threads: it must be a pure function.
    std::function<double(double x, double z, double y, double slopeCos)> density;
    // MANAGED GROUND (Glenn: "a supplemental map ... to shorten grass in some places where we want vegetation but
    // it's mostly still city"): how tall the grass stands at (x, z), 0..1 of its authored height -- mown in the
    // city's blocks, wild outside. Empty: full height everywhere. A pure function too (worker threads).
    std::function<double(double x, double z)> height;
    double bladeHeight = 0.5;   // the authored clump height (m), before `height` mows it: what a leg wades through
    std::vector<MeshHandle> clumps;                   // the clump variants
    RenderMaterial material;
    double spacing = 0.3;       // grid step inside nearRadius (m); 1.6x beyond
    double nearRadius = 24.0;
    double radius = 62.0;       // tiles are kept out to here
    double tile = 16.0;
    double fadeStart = 44.0, fadeEnd = 60.0;
    uint32_t seed = 1;
    // THE FAR FIELD: grass cards (procgen/grass.h grassCardMesh) from where the clumps fade out
    // to cardRadius, fading in over [cardFadeIn, fadeEnd - 4] and out over the last cardFadeOut
    // metres, in bigger tiles. No card mesh: the field ends with the clumps.
    MeshHandle card;
    RenderMaterial cardMaterial;
    double cardSpacing = 1.1;
    double cardRadius = 150.0;
    double cardFadeIn = 38.0, cardFadeOut = 40.0;
    double cardTile = 32.0;
    // CLUTTER LAID ON THE GROUND (ground clutter, ADR-0212): each instance tilted to the ground's normal under it (its
    // yaw kept), so a stone on a slope rests on it instead of standing upright with its downhill side in the air;
    // false: upright, as grass
    bool alignToGround = false;
};

// THE OCEAN a level draws (its "water" block): every cell the water mesh covers, at `level` -- what "is this point
// sea?" means to a swimmer, the camera and a splash (UnderwaterSystem::surfaceAt). A river channel carved below sea
// level is not sea (the mesh leaves it out). Each cell is OPEN water or a POND (ADR-0286): a pond the water plane
// fills in a basin is drawn and swum in, but has no waves -- surf() asks for the open water only (openSeaCells keeps
// the water that reaches the edge of the map or is big enough to have waves; #65's surf). Before ADR-0286 the
// ponds were drawn but not here, so a swimmer walked on them.
// A POOL: still water in a box, for a level with no terrain (the movement lab's). The loader draws its surface;
// UnderwaterSystem::surfaceAt finds it, so the swimmer floats in it and the camera sees under it.
struct WaterPool {
    double x0 = 0, z0 = 0, x1 = 0, z1 = 0;   // the water's extent
    double level = 0;                        // its surface
};

struct Sea {
    double level = 0.0;
    std::vector<std::array<double, 4>> boxes;             // each cell: minX, minZ, maxX, maxZ
    std::vector<uint8_t> open;                            // per cell: open water (1) or a pond (0)
    double bucket = 64.0;                                 // lookup grid (m)
    std::unordered_map<int64_t, std::vector<int>> index;  // bucket -> boxes touching it
    static int64_t key(int64_t bx, int64_t bz) {   // unsigned shift: negative buckets are UB shifted signed
        return static_cast<int64_t>((static_cast<uint64_t>(bx) << 32) ^ (static_cast<uint64_t>(bz) & 0xffffffffULL));
    }
    void add(double x0, double z0, double x1, double z1, bool openWater = true) {
        const int id = static_cast<int>(boxes.size());
        boxes.push_back({x0, z0, x1, z1});
        open.push_back(openWater ? 1 : 0);
        for (int64_t bx = static_cast<int64_t>(std::floor(x0 / bucket)); bx <= static_cast<int64_t>(std::floor(x1 / bucket)); ++bx)
            for (int64_t bz = static_cast<int64_t>(std::floor(z0 / bucket)); bz <= static_cast<int64_t>(std::floor(z1 / bucket)); ++bz)
                index[key(bx, bz)].push_back(id);
    }
    // Any water drawn here, pond or open.
    bool contains(double x, double z) const { return find(x, z, false); }
    // Open water here: the sea that has waves.
    bool surf(double x, double z) const { return find(x, z, true); }
    bool find(double x, double z, bool openOnly) const {
        auto it = index.find(key(static_cast<int64_t>(std::floor(x / bucket)), static_cast<int64_t>(std::floor(z / bucket))));
        if (it == index.end()) return false;
        for (int id : it->second) {
            const auto& b = boxes[static_cast<std::size_t>(id)];
            if (x >= b[0] && x <= b[2] && z >= b[1] && z <= b[3] && (!openOnly || open[static_cast<std::size_t>(id)]))
                return true;
        }
        return false;
    }
};

// Which sea cells (axis-aligned squares) belong to OPEN water, per cell: connected bodies reaching the edge of
// the water's region [lo, hi] (the ocean runs off the map), or larger than `minArea` m^2. Basin ponds are 0.
inline std::vector<uint8_t> openSeaMask(const std::vector<std::array<double, 4>>& cells, double loX, double loZ,
                                        double hiX, double hiZ, double minArea = 5e5) {
    const std::size_t n = cells.size();
    if (n == 0) return {};
    std::vector<int> parent(n);
    for (std::size_t i = 0; i < n; ++i) parent[i] = static_cast<int>(i);
    auto find = [&](int i) { while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
    Sea grid;   // the bucket index, to find touching cells
    for (const auto& b : cells) grid.add(b[0], b[1], b[2], b[3]);
    const double eps = 1e-3;
    // "at the edge": within a cell or so of the region's border (cells may not land exactly on it)
    double cellSize = 0;
    for (const auto& a : cells) cellSize = std::max(cellSize, std::max(a[2] - a[0], a[3] - a[1]));
    const double X0 = loX + cellSize, Z0 = loZ + cellSize, X1 = hiX - cellSize, Z1 = hiZ - cellSize;
    for (std::size_t i = 0; i < n; ++i) {
        const auto& a = cells[i];
        for (int64_t bx = static_cast<int64_t>(std::floor(a[0] / grid.bucket)); bx <= static_cast<int64_t>(std::floor(a[2] / grid.bucket)); ++bx)
            for (int64_t bz = static_cast<int64_t>(std::floor(a[1] / grid.bucket)); bz <= static_cast<int64_t>(std::floor(a[3] / grid.bucket)); ++bz) {
                auto it = grid.index.find(Sea::key(bx, bz));
                if (it == grid.index.end()) continue;
                for (int j : it->second) {
                    const auto& b = cells[static_cast<std::size_t>(j)];
                    if (a[0] <= b[2] + eps && b[0] <= a[2] + eps && a[1] <= b[3] + eps && b[1] <= a[3] + eps)
                        parent[find(static_cast<int>(i))] = find(j);
                }
            }
    }
    std::unordered_map<int, double> area;
    std::unordered_map<int, bool> edge;
    for (std::size_t i = 0; i < n; ++i) {
        const auto& a = cells[i];
        const int r = find(static_cast<int>(i));
        area[r] += (a[2] - a[0]) * (a[3] - a[1]);
        if (a[0] <= X0 + eps || a[1] <= Z0 + eps || a[2] >= X1 - eps || a[3] >= Z1 - eps) edge[r] = true;
    }
    std::vector<uint8_t> out(n, 0);
    for (std::size_t i = 0; i < n; ++i) {
        const int r = find(static_cast<int>(i));
        out[i] = edge[r] || area[r] >= minArea ? 1 : 0;
    }
    return out;
}
// The open cells themselves (openSeaMask's).
inline std::vector<std::array<double, 4>> openSeaCells(const std::vector<std::array<double, 4>>& cells, double loX, double loZ,
                                                       double hiX, double hiZ, double minArea = 5e5) {
    const std::vector<uint8_t> open = openSeaMask(cells, loX, loZ, hiX, hiZ, minArea);
    std::vector<std::array<double, 4>> out;
    for (std::size_t i = 0; i < open.size(); ++i)
        if (open[i]) out.push_back(cells[i]);
    return out;
}

// CDLOD heightfield terrain (ADR-0036, open-world Phase 1c). One per level: when a
// terrain block opts in via "cdlod", the loader stamps this instead of static chunk
// entities, and TerrainLodSystem reads it each frame to select a quadtree of nodes
// by camera distance, cache/upload their meshes, frustum-cull, and draw them with
// vertex morphing. Carries the same height field (TerrainParams + seed) as the
// static terrain so the surface is identical.
struct TerrainLodConfig {
    TerrainParams params;          // shared height field
    uint32_t seed = 0;
    float worldHalf = 1024.0f;     // half-extent of the square world (XZ, origin-centred)
    int   numLods = 6;             // quadtree depth (level 0 = finest)
    int   gridRes = 32;            // grid cells per node (forced even)
    float rangeFactor = 2.5f;      // LOD range = leafNodeSize * this (>= 2)
    RenderMaterial material;
    // Static collider window: leaf-level nodes within this distance of the player
    // get a triangle-mesh collider so the player walks on the surface. 0 = derive
    // (~1.5 leaf nodes). The window follows the player; far colliders are freed.
    float colliderRadius = 0.0f;
    // Road conforming (ADR-0044): the non-road cut/fill set (city/script grading) the
    // level loaded with. The editor's "Conform terrain to roads" action rebuilds
    // `params.flatten` = baseFlatten + fresh road footprints, so re-conforming never
    // double-applies or strands a moved road's old grading.
    std::vector<TerrainFlatten> baseFlatten;
    // Bumped whenever `params` changes at runtime (a re-conform). TerrainLodSystem
    // watches it and rebuilds its tile cache + collider window when it changes.
    uint32_t revision = 0;
    // BAKED (ADR-0095): the final ground as a height pyramid. When set, worldHalf/numLods/
    // gridRes are the pyramid's grid (bakedCdlodGeometry) and TerrainLodSystem draws its
    // stored tiles instead of evaluating `params` per vertex.
    std::shared_ptr<const pyramid::Pyramid> baked;
    // ...and its slope per texel (ADR-0205): the far ground lights by it; what covers it per texel and its gullies
    // and wet ground (ADR-0208): the far ground's layers, and the macro shading everywhere (TerrainLodSystem uploads
    // them)
    std::shared_ptr<const TerrainWorldMap> normalMap, coverMap, macroMap;
};

// The ears of the scene (ADR-0069): AudioSystem drives the AudioEngine
// listener from this entity's Transform (position + forward). At most one per
// world; with none, the listener follows the render camera, so audio "just
// works" before any entity opts in.
struct AudioListener {};

// A sound attached to an entity (ADR-0069). AudioSystem loads `clip` through
// its path cache, starts it (immediately when `autoplay`, or when `trigger` is
// set), and — for spatial sources — feeds the entity's Transform position to
// the voice every frame. One-shot voices clear `voice` when they finish;
// destroying the entity stops its voice.
struct AudioSource {
    std::string clip;          // audio file path (wav/flac/mp3)
    float volume = 1.0f;
    float pitch = 1.0f;
    Real range = 25.0;         // audible radius (world units, spatial only)
    bool loop = false;
    bool spatial = true;
    bool autoplay = true;      // start as soon as the system sees the source
    bool trigger = false;      // set true to (re)start manually; system clears
    AudioBus bus = AudioBus::Sfx;

    AudioClipHandle clipHandle;   // filled by AudioSystem (cache)
    AudioVoiceHandle voice;       // live voice while playing
};

// Associates an entity with a local player slot (ADR-0010). This is the only
// bridge the engine provides between players and entities: the game tags
// whatever entity it wants and reads the player's input via that index. The
// engine does not define any other notion of "player".
struct ControlledBy {
    int playerIndex = 0;
};

// Authoring provenance for level-document entities (docs/edit-mode-plan.md).
// The level loader and the editor's Add menu fill it; LevelWriter serializes
// entities carrying it back to the level JSON. Runtime-spawned entities
// (bullets, gizmos) lack it and are never saved — by construction.
struct SourceSpec {
    // Stable document id: survives save/load so parenting (and future
    // cross-references) can name an entity independently of its runtime
    // Handle, which is reminted every load. 0 = unassigned (the loader and
    // editor fill these in). `parentId` is another entity's id, 0 = root.
    uint32_t id = 0;
    uint32_t parentId = 0;
    std::string name;            // optional display name ("name" in JSON)
    std::string shape = "box";   // MeshBuilder shape; empty when meshFile is set
    Vec3 size{1, 1, 1};
    std::string meshFile;        // glTF path, level-relative ("mesh" in JSON)
    // A procedural recipe entity (e.g. shape == "tree"): the raw JSON of the
    // generator's parameter block (the "tree" object), kept verbatim so the
    // entity round-trips through save/load. Empty for primitives and meshes.
    // Without this the generated entity carries no document state and the
    // LevelWriter drops it on save (silent data loss).
    std::string recipe;
    // Reference into the level's named "materials" table (ADR-0039). When set,
    // the entity shares that material asset; LevelWriter emits "material": <name>
    // and the table, instead of an inline material block. Empty = inline material.
    std::string materialName;
    bool hasPhysics = false;
    std::string motion = "static";
    Real friction = 0.5;
    Real restitution = 0.0;
    bool lockRotation = false;

    // A group/null object: no mesh of its own, just a named transform other
    // entities parent under. Shape is empty AND no glTF mesh is set.
    bool isGroup() const { return shape.empty() && meshFile.empty(); }
};

// Where the player starts (editor-app plan): in the editor the spawn is a
// real, pickable, gizmo-movable entity; LevelWriter syncs its Transform back
// into the level's "player" block, which the game loader consumes unchanged.
struct PlayerSpawn {};

enum class ColliderShape { Box, Sphere, Capsule };
struct Collider {
    ColliderShape shape = ColliderShape::Box;
    Vec3 halfExtent{0.5, 0.5, 0.5};   // Box
    Real radius = 0.5;                // Sphere, Capsule
    Real halfHeight = 0.5;            // Capsule (half of the cylinder segment)
    Real restitution = 0.0;
    Real friction = 0.2;
};

// Marks an entity as simulated by the PhysicsSystem (ADR-0012). The body is
// created from the entity's Transform + Collider; bodyId is filled in then.
// PhysicsSystem owns the Transform of these entities — MotionSystem yields to
// it — so an entity should not carry both a RigidBody and a script-driven
// Velocity for the same motion.
struct RigidBody {
    BodyMotion motion = BodyMotion::Dynamic;
    PhysicsBodyId bodyId = INVALID_PHYSICS_BODY;
    bool lockRotation = false;
    // Continuous collision (linear sweep) — for fast movers (the player on a long
    // fall, a bullet), so they don't tunnel through thin colliders. Capsule and
    // box bodies.
    bool continuousCollision = false;
    // a body this one is born overlapping and must not be pushed off (a part knocked off a car, the car; ADR-0353):
    // the pair ignores each other while they overlap and `ignoreGrace` steps after (PhysicsWorld::ignoreContacts)
    PhysicsBodyId ignore = INVALID_PHYSICS_BODY;
    int ignoreGrace = 30;
};

// A kinematic capsule character controller (ADR-0012). Unlike a dynamic
// RigidBody capsule, it collide-and-slides and steps up ledges up to stepHeight
// (curbs, sidewalks, stairs, low cubes) instead of being stopped by them. The
// PhysicsSystem creates the controller from this + the entity's Transform;
// PlayerSystem drives it. radius/halfHeight describe the same capsule a Capsule
// Collider would, and `position` (the Transform) is the capsule centre.
struct CharacterController {
    Real radius = 0.3;
    Real halfHeight = 0.6;   // + the radius each end: 1.8 m, a walker's height (was 1.4 m: "I look like a child")
    Real stepHeight = 0.4;   // tallest ledge it can walk up in one step
    CharacterId characterId = INVALID_CHARACTER;
    bool swimming = false;   // afloat in deep water (PlayerSystem, #43): footsteps become strokes
};

// A static triangle-mesh collider (terrain, and later any baked static geometry)
// the PhysicsSystem turns into one static Jolt mesh body. Separate from Collider
// because it owns geometry (CPU triangles in world space), not just dimensions.
// bodyId is filled when the body is created, so it is made exactly once.
// What a collider's surface is to the ear (footsteps, landings: engine/audio/footsteps.h). Terrain
// asks the ground-cover map instead (grass, sand, snow ... under the foot); Unknown reads as concrete.
enum class ColliderSurface : uint8_t { Unknown = 0, Terrain, Asphalt, Concrete, Grass, Dirt, Sand, Rock, Snow, Wood, Metal };

struct MeshCollider {
    std::vector<Vec3> vertices;
    std::vector<uint32_t> indices;
    Real friction = 0.6;
    ColliderSurface surface = ColliderSurface::Unknown;
    PhysicsBodyId bodyId = INVALID_PHYSICS_BODY;
    // `m`'s triangles added (its positions; #191: the one copy from a drawn mesh, for the loops each loader wrote)
    void append(const RenderMesh& m) {
        const uint32_t base = static_cast<uint32_t>(vertices.size());
        vertices.reserve(vertices.size() + m.vertices.size());
        for (const Vertex& v : m.vertices) vertices.push_back(v.position);
        indices.reserve(indices.size() + m.indices.size());
        for (uint32_t ix : m.indices) indices.push_back(base + ix);
    }
};

// A physics-driven car (ADR-0059). VehicleSystem creates the Jolt vehicle from
// `config` + the entity's Transform, drives it from the seated driver's input,
// and writes the chassis Transform back each fixed step. The entity also carries
// a Renderable (body mesh) + Transform/PrevTransform so RenderSystem draws it;
// `wheelEntities` are optional child Renderables whose transforms VehicleSystem
// refreshes from the wheels. UNVERIFIED submodule-gated path (needs Jolt).
// CARRYING (ADR-0358; Glenn, 2026-11-07: trunk carry). A loose thing light enough to lift -- a panel off a car, a
// bin knocked off its post, a box -- is CARRYABLE: E picks it up (its body goes; it rides in front of the player),
// E puts it down (a body again), and beside a car's open trunk, hatch or bed E puts it IN: STOWED, it rides the car
// where it was laid until E takes it out again (CarrySystem).
struct Carryable {
    std::string name = "box";
    float mass = 10.0f;    // kg (its body's, once it is put down)
    Vec3 half{0.2, 0.2, 0.2};   // its box's half extents, its own frame
};
// A carried thing that has been PUT ON a slot of a stamped prefab (#191): a marker whose role is "slot" (a desk's
// corner, a shelf). It rides that marker (RidesMarker), has no body, and the slot is taken while it is there.
struct OnSlot {
    Entity owner;
    std::string marker;
};
struct CarriedBy {
    Entity holder;
};
struct Stowed {
    Entity vehicle;
    Vec3 local{0, 0, 0};   // its middle, the chassis frame
    Quat turn;             // ...and its turn in it
};

// A FUEL STOP (ADR-0357): the standing place beside a gas station's pump (a lot's area
// "fuel_pump"), world XZ -- a car stopped with its middle inside fills there (VehicleSystem::servicePumps)
struct FuelStop {
    Vec2 center, axis{1, 0};
    Real halfL = 3.0, halfW = 1.5;
};

struct Vehicle {
    PhysicsWorld::VehicleConfig config;
    // A PART-TIME 4x4 (spec drive = "4wd"): the driver switches 2WD (rear) <-> 4WD (VehicleSystem, key
    // `drive_4wd`); fourWheel is the current mode.
    bool partTime4wd = false;
    bool fourWheel = false;
    bool pedalled = false;         // legs, not an engine (a bicycle): no engine note (VehicleSystem's tyre sounds)
    PhysicsWorld::VehicleId vehicleId = PhysicsWorld::INVALID_VEHICLE;
    // MOVING FROM THE START (ADR-0447): when its Jolt car is made, it is set going at `startVelocity`, its wheels
    // rolling with it (PhysicsWorld::setVehicleMotion) -- a car switched into physics carries on at its speed.
    bool startMoving = false;
    Vec3 startVelocity{0, 0, 0};
    Entity driver;                 // invalid = unoccupied; set on enter, cleared on exit
    // Live driver input, written by VehicleSystem each step (for inspection/debug).
    // `steer` is the driver's raw value (the indicators read it); `steerApplied`
    // is what reached the wheels after the keyboard assist (vehicle_steering.h).
    Real throttle = 0, steer = 0, brake = 0, handBrake = 0;
    Real steerApplied = 0;
    Real slide = 0;                // the player's ride: how hard its tyres slide, 0..1 (VehicleSystem::measureSlide)
    std::vector<Entity> wheelEntities;   // rendered wheels (optional)
    // ITS WHEEL as drawn, set by whoever made the car (true size, axle on x, outer face toward +x). None: a cylinder.
    MeshHandle wheelLook;
    // The manual headlight switch (ADR-0059); `driverModel` is the occupant shown in the seat while occupied.
    bool lightsOn = false;               // manual switch: forces headlights ON
    Entity driverModel;                  // driver capsule (stowed when unoccupied)
    // WHO SITS AT ITS WHEEL, as a mesh (origin on the hip point, facing +Z), set by whoever made the car before
    // VehicleSystem builds it (the city: one of its kit people, ADR-0711). None: the engine's seated figure.
    MeshHandle driverLook;

    // Lamp state, so the player's car behaves like the city's traffic rather than
    // having only a manual headlight toggle: headlights come on at dusk, brake
    // lights on deceleration, indicators while turning. Decided by
    // engine::vehicleLampState (vehicle_lamps.h) — the same predicate citysim
    // uses — from these per-step inputs.
    Real speed = 0;                      // chassis speed, m/s
    Real prevSpeed = 0;                  // last step's, so a hard decel reads as braking
    int turnSignal = 0;                  // -1 left, +1 right, 0 none
    Real signalHold = 0;                 // seconds an indicator stays on after the
                                         // steering straightens, so it doesn't flicker
    // Where the lamps are, from the body recipe's markers (the chassis corners when it has none): the headlight
    // cones start there. The lenses that LIGHT are the body's own (ADR-0342).
    struct Lamp {
        Vec3 local{0, 0, 0};
        bool front = true;               // headlight end vs tail end
        bool left = false;               // which indicator side it belongs to
    };
    std::vector<Lamp> lamps;

    // Hip point for the seated occupant, from the body recipe. Without it the
    // driver falls back to a guess off the chassis half-extents.
    Vec3 driverSeat{0, 0, 0};
    bool hasDriverSeat = false;
    // AN OPEN SEAT (a bike's, a convertible's: nothing round the rider) throws its rider in a crash; a closed car keeps
    // them in (engine/player/driver_seat.h, ADR-0252). And where the rider's hands and feet go about the hip.
    bool openSeat = false;
    SeatGeometry seat;
    // The driver's hip (chassis frame): the recipe's, else on the driver's RIGHT (-X; +X is the driver's left,
    // car_mesh.cpp) -- the world drives on the left, so its cars are right-hand drive, as the fleet's interiors are.
    Vec3 hipPoint() const {
        const Vec3& hx = config.chassisHalfExtent;
        return hasDriverSeat ? driverSeat : Vec3(-hx.x * 0.35, hx.y * 0.15, -hx.z * 0.05);
    }

    // Extra body meshes rigidly fixed to the chassis, each its own Renderable so
    // it can carry its own material — the reason `mesh.car` returns separate
    // parts. Transparent glass and the matte interior live here; they cannot
    // share the body mesh because a Renderable holds ONE material and glass needs
    // opacity < 1. Posed at chassis-local origin (0,0,0) every step, exactly like
    // the lamp lenses.
    std::vector<Entity> bodyParts;
    // THE MOVING PANELS (ADR-0352): each door, the hood and the trunk turns about its hinge (chassis frame) by
    // `angle`, which runs toward `target` (0 shut .. `open`); `hold` seconds until it swings shut by itself (a door
    // the driver opens to get in or out). bodyPartPanel: per bodyParts entry, its panel or -1.
    struct Panel {
        std::string name;
        Vec3 pivot{0, 0, 0};
        Vec3 axis{0, 1, 0};
        float open = 0.0f;               // radians, fully open
        float angle = 0.0f, target = 0.0f;
        float hold = 0.0f;
        Vec3 centre{0, 0, 0};
        Vec3 lo{0, 0, 0}, hi{0, 0, 0};   // its box, shut
        float mass = 20.0f;              // kg, loose
        Vec3 slide{0, 0, 0};             // travel at fully open, on top of the turn (a bus's plug door, ADR-0356)
        float health = 1.0f;             // ADR-0353: at 0 it comes off
        bool gone = false;
        // where the part's points go: q (x - pivot) + pivot + slide x (how far open)
        Quat turn() const { return Quat::fromAxisAngle(axis, angle); }
        Vec3 travel() const { return open > 0.0f ? slide * static_cast<Real>(angle / open) : Vec3(0, 0, 0); }
    };
    std::vector<Panel> panels;
    std::vector<int> bodyPartPanel;
    // DAMAGE (ADR-0353, engine/vehicle_damage.h): each zone's health (DamageZone order: front, rear, left, right, roof,
    // under); the nose at zero kills the engine. The meshes as drawn, kept on the CPU to dent: the body's and each
    // bodyParts entry's (copied on the first dent; null until then), re-uploaded at most every `uploadEvery` s.
    float zoneHealth[6] = {1, 1, 1, 1, 1, 1};
    DamageRule damage;                       // its tuning (vehicles.lua KIT_DAMAGE, ADR-0355)
    bool engineDead = false;
    // FUEL (ADR-0357, engine/vehicle_fuel.h): litres in the tank (< 0: not filled yet -- the spawn fills it to its
    // rule's `start`); at empty the engine dies as a spent nose's does, until a pump fills it
    FuelRule fuelRule;
    float fuel = -1.0f;
    bool outOfFuel = false;
    bool stalled() const { return engineDead || outOfFuel; }   // no engine: it steers, brakes and coasts
    // ITS CARGO SPACE (ADR-0358, from the kit: vehicle_kit.lua `cargo`): the box things are laid in, chassis frame, and
    // the panel that has to be open to reach it (-1: open to the sky, a pickup's bed); what is in it, by entity
    Vec3 cargoLo{0, 0, 0}, cargoHi{0, 0, 0};
    int cargoPanel = -1;
    bool hasCargo = false;
    std::vector<Entity> cargo;
    std::shared_ptr<RenderMesh> bodyMesh;
    std::vector<std::shared_ptr<RenderMesh>> partMeshes;
    // ...and as they were built: what a repair puts back (ADR-0356)
    std::shared_ptr<RenderMesh> bodyMeshBuilt;
    std::vector<std::shared_ptr<RenderMesh>> partMeshesBuilt;
    std::vector<int> partBuilt;              // per bodyParts entry: its index in partMeshesBuilt
    bool bodyDented = false;                 // bodyMesh is this car's own copy
    std::vector<char> partDented;            // ...and each part's
    bool meshDirty = false;                  // dented since the last upload
    float sinceUpload = 0.0f;
    float scrapeSparkClock = 0.0f;
    float age = 0.0f;                        // s since it was made (a car settling where it spawned is not hit)
    float stoppedFor = 0.0f;                 // s standing still with its driver in (a bus's doors open, ADR-0356)
    // ONE CRASH IS ONE KNOCK (Glenn: "I hit a fence with my truck... is it dead?"): a fence is a dozen posts and rails,
    // each its own contact in the same instant; per zone, the knocks within a third of a second cost only the worst of them
    Entity engineSmoke;                      // the hood's steam, then smoke, once the nose is hurt (ADR-0355)
    float crashHarm[6] = {0, 0, 0, 0, 0, 0};
    float crashClock[6] = {0, 0, 0, 0, 0, 0};
    int panelIndex(const std::string& n) const {
        for (std::size_t i = 0; i < panels.size(); ++i) if (panels[i].name == n) return static_cast<int>(i);
        return -1;
    }
    // the driver's door: the front door on the side the driver sits (-X: the right, the world drives on the left)
    int driverDoor() const { return panelIndex(hipPoint().x < 0 ? "door_front_r" : "door_front_l"); }
    // swing a panel open, shutting again by itself after `hold` seconds (0: stays open)
    void swingOpen(int i, float hold) {
        if (i < 0 || i >= static_cast<int>(panels.size())) return;
        panels[static_cast<std::size_t>(i)].target = panels[static_cast<std::size_t>(i)].open;
        panels[static_cast<std::size_t>(i)].hold = hold;
    }
};

// HOW WET THE PLAYER IS (ADR-0616): the city's people carry theirs in the sim (Agent::wet); the player, not one of them,
// carries this, stepped by the same rule (sky/wetness.h personWetAfter: WeatherSimSystem). `covered`: the rain map's
// last answer at their head (CityRenderSystem asks it with the people's), out of doors but under a roof or a tree.
struct Wetness {
    float wet = 0.0f;
    bool covered = false;
};

// Marks a player entity currently seated in a vehicle (ADR-0059). PlayerSystem
// suppresses on-foot character movement while this is present; the enter/exit
// logic in VehicleSystem adds it on entry and removes it on exit. `vehicle` is
// the car entity being driven.
struct InVehicle {
    Entity vehicle;
};

// The player is a PASSENGER: carried by a vehicle another system moves (a
// city bus), walking around inside it in that vehicle's own frame. PlayerSystem
// leaves the character alone while this is present -- no walking, no gravity,
// no ground snapping -- because the carrier owns the position every step, and
// the character's own motion between its pins was what jittered the view.
struct Passenger {
    // Where the rider stands IN THE CARRIER'S OWN FRAME, and whether on their feet: the footsteps pace by this,
    // not by how far the world moved them (Glenn, seated on a bus: "it sounds like I'm running"). A rider
    // system that never sets them (a cab, a car's seat) leaves a seated passenger: silent.
    Vec3 local{0, 0, 0};
    bool onFoot = false;
    // SAT DOWN (a car's passenger seat, a bus seat): the body is drawn sitting, its hip `hipBelow` under the rider's
    // Transform, facing `facing` (the carrier's forward). Glenn, beside an NPC driver: "I'm not in a seat" -- the
    // standing walker was drawn at the hip, through the floor and the roof.
    bool sitting = false;
    Real hipBelow = 0;
    Vec3 facing{0, 0, 1};
    // ...in a car (a low seat under a low roof: the sedan's numbers, procgen/vehicle/occupant.h carPassenger), not a
    // bus's or a train's upright seat (chairOccupant). Glenn, in a cab's back seat: "He's poking out the back of the
    // car" -- a bus seat's 0.86 m sitting height put the head through the rear window.
    bool carSeat = false;
    // THE CARRIER (engine/riding.h, ADR-0243): one way of riding for the bus, the car, the cab and the train. The owner
    // (the system that knows the vehicle) sets `carrier` -- its frame to world this fixed step -- `local`, `sitting`
    // and `eyeAbove`, and calls rideStep(), which keeps the step before (`carrierPrev`). RidingSystem draws the rider
    // between the two by the frame's interpolation, as the renderer draws the vehicle.
    Mat4 carrier;
    Mat4 carrierPrev;
    Mat4 carrierLast;           // (rideStep's: the carrier as of the step before this one)
    bool haveLast = false;
    Real eyeAbove = 1.62;       // the eye above `local`: standing 1.62 over the feet, sitting 0.74 over the hip
    bool haveYaw = false;       // the view turns with the carrier: its heading last step (rideStep) ...
    Real lastYaw = 0;
    Real yawShown = 0;          // ...and how far past it the drawn carrier had turned last frame (RidingSystem)
    // where the camera was framed from this frame (RidingSystem's update: the body and the view heading then, before
    // the frame's fixed steps), for its render to carry the camera on with the rider
    Vec3 framedAt;
    Real framedYaw = 0;
    bool framed = false;
    // THE VIEW goes round with the carrier (a bus's corner swings the saloon, not the world) -- not at the wheel, where
    // the chase rig frames the car (VehicleSystem sets it false for the driver)
    bool turnsView = true;
    // WHAT THE SEAT DOES TO THE RIDER (rideStep, from the carrier's own motion; item 26, #117): the body thrown against
    // the carrier's change of velocity and pulled back (the driver's, a cab's, a bus's, a train's), and the jolt over
    // the last moment (`joltNow`, the velocity before it in `joltBefore`) -- what throws a driver off an open seat
    SeatSway sway;
    RideJolt jolt;
    Real joltNow = 0;
    Vec3 joltBefore;
    Vec3 carrierVel;            // (the carrier's velocity last step)
    bool haveVel = false;
    // THE CARRIER AS DRAWN this frame (RidingSystem's render: between its last two steps by the interpolation), for
    // the body to sit in: one place that knows where the vehicle is drawn
    Mat4 drawn;
    bool haveDrawn = false;
};

// Marks a Vehicle as driven by an AI brain rather than the player (ADR-0062): the
// SAME physics Vehicle, but its {throttle, steer, brake} come from
// computeDriverInput(command) instead of host input, so an NPC car and the
// player's car share one physics path. A brain (e.g. the CitySim bridge) writes
// `command` each step; VehicleSystem consumes it. `agentId` links back to that
// brain (e.g. a CitySim agent index) so the player can EJECT the agent on entry
// (remove this component) and the brain can free the agent. When the player takes
// the wheel this component is removed; on exit it may be restored.
struct AgentDriver {
    DriverCommand command;      // heading + speed the brain currently wants
    DriverTuning tuning;        // controller gains
    int agentId = -1;           // brain handle (CitySim agent index); -1 = none
    // The wheel through the player's steering assist (vehicle_steering.h shapeSteer: less lock the faster, wound on
    // at a finite rate; ADR-0087), as a car of the near tier is driven (ADR-0447). Off: the controller's angle as is.
    bool assistSteer = false;
};

// TAKE THIS CAR OUT OF PHYSICS (ADR-0447; #293's engine half): VehicleSystem removes its Jolt vehicle and body, the
// entities it made for it (wheels, the driver, body parts, the hood's smoke) and the Vehicle component, then this
// request. `dropRenderable`: its Renderable goes too (a car drawn some other way once it is not a Vehicle). Refused,
// the request removed and the car left as it is, while someone sits at its wheel or carries things in its trunk.
struct VehicleRetire {
    bool dropRenderable = false;
};

// Night-gated emission (WS3, "street lights, building window lights"): a
// DayNightSystem pass scales this entity's Renderable (or InstanceGroup)
// material emission from black at noon to `fullEmission` at night, on the
// SAME dusk ramp the headlights and street-lamp point lights use — every
// light in the city agrees on when evening starts. Runtime-only (the loader
// tags lamp glow shells and lit-window chunks; never saved).
struct NightGlow {
    Vec3 fullEmission{1.0, 0.85, 0.55};
    // Optional NIGHT DIM (skyscrapers v2 M4, the distant tier): the albedo
    // is scaled from `dayAlbedo` toward `dayAlbedo * nightAlbedo` on the same
    // ramp, so a flat proxy box — sky-lit and six times brighter under the
    // night exposure — goes dark like the broken-up facade it stands in for,
    // and its lit-window glow reads. 1 = leave the albedo alone.
    float nightAlbedo = 1.0f;
    Vec3 dayAlbedo{1.0, 1.0, 1.0};
    // The ramp this entity was last lit at (DayNightSystem). -1 = never: a chunk that STREAMS IN after dusk is
    // lit on its first frame, not left dark until the ramp next changes (Glenn's towers that went dark once he
    // had walked past them, 2026-09-30).
    float appliedRamp = -1.0f;
    // ITS REAL LUMINANCE (cd/m^2, lights.lua glows; ADR-0369): what it glows at under the physical sky, in
    // fullEmission's colour. 0: its old emission, scaled.
    float nits = 0.0f;
};

// A FLASHING night light (skyscrapers v2 M4): with NightGlow on the same
// entity, the DayNightSystem multiplies the dusk-ramped emission by the
// beaconBlinkGate every frame. The loader tags the aviation-beacon part's
// chunks, each with a phase hashed from where it stands. Runtime-only.
struct BeaconBlink {
    float period = 2.0f;   // seconds per flash cycle
    float phase = 0.0f;    // cycles, 0..1
    float duty = 0.45f;    // lit fraction of the cycle
    // A translucent halo's authored opacity: the pass scales the material's
    // opacity by ramp x gate too, so the bulb vanishes by day and between
    // flashes instead of hanging as a grey ball. 1 = opaque, left alone.
    float baseOpacity = 1.0f;
};

// Which lot-grammar part (PartId, as its integer) a world-space city chunk
// carries. The chunks are merged per render cell and unkeyed, so without this
// nothing downstream can ask for "the hedges" or "the front walks" — a gate
// checking that ground dressing stands on the drawn terrain needs exactly that.
struct LotPartChunk {
    uint8_t part = 0;
};

// THE GROWN LOTS, for finding one (ADR-0359; the `frame lot` and `lots?` verbs): each lot the city grew -- a building,
// a park, a car park, a gas station -- by its recipe, with the box round it (world; y from its ground to its top).
struct LotSites {
    struct Site {
        std::string recipe, type;
        Vec3 lo, hi;
    };
    std::vector<Site> sites;
};

// Level-authored city-simulation settings (ADR-0063): a top-level "citysim"
// block in the level JSON becomes one entity carrying this, and the city render
// bridge reads it at build. Lets a level choose its own population — the agent
// lab runs ONE driver and ONE walker with the debug HUD on, while grown.json
// keeps the default bustle. Defaults mirror CityRenderParams so an absent field
// changes nothing.
// A level-authored place (Living City, ADR-0066): a labelled destination in the
// citysim world. Its TYPE is a citysim PlaceType TAG kept as a string here — the
// citysim bridge parses it (parsePlaceType) — so engine core stays free of
// citysim types. `x`/`z` are the site (world XZ); the bridge snaps the entrance
// onto the nearest sidewalk. Hours are in-world 0..24 (default = always open).
// The city PLAN as data (Living City, ADR-0066): the block interiors the lot
// pass subdivided and every lot it produced. One entity carries this when a
// citysim level grew lot buildings; the citysim render bridge draws the
// polygons as ground-outline debug layers ("show me the blocks and the lots").
// Plain data — absent on levels that grew nothing.
struct CityPlanDebug {
    std::vector<Poly2> blocks;   // buildable block interiors (inset from the roads)
    std::vector<Poly2> lots;     // every parcelled lot inside them
    // Physics-collider outlines (device: "maybe we need a physics hull
    // visualizer"): every building's plan-prism collider footprint with its
    // world base/top, so the debug layer can draw the exact volumes Jolt sees.
    struct Prism {
        Poly2 plan;      // world-XZ footprint (the collider's side walls)
        Real y0 = 0, y1 = 0;   // world base/top of the extrusion
        std::string district;  // the block's district ("financial", ...) — the city map's tint
        std::string type;      // "home" | "shop" | "office" | "civic" | ...
    };
    std::vector<Prism> prisms;
};

// The road mesher's curb/sidewalk BAND outlines for one road entity — its own
// CurbBandAudit, kept so the city map (RT_CITY_SVG, `citymap`) draws the
// sidewalks that were BUILT: closed loops around every asphalt union, the band
// riding each loop's right normal outward by sidewalkWidth; mouthGaps where
// the band is suppressed. A few thousand points per city.
struct RoadBandDebug {
    std::vector<Poly2> loops;
    std::vector<std::pair<Vec2, Vec2>> mouthGaps;
    Real sidewalkWidth = 3.5;
};

// THE CITY MAP's data (procgen/city/city_svg.h), assembled by the loader after
// the streets, lots, furniture and scatter exist, so the map can be written
// at any time from the running viewer (`citymap <path> [layers]`).
struct CityMapData;
struct SidewalkCrossing;
struct CityMap {
    std::shared_ptr<CityMapData> data;
    // The sidewalk-on-asphalt census (city_svg.h), computed at load so the
    // Teleport panel can list the places with Go buttons.
    std::shared_ptr<const std::vector<SidewalkCrossing>> conflicts;
};

// THE LEVEL'S ROAD MODEL (procgen/city/roads/road_model.h, ADR-0420): one per level, covering every lane-built city in
// it, in the order the level lists them. It is made in one place, lanes/road_model_cache.h obtainLevelRoadModel
// (ADR-0435), and the loader publishes what that returns: the first city's BUILT model (lanes, turns and the lane level
// the driving reads, from its cache or built) when its road file states what the lane level needs, otherwise its
// planned layer; every later city's planned layer. The lot pass and the driving read this object; nothing else makes a
// road model for a level. What the readers that only label the roads read: the
// street names (the model's name attachments), the name signs (attached to the junction arms they stand at, as the
// loader plans them), the map, and a bus stop's street; and (ADR-0421) which junctions are lit -- the street furniture's
// signal poles, the city sim's signals -- and the junctions and streets the lamps and trees keep to. (The street map
// made from it, ADR-0425, went with #306: every reader asks the model.)
struct RoadModel;
struct ModelJunction;
struct LevelRoadModel {
    std::vector<std::shared_ptr<RoadModel>> cities;
    // THE ROAD MODEL OF CITY `c`, and THE JUNCTION `junction` OF IT, by the numbers the street map's nodes and the
    // placed signs carry (ADR-0436: the one look-up, with the bounds checked once). Null: no such city or junction.
    const RoadModel* city(int c) const {
        return c >= 0 && static_cast<std::size_t>(c) < cities.size() ? cities[static_cast<std::size_t>(c)].get() : nullptr;
    }
    const ModelJunction* junctionAt(int c, int junction) const;
    // THE BUILT MODEL (its lanes and lane level, the walks among them): the first city's, when it was built; null when
    // the level has no lane-built city or its first city is only the planned layer. The one the city sim's people walk
    // by and its driving drives on (CitySim::setRoads), whether or not the level drives (ADR-0480).
    std::shared_ptr<RoadModel> builtCity() const;
    // What making the first city's lane level found, in one line (the load's log line and the `lanegraph?` answer):
    // its counts and where it came from, or why there is none.
    std::string laneLevelReport;
    // The named street nearest `p` over every city (its name; empty when none is within `reach` metres): the model's
    // own question (road_model.h streetNameNear), for a label (a bus stop's street).
    std::string streetNameNear(const Vec2& p, Real reach = 40.0) const;

    // A place on the model: a city and a junction (and one of its arms), or a street.
    struct Place {
        int city = -1, junction = -1, arm = -1, street = -1;
        bool valid() const { return city >= 0; }
    };
    // Every junction's points (its centre and its arms' mouths), every city: what lamps and trees keep clear of.
    std::vector<Vec2> junctionPoints() const;
    // A key the same for every street of one stated run (its name: a run is named as one), or the street's own id.
    uint64_t runKey(const Place& s) const;
    // Does any junction state a control (the road file carries a control plan)?
    bool controlsStated() const;
    // Is this junction's stated control one the signal poles stand for (road_attachments.json, "signal_pole")?
    bool lit(const Place& j) const;
};

struct AuthoredPlace {
    std::string type;      // "home" | "shop" | "office" | "park" | "civic"
    float x = 0, z = 0;    // building site (world XZ)
    std::string name;      // optional label (may be empty)
    float openHour = 0, closeHour = 24;
    // The building's real DOOR (ADR-0080): world XZ a step outside the
    // grammar's entrance aperture (foot + normal x 1.5). When set, the
    // citysim snaps the place entrance from HERE instead of the footprint
    // centroid, so routing targets the actual door face. hasEntrance=false
    // keeps the legacy centroid snap.
    bool hasEntrance = false;
    float ex = 0, ez = 0;
    // WHERE THAT DOOR FRONTS (ADR-0474): the street, station and kerb the lot pass recorded for it (DoorSpec::frontage).
    // Says nothing for an authored marker, a shop front or a door the lot pass found no street for. Nothing reads it
    // yet: the walks will ask from it (RoadModel::walkJoinOn) in #306 task 4 piece 6.
    StatedFrontage frontage;
    // The RECIPE that grew it (empty for an authored marker): the citysim's place kind (places.lua) and, for a home,
    // its dwellings' rule (by the recipe's use, building_uses.lua) come from it. `units`: how many units it grew (a
    // row of houses is one place of several houses). `capacity`: how many it holds; 0 = no limit (a hall's beds
    // come from its kind).
    std::string recipe;
    int units = 1;
    int capacity = 0;
    // Its FLOOR AREA, m2 (the busy streets): every storey of the building, so a tower draws the residents or the staff
    // a tower holds and a corner shop a corner shop's -- the citysim weights who lives and works where by it. 0: unknown
    // (an authored marker), weighed as one ordinary house.
    float floorArea = 0;
    // Optional building (Living City Phase 4): when width/depth/height are all > 0
    // the loader spawns a static box STRUCTURE of this footprint at the site, so
    // the place IS a building you can walk up to (its door snaps to the sidewalk).
    // All-zero = a bare marker (e.g. a park). `buildingColor` tints the structure.
    float buildingW = 0, buildingH = 0, buildingD = 0;   // full extents (m)
    Vec3 buildingColor{0.72f, 0.70f, 0.64f};
};

// Level-authored day/night cycle policy (device: "the scene loads bright but
// as soon as the level starts everything gets dark" — DayNightSystem was
// overwriting the level's sun + ambient every frame with its own mid-morning
// default, the same silent-override class as the bloom-settings stomp). A
// level that authors a static sun sets enabled=false; one that wants the
// cycle seeds its start time/speed. Absent block = cycle runs as before.
// THE GAME'S CLOCK, where anything can read it (#191: a prefab's clock shows the game's time). One entity carries it;
// DayNightSystem writes the hour of the game's day each frame. Absent in a level with no cycle.
// A DOOR THAT SWINGS OUT OF A WALKER'S WAY (#191): on a door prefab stood in a building's doorway
// (BuildingInteriorSystem). DoorSystem turns its leaves (the model's `door_1`, `door_2`) away from whoever comes
// through and shuts them behind. The doorway stays open to walk through: the leaf is for show, as the old box leaf was.
struct SwingDoor {
    Vec2 foot, normal;        // the sill's middle and the way out (world XZ)
    Real y = 0;               // the sill's height
    Real target = 0;          // degrees its leaves were last sent to
    double clearFor = 1e9;    // seconds since anyone was near
};

struct GameClock {
    double hour = 12.0;   // 0..24
};

struct DayNightConfig {
    bool enabled = true;
    float timeOfDay = -1.0f;   // [0,1) start; <0 = keep the cycle's default
    // Loop length in REAL MINUTES (the authored knob since the 30-minute
    // day); <0 = keep the default. `speed` (days per second) is the legacy
    // spelling, honoured only when dayMinutes is absent.
    float dayMinutes = -1.0f;
    float speed = -1.0f;
    float latitude = -1000.0f; // degrees north; < -90 = keep the default
    int dayOfYear = -1;        // 1..365 (season); < 1 = keep the default
    float newMoonDay = -1.0f;  // day of year of a new moon (the month); < 0 = default
    float lightPollution = -1.0f;   // downtown sky glow 0..1; < 0 = default (0.7)
    float pollutionFalloff = -1.0f; // metres past the city edge to a dark sky; < 0 = 1500
    // WEATHER policy ("dayNight": {"weather": "auto"|"off"|"clear"|"fair"|
    // "overcast"|"storm"}): -1 = unset — auto whenever the level has a
    // volumetric deck, so days differ; 0 = off (the authored cloud block
    // stands); 1 = auto (today's state from the seed and the day of year,
    // then the walk); 2..5 = a fixed state.
    int weather = -1;
    // THE CLOCK SOURCE. 0 = fixed (timeOfDay above is where the day opens);
    // 1 = real (open at the wall clock's time of day); < 0 = unset, keep the
    // cycle's default. `utcOffsetHours` <= -100 uses the machine's timezone.
    // Pair with "dayMinutes": 1440 for one-to-one with reality.
    int clockSource = -1;
    float utcOffsetHours = -1000.0f;
    // THE CLIMATE ("dayNight": {"climate": {"summer": [c, f, o, s], "winter": [...], "odds": [...] (both),
    // "prevailingFrom": deg, "windScale": x}}, ADR-0340): the odds each day's weather is drawn from, the wind's home
    bool hasClimate = false;
    WeatherClimate climate;
};

// A MARKER (ADR-0441): a named point beside a street, where a resident with the agent brain can be told to be. It
// stands in for a building's door on a level that has none (the traffic lab). STATED: a street of the road file by its
// id, a station (metres along that road's centre line) and a kerb -- "along": the kerb of the traffic running along the
// centre line; "against": of the traffic running against it -- so the road model answers with no search
// (RoadModel::frontageOn). INTERIM: a plan point `at`, which the model looks up by position (RoadModel::frontageAt).
//   "markers": [{"name": "home", "street": "s75", "station": 45, "kerb": "along"}, {"name": "south", "at": [15, -425]}]
struct CityMarker {
    std::string name;
    // what kind of place it is ("lunch", "work": a data name, never asked about by name in C++). A person who finds no
    // way to a place may choose another of the same kind (ADR-0446); empty: of no kind, never swapped. ("kind" in JSON)
    std::string kind;
    bool stated = false;          // street, station and kerb are given
    std::string street;           // the road file's street id
    double station = 0;
    int dir = 1;                  // +1: the kerb of the traffic running along the centre line; -1: against it
    double x = 0, z = 0;          // the interim point
};

// ONE RESIDENT WITH THE AGENT BRAIN (ADR-0441; docs/agent-brain-design.md section 9): where they live (a marker), what
// they have (travel.lua's traits by name; a car, parked in the kerb space nearest home), and their day: the markers
// they go round, in order, staying `minutes` at each before leaving for the next. An empty day: they stay until told.
// Before first setting out they wait at home for the minutes of the day's last stop (the stop the round comes back to).
// `intent` is the row of brain.lua's `intents` their wants are (what they do once there: stand outside, go indoors).
//   "residents": [{"name": "ana", "home": "home", "intent": "be_outside_at", "traits": [],
//                  "day": [{"at": "work", "minutes": 2}, ...]}, ...]
// SEVERAL RESIDENTS (ADR-0443): a list, each with a `name` the verbs take (`goto ana work`). Which car a resident may
// use is their HOUSEHOLD's to say (CityHousehold below), not theirs. The older single form
//   "resident": {"home": "home", "intent": "be_outside_at", "car": true, "traits": [], "day": [...]}
// still reads: one resident named "resident" in a household of their own, with one car near home when `car` is true.
struct CityResident {
    std::string name;
    std::string home;
    std::string intent;
    std::vector<std::string> traits;
    // false: they never drive (a child, a student; ADR-0490): their household's cars are not theirs to take ("drives")
    bool drives = true;
    // true: their day is their ROLE's (the city's own households, ADR-0491): the brain runs the sim's role table for
    // their agent on the sim's clock, going where it says, and `day` is not used. Made by code, never stated.
    bool roleDay = false;
    struct Stop {
        std::string at;
        double minutes = 0;
    };
    std::vector<Stop> day;
};

// A HOUSEHOLD (ADR-0443; docs/agent-brain-design.md section 12): the residents who live together and the cars they
// share. Nobody is assigned a car: whoever reaches one first takes it, and it stays where its last driver left it.
// Each car states the marker it starts near (`near`: the nearest free kerb space to that marker on foot) and may name
// the space itself as the road model names it (`space`: "s19 along 3" or "driveway 12", as a level file writes it).
// A household the city deals itself (brain_people.cpp) gives the space by its numbers instead (ADR-0755: the brain
// matched the dealt space's display name among the few spaces near the marker, and refused the whole brain when the
// dealt one was further out).
//   "households": [{"name": "east", "members": ["ana", "ben"], "cars": [{"near": "home"}]}, ...]
struct CityHousehold {
    std::string name;
    std::vector<std::string> members;
    struct Car {
        std::string near;
        std::string space;
        int driveway = -1;                  // the road model's driveway (or car park stall) it stands in
        int kerbStreet = -1, kerbDir = 0;   // ...or the kerb space: its street, its side (+1 along, -1 against)...
        uint32_t kerbIndex = 0;             // ...and its number along that side
    };
    std::vector<Car> cars;
};

struct CitySimConfig {
    // Population: explicit counts, or -1 = BY DENSITY (roads-v2.1 4c) — the
    // citysim bridge computes counts from the built nav graph's lane-km /
    // sidewalk-km, so a metropolis is busy and a hamlet is quiet from the
    // same recipe. Flat counts remain as overrides.
    // CARS THAT DRIVE ROUND FOR EVER, with nobody in them (ADR-0730): only on a level where nobody lives (the traffic
    // lab). Where people live, every car on the road is someone's trip, by the way they chose (and the buses).
    int cars = 0;
    int pedestrians = 40;
    float pedsPerKm = 6.0f;        // density mode: walkers per sidewalk-km
    // (The old driving's buses and cabs are gone, ADR-0460: busRoutes, busStops, buses, busMaxWalk, busService,
    // busCommuteShare, taxiFraction, hailChance and hailMinMetres in a level file are not read.)
    // Ceiling on EACH density-derived count. This was a literal 400 in the
    // bridge, which silently halved metro v2: its own network asks for 769
    // cars and 788 walkers, and got 400 of each (measured 2026-09-16,
    // metro_v2_density_target_prints). Kept at 400 so no existing level
    // changes; a level that wants its full density raises it.
    int maxAmbient = 400;
    // About this many agents in the full sim round the player (the K ring's radii adapt; the GPU crowd shows the
    // rest). 0: the radii as authored. For a level whose population is past what a full ring carries.
    int nearTarget = 0;
    int farTarget = 0;    // the far (V) ring held to about this many agents (0: the radii as set)
    uint32_t seed = 1;
    float hoursPerSecond = 1.0f / 3600.0f;   // sim-clock hours per real second (real time: DayNightCycle)
    // The in-world hour the level OPENS at. Agents are placed straight from
    // their schedules at this hour, so any start costs the same — a level can
    // open at 03:00 as cheaply as at midday.
    float startHour = 10.5f;
    // Draw radius for PARKED scenery cars (m). City-wide instance groups can't
    // be partially frustum-culled, so this is what keeps thousands of parked
    // bodies out of the colour and shadow passes. 0 = draw them all.
    float sceneryRadius = 450.0f;
    // How many pedestrians may hold a real Jolt capsule at once. The rest are
    // drawn and animated from the sim ghost. Bounds an O(bodies^2) separation
    // pass that was otherwise a function of how crowded downtown happened to be.
    int maxWalkerBodies = 200;
    // How far pedestrians promote INTO the drawn/simulated near tier, and fall
    // back out of it (hysteresis). What is drawn is bounded by THIS, not by the
    // population: ~350 agents stood near the player at every hour of the day on
    // metro v2 whatever the density, because beyond the demote radius an agent
    // has no render membership at all (Glenn, 2026-09-16: "it's still very
    // sparse"). Drawn count scales with AREA, so 280 -> 400 is ~2x. Near-tier
    // agents are the expensive ones (3 -> 30 us each as local density rises,
    // test_sim_scale), so this is deliberately a level knob and NOT a new
    // default: a level that wants a crowded street pays for it, agent_lab does
    // not.
    float pedPromoteRadius = 280.0f;
    float pedDemoteRadius = 350.0f;
    // THE RULE SET the driving drives by (#258): a Lua file under assets/scripts ("rules/lab.lua"). A level that names
    // one has traffic: the driving (src/apps/driving) runs on its road model and drives its `cars` and its crowd's
    // households' cars. Empty: no driving and no traffic (ADR-0461: the old driving, and the `driving` key that chose
    // between the two, are gone).
    std::string drivingRules;
    // The level file this block came from (the loader's path): the city sim keys and builds the level's built road
    // model from it (lanes/road_model_cache.h). Empty for a level not loaded from a file.
    std::string levelPath;
    // Sim tick rate for LOCAL agents (Hz). 0 = every fixed step (historical).
    // 30 halves the traffic sim's cost; poses extrapolate between ticks.
    float localHz = 0.0f;
    bool adaptiveRate = true;   // dip further while the clock is behind
    bool debugWidgets = false;           // start with the agent-state HUD on
    bool tieredAgents = false;           // P4: opt into V/K traffic tiering
    // P5: opt into the DORMANT tier below V — far agents stop being simulated
    // entirely and are rebuilt from their schedule when the player returns.
    // Requires tieredAgents (dormancy is a demotion from V).
    bool dormantAgents = false;
    bool showPlan = false;               // boot with block/lot outlines on
                                         // (plan-only demarcation levels)
    bool schedule = true;                // false: nobody keeps a day; everyone waits at home to be sent (the trip lab)
    // MARKERS AND THE RESIDENT WITH THE AGENT BRAIN (ADR-0441). `"markers"`: a list, or the name of a file beside the
    // level holding {"markers": [...]} (so two levels on the same roads share one list). `"residents"` and
    // `"households"`: the people driven by the brain and the cars they share (ADR-0443; the older `"resident"` reads as
    // one of each). None changes a lot, so none is part of the lots' bake key (lots_producer.cpp).
    std::vector<CityMarker> markers;
    std::vector<CityResident> residents;
    std::vector<CityHousehold> households;
    // THE CITY'S OWN HOUSEHOLDS, RUN BY THE BRAIN (ADR-0490; apps/citysim/brain_people.h): `"brainPeople": 630` has the
    // agent brain run whole households of the people the city's dwellings were filled with, up to that many people,
    // added to what the level states. -1 (the default since ADR-0499, the old sim's people gone): every household.
    // 0: none -- the city's people stand where they were made.
    int brainPeople = -1;
    // `"brainHouseholds": ["family", ...]`: people.lua household kinds the brain takes first, in the order named (each
    // kind's households in the seeded order), before any other (a lab of a few people that are one family: day_lab). Empty: every kind alike.
    std::vector<std::string> brainHouseholds;
    // `"followOnLoad": true`: the camera starts on the brain's first resident (`brain follow`), indoors or out -- a lab
    // that is about watching them (brain_lab, day_lab). Off (the default), the level starts on the player: with every
    // household on the brain (ADR-0499) the first resident was usually at home, and the view stayed locked on their house.
    bool followOnLoad = false;
    // `"drivableSpacesOnly": true` (ADR-0446): the brain offers its households only kerb spaces a car can drive away
    // from and back to (apps/citysim/city_brain.h). brain_lab, built before it, does not ask.
    bool drivableSpacesOnly = false;
    bool ambientBus = false;             // a test lab's ambient rotation includes the bus body (wheel_lab)
                                         // (no schedule) — the lab car keeps lapping
    // Scripted goal tables (ADR-0064): the loaded TEXT of the level's
    // `"agents"` script (an agents.lua-style file resolved by level_loader).
    // The citysim render bridge runs it at build (scripting builds only) and
    // installs its archetype tables over the built-ins. "" = built-ins.
    std::string agentScript;
    // LIGHT LOD (skyscrapers v2 M4; Glenn: "it would be good if they were all
    // using the lod system"): the distances the small-light tiers hand over,
    // level-authored in the citysim block like detailDistance. Today the
    // aviation beacons use them (BeaconLightSystem, DayNightSystem); street
    // lamps are the next tenant.
    float lightSpriteIn = 20.0f;    // the billboard is fully on beyond this (fades in over the last 60 %)
    float lightSphereOut = 35.0f;   // the near-tier glow geometry is gone beyond this (fades over the last 40 %)
    float lightRadius = 60.0f;      // point lights within this of the camera
    float lightRange = 10.0f;       // each small light's reach (a tighter pool reads sharper)
    int   lightCount = 6;           // at most this many small-light point lights
    // The street lamps' tiers (the same block; they were constants in the
    // render system's merge and the loader before): the nearest lampLightCount
    // bulbs within lampLightRadius become point lights of lampLightRange, the
    // glow shells and poles draw to lampGlowDistance, and beyond that the
    // bulb is a sprite out to the beacons' far limit.
    float lampLightRadius = 160.0f;
    int   lampLightCount = 20;
    float lampLightRange = 34.0f;
    float lampGlowDistance = 650.0f;
    // Data-driven fleet bodies (ADR-0065): the loaded TEXT of the level's
    // `"vehicles"` script (a vehicles.lua-style file resolved by level_loader).
    // The citysim render bridge runs it at build (scripting builds only) and
    // builds each instanced fleet mesh from its `vehicle.fleet` recipes. Any
    // "" = this level draws no cars (vehicles are optional content).
    std::string vehicleScript;
    // Which of the script's named fleets to draw (vehicles.lua: fleet_kit, classic, fleet_mixed); "" = its
    // default `vehicle.fleet`. From the level's citysim.fleet.
    std::string fleet;
    // Level-authored places (ADR-0066): labelled destinations (home/shop/office/
    // park/civic) the citysim bridge turns into a routable PlaceMap at build.
    // Empty for levels that don't author any (the generator emits them later).
    std::vector<AuthoredPlace> places;
    // (THE WALKS -- parks' paths, the campus quad's -- are the road model's walkways, ADR-0476: the citysim walks them
    // as walks of its lane level)
    // LOOPS to run (a sports field's track), closed polylines world XZ: the citysim's jog spots.
    std::vector<std::vector<std::array<double, 2>>> jogLoops;
    // AREAS an activity happens on (a pitch): kind, centre x z, long axis x z, half length, half width.
    struct ActivityAreaSpec { std::string kind; double cx = 0, cz = 0, ax = 1, az = 0, halfL = 0, halfW = 0; };
    std::vector<ActivityAreaSpec> activityAreas;
    // PLACES TO SIT that are not furniture (a fountain's rim, a bus shelter's bench): where, the way a sitter faces, and
    // the hip's height. A lot's spot gives it above the terrain under it (`overTerrain`); a kerb prop's seat marker gives
    // it in the world, where its model stands on the pavement (ADR-0576). Its spot tags by name, space-separated
    // ("transit": a bus stop's bench, ADR-0575).
    // A kerb prop's seat also names the prefab use it is (ADR-0576): its batch holder, copy and use, so the player
    // sitting there and the city's people are one record (the city's spot reservations). `use` -1: no prefab seat.
    struct SitSpotSpec {
        double x = 0, z = 0, faceX = 0, faceZ = 1, hip = 0.45;
        bool overTerrain = true;
        std::string tags;
        Entity holder;
        uint32_t copy = 0;
        int use = -1;
    };
    std::vector<SitSpotSpec> sitSpots;
    // THE BUS STOPS' TIMETABLES (ADR-0575): where each stop's panel is (its model's "timetable" marker, in the world)
    // and the lines that call there, by their ids in the road file
    struct StopTimetable {
        Mat4 at;
        std::vector<std::string> lines;
    };
    std::vector<StopTimetable> stopTimetables;
    // WHAT A WALKER STEPS ROUND on the pavement besides the furniture the city finds itself (ADR-0575): points along the
    // standing walls and posts of kerb props solid by their own model's shapes (a bus shelter), world x z
    std::vector<std::array<double, 2>> propObstacles;
};

// THE OPEN SIGNS in shop windows (storefronts stage 3), one 200 m cell's: the loader makes two InstanceGroups of the
// one sign mesh -- this entity's, lit, and `dark`'s, unlit -- and the citysim deals each sign (its world matrix, the
// place it belongs to as an index into CitySimConfig::places) into one or the other: lit while someone is on shift
// there and it is open. Runtime-only.
struct OpenSigns {
    Entity dark;
    std::vector<Mat4> at;
    std::vector<int> place;
    std::vector<uint8_t> lit;   // as last dealt (0xFF: not yet)
};

// Build-time street furniture (device: "place the stop lights when we build
// the city ... the simulation should use it but it shouldn't be responsible
// for where they are"). The loader plans and SPAWNS every signal pole and
// street lamp from the roads' deterministic nav graph; this component tells
// the sim where they stand. The sim animates lenses / reacts to phases only.
// The DECK a road entity's mesh actually rode (RoadDeckField), stored by the
// loader beside the Renderable. Everything placed ON a road — sim cars, parked
// cars, bay paint, signal lenses and poles — samples this, not the terrain
// the mesher carved 0.22 m under it.
struct RoadDeck {
    RoadDeckField field;
};

// The RAIL TRACKS a road entity's builder laid (rail_track.h), stored beside its RoadDeck: what the trains run on.
struct RailTracks {
    std::vector<RailTrack> tracks;
};

struct StreetFurniture {
    struct Signal {
        Vec3 base;      // pole foot (on the road deck)
        Vec3 face;      // head faces this way (toward its approaching traffic)
        bool shared = false;   // an earlier signal's pole and head (two arms on one approach): no head of its own
        // THE ARM ITS HEAD IS ATTACHED TO in the road model (attachFurniture's `signal_head`, ADR-0421): the city (an
        // index into LevelRoadModel::cities), the model junction and its arm. -1: none (a hand-made road graph, or an
        // approach no arm takes). The ids only: what the head shows is asked of the new driving's lamps there (ADR-0456).
        int city = -1, junction = -1, arm = -1;
    };
    std::vector<Signal> signalPoles;   // ("signals" is a Qt macro — editor includes this)
    std::vector<Vec3> lampHeads;  // street-lamp bulb positions (night lights)
    std::vector<Vec3> streetTrees;   // street-tree trunk feet, in their pits on the sidewalk (Scenery instances)
    Entity postGroup{};           // the loader's signal-post InstanceGroup
};

// --- Document hierarchy (stable ids + parenting) --------------------------
// Document entities (those carrying a SourceSpec) reference one another by
// stable id, not by runtime Handle. These helpers index and compose that
// graph; the editor owns it, and PLAY flattens it into world transforms at
// load (so the runtime never walks a hierarchy — see level_loader).

// The largest SourceSpec.id in the world (0 if none): nextDocumentId is +1.
uint32_t maxDocumentId(World& world);
uint32_t nextDocumentId(World& world);

// Give every SourceSpec with id == 0 a fresh unique id (e.g. a hand-authored
// level with no ids yet). Stable across a single load: assigned in iteration
// order from maxDocumentId+1.
void assignMissingDocumentIds(World& world);

// The document entity with this id, or an invalid Entity. id 0 never matches.
Entity findByDocumentId(World& world, uint32_t id);

// Local-to-world matrix for `e`, composing its local Transform with its
// ancestors' (SourceSpec.parentId chain). Unparented entities return their
// own Transform::matrix(). Cycles and missing parents terminate the walk.
Mat4 worldMatrix(World& world, Entity e);

// True if making `child` a child of `parent` would form a cycle (parent is
// child itself, or a descendant of child). Reparenting guards with this.
bool wouldCreateCycle(World& world, Entity child, Entity parent);


}  // namespace engine

#endif
