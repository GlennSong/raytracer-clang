#ifndef RAYTRACER_ENGINE_SYSTEMS_BUILDING_INTERIOR_SYSTEM_H
#define RAYTRACER_ENGINE_SYSTEMS_BUILDING_INTERIOR_SYSTEM_H

#include "../system.h"
#include "../asset_manager.h"
#include "../physics/physics_world.h"
#include "../procgen/city/building_records.h"
#include "../procgen/city/core_plan.h"   // the storey window rides the core (M5)
#include "../furniture_draw.h"   // FurnitureDrawCache
#include <nlohmann/json.hpp>
#include <array>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include <map>
#include <memory>
#include <string>
namespace engine {

class PhysicsSystem;
class World;

// Streams building INTERIORS (ADR-0080 Phase 2). A building's inside exists
// only while someone is there or arriving: the system reads the CityBuildings
// records (plan + doors + the 824 B BuildingParams regen key), decides
// "inside" (XZ in the plan, y in the prism band) and "approaching" (within
// APPROACH_M in FRONT of a door — the dot with the door normal is what makes
// walking PAST a shop not build it), and grows the interior deterministically
// with growInterior — floors, inner walls, the stairwell — plus one Jolt mesh
// body for the walkable parts. The approach trigger means floors exist before
// the threshold is crossed. Release is hysteretic (RELEASE_M from every door)
// and GPU frees are rate-limited (VulkanRenderer::removeMesh waits on the
// device — never more than one free per FREE_EVERY steps, never on a step
// that built). The terrain collider window (terrain_lod_system.cpp) is the
// pattern: bodies owned directly, one build per fixed step, the record the
// player is inside exempt from the budget.
class BuildingInteriorSystem : public System {
public:
    explicit BuildingInteriorSystem(PhysicsSystem* physics = nullptr)
        : physics_(physics) {}

    void fixedUpdate(FrameContext& ctx) override;
    void onStop(FrameContext& ctx) override;

    // Headless step for tests: the same logic as fixedUpdate with explicit
    // dependencies (no clock; renderer nullable — without it, surface maps
    // stay unbound and parts shade flat).
    void step(World& world, PhysicsWorld* phys, AssetManager& assets,
              Renderer* renderer, const Vec3& player, const Vec3* camera = nullptr);   // (`camera`: where doors are seen from)

    std::size_t residentCount() const { return resident_.size(); }

    static constexpr double APPROACH_M = 6.0;   // build when this near a door
    static constexpr double SHUT_M = 320.0;   // (past the distance full facades are drawn to)
    static constexpr double RELEASE_M = 40.0;   // free when this far from all
    static constexpr std::size_t MAX_RESIDENT = 5;
    static constexpr std::uint64_t FREE_EVERY = 120;   // steps between GPU frees
    // The storey WINDOW (skyscrapers v2 M5): a building of up to WHOLE_UP_TO
    // storeys is grown whole; a taller one streams [f - WINDOW_BELOW,
    // f + WINDOW_ABOVE) around the player's storey f (the lobby's first
    // three storeys while they are still outside), regrown when f nears an
    // edge of the window — except while riding a cab, when the arrival is
    // the moment the window catches up.
    static constexpr int WHOLE_UP_TO = 8;
    static constexpr int WINDOW_BELOW = 2;
    static constexpr int WINDOW_ABOVE = 3;
    // The storey a walker at `y` (capsule centre) stands in, 0 = ground.
    static int storeyOf(const BuildingRecord& r, Real y, Real feetDrop = 0.7);
    // The window a resident holds ([k0, k1); k1 < 0 = whole); k1 = 0 when absent.
    void residentWindow(std::size_t key, int& k0, int& k1) const;
    // How many of a record's doorways, street and balcony, are filled with a shut door just now.
    std::size_t shutDoorCount(std::size_t key) const;

private:
    struct Resident {
        std::vector<Entity> entities;
        // THE PREFABS IN IT (kit pieces stood as prefabs, prefab pieces, doors): copies drawn in batches, held by this
        // entity (prefab_batch.h PrefabBatches) and let go with the resident
        Entity holder;
        std::vector<MeshHandle> meshes;
        PhysicsBodyId body = INVALID_PHYSICS_BODY;
        int k0 = 0, k1 = -1;   // the storey window grown
        CorePlan core;         // lazily derived (the hoistway test while riding)
        bool coreKnown = false;
        std::vector<RoomLight> lights;   // its ceiling fittings' lights, each kept to its room (ADR-0365)
    };
    void build(World& world, PhysicsWorld* phys, AssetManager& assets,
               Renderer* renderer, const BuildingRecord& r, std::size_t key,
               int k0, int k1);
    // Destroys entities and the body at once; queues the GPU meshes for the
    // rate-limited free.
    void release(World& world, PhysicsWorld* phys, std::size_t key);

    PhysicsSystem* physics_ = nullptr;
    // THE DOORS SHUT (shape_grammar.h closedDoor): what stands in a building's doorways, street and balcony, while its
    // rooms are not there -- else its walls have holes to see through. A tower's rooms are only on the storeys round
    // the player, so its other storeys' balcony doors stay shut. Within SHUT_M, all of them one group a part.
    struct Shut { Mat4 at; int part; };   // a door, and what fills it: Glass, GlassLit or Door
    struct ShutDoors { int k0 = 0, k1 = 0; std::vector<Shut> doors; };   // a building's, and the residentWindow they allow for
    void shutDoors(World& world, AssetManager& assets, const struct CityBuildings& city, const Vec2& at);
    std::vector<Shut> doorsShutIn(const struct BuildingRecord& r, std::size_t key, int k0, int k1);   // ([k0, k1): residentWindow's)
    void openAllDoors(World& world, AssetManager& assets);
    std::map<std::size_t, ShutDoors> shut_;   // by record
    std::vector<std::pair<int, Entity>> shutGroups_;  // a part, and its group
    // The balcony doors of a record (they are its layout's: worked out once).
    const std::vector<BalconyDoor>& balconiesOf(const struct BuildingRecord& r, std::size_t key);
    std::unordered_map<std::size_t, std::vector<BalconyDoor>> balconies_;
    std::unordered_map<std::size_t, Resident> resident_;   // key: record index
    // Baked surface texture sets (WoodSiding, Concrete, ...), one per surface
    // id, session-lived like the loader's SurfaceTexCache. Without this bind
    // the streamed parts fell back to the in-shader procedural: the "second
    // floor texture is black / no bump / 45-degree diagonal" report.
    std::unordered_map<int, std::array<TextureHandle, 4>> surfTex_;
    // The FURNITURE KIT's meshes on the GPU (buildings M4b): one per (piece, variant, finish), uploaded on first
    // use and kept -- every resident building's instance groups draw from them.
    // PREFABS IN PLACE OF KIT PIECES (CityBuildings::prefabSwaps): the list read (kit piece -> the prefab that stands
    // in its place, and how far from the wall its middle stands; < 0: half the kit piece's depth), and what
    // dresses a stamped prefab's meshes.
    struct Swap {
        std::string prefab;
        Real back = -1;
        Real turn = 0;         // degrees about +y, on top of the kit piece's own facing (a prefab that faces the other way)
        Real widest = 0;       // > 0: a kit piece wider than this stays the kit's (a lecture hall's 4 m whiteboard)
        std::string surface;   // the prefab's marker that what stood on the kit piece now rides ("": nothing rides)
    };
    void readSwaps(const std::string& file);
    // DOORS IN THE DOORWAYS (CityBuildings::prefabDoors, building_doors.lua): which door prefab hangs where. Each
    // entry is a list of prefab names a building picks one of; an empty list leaves the doorway open.
    struct DoorChoice { std::vector<std::string> front, back, inside, insideGlass, balcony; };
    void readDoors(const std::string& file);
    const std::vector<std::string>& doorsFor(const struct BuildingRecord& r, std::vector<std::string> DoorChoice::* which) const;
    // One copy of door prefab `name`, its recipe run to fill an opening `width` x `height` (the recipe's fill_width
    // and fill_height), its sill's middle at `at`, opening toward `out`.
    bool standDoor(World& world, Entity holder, const std::string& name, const Vec3& at, const Vec2& out, Real width, Real height);
    std::string doorsFile_;
    DoorChoice doorDefault_;
    std::map<std::string, DoorChoice> doorByType_, doorByRecipe_;
    nlohmann::json doorModels_;   // models.lua, read once: a door prefab's recipe and arguments
    std::string swapsFile_;
    std::map<std::string, Swap> swaps_;
    std::shared_ptr<class ModelDresser> dresser_;   // (shared: its type is whole only in the .cpp)
    FurnitureDrawCache drawCache_;   // the kit's meshes + surface maps, shared by every resident
    std::vector<MeshHandle> freeQueue_;
    std::uint64_t stepCount_ = 0;
    std::uint64_t lastFree_ = 0;
    long tablesGeneration_ = -1;   // building_uses.lua + floor_programs.lua as last seen (hot reload)
    Real lastPlayerY_ = 0;
    bool havePlayerY_ = false;
};

}  // namespace engine

#endif
