#ifndef RAYTRACER_ENGINE_SCRIPTING_VEHICLE_SPEC_H
#define RAYTRACER_ENGINE_SCRIPTING_VEHICLE_SPEC_H

#include "../../rt_math.h"
#include "../physics/physics_world.h"   // PhysicsWorld::VehicleConfig
#include "../player/seat_geometry.h"    // SeatGeometry
#include "../world.h"                    // Entity, World
#include "../vehicle_damage.h"            // DamageRule
#include "../vehicle_fuel.h"              // FuelRule
#include <memory>
#include <string>
#include <vector>
#include <string>

struct lua_State;

namespace engine {

class ScriptVM;
class AssetManager;
struct RenderMesh;

// The data a `vehicle.*` Lua recipe returns (ADR-0059): a body mesh + material
// intent and the physics handling config. The Lua authoring mirrors flora/gun;
// this is the C++ side the host reads back.
struct VehicleSpec {
    std::shared_ptr<RenderMesh> body;
    Vec3 albedo{0.70, 0.12, 0.12};
    float metallic = 0.6f;
    float roughness = 0.35f;
    PhysicsWorld::VehicleConfig config;

    // Extra body meshes that need their OWN material — transparent glass, the
    // matte cabin interior — because a Renderable carries one material and glass
    // needs opacity < 1. `mesh.car` returns these as separate parts precisely so
    // the body stays opaque and the glass can be see-through; merging them into
    // `body` (the old path) forced the glass opaque and you saw a solid panel.
    struct Part {
        std::shared_ptr<RenderMesh> mesh;
        Vec3 albedo{1, 1, 1};        // white: hue rides the mesh's vertex colours
        float metallic = 0.0f;
        float roughness = 0.5f;
        float opacity = 1.0f;
        Vec3 emission{0, 0, 0};
        int panel = -1;              // the moving panel it rides (panels[]), -1: fixed to the chassis
    };
    std::vector<Part> parts;
    // THE WHEEL as it is drawn (the spec's wheel.mesh, true size, its axle on x, its outer face toward +x); each wheel
    // on the car's -x side is the same one turned about. None: the engine's plain cylinder.
    std::shared_ptr<RenderMesh> wheelMesh;
    // THE MOVING PANELS (ADR-0352): a door, the hood, the trunk -- each turning about its hinge (chassis frame; a
    // positive turn of `openDeg` about `axis` opens it). Parts name the panel they ride.
    struct Panel {
        std::string name;
        Vec3 pivot{0, 0, 0};
        Vec3 axis{0, 1, 0};
        float openDeg = 0.0f;
        Vec3 centre{0, 0, 0};        // the panel's middle (where its E prompt sits)
        Vec3 lo{0, 0, 0}, hi{0, 0, 0};   // its box (chassis frame): what a touch is measured against
        float mass = 20.0f;              // kg, once it comes off
        Vec3 slide{0, 0, 0};             // chassis-frame travel at fully open (a bus's plug door slides; ADR-0356)
    };
    std::vector<Panel> panels;
    // its damage tuning (ADR-0355): the spec's `damage` table (vehicles.lua KIT_DAMAGE), else the defaults
    DamageRule damage;
    // its tank (ADR-0357): the spec's `fuel` table (vehicles.lua KIT_FUEL), else the defaults
    FuelRule fuel;
    // its cargo space (ADR-0358): the spec's `cargo = { lo = {x,y,z}, hi = {x,y,z}, panel = "trunk" }`, chassis frame
    bool hasCargo = false;
    Vec3 cargoLo{0, 0, 0}, cargoHi{0, 0, 0};
    std::string cargoPanel;   // empty: open to the sky

    // Named lamp mount points from the recipe's `lights` array — the same marker
    // format citysim's traffic already uses, so one generator feeds both. Names
    // are "headlight_l/r" and "taillight_l/r"; the prefix picks the end and the
    // trailing l/r picks the indicator side. Empty means "use chassis corners".
    struct LampMarker {
        std::string name;
        Vec3 pos{0, 0, 0};
    };
    std::vector<LampMarker> lights;

    // Where the occupant's hip goes. `mesh.car` publishes this alongside the lamp
    // markers as "driver_seat"; hasDriverSeat distinguishes "at the origin" from
    // "not supplied", which would otherwise put the driver in the boot.
    Vec3 driverSeat{0, 0, 0};
    bool hasDriverSeat = false;
    // `open_seat = true`: nothing round the rider (a convertible; every two-wheeler is): a crash throws them. `seat =
    // { grip = {x,y,z}, foot = {x,y,z}, lean = deg, bars = true, pedals = true }`: the rider's hands and feet about the
    // hip (the left ones; SeatGeometry's car by default)
    bool openSeat = false;
    SeatGeometry seat;
    // `pedals = true`: legs, not an engine (a bicycle) -- no engine note; the freewheel and the tyres instead
    bool pedalled = false;

    // The suspension the wheels get (the street rig unless the recipe's `suspension` says otherwise) and
    // whether the drivetrain is a part-time 4x4 the driver switches (`drive = "4wd"`).
    Real suspensionMin = PhysicsWorld::kStreetSuspensionMin;
    Real suspensionMax = PhysicsWorld::kStreetSuspensionMax;
    Real suspensionFrequency = PhysicsWorld::kStreetSuspensionFrequency;
    Real suspensionDamping = PhysicsWorld::kStreetSuspensionDamping;
    Real suspensionRestDrop = PhysicsWorld::kStreetSuspensionRestDrop;
    bool partTime4wd = false;
};

// Run a `vehicle.*` recipe in `vm` (which must already have openProcgenLibrary
// AND the vehicles.lua library loaded, so the global `vehicle` table exists) and
// read the returned spec table into `out`. Sets the `seed` global first. Returns
// false (with `err` filled, if non-null) on a script error or a malformed return.
// UNVERIFIED: the Lua submodule can't be fetched here, so this hasn't compiled.
bool loadVehicleSpec(ScriptVM& vm, const std::string& recipe, uint32_t seed,
                     VehicleSpec& out, std::string* err = nullptr);

// The one handling reader (item 23, #117): the handling table at stack index `t` -- chassis, mass, engine,
// brakes, grip, drivetrain, gearbox, suspension, wheels -- into `out.config` and its rig and drivetrain flags.
// loadVehicleSpec reads a recipe's spec with it, and the city reads each fleet slot's `handling` with it.
void readVehicleHandling(lua_State* L, int t, VehicleSpec& out);

// The DRIVABLE CATALOGUE (vehicles.lua `vehicle.drivable`): what the player can pick and drop. `drive` is
// "fwd" | "rwd" | "awd" | "4wd" (part-time). The VM must have vehicles.lua loaded.
struct DrivableEntry { std::string recipe, label, drive; bool quick = false; };   // quick: the one key's vehicle (M)
bool loadDrivableCatalogue(ScriptVM& vm, std::vector<DrivableEntry>& out, std::string* err = nullptr);
// "4WD (part-time, Z)" style text for a drive code.
std::string driveLabel(const std::string& drive);

// Spawn a drivable vehicle entity from a spec: Transform + PrevTransform, a
// Renderable (body uploaded via `assets`), and a Vehicle component — VehicleSystem
// then creates the Jolt vehicle and brings it to life. Returns the new entity.
Entity spawnVehicle(World& world, AssetManager& assets, const VehicleSpec& spec,
                    const Vec3& position, Real yawDegrees);
// ...the same onto an entity that already exists (its Transform, PrevTransform and Renderable replaced, a Vehicle and
// its part entities added): a thing in the world that BECOMES a drivable car, as a household's car of the city does
// when the player takes it (ADR-0445), rather than one put in its place.
void makeVehicle(World& world, AssetManager& assets, const VehicleSpec& spec, Entity e, const Vec3& position,
                 Real yawDegrees);

}  // namespace engine

#endif
