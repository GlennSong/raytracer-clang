#ifndef RAYTRACER_APPS_CITYSIM_CITY_NEAR_H
#define RAYTRACER_APPS_CITYSIM_CITY_NEAR_H

// THE CITY'S CARS AROUND THE PLAYER (ADR-0716; was the near tier, ADR-0447/0448).
//
// ONE TRUTH FOR WHERE A CAR IS: the driving's record. Every car the driving drives is a lane car, near the player as far
// from it: it moves along its lane, and its kinematic box (CityPhysicsSystem) goes with it, so the player and the
// player's car collide with it. (Until ADR-0716 the cars nearest the player were Jolt cars a controller steered, their
// poses written back into the driving: two copies of each car, which drifted apart -- a car shoved off its lane froze
// in the driving's record for 45 minutes, and the walkers at ci_town's j29 waited on it.)
//
// Physics has a car only when something outside the driving acts on it:
//   - THE PLAYER TAKES IT (VehicleSystem's key; the household loses it), and GIVES IT BACK (#293): once the player is
//     out and it has stopped, its Jolt car goes and the household has it again where it stands.
//   - THE PLAYER'S CAR STRIKES IT, closing faster than the rule set's `struck_at`: the driving makes it a wreck where it
//     stands (Driving::strike), as any crash between drivers; it is cleared after wreck_seconds.
// Horns the driving sounds are played from the lane cars near the player.

#include "../../engine/audio/audio_engine.h"
#include "../../engine/event_bus.h"
#include "../../engine/system.h"
#include "../driving/driving.h"
#include "city_car.h"

#include <memory>
#include <string>
#include <vector>

namespace engine {
class PhysicsSystem;
class ScriptVM;
struct VehicleSpec;
}  // namespace engine

namespace citysim {

class CityRenderSystem;
class CityPhysicsSystem;

// A car the player left is given back to its household once it is slower than this (m/s): not while it rolls (#293).
constexpr engine::Real kGiveBackBelow = 0.5;

// THE DRIVABLE SPEC OF A FLEET SLOT: its recipe from vehicles.lua in its paint (the car the player takes is built the
// same way: city_vehicles.cpp). False, with the reason, when the slot has none or the recipe fails.
// `vehicles`: a VM with vehicles.lua loaded already (openVehiclesLibrary), for many slots at once; null: one is made.
bool slotVehicleSpec(const CityRenderSystem& city, int slot, engine::VehicleSpec& spec, std::string* recipe,
                     std::string* why, engine::ScriptVM* vehicles = nullptr);
std::unique_ptr<engine::ScriptVM> openVehiclesLibrary(std::string* why);

struct NearCounts {
    uint32_t taken = 0, givenBack = 0;   // household cars the player took, and gave back (#293)
    uint32_t struck = 0;                 // driven cars the player's car struck hard enough to wreck (ADR-0716)
    uint32_t bumps = 0;                  // ...touches below that
    uint32_t hornsPlayed = 0;            // horns sounded by lane cars near the player (played where there is sound)
};

class CityNearSystem : public engine::System {
public:
    CityNearSystem(CityRenderSystem& city, engine::PhysicsSystem& physics) : city_(city), physics_(physics) {}

    void onStart(engine::FrameContext& ctx) override;        // the strike listener; the `near`, `things?`, `crosswalks?` verbs
    void fixedUpdate(engine::FrameContext& ctx) override;    // giving back, horns
    void onStop(engine::FrameContext& ctx) override;
    void update(engine::FrameContext& ctx) override;   // `near key`: the key to get in or out, pressed

    const NearCounts& counts() const { return counts_; }
    void useBoxes(CityPhysicsSystem* boxes) { boxes_ = boxes; }

private:
    CityRenderSystem& city_;
    engine::PhysicsSystem& physics_;
    engine::World* world_ = nullptr;
    CityPhysicsSystem* boxes_ = nullptr;   // useBoxes: the lane cars' kinematic boxes
    NearCounts counts_;
    bool pressEnter_ = false;   // `near key`: VehicleSystem's own get-in/get-out press on the next frame
    engine::AudioClipHandle hornClip_;
    std::vector<engine::Entity> taken_;   // household cars the player has (to give back when left)
    engine::EventBus::Subscription onCollision_;   // the player's car against a lane car's box
    void soundHorns(engine::FrameContext& ctx, const driving::Driving& d);
    void giveBack(engine::World& world);
};

}  // namespace citysim

#endif
