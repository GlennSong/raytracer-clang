#ifndef RAYTRACER_APPS_CITYSIM_WALKER_RAGDOLLS_H
#define RAYTRACER_APPS_CITYSIM_WALKER_RAGDOLLS_H

// TOWNSPEOPLE KNOCKED FLYING (Glenn, 2026-10-24: "this might also go for agents you run into, but we wouldn't
// want them all to ragdoll because I'm sure that would be stupid expensive"). A walker a car floors becomes, for a
// few seconds, a ragdoll -- physics' ten blocks (engine/block_body.h), the same kit person's skeleton put over them
// (engine/anim/kit_body.h, ADR-0767) -- thrown away from the car, and up on its feet again where it lies --
// one of at most kSlots at once; past that, the oldest gets up early. Only walkers with a physical body can be
// hit at all (the nearest few hundred), and only a hit costs anything: ten Jolt bodies a slot.

#include "../../engine/block_body.h"
#include "../../engine/anim/kit_body.h"
#include "../../engine/system.h"
#include "../../engine/physics/physics_world.h"
#include "../../engine/procgen/city/polygon.h"   // Vec2

#include <array>
#include <map>

namespace citysim {

class WalkerRagdolls {
public:
    static constexpr int kSlots = 6;

    // Throw a walker standing at `centre` (its middle), facing `facing`, at `velocity`: the person `outfit` is of body
    // type `body` (city_meshes.h kitPersonOf), `scale` of a 1.8 m one. Returns the slot
    // (the oldest is recycled when all are busy) -- or -1 without physics.
    int knock(engine::World& world, engine::AssetManager& assets, engine::PhysicsWorld& pw, int owner,
              const engine::Vec3& centre, engine::Vec2 facing, engine::Real scale, int outfit, int body,
              const engine::Vec3& velocity);
    // Each step: draw the busy slots where their bodies are; one that has lain still long enough (or been down kMaxDown s)
    // gets to its feet over kRise s, then the slot is freed and its owner told where they stand.
    struct Up { int owner; engine::Vec3 feet; };
    std::vector<Up> step(engine::World& world, engine::PhysicsWorld& pw, engine::Real dt);
    // Is this owner down in a slot now?
    bool down(int owner) const;
    // "N down: agent A torso (x y z) speed s; ..." for `knock?`
    std::string describe(engine::PhysicsWorld& pw) const;
    // Free them all (the system stopping).
    void clear(engine::World& world, engine::PhysicsWorld& pw);

private:
    struct Slot {
        engine::PhysicsWorld::RagdollId body = engine::PhysicsWorld::INVALID_RAGDOLL;
        engine::Entity drawn;                  // the one skinned mesh
        const engine::anim::KitBody* person = nullptr;
        int bodyType = 0;
        engine::anim::KitBody::Posed posed;    // as last drawn
        engine::anim::KitBody::Posed lay;      // as it lay, getting up
        engine::Real rising = -1;              // s into getting up (-1: still limp)
        engine::Vec3 feet;                     // where it will stand
        engine::Vec2 facing{0, 1};
        bool made = false;
        int owner = -1;
        engine::Real age = 0, still = 0, scale = 1;
    };
    std::array<Slot, kSlots> slots_;
    std::map<int, engine::anim::KitBody> people_;   // each person knocked so far, dressed once (outfit x body type)
    engine::AssetManager* assets_ = nullptr;   // (from knock)
    void draw(engine::World& world, Slot& s, const engine::anim::KitBody::Posed& posed);
    void stow(engine::World& world, Slot& s);
};

}  // namespace citysim

#endif
