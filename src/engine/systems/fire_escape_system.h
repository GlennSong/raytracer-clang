#ifndef RAYTRACER_ENGINE_SYSTEMS_FIRE_ESCAPE_SYSTEM_H
#define RAYTRACER_ENGINE_SYSTEMS_FIRE_ESCAPE_SYSTEM_H

#include "../system.h"
#include "../../rt_math.h"
#include <cstdint>
#include <unordered_map>

namespace engine {

class PhysicsSystem;
class PhysicsWorld;
struct CityBuildings;

// THE FIRE ESCAPES AND THE BALCONIES round the player, solid: treads, landings, floors and rails (shape_grammar.h
// fireEscapeCollider, balconyCollider), whether or
// not their building's interior is streamed. Compiled with the physics hosts (CMakeLists.txt RT_PHYSICS_HOST_SOURCES).
// It was part of the LadderSystem under #ifdef RT_ENABLE_PHYSICS, in a library that never defines it: compiled out of
// every build, so the player walked through the stairs (Glenn, 2026-12-22: "you can't climb them").
class FireEscapeSystem : public System {
public:
    explicit FireEscapeSystem(PhysicsSystem& physics) : physics_(physics) {}
    void update(FrameContext& ctx) override;
    void onStop(FrameContext& ctx) override;

    static constexpr Real NEAR_M = 120.0, RELEASE_M = 170.0;

private:
    PhysicsSystem& physics_;
    std::unordered_map<std::size_t, uint64_t> bodies_;   // record index -> its body (kNoEscape: the wall has no room for one)
};

constexpr uint64_t kNoEscape = ~0ull;
// The bodies within NEAR_M of `pos` made, those beyond RELEASE_M let go. The system's work, headless-tested.
void syncFireEscapes(PhysicsWorld& world, const CityBuildings& city, const Vec3& pos, std::unordered_map<std::size_t, uint64_t>& bodies);

}  // namespace engine

#endif
