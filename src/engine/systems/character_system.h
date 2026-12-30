#ifndef RAYTRACER_ENGINE_SYSTEMS_CHARACTER_SYSTEM_H
#define RAYTRACER_ENGINE_SYSTEMS_CHARACTER_SYSTEM_H

// Plays the characters that move (posed_character.h, ADR-0821). Before each picture their meshes are given the pose of the
// moment it shows, so they move smoothly at any frame rate; each fixed step the capsule a character is bumped into by is
// driven to where its hips are. BEFORE RenderSystem, which culls by the pose's bounds.

#include "../system.h"

namespace engine {

class PhysicsSystem;

class CharacterSystem : public System {
public:
    // `playing` false (the editor): each holds the moment its level says. `physics` may be null.
    explicit CharacterSystem(bool playing, PhysicsSystem* physics = nullptr) : playing_(playing), physics_(physics) {}
    void fixedUpdate(FrameContext& ctx) override;
    void render(FrameContext& ctx) override;
    // The capsules sent, over a step of `dt`, to where they are `seconds` after the characters began (a test steps a World itself)
    void moveCapsules(World& world, Real seconds, Real dt);

private:
    Real since(double time);   // seconds they have played at `time` on the simulation's clock

    bool playing_;
    PhysicsSystem* physics_;
    double began_ = -1;        // when the first step or picture was
};

}  // namespace engine

#endif
