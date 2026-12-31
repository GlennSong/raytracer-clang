#ifndef RAYTRACER_ENGINE_SYSTEMS_CHARACTER_SYSTEM_H
#define RAYTRACER_ENGINE_SYSTEMS_CHARACTER_SYSTEM_H

// Plays the characters that move (posed_character.h, ADR-0821). Before each picture their meshes are given the pose of the
// moment it shows, so they move smoothly at any frame rate; each fixed step the capsule a character is bumped into by is
// driven to where its hips are. BEFORE RenderSystem, which culls by the pose's bounds.
//
// It also shows their bones, a colour a set, and puts a set to sleep (ADR-0822): Debug > Characters, and `bones` on the
// control channel. DebugDrawSystem, later in the frame, draws the lines.

#include "../control/control_commands.h"
#include "../loose_physics.h"
#include "../posed_character.h"
#include "../system.h"

#include <utility>
#include <vector>

namespace engine {

class PhysicsSystem;

class CharacterSystem : public System {
public:
    // `playing` false (the editor): each holds the moment its level says. `physics` may be null.
    explicit CharacterSystem(bool playing, PhysicsSystem* physics = nullptr) : playing_(playing), physics_(physics) {}
    void onStart(FrameContext& ctx) override;
    void fixedUpdate(FrameContext& ctx) override;
    void render(FrameContext& ctx) override;
    // The capsules sent, over a step of `dt`, to where they are `seconds` after the characters began (a test steps a World itself)
    void moveCapsules(World& world, Real seconds, Real dt);

    // THEIR LOOSE PARTS (ADR-0826), `seconds` after the characters began, when the physics has just done its step to there: what
    // that step did to them is noted, and what they hang from is sent to where it is when the next one, of `dt`, ends.
    void moveLoose(World& world, Real seconds, Real dt);

    // THEIR BALANCE (ADR-0832) after that same step, worked out for everybody who stands
    void feelBalance(World& world, Real seconds, Real dt);

    // What `who` finds under its feet: whatever stands still, but for its own capsule. Empty without physics.
    GroundBelow groundFor(World& world, const PosedCharacter& who) const;

private:
    void weigh(PosedCharacter& who) const;   // where each of its solid pieces has the middle of its weight, once
    Real since(double time);   // seconds they have played at `time` on the simulation's clock
    std::string bonesCommand(World& world, const ControlCommand& cmd);
    std::string characterCommand(World& world, const ControlCommand& cmd);
    void drawPanel(FrameContext& ctx);

    std::vector<std::pair<Entity, LoosePhysics>> loose_;   // whose parts physics moves now

    ControlCommands::Binding bonesCmd_, characterCmd_;   // `bones`, `character`
    Real now_ = 0;             // the characters' clock at the last picture
    bool showBones_ = false;
    bool showBalance_ = false;
    bool playing_;
    PhysicsSystem* physics_;
    double began_ = -1;        // when the first step or picture was
};

}  // namespace engine

#endif
