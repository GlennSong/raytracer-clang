#ifndef RAYTRACER_ENGINE_LOOSE_PHYSICS_H
#define RAYTRACER_ENGINE_LOOSE_PHYSICS_H

#include "posed_character.h"

#include <cstdint>
#include <optional>
#include <vector>

namespace engine {

class PhysicsWorld;

// WHAT PHYSICS MOVES OF ONE CHARACTER: its loose parts (what hangs from it, its nets; ADR-0826), and the solid pieces of its body
// (ADR-0827). While it moves as it plays, those are driven, and only its nets meet them. Once it is limp, or moves by its own
// muscles (ADR-0828), they are a body in the world, joined at the joints, and all the rest goes with them. Made at the first
// step, and gone with letGo.
class LoosePhysics {
public:
    // Whether there is anything of `who` for the physics to move
    static bool wants(const PosedCharacter& who);
    // The physics has just done its step to `now`: notes in `who` what that did, and sends what holds the parts to where it is
    // when the next step, of `dt`, ends. After a jump of the clip, or of the character, everything is put there instead.
    void step(PhysicsWorld& physics, PosedCharacter& who, Real now, Real dt);
    // Somebody at `from`, who goes at `velocity`, is up against it: on its feet, it is pushed the way they go
    void bump(PhysicsWorld& physics, const PosedCharacter& who, const Vec3& from, const Vec3& velocity, Real now, Real dt);
    // ...and `who` goes as it plays again
    void letGo(PhysicsWorld& physics, PosedCharacter* who);

private:
    void fall(PhysicsWorld& physics, PosedCharacter& who, Real now, Real dt);
    void pull(PhysicsWorld& physics, PosedCharacter& who, Real then, Real dt, bool taken);
    static Vec3 press(const PosedCharacter::Poise& poise, Real rights, Real gravity, Real down);
    bool keepsFeet(PosedCharacter& who, Real now, Real dt, Real gravity);
    bool lostFooting(const PosedCharacter& who, const Vec3& hips) const;
    // Off its feet (ADR-0831): it goes down, gets on with that (true: to the next part of it, which pulls elsewhere), and its
    // muscles pull towards how it holds itself meanwhile
    void goDown(PosedCharacter& who, Real now);
    bool moveDown(const PhysicsWorld& physics, PosedCharacter& who, Real now, Real dt);
    void pullDown(PhysicsWorld& physics, PosedCharacter& who, Real then, Real dt);
    void giveBack(PhysicsWorld& physics, PosedCharacter& who, Real now);
    void noteBody(PhysicsWorld& physics, PosedCharacter& who, Real now);
    void make(PhysicsWorld& physics, const PosedCharacter& who, const Holding& held);
    void note(PhysicsWorld& physics, PosedCharacter& who, const Holding& held);
    // Its pieces as bodies of the world: driven, or the limp body's
    std::vector<uint32_t> solids(const PhysicsWorld& physics, const PosedCharacter& who) const;

    bool made_ = false;
    std::vector<uint32_t> hanging_, nets_;   // PhysicsWorld's ids, per LooseParts::hanging and ::nets
    std::vector<uint32_t> driven_;    // ...per SolidBody::pieces, while they are driven; none when there is no net to meet them
    std::optional<uint32_t> body_;    // ...of the body the physics has, its parts in the order of SolidBody::pieces
    bool wasLimp_ = false;            // ...which had no muscles at the last step
    Real shaken_ = 0;                 // ...how much something has knocked it off its movement (1: just now)
    Real off_ = 0;                    // ...and how far off it was then (m, on average over its weight, sideways)
    Real stepped_ = -1;               // ...when it last put a foot out (-1: it did not)
    std::optional<Vec2> aims_;        // ...and how far off that is to land (m), while it is on its way to catch it
    Real bumped_ = -1;               // ...when somebody last walked into it (-1: nobody did)
    Real tips_ = 0;                   // ...for how long its weight has been heading off its feet
    std::optional<Real> rose_;        // ...and how fast its weight was going up a step ago (m/s)
    std::vector<BonePlace> sought_;   // ...and where its muscles last pulled towards
    Holding sent_;                    // where all of it was last sent...
    Real at_ = -1;                    // ...for this moment
    bool placed_ = true;              // ...and whether it was put there
};

}  // namespace engine

#endif
