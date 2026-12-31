#ifndef RAYTRACER_ENGINE_LOOSE_PHYSICS_H
#define RAYTRACER_ENGINE_LOOSE_PHYSICS_H

#include "posed_character.h"

#include <cstdint>
#include <optional>
#include <vector>

namespace engine {

class PhysicsWorld;

// WHAT PHYSICS MOVES OF ONE CHARACTER: its loose parts (what hangs from it, its nets; ADR-0826), and the solid pieces of its body
// (ADR-0827). While it moves as it plays, those are driven, and only its nets meet them. Once it is limp they are a body in the
// world, joined at the joints, and all the rest goes with them. Made at the first step, and gone with letGo.
class LoosePhysics {
public:
    // Whether there is anything of `who` for the physics to move
    static bool wants(const PosedCharacter& who);
    // The physics has just done its step to `now`: notes in `who` what that did, and sends what holds the parts to where it is
    // when the next step, of `dt`, ends. After a jump of the clip, or of the character, everything is put there instead.
    void step(PhysicsWorld& physics, PosedCharacter& who, Real now, Real dt);
    // ...and `who` goes as it plays again
    void letGo(PhysicsWorld& physics, PosedCharacter* who);

private:
    void fall(PhysicsWorld& physics, PosedCharacter& who, Real now, Real dt);
    void noteBody(PhysicsWorld& physics, PosedCharacter& who, Real now);
    void make(PhysicsWorld& physics, const PosedCharacter& who, const Holding& held);
    void note(PhysicsWorld& physics, PosedCharacter& who, const Holding& held);
    // Its pieces as bodies of the world: driven, or the limp body's
    std::vector<uint32_t> solids(const PhysicsWorld& physics, const PosedCharacter& who) const;

    bool made_ = false;
    std::vector<uint32_t> hanging_, nets_;   // PhysicsWorld's ids, per LooseParts::hanging and ::nets
    std::vector<uint32_t> driven_;    // ...per SolidBody::pieces, while they are driven; none when there is no net to meet them
    std::optional<uint32_t> body_;    // ...of the limp body, its parts in the order of SolidBody::pieces
    Holding sent_;                    // where all of it was last sent...
    Real at_ = -1;                    // ...for this moment
    bool placed_ = true;              // ...and whether it was put there
};

}  // namespace engine

#endif
