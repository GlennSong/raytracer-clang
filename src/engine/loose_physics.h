#ifndef RAYTRACER_ENGINE_LOOSE_PHYSICS_H
#define RAYTRACER_ENGINE_LOOSE_PHYSICS_H

#include "posed_character.h"

#include <cstdint>
#include <vector>

namespace engine {

class PhysicsWorld;

// ONE CHARACTER'S LOOSE PARTS IN THE PHYSICS (ADR-0826): what hangs from it, its nets, and its body as the solid pieces those
// lie on. Made at the first step, and gone with letGo.
class LoosePhysics {
public:
    // The physics has just done its step to `now`: notes in `who.swings` what that did, and sends what holds the parts to where
    // it is when the next step, of `dt`, ends. After a jump of the clip, or of the character, everything is put there instead.
    void step(PhysicsWorld& physics, PosedCharacter& who, Real now, Real dt);
    void letGo(PhysicsWorld& physics);

private:
    void make(PhysicsWorld& physics, const PosedCharacter& who, const Holding& held);
    void note(PhysicsWorld& physics, PosedCharacter& who);

    bool made_ = false;
    std::vector<uint32_t> hanging_, nets_, solids_;   // PhysicsWorld's ids, per LooseParts::hanging, ::nets and ::solids
    Holding sent_;                    // where all of it was last sent...
    Real at_ = -1;                    // ...for this moment
    bool placed_ = true;              // ...and whether it was put there
};

}  // namespace engine

#endif
