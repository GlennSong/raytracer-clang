#ifndef RAYTRACER_ENGINE_POSED_CHARACTER_H
#define RAYTRACER_ENGINE_POSED_CHARACTER_H

// A CHARACTER THAT MOVES (ADR-0821): a clip played on a skeleton, on meshes the renderer moves to each pose. The component
// says what plays; systems/character_system.h plays it.

#include "anim/clip.h"
#include "anim/skeleton.h"
#include "components.h"
#include "world.h"

#include <memory>
#include <vector>

namespace engine {

class Renderer;

struct PosedCharacter {
    std::shared_ptr<const anim::Skeleton> skeleton;
    std::shared_ptr<const anim::Clip> clip;
    std::vector<MeshHandle> meshes;   // each drawn by an entity of its own, at `at`
    Transform at;                     // its feet
    Real size = 1;                    // the file's size to life size
    Real time = 0;                    // how far into the clip it stands, and starts from (s)

    Entity capsule;                   // what others walk into; invalid: nothing
    Real capsuleMiddle = 0;           // ...its middle, above the feet
    int hips = -1;                    // ...the joint it stands under; -1: it stays at `at`

    Real shownTime = -1;              // the moment of the clip its meshes were last given (-1: none), and in which round
    long shownRound = 0;
    long capsuleRound = 0;
};

// Its pose `seconds` after it began, as the renderer is given it (posed_mesh.h's rows)
std::vector<float> poseRows(const PosedCharacter& who, Real seconds);
// Where the middle of its capsule is then
Vec3 capsulePlace(const PosedCharacter& who, Real seconds);
// Gives its meshes that pose, if they are not in it already. True: it did.
bool showPose(PosedCharacter& who, Real seconds, Renderer& renderer);

}  // namespace engine

#endif
