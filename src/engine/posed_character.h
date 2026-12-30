#ifndef RAYTRACER_ENGINE_POSED_CHARACTER_H
#define RAYTRACER_ENGINE_POSED_CHARACTER_H

// A CHARACTER THAT MOVES (ADR-0821): a clip played on a skeleton, on meshes the renderer moves to each pose. The component
// says what plays; systems/character_system.h plays it.

#include "anim/clip.h"
#include "anim/rig_roles.h"
#include "anim/skeleton.h"
#include "components.h"
#include "world.h"

#include <memory>
#include <string>
#include <vector>

namespace engine {

class DebugDraw;
class Renderer;

struct PosedCharacter {
    std::string name;                 // its kit, for a list of who is there
    std::shared_ptr<const anim::Skeleton> skeleton;
    std::shared_ptr<const anim::Clip> clip;
    std::shared_ptr<const anim::BoneSets> sets;   // which of its bones belong together (ADR-0822); null: not sorted
    std::vector<char> asleep;         // per set: 1, its bones stay as they were modelled and nobody works them out
    std::vector<MeshHandle> meshes;   // each drawn by an entity of its own, at `at`
    Transform at;                     // its feet
    Real size = 1;                    // the file's size to life size
    Real time = 0;                    // how far into the clip it stands, and starts from (s)

    Entity capsule;                   // what others walk into; invalid: nothing
    Real capsuleMiddle = 0;           // ...its middle, above the feet
    int hips = -1;                    // ...the joint it stands under; -1: it stays at `at`

    Real shownTime = -1;              // the moment of the clip its meshes were last given (-1: none), and in which round
    long shownRound = 0;
    std::vector<char> shownAsleep;    // ...and which sets slept
    long capsuleRound = 0;
};

// Puts one of its sets to sleep, or wakes it. False: it has no such set.
bool setAsleep(PosedCharacter& who, const std::string& set, bool asleep);
// The colour a set is shown in, by its place in BoneSets::names
Vec3 setColour(int set);
// Its bones `seconds` after it began, as lines where it stands, each in its set's colour; a sleeping set's are grey
void drawBones(const PosedCharacter& who, Real seconds, DebugDraw& out);

// Its pose `seconds` after it began, as the renderer is given it (posed_mesh.h's rows)
std::vector<float> poseRows(const PosedCharacter& who, Real seconds);
// Where the middle of its capsule is then
Vec3 capsulePlace(const PosedCharacter& who, Real seconds);
// Gives its meshes that pose, if they are not in it already. True: it did.
bool showPose(PosedCharacter& who, Real seconds, Renderer& renderer);

}  // namespace engine

#endif
