#ifndef RAYTRACER_ENGINE_POSED_CHARACTER_H
#define RAYTRACER_ENGINE_POSED_CHARACTER_H

// A CHARACTER THAT MOVES (ADR-0821): a skeleton posed from what it plays, on meshes the renderer moves to each pose. The
// component says what plays; systems/character_system.h plays it. Its pose is built up in one place and in one order
// (poseAt, ADR-0823). `now` everywhere is the character's own clock: seconds since it began.

#include "anim/gaze.h"
#include "anim/limbs.h"
#include "anim/loose.h"
#include "anim/playing.h"
#include "anim/rig_roles.h"
#include "anim/skeleton.h"
#include "anim/solid_body.h"
#include "components.h"
#include "world.h"

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace engine {

class DebugDraw;
class Renderer;

// A clip it can play, by the kit's name for it
struct Movement {
    std::shared_ptr<const anim::Clip> clip;
    Real fade = 0;                    // how long it takes to come in over what plays (s)
    bool blinks = false;              // it has blinks of its own
};

// The first ground a ray meets on its way from `from`, `way` long. False: none.
using GroundBelow = std::function<bool(const Vec3& from, const Vec3& way, Vec3& at, Vec3& out)>;

// What of a pose goes on from the moment before: where its feet, hands, head and eyes have got to. Kept twice, because a
// character is worked out at two moments: the one that is drawn, and the end of the physics' next step, which is later.
struct Settled {
    anim::Stance stance;
    std::vector<Real> holding;        // per PosedCharacter::holds: 0, the hand goes as the clip has it .. 1: it holds on
    Real heldAt = -1;                 // the moment its hands were last moved on
    anim::Gaze gaze;
};

// Where a bone is in the world, and how it is turned
struct BonePlace {
    Vec3 at;
    Quat turned;
};

struct PosedCharacter {
    std::string name;               // its kit, for a list of who is there
    std::shared_ptr<const anim::Skeleton> skeleton;
    std::shared_ptr<const std::map<std::string, Movement>> movements;
    std::shared_ptr<const anim::BoneSets> sets;   // which of its bones belong together (ADR-0822); null: not sorted
    std::shared_ptr<const anim::GazeRig> gazeRig; // what it looks and blinks with; null: it does neither
    std::vector<anim::Playing> plays; // what it is doing, each over the ones before it
    std::vector<char> asleep;         // per set: 1, its bones stay as they were modelled and nobody works them out
    bool live = false;                // it looks and blinks (not while editing: there it holds the level's moment)
    bool watchesCamera = false;
    std::optional<Vec3> looksAt;      // the point it looks at, in the world; none: as its clip has it
    uint32_t seed = 0;                // whose blinks they are

    std::vector<MeshHandle> meshes;   // each drawn by an entity of its own, at `at`
    Transform at;                     // its feet
    Real size = 1;                    // the file's size to life size

    Entity capsule;                   // what others walk into; invalid: nothing
    Real capsuleMiddle = 0;           // ...its middle, above the feet
    int hips = -1;                    // ...the joint it stands under; -1: it stays at `at`

    std::shared_ptr<const anim::LimbRig> limbs;   // its arms and legs (ADR-0825); null: they go as the clip has them
    GroundBelow ground;               // the ground there is, in the world; none: as flat as the clip's own
    bool feelsGround = true;          // ...its feet go by it
    struct Hold {
        size_t limb = 0;              // the arm, in `limbs`
        Vec3 at, out;                 // where its palm lies, and which way that surface looks: in the world
    };
    std::vector<Hold> holds;          // what its hands are on, whenever that is in reach
    bool holdsOn = true;
    Settled shown, stepped;           // at the moment drawn, and at the end of the physics' next step

    // What physics moves of it (ADR-0826; null: nothing), and how far each of those bones is from where it is held: at the last
    // two steps, of which the picture shows `between` (0: the one before .. 1: the last). loose_physics.h writes them.
    std::shared_ptr<const anim::LooseParts> parts;
    struct Drift {
        Vec3 slid;                    // in the held bone's own space, the file's metres
        Quat turned;
    };
    struct Swing {
        Drift before, after;
    };
    std::vector<Swing> swings;        // each net's joints, strand by strand, then each that hangs; empty: nobody moves them,
                                      // and they go as the clip has them
    Real between = 1;
    bool loose = true;                // false: they go as the clip has them, whoever moves them

    // ITS BODY AS SOLID PIECES (ADR-0827; null: none). Limp, the physics has all of it: it falls from where it was, and how it
    // is posed is where its pieces are.
    std::shared_ptr<const anim::SolidBody> solid;
    bool limp = false;
    // By its MUSCLES (ADR-0828) the physics has it as well, but every joint pulls towards what it plays. Limp comes first, and
    // knocked off its feet it goes limp by itself.
    bool muscled = false;
    bool takenByPhysics() const { return solid != nullptr && !solid->pieces.empty() && (limp || muscled); }
    struct Fallen {
        anim::Pose pose;              // what no piece moves (fingers, a face) is so: as it plays now, or did when it went limp
        std::vector<BonePlace> before, after;   // each piece's joint in the world, at the last two steps...
        std::vector<BonePlace> next;  // ...and where it is at the next, if nothing stops it
        Real at = 0;                  // the moment of `after`
        std::vector<uint32_t> bodies; // the physics' own, one a piece: the ground is not among them
    };
    std::optional<Fallen> fallen;     // from the first step the physics has it: loose_physics.h writes it
    // From where its muscles had it back to what it plays: how far off each joint was, which wears away
    struct Back {
        std::vector<Quat> turned;     // per joint, in its own space
        Vec3 slid;                    // the first piece's, in its parent's space
        Real from = 0, over = 0;      // seconds
        Real left(Real now) const { return over > 0 ? 1 - smoothstep01(std::clamp((now - from) / over, Real(0), Real(1))) : 0; }
    };
    std::optional<Back> back;
    std::vector<Mat4> bones;         // its last pose: where each bone is, in the skeleton's space
    Real shownAt = -1;                // the moment its meshes were last given (-1: none)...
    bool jumped = false;              // ...and whether something has changed at a stroke since
    Real capsuleAt = -1;              // the moment its capsule was last sent to (-1: none, it is put there)
};

// Plays the movement of that name from its start, over what plays now: with the whole body, or with some of its sets (a
// layer). It fades in unless `fades` is false. One that moves the hips begins where they are and facing as they do. False, and nothing changes,
// when it has no such movement or set.
bool playMovement(PosedCharacter& who, const std::string& name, const std::vector<std::string>& sets, Real now, bool fades = true);
// Its layers go out again, and what is under them is seen
void stopLayers(PosedCharacter& who, Real now, bool fades = true);
// Puts one of its sets to sleep, or wakes it. False: it has no such set.
bool setAsleep(PosedCharacter& who, const std::string& set, bool asleep);

// ITS POSE: what it plays, then elbows and knees inside their limits, feet on the ground and hands on what they hold
// (ADR-0825), then where it looks, then its blinks (ADR-0823), then its loose parts, which physics moves (ADR-0826). Moves all
// of that on to `now`, leaves the pose in `bones`, and drops what no longer shows of what it plays. Once it has fallen, all but
// the last is where its solid pieces are.
const std::vector<Mat4>& poseAt(PosedCharacter& who, Real now);

// WHERE ITS SOLID PIECES ARE, AND ITS LOOSE PARTS HELD, at `now`, the end of the physics' next step (ADR-0826), in the world.
// Moves `stepped` on to `now` and nothing else.
struct Holding {
    struct Net {
        std::vector<Vec3> knots;      // where each would be, did nothing move it (netKnots)
        std::vector<Quat> turns;      // ...and how each joint would be turned
        Quat turned;                  // how what it is fixed to is turned from upright
    };
    std::vector<Net> nets;            // per LooseParts::nets
    std::vector<BonePlace> hinges;    // per LooseParts::hanging, turned as if it hung as it was made. One on a net goes with
                                      // where that net was last
    std::vector<BonePlace> solids;    // per SolidBody::pieces, its joint
};
Holding holdingAt(PosedCharacter& who, Real now);
// It has gone limp at `now`: its pose from here on is where its pieces are, which are now there and would be at `next`
void beginFall(PosedCharacter& who, Real now, const std::vector<BonePlace>& there, const std::vector<BonePlace>& next);
// Where what it plays has each of its solid pieces at `now`, though the physics has them (ADR-0828): what its muscles pull
// towards. Moves `stepped` on, and what no piece moves goes as it plays.
std::vector<BonePlace> soughtAt(PosedCharacter& who, Real now);
// The physics lets it go at `now`, and it plays on from the pose it is in
void endFall(PosedCharacter& who, Real now);
// How far the lower of its feet is down, as the physics has them: 1 on the ground .. 0 in the air (StanceRules::lifted)
Real footDown(const PosedCharacter& who);
// How far each of that net's joints is from where it is held, with its knots at `now`
std::vector<PosedCharacter::Drift> driftsOf(const PosedCharacter& who, size_t net, const Holding::Net& held, const std::vector<Vec3>& now);
// That pose as the renderer is given it (posed_mesh.h's rows)
std::vector<float> poseRows(PosedCharacter& who, Real now);
// Gives its meshes that pose, if they are not in it already. True: it did.
bool showPose(PosedCharacter& who, Real now, Renderer& renderer);
// Its last pose's bones as lines where it stands, each in its set's colour; a sleeping set's are grey
void drawBones(const PosedCharacter& who, DebugDraw& out);
// The colour a set is shown in, by its place in BoneSets::names
Vec3 setColour(int set);

// Where the middle of its capsule is at `now`
Vec3 capsulePlace(const PosedCharacter& who, Real now);
// Did something it plays go back to its beginning at a stroke between the two moments (Clip::hold)
bool leapt(const PosedCharacter& who, Real from, Real to);

}  // namespace engine

#endif
