#ifndef RAYTRACER_ENGINE_POSED_CHARACTER_H
#define RAYTRACER_ENGINE_POSED_CHARACTER_H

// A CHARACTER THAT MOVES (ADR-0821): a skeleton posed from what it plays, on meshes the renderer moves to each pose. The
// component says what plays; systems/character_system.h plays it. Its pose is built up in one place and in one order
// (poseAt, ADR-0823). `now` everywhere is the character's own clock: seconds since it began.

#include "anim/balance.h"
#include "anim/footwork.h"
#include "anim/gaze.h"
#include "anim/limbs.h"
#include "anim/loose.h"
#include "anim/playing.h"
#include "anim/posture.h"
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
    bool takenByPhysics() const { return solid != nullptr && !solid->pieces.empty() && (limp || muscled || down); }
    // KNOCKED OFF ITS FEET (ADR-0831; none: it stands): its muscles hold it braced as it goes over, give as it lands, and are at
    // ease while it lies; then it gets up, and goes on with what it plays. Moments; -1: not yet.
    struct Down {
        Real since = 0;               // it began to fall
        Real landed = -1;             // the first of it met the ground
        Real held = 0;                // the last moment something was under it
        Real calm = 0;                // for how long nothing of it has moved
        bool back = false;            // it is on its back
        Real rises = -1;              // it began to get up...
        anim::Standing stands;        // ...here (in the skeleton's space; `by` is on the ground there)
        anim::Footing slope;          // ...on ground that goes like this, taken as one slope (from `stands`, facing as it does)
    };
    std::optional<Down> down;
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
        bool steps = false;           // its feet are not off: they get there by stepping (`footwork`)
        Real left(Real now) const { return over > 0 ? 1 - smoothstep01(std::clamp((now - from) / over, Real(0), Real(1))) : 0; }
    };
    std::optional<Back> back;
    // ITS BALANCE at the end of the physics' last step (ADR-0832; none: it is off its feet, or nobody has worked it out). What it
    // plays is taken to be balanced, though a recording rarely is to the centimetre and a dancer leans on purpose. So what counts
    // is how far its weight is heading from where that would take it, laid out from where what it plays leans.
    struct Poise {
        anim::Balance is, plays;      // as its body is, and as what it plays would have it. The same, unless the physics has it
        Vec2 leans;                   // where in its footprint what it plays has its weight: at most StanceRules::leans of the way out
        Vec2 dot;                     // ...and where its weight is heading, from there
        Real inside = 0;              // how far that is inside its footprint (m; below 0: outside, and only a step helps)
        Real spread = 0;              // how far its soles press from the middle of them (m): what it can hold against turning with
        Vec3 ground = Vec3(0, 1, 0);  // the way the ground its soles press on faces, on average
        Vec3 drives;                  // how what it plays speeds its weight up and slows it down (m/s2)...
        BonePlace hips;               // ...and has its hips, in the world
        Vec2 off() const { return dot - leans; }   // how far its weight is heading from where what it plays takes it
    };
    std::optional<Poise> poise;
    std::vector<Vec3> heavy;          // per solid piece, the middle of its weight, in its joint's space (the file's metres);
                                      // empty: the physics has not been asked yet
    anim::Footwork footwork;          // where on the floor its movement goes on, since it was pushed off its spot (ADR-0830)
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
// ...with its hips over there (the world's; as high as they can be with its feet where they belong): it leans, and does not slide
std::vector<BonePlace> soughtOver(PosedCharacter& who, Real now, const Vec3& hips);
// The physics lets it go at `now`, and it plays on from the pose it is in
void endFall(PosedCharacter& who, Real now);
// It has to put a foot out to stay up: from `now` its movement goes on `by` further over the floor (in the world), the foot that
// catches it first. No foot lands further from the other one than its thighs open. Returns how far it goes on: less than that, where
// its legs stop it. None: there is no ground there to step on, or neither foot gets anywhere.
std::optional<Vec3> stepAside(PosedCharacter& who, const Vec3& by, Real now);
// ...which it steers until it lands: `by` further still, or as much of that as its legs let it. Returns that.
Vec3 aimStep(PosedCharacter& who, const Vec3& by, Real now);
// ...and what it stands on meanwhile: the outline round the soles of its other foot that touch the ground (empty: they do not)
Poly2 standsWhileStepping(const PosedCharacter& who, const Vec3& by, Real now);
// It was twisted round by `by` (radians, about the upright) and steps round with it
void stepRound(PosedCharacter& who, Real by, Real now);
// What it does while it is `down`, and how readily its muscles answer (times a second)
anim::Rising downAt(const PosedCharacter& who, Real now);
// Which of its solid pieces is its chest, and the way that faces, as the physics has it (in the world)
size_t chestOf(const PosedCharacter& who);
Vec3 chestFaces(const PosedCharacter& who);
// It has lain long enough at `now`, and gets up from where its pieces are
void beginRising(PosedCharacter& who, Real now);
// It is on its feet at `now`, and steps back into what it plays
void standUp(PosedCharacter& who, Real now);
// ...and is still doing so. Its feet are where it got up, not where that has them, so it is held as while it gets up
bool joinsAgain(const PosedCharacter& who, Real now);
// A step round towards the way its movement faces, if it does not yet
void faceAgain(PosedCharacter& who, Real now);
// How far the lower of its feet is down, as the physics has them: 1 on the ground .. 0 in the air (StanceRules::lifted)
Real footDown(const PosedCharacter& who);
// Its balance at `now`, the end of a step of `dt`: none while it is down, getting up or limp. Changes nothing of it.
std::optional<PosedCharacter::Poise> poiseAt(const PosedCharacter& who, Real now, Real dt, Real gravity);
// ...drawn on the ground: its footprint white, where what it plays leans grey, and its dot green inside the footprint and red outside
void drawPoise(const PosedCharacter& who, DebugDraw& out);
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
