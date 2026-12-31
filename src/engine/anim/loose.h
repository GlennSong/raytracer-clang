#ifndef RAYTRACER_ENGINE_ANIM_LOOSE_H
#define RAYTRACER_ENGINE_ANIM_LOOSE_H

#include "limbs.h"
#include "rig_roles.h"
#include "skeleton.h"

#include <string>
#include <vector>

namespace engine {
namespace anim {

struct SkinnedMesh;

// A CHARACTER'S LOOSE PARTS (ADR-0826): bones that no clip needs to move, because physics does. What kind of loose each set of
// bones is, and its numbers, are the character's own (`sets` in character.lua); here they are put on its skeleton. The
// physics is PhysicsWorld's, and systems/character_system.h joins the two.

// `hangs` of a set: each of its bones is a part that swings from what it is fixed to, such as a zip's pull. Degrees.
struct HangRule {
    Vec3 away{0, 0, 1};               // out from what lies behind it, in the model's own space as it was modelled
    Real behind = 0, lift = 90, side = 45;   // how far it goes towards that, out from it, and to either side
    Real damping = 0.1;               // 0: it swings for ever .. 1: not once past the middle
};

struct HangingBone {
    int joint = -1;
    Vec3 along, away;                 // from its hinge to its tip, and out from what is behind it: in the joint's own space
    Real length = 0;                  // to its tip (the file's metres)
    Real behind = 0, lift = 0, side = 0;     // radians
    Real damping = 0;
};
// `joint`'s part as its skin has it at rest. No length: it has no skin.
HangingBone hangingBone(const HangRule& rule, int joint, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes);

// `soft` of a set: its bones are the knots of a net. Either strands, each hanging from one bone of the body (locks of hair:
// a bone, its child, and so on), or rows that go round the body, one under the other (a skirt). Every knot springs back
// towards where it was modelled, is tied to its neighbours, and is kept out of the body's solids. Metres are the world's.
struct SoftRule {
    std::vector<std::string> rows;    // how the names of each row's bones begin, from the top; the number after that says
                                      // which is beside which. Empty: strands
    Real spring = 3, tip = 3;         // how many times a second a knot would swing about its place, alone: at the top, at the tip
    Real strays = 0;                  // the furthest a knot gets from there, for each metre it is down its strand; 0: as far as
                                      // it likes
    Real sinks = -1;                  // rows only, of a tight skirt: each row is held taut, straight over the gap between two
                                      // legs (tighten), and no knot gets further inwards from there (m). Below 0: it is loose
    Real damping = 4;                 // how much of its movement past the body's is lost (per second)
    std::vector<std::string> on;      // which of the body's solid pieces it lies on and is pushed by (roles); empty: all but
                                      // the bare ones (solid_body.h)
    Real thick = 0.01;                // how far the middle of the net stays off those
    Real along = 0;                   // how much the ties down a strand give (PhysicsWorld::SoftPart::Tie::give)...
    Real across = 0, bend = -1;       // ...those to its neighbours in the row, and those that keep a strand straight; below
                                      // 0: there are none
    bool shaped = true;               // the shape it was modelled in is how it hangs under its own weight
};

struct SoftNet {
    SoftRule rule;
    bool round = false;               // its strands are side by side, the last beside the first
    struct Strand {
        std::vector<int> joints;      // from the top
        Vec3 top, tip;                // where a round net goes on above the first, and any past the last: in that joint's space
    };
    std::vector<Strand> strands;      // all as long as one another where they are `round`

    // The skin a round net lies on. Each point is under a patch of it, and moves as all skin does, with several bones at once:
    // where a leg folds, it is not where any one of them would have it.
    struct Under {
        struct Corner {               // of the patch
            int strand = 0, row = 0;
            Real share = 0;           // how much of what is straight over the point is that corner's
        };
        Corner over[3];
        Real off = 0;                 // how far out from it the patch is, as modelled (the file's metres)
        struct Pull {
            int joint = -1;
            Real share = 0;
            Vec3 at, out;             // where it is and which way it faces, in that joint's space
        };
        std::vector<Pull> pulls;
    };
    std::vector<Under> skin;

    // ITS KNOTS, strand by strand: a round net's top, which goes with the body; the joints; the tip. A strand by itself goes
    // with the body by its first joint.
    size_t first() const { return round ? 1 : 0; }   // which knot of a strand its first joint is
    size_t knots(const Strand& s) const { return first() + s.joints.size() + 1; }
};
// The net of the bones `joints`. No strands, and the reason logged, when they do not make one.
SoftNet softNet(const SoftRule& rule, const std::vector<int>& joints, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes);
// Pulls a tight net straight where its joints have been carried by the legs: each below the one above it, and each row out until
// none of it lies further in from the line between the two beside it than it was modelled, as a band round two poles. (Only
// joints that hang from the same one.)
void tighten(const SoftNet& net, const Skeleton& skeleton, Pose& pose);
// Pushes the joints of a round net out until all of it is as far off the skin under it as it was modelled. (Only joints that
// hang from none of the net's own. Turning them as the net then lies closed a fold a little, and let skin out in the dance.)
void clearSkin(const SoftNet& net, const Skeleton& skeleton, Pose& pose);
// Where its knots are when its joints are at `bones`
std::vector<Vec3> netKnots(const SoftNet& net, const std::vector<Mat4>& bones);
// How each of its joints is turned from where the net is held, strand by strand, with its knots at `now` in place of `held`
std::vector<Quat> netTurns(const SoftNet& net, const std::vector<Vec3>& held, const std::vector<Vec3>& now);

// All that is loose of one character
struct LooseParts {
    std::vector<HangingBone> hanging;
    std::vector<SoftNet> nets;
    bool empty() const { return hanging.empty() && nets.empty(); }
    std::vector<char> joints(const Skeleton& skeleton) const;   // per joint: 1, it is one of theirs
};

}  // namespace anim
}  // namespace engine

#endif
