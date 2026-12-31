#ifndef RAYTRACER_ENGINE_ANIM_POSTURE_H
#define RAYTRACER_ENGINE_ANIM_POSTURE_H

#include "limbs.h"
#include "skeleton.h"
#include "solid_body.h"

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace engine {
namespace anim {

// A POSTURE WRITTEN IN NUMBERS (ADR-0831, assets/scripts/falls.lua): how somebody holds themself, in degrees from standing
// straight with the arms down, and lengths in how long their legs are. It fits any body with the shared bones. Falling and getting
// up are made of these.
struct Posture {
    Real pelvis = 0, chest = 0, head = 0;   // tipped forward, each from upright
    Real up = 0, ahead = 0;                 // the hips, from where they are standing
    Real hop = 0;                           // 1: where the hips go higher than the legs reach, the feet leave the floor; 0: the hips stay down
    Real stands = 0;                        // 1: the legs go to where the feet are put; 0: they are as bent as they are said to be
    struct Side {
        Real armAhead = 0, armOut = 10, armTurn = 0, elbow = 10;
        Real legAhead = 0, legOut = 3, knee = 5, toes = 0;      // (stands 0)
        Real footAhead = 0, footTip = 0, kneeOut = 0;           // (stands 1; a tipped foot stands on its ball)
        Real kneels = 0;                                        // ...1: that knee is on the floor, and carries the hips
        std::vector<Real> reach;                                // per FallRules::places, how far the hand is there
    };
    Side side[2];                           // left, right
};
// Part of the way from one to the other
Posture mixed(const Posture& a, const Posture& b, Real way);

struct FallRules {
    struct Trunk {                          // a joint between the hips (0), the chest (1) and the head (2)
        std::string role;
        Real place = 0;
    };
    std::vector<Trunk> trunk;
    struct Place {                          // what a hand goes to, on the floor
        std::string name;
        Real side = 0, ahead = 0;           // to its own side of where the body stands, and ahead of that (how tall it is)
    };
    std::vector<Place> places;

    struct Phase {
        Posture posture;
        Real over = 0;                      // how long it takes to get there (s)
        Real rest = 0;                      // ...and how long it stays
        Real quick = 0;                     // how readily the muscles answer, meanwhile (times a second)
    };
    struct Way {                            // forwards, or on the back
        Phase brace, land, lie;             // in the air; from the first of it on the ground; at rest
        std::vector<Phase> rise;            // and up again
        Real place = 0;                     // where it stands up, ahead of where its hips lie (leg lengths)
    };
    Way front, back;
    Real shuts = 0, opens = 0;              // its eyes: how long they take to shut, falling, and to open, getting up (s)
    Real lands = 0;                         // its hips or chest this near the ground, and it has landed (how tall it is)
    Real lost = 0;                          // falling this long with no ground, it is put back where it began (s)
    Real grip = 0;                          // how well it grips what it falls on
    Real still = 0, waits = 0;              // it lies there once nothing moves faster (m/s), for this long (s)
    Real least = 0, most = 0;               // ...but goes on after this long at least and at most, since it landed (s)
    Real joins = 0;                         // from its last posture to its own movement (s)
    Real turns = 0;                         // the furthest it turns in one step, to face the way its movement does (radians)

    bool valid() const { return !front.rise.empty() && !back.rise.empty(); }
    const Way& way(bool onBack) const { return onBack ? back : front; }
};
// falls.lua, loaded once (not valid, and logged, when the file or Lua is missing: nobody braces or gets up)
const FallRules& fallRules();
FallRules parseFallRules(const std::string& source, std::string* error = nullptr);

// How far up it is, `since` seconds after it began: the posture, and how readily its muscles answer. `done`: it stands. It goes
// through a posture without stopping, but where it rests, or turns back.
struct Rising {
    Posture posture;
    Real quick = 0;
    bool done = false;
};
Rising risingAt(const FallRules::Way& way, Real since);

// THE GROUND A POSTURE IS HELD ON (ADR-0835), where the posture is: over the origin, facing +z. A posture says what is on the floor.
// Where that is, the ground says: a slope, or the steps of a stair.
struct Floor {
    Footing whole{true, Vec3(), Vec3(0, 1, 0)};              // as one slope: what a body lies along
    std::function<Footing(const Vec3& p)> under;             // ...and just there: what a hand, a knee or a foot is on
};
// That slope: through what was found of these, and lifted to the highest of them within `near` of `middle` (a back lies on the edges
// of the steps)
Footing slopeOf(const std::vector<Footing>& found, const Vec3& middle, Real near);

// The body held so: over the skeleton's origin, facing +z, and no joint past its range (`solid`). Everything it does not speak of
// (a face, fingers) is as modelled. No `floor`: a level one.
Pose posturePose(const FallRules& rules, const Posture& posture, const SolidBody& solid, const LimbRig& limbs, const Skeleton& skeleton,
                 const Floor* floor = nullptr);
// ...just as the numbers have it, whatever that asks of the joints
Pose writtenPose(const FallRules& rules, const Posture& posture, const SolidBody& solid, const LimbRig& limbs, const Skeleton& skeleton,
                 const Floor* floor = nullptr);

}  // namespace anim
}  // namespace engine

#endif
