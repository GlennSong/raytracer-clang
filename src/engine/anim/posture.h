#ifndef RAYTRACER_ENGINE_ANIM_POSTURE_H
#define RAYTRACER_ENGINE_ANIM_POSTURE_H

#include "limbs.h"
#include "skeleton.h"
#include "solid_body.h"

#include <map>
#include <string>
#include <vector>

namespace engine {
namespace anim {

// A POSTURE WRITTEN IN NUMBERS (ADR-0831, assets/scripts/falls.lua): how somebody holds themself, in degrees from standing
// straight with the arms down, and lengths in how tall they stand. It fits any body with the shared bones. Falling and getting
// up are made of these.
struct Posture {
    Real pelvis = 0, chest = 0, head = 0;   // tipped forward, each from upright
    Real up = 0, ahead = 0;                 // the hips, from where they are standing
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
    struct Place {                          // what a hand goes to
        std::string name;
        bool knee = false;                  // over the knee on its side; else on the floor
        Vec3 at;                            // to its side, up, ahead; the floor's, from where the body stands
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
        Real place = 0;                     // where it stands up, ahead of where its hips lie (how tall it is)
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

// How far up it is, `since` seconds after it began: the posture, and how readily its muscles answer. `done`: it stands.
struct Rising {
    Posture posture;
    Real quick = 0;
    bool done = false;
};
Rising risingAt(const FallRules::Way& way, Real since);

// The body held so: over the skeleton's origin, facing +z. Everything it does not speak of (a face, fingers) is as modelled.
Pose posturePose(const FallRules& rules, const Posture& posture, const SolidBody& solid, const LimbRig& limbs, const Skeleton& skeleton);

}  // namespace anim
}  // namespace engine

#endif
