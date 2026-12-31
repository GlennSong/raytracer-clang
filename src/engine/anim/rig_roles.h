#ifndef RAYTRACER_ENGINE_ANIM_RIG_ROLES_H
#define RAYTRACER_ENGINE_ANIM_RIG_ROLES_H

#include "skeleton.h"

#include <map>
#include <string>
#include <vector>

namespace engine {
namespace anim {

// How a body stands on uneven ground and takes hold of things (`rigs.limbs.<kind>.stance`): degrees, seconds, and lengths
// as shares of the leg
struct StanceRules {
    Real ankle = 0, drop = 0, step = 0, lifted = 0, settle = 0, hold = 0, touches = 0, leans = 0;
};

// THE STANDARD HUMANOID (ADR-0684, #407): every person's joints named by ROLE ("hips", "thigh.L"), and each family
// of source rig's names for them -- `rigs.kinds.humanoid` and `rigs.sources.humanoid` in assets/scripts/rigs.lua,
// the rig tables every kind's joints live in (#191), the only copy (no table in C++). Code that poses a person (the
// walk, IK, ragdolls, the crowd pass) asks a RoleMap for a role's joint, never for a file's name.
struct RigTable {
    struct Role {
        std::string name;
        std::string set;     // which bone set it is in (BoneSets below); empty for a kind that has none
        bool need = false;   // a skeleton missing it is refused
        int parent = -1;     // the role it hangs from; -1: none
    };
    std::vector<Role> roles;   // parent-first
    struct Family {
        std::string prefix;
        std::map<std::string, std::string> names;   // role -> joint name (without the prefix); empty map = role names
    };
    std::map<std::string, Family> families;
    // `rigs.fits`: how a movement on one body goes onto another (fit.h)
    std::map<std::string, std::string> lineUp;               // a role whose bone is lined up first -> the one it points at
    std::map<std::string, std::vector<std::string>> sizes;   // a set whose bones slide -> the roles its size is measured along
    struct Roll {                                            // skin a hand can rest on, round a line (landing.h)
        std::vector<std::string> of;                         // whose skin
        std::string from, to;                                // the line; no `to`: up to the top of that skin
        Real begins = 0, ends = 1;
    };
    std::vector<Roll> skin;
    // `rigs.limbs`: its arms and legs (limbs.h)
    struct LimbRule {
        std::string upper, lower, end;
        Real least = 0, most = 0;   // how far its elbow or knee folds (degrees)
        bool leg = false;
    };
    std::vector<LimbRule> limbs;
    StanceRules stance;
    // `rigs.solids`: the body as solid pieces, each hanging from another (solid_body.h). Degrees.
    struct Piece {
        std::string joint;                    // the role it moves with
        Real weight = 0;                      // its share of the body's
        Vec3 middle;                          // which way it points in the middle of its range; 0: as modelled
        Real ahead = 0, aside = 0, round = 0; // how far it goes from there, either way
        Real stiff = 0;                       // what it takes to move it when the body is limp (N m)
        Real strong = 0;                      // the most its muscles pull with (N m)
        bool bare = false;                    // hair and skirts do not meet it
    };
    // ...and how it moves by its own strength (ADR-0828)
    struct Muscles {
        Real quick = 0;                       // times a second a muscle would swing, as the spring it is
        Real legs = 0;                        // how hard the legs hold the hips up, in times the body's weight
        Real upright = 0;                     // ...and from tipping over (N m)
        Real rights = 0;                      // how readily its feet press its weight back to where it should be (1/s)
        Real grips = 0;                       // how well its soles hold against turning round (friction)
        Real late = 0;                        // how long it takes to feel that it is off balance (s)
        Real reach = 0;                       // how far the hips can drop and the legs still hold them, in leg lengths
        Real back = 0;                        // from where the muscles had it to the movement itself (s)
        struct Shaken {                       // knocked off its movement, until it is steady again
            Real off = 0;                     // from how far off that is (m, on average over its weight, sideways)
            Real quick = 0;                   // `quick`, then, for all but its legs
            Real settle = 0;                  // how long it takes to be firm again (s)
        };
        Shaken shaken;
        struct Step {                         // ...and it puts a foot out, once its weight is heading off its feet
            Real from = 0, most = 0;          // the shortest one worth taking, and how far one goes at most (leg lengths)
            Real over = 0;                    // how long each foot takes (s)
            Real lift = 0;                    // how high it goes (leg lengths)
            Real round = 0;                   // twisted further than this over its feet, it steps round (degrees)
            Real opens = 0;                   // the furthest its thighs go apart, whatever it wears (degrees)
        };
        Step step;
        struct Bumped {                       // somebody walks into it, taken to weigh what it does
            Real share = 0;                   // how much of the blow of two such bodies it gets: whoever walks gives way too
            Real least = 0;                   // ...if they come at it faster than this (m/s)
            Real again = 0;                   // ...and how long until the next, if they keep on (s)
        };
        Bumped bumped;
    };
    Muscles muscles;
    std::vector<Piece> pieces;                // parent-first
    Real build = 0;                           // the body's weight for each square metre of its height squared (kg)

    bool valid() const { return !roles.empty(); }
    int roleIndex(const std::string& role) const;
};

// rigs.lua's humanoid, loaded once (an invalid table, logged, when the file or Lua is missing).
const RigTable& humanoidRig();
// One kind's joints and source families from a rigs.lua source (a module returning its table).
RigTable parseRigTable(const std::string& source, const std::string& kind, std::string* error = nullptr);

// One skeleton's joints by role.
struct RoleMap {
    std::vector<int> joints;            // per RigTable role, the skeleton index; -1 = this skeleton has none
    std::vector<std::string> missing;   // needed roles it lacks (non-empty: the character is refused)

    bool ok() const { return !joints.empty() && missing.empty(); }
    // The joint playing `role`, -1 when absent or unknown.
    int joint(const RigTable& table, const std::string& role) const;
};

RoleMap mapRoles(const RigTable& table, const Skeleton& skeleton, const std::string& family);

// ONE SKELETON'S BONES SORTED INTO SETS (ADR-0822): bones that are driven, or left alone, together. Every bone is in
// exactly one: the set of its role (`body`, `hands`, `face` in rigs.lua), or one of the character's own (character.lua).
struct BoneSets {
    std::vector<std::string> names;   // the table's sets in its order, then the character's own by name; none is empty
    std::vector<int> of;              // per skeleton joint, its set's place in `names`

    int find(const std::string& name) const;   // -1 when this skeleton has none of it
    int count(int set) const;                  // how many bones are in it
};

// `own`: each set the character has for itself -> how its bones' names begin (after the family's prefix). A role comes
// first; a bone nobody claims goes with the one it hangs from. A set of `own` that no bone is in is logged and left out.
BoneSets sortBones(const RigTable& table, const RoleMap& roles, const Skeleton& skeleton, const std::string& family,
                   const std::map<std::string, std::vector<std::string>>& own);

}  // namespace anim
}  // namespace engine

#endif
