#ifndef RAYTRACER_ENGINE_ANIM_GAZE_H
#define RAYTRACER_ENGINE_ANIM_GAZE_H

#include "rig_roles.h"
#include "skeleton.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace engine {
namespace anim {

// WHERE A CHARACTER LOOKS, AND HOW IT BLINKS (ADR-0823): the head and eyes of a finished pose turned to a point, and the lids
// shut. The numbers are assets/scripts/gaze.lua's, by role; the parser is a pure function of the file's text. Angles in
// the rules are degrees, as written there.
struct GazeRules {
    struct Share {
        std::string role;
        Real share = 0;
    };
    struct Reach {
        Real side = 0, up = 0, down = 0;
    };
    std::vector<Share> head;            // who turns, from the chest up
    Reach headReach;                    // ...as far as this from the chest
    Real leave = 0, speed = 1;
    std::vector<std::string> eyes;
    Reach eyeReach;                     // from straight ahead in the head
    Real nearest = 0, jump = 0;
    Real keep = 0, catches = 0, attention = 0;
    std::vector<Share> lids;            // ...of the eye's own turn up or down

    std::map<std::string, Vec3> shut;   // lid role -> its turn from rest, about its own axes
    Real every = 0, sway = 0, twice = 0, again = 0, shutting = 0, stays = 0, opening = 0;

    bool valid() const { return !head.empty(); }
};
GazeRules parseGazeRules(const std::string& source, std::string* error = nullptr);
const GazeRules& gazeRules();   // gaze.lua's, loaded once (invalid, logged, when the file or Lua is missing)

// The rules on one skeleton
struct GazeRig {
    struct Turns {
        int joint = -1;
        Real share = 0;
    };
    struct Lid {
        int joint = -1;
        Vec3 shut;
        Real follows = 0;
    };
    std::vector<Turns> head;            // empty: it cannot look at anything
    int chest = -1;                     // what the head's reach is measured from
    std::vector<int> eyes;
    std::vector<Lid> lids;
    Vec3 ahead, up;                     // the way the whole of it faces at rest, in the skeleton's space
    std::vector<Quat> rest;             // per joint, its turn at rest, there
};
GazeRig gazeRig(const GazeRules& rules, const RigTable& table, const RoleMap& roles, const Skeleton& skeleton,
                const Vec3& ahead = Vec3(0, 0, 1));

// How far round something is: to the side and up, in radians
struct GazeAngle {
    Real side = 0, up = 0;
};
// What a looking character carries from one moment to the next, so that head and eyes take time to arrive
struct Gaze {
    Real last = -1;                     // the moment it was last moved on (-1: never)
    GazeAngle head, headSpeed;          // the turn added to the recorded head
    std::vector<GazeAngle> eyes;        // where each eye is, from straight ahead
    Real attention = 0;                 // 0: as the clip has it .. 1: on the thing
    bool sees = false;
};
// Moves `gaze` on to `now` and turns the pose by it: towards `target` (the skeleton's space), or back to the clip's own look
// when that is null or out of reach. After a jump in time there is no glide. Joints marked in `asleep` are left alone.
void lookAt(const GazeRules& rules, const GazeRig& rig, const Skeleton& skeleton, const Vec3* target, Real now, Gaze& gaze,
            Pose& pose, const std::vector<char>& asleep = {});

// How shut someone's eyes are at `now`, 0 .. 1, from the time and who they are alone
Real blinkAt(const GazeRules& rules, Real now, uint32_t who);
// Shuts the lids that far, from wherever they are
void shutLids(const GazeRig& rig, const Skeleton& skeleton, Real amount, Pose& pose, const std::vector<char>& asleep = {});

}  // namespace anim
}  // namespace engine

#endif
