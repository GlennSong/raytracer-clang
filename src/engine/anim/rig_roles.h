#ifndef RAYTRACER_ENGINE_ANIM_RIG_ROLES_H
#define RAYTRACER_ENGINE_ANIM_RIG_ROLES_H

#include "skeleton.h"

#include <map>
#include <string>
#include <vector>

namespace engine {
namespace anim {

// THE STANDARD HUMANOID (ADR-0684, #407): every person's joints named by ROLE ("hips", "thigh.L"), and each family
// of source rig's names for them -- `rigs.kinds.humanoid` and `rigs.sources.humanoid` in assets/scripts/rigs.lua,
// the rig tables every kind's joints live in (#191), the only copy (no table in C++). Code that poses a person (the
// walk, IK, ragdolls, the crowd pass) asks a RoleMap for a role's joint, never for a file's name.
struct RigTable {
    struct Role {
        std::string name;
        bool need = false;   // a skeleton missing it is refused
    };
    std::vector<Role> roles;   // parent-first
    struct Family {
        std::string prefix;
        std::map<std::string, std::string> names;   // role -> joint name (without the prefix); empty map = role names
    };
    std::map<std::string, Family> families;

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

}  // namespace anim
}  // namespace engine

#endif
