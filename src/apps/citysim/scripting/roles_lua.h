#ifndef RAYTRACER_CITYSIM_ROLES_LUA_H
#define RAYTRACER_CITYSIM_ROLES_LUA_H

// The role catalog from Lua (assets/scripts/roles.lua): global `roles` (name -> { agenda = {...}, night_out = share,
// job = {...}, staff = {...} }, with `order` naming them). See citysim/city_roles.h for what an agenda's entries mean;
// an unknown word, place or label, an agenda that does not compile (buildDayTable), or a catalog with no catch-all
// job role, is an error, not a guess.

#include "../city_roles.h"
#include <string>

namespace engine {
class ScriptVM;
bool loadRoleCatalog(ScriptVM& vm, citysim::RoleCatalog& out, std::string* err);
}  // namespace engine

#endif
