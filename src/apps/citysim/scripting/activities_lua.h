#ifndef RAYTRACER_CITYSIM_ACTIVITIES_LUA_H
#define RAYTRACER_CITYSIM_ACTIVITIES_LUA_H

// The activity catalog from Lua (assets/scripts/activities.lua): global `activities` (name -> definition). See
// citysim/activities.h for the fields; an unknown site kind, tag or perform, or a refill outside 0..1, is an error, not
// a guess.

#include "../activities.h"
#include <string>

namespace engine {
class ScriptVM;
bool loadActivityCatalog(ScriptVM& vm, citysim::ActivityCatalog& out, std::string* err);
}  // namespace engine

#endif
