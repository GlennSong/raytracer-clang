#ifndef RAYTRACER_CITYSIM_NEEDS_LUA_H
#define RAYTRACER_CITYSIM_NEEDS_LUA_H

// A person's needs and traits from Lua (assets/scripts/needs.lua; ADR-0679): globals `needs` = { order = { names },
// <name> = { low, start = {lo, hi}, per_hour = { <activity> = r, default = r } } } and `traits` = { order = { names },
// <name> = { range = {lo, hi}, mostly = m } }. Refused (false, `err` says why) on an order without names, a name
// listed twice or with no table, a mark or a start outside 0..1, a start or range whose ends are out of order, or a
// per_hour key that names no activity.

#include "../needs.h"

#include <string>

namespace engine {
class ScriptVM;
bool loadNeedsCatalog(ScriptVM& vm, citysim::NeedsCatalog& out, std::string* err);
}  // namespace engine

#endif
