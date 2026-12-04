#ifndef RAYTRACER_ENGINE_SCRIPTING_WETNESS_LUA_H
#define RAYTRACER_ENGINE_SCRIPTING_WETNESS_LUA_H

// SURFACES IN THE RAIN AS DATA (ADR-0613/0614): assets/scripts/wetness.lua -> WetBook: how the ground fills and dries
// (the weather simulation's, sky/wetness.h) and how each material looks wet (the renderer's, Renderer::WetLook).

#include "../sky/wetness.h"
#include "../../renderer/renderer.h"   // Renderer::WetLook
#include <string>

namespace engine {

struct WetBook {
    WetDrying drying;
    Renderer::WetLook look;
    bool loaded = false;
};

// Read `code` (it returns the table) into `out`. False, with `err`, when it does not read; `out` is then untouched.
bool loadWetnessSource(const std::string& code, WetBook& out, std::string* err);
// wetness.lua, read the first time it is asked for; absent or broken, the defaults (and it says so)
const WetBook& wetBook();

}  // namespace engine

#endif
