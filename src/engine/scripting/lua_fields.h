#ifndef RAYTRACER_ENGINE_SCRIPTING_LUA_FIELDS_H
#define RAYTRACER_ENGINE_SCRIPTING_LUA_FIELDS_H

// READING A TABLE OF RULES (gaze.lua, falls.lua): the table is on top of the stack, and a field that is not there reads as
// nothing. Only for a .cpp inside RT_ENABLE_SCRIPTING.

#include "lua_state.h"

#include "../../rt_math.h"

#include <string>

namespace engine {

// The table's field on top of the stack for as long as this lives
class LuaField {
public:
    LuaField(lua_State* L, const char* name) : L_(L) {
        if (lua_istable(L, -1)) lua_getfield(L, -1, name);
        else lua_pushnil(L);
    }
    ~LuaField() { lua_pop(L_, 1); }
    LuaField(const LuaField&) = delete;
    LuaField& operator=(const LuaField&) = delete;

private:
    lua_State* L_;
};

inline Real luaNumber(lua_State* L, const char* name, Real otherwise = 0) {
    const LuaField f(L, name);
    return lua_isnumber(L, -1) ? static_cast<Real>(lua_tonumber(L, -1)) : otherwise;
}

inline std::string luaText(lua_State* L, const char* name) {
    const LuaField f(L, name);
    return lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : "";
}

// each(): with each of a list's in turn on top of the stack
template <class Each>
void eachOfLua(lua_State* L, const char* name, Each each) {
    const LuaField list(L, name);
    const lua_Integer n = lua_istable(L, -1) ? static_cast<lua_Integer>(lua_rawlen(L, -1)) : 0;
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_rawgeti(L, -1, i);
        each();
        lua_pop(L, 1);
    }
}

}  // namespace engine

#endif
