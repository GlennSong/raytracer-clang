#include "needs_lua.h"

#include "../../../engine/scripting/lua_helpers.h"
#include "../../../engine/scripting/script_vm.h"

namespace engine {

namespace {

bool fail(lua_State* L, int base, std::string* err, const std::string& why) {
    lua_settop(L, base);
    if (err) *err = "needs.lua: " + why;
    return false;
}

// {lo, hi} at `key` of the table at t, both in 0..1 when `unit`, lo <= hi. Absent keeps the defaults.
bool pair(lua_State* L, int t, const char* key, float& lo, float& hi, bool unit) {
    lua_getfield(L, t, key);
    bool ok = true;
    if (lua_istable(L, -1)) {
        lua_rawgeti(L, -1, 1);
        lua_rawgeti(L, -2, 2);
        ok = lua_isnumber(L, -2) && lua_isnumber(L, -1) && lua_tonumber(L, -1) >= lua_tonumber(L, -2);
        if (ok && unit) ok = lua_tonumber(L, -2) >= 0 && lua_tonumber(L, -1) <= 1;
        if (ok) { lo = static_cast<float>(lua_tonumber(L, -2)); hi = static_cast<float>(lua_tonumber(L, -1)); }
        lua_pop(L, 2);
    } else if (!lua_isnil(L, -1)) {
        ok = false;
    }
    lua_pop(L, 1);
    return ok;
}

}  // namespace

bool loadNeedsCatalog(ScriptVM& vm, citysim::NeedsCatalog& out, std::string* err) {
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    citysim::NeedsCatalog cat;
    lua_getglobal(L, "needs");
    if (!lua_istable(L, -1)) return fail(L, base, err, "no global `needs` table");
    const int nt = lua_gettop(L);
    const std::vector<std::string> order = stringsField(L, nt, "order");
    if (order.empty()) return fail(L, base, err, "needs.order names no meters");
    for (const std::string& name : order) {
        if (cat.need(name) >= 0) return fail(L, base, err, "needs: `" + name + "` is listed twice");
        lua_getfield(L, nt, name.c_str());
        const int t = lua_gettop(L);
        if (!lua_istable(L, t)) return fail(L, base, err, "needs." + name + " is not a table");
        citysim::NeedDef d;
        d.name = name;
        d.low = static_cast<float>(numField(L, t, "low", d.low));
        if (d.low < 0 || d.low > 1) return fail(L, base, err, "needs." + name + ".low is outside 0..1");
        if (!pair(L, t, "start", d.startLo, d.startHi, true))
            return fail(L, base, err, "needs." + name + ".start is not {lo, hi} in 0..1, lo <= hi");
        lua_getfield(L, t, "per_hour");
        if (lua_istable(L, -1)) {
            const int ph = lua_gettop(L);
            const float dflt = static_cast<float>(numField(L, ph, "default", 0.0));
            for (float& r : d.perHour) r = dflt;
            lua_pushnil(L);
            while (lua_next(L, ph) != 0) {
                const std::string key = lua_type(L, -2) == LUA_TSTRING ? lua_tostring(L, -2) : "";
                if (key != "default") {
                    int k = -1;
                    for (int a = 0; a < citysim::kActivityKinds; ++a)
                        if (key == citysim::activityKey(static_cast<citysim::Activity>(a))) k = a;
                    if (k < 0 || !lua_isnumber(L, -1))
                        return fail(L, base, err, "needs." + name + ".per_hour: `" + key + "` is not an activity with a rate");
                    d.perHour[k] = static_cast<float>(lua_tonumber(L, -1));
                }
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 2);   // (per_hour, the need's table)
        cat.needs.push_back(d);
    }
    lua_pop(L, 1);   // needs
    lua_getglobal(L, "traits");
    if (lua_istable(L, -1)) {
        const int tt = lua_gettop(L);
        for (const std::string& name : stringsField(L, tt, "order")) {
            if (cat.trait(name) >= 0) return fail(L, base, err, "traits: `" + name + "` is listed twice");
            lua_getfield(L, tt, name.c_str());
            const int t = lua_gettop(L);
            if (!lua_istable(L, t)) return fail(L, base, err, "traits." + name + " is not a table");
            citysim::TraitDef d;
            d.name = name;
            if (!pair(L, t, "range", d.lo, d.hi, false)) return fail(L, base, err, "traits." + name + ".range is not {lo, hi}, lo <= hi");
            d.mostly = static_cast<float>(numField(L, t, "mostly", 0.5 * (d.lo + d.hi)));
            if (d.mostly < d.lo || d.mostly > d.hi) return fail(L, base, err, "traits." + name + ".mostly is outside its range");
            lua_pop(L, 1);
            cat.traits.push_back(d);
        }
    }
    lua_settop(L, base);
    out = std::move(cat);
    return true;
}

}  // namespace engine
