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
        lua_pop(L, 1);   // (per_hour)
        lua_getfield(L, t, "heat");   // (ADR-0728) { above_c, per_degree, most, not_while = { activity, ... } }
        if (lua_istable(L, -1)) {
            const int ht = lua_gettop(L);
            d.heatAboveC = static_cast<float>(numField(L, ht, "above_c", d.heatAboveC));
            d.heatPerDegree = static_cast<float>(numField(L, ht, "per_degree", d.heatPerDegree));
            d.heatMost = static_cast<float>(numField(L, ht, "most", d.heatMost));
            if (!(d.heatMost >= 1)) return fail(L, base, err, "needs." + name + ".heat.most is under 1");
            for (const std::string& key : stringsField(L, ht, "not_while")) {
                int k = -1;
                for (int a = 0; a < citysim::kActivityKinds; ++a)
                    if (key == citysim::activityKey(static_cast<citysim::Activity>(a))) k = a;
                if (k < 0) return fail(L, base, err, "needs." + name + ".heat.not_while: `" + key + "` is not an activity");
                d.heatSpares[k] = true;
            }
        } else if (!lua_isnil(L, -1)) {
            return fail(L, base, err, "needs." + name + ".heat is not a table");
        }
        lua_pop(L, 2);   // (heat, the need's table)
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

NeedsScore::NeedsScore() = default;
NeedsScore::~NeedsScore() = default;
NeedsScore::NeedsScore(NeedsScore&&) noexcept = default;
NeedsScore& NeedsScore::operator=(NeedsScore&&) noexcept = default;

bool NeedsScore::load(const std::string& activitiesCode, const std::string& needsCode, std::string* err) {
    std::unique_ptr<ScriptVM> vm = std::make_unique<ScriptVM>();
    if (!vm->doString(activitiesCode, err) || !vm->doString(needsCode, err)) return false;
    lua_State* L = luaState(*vm);
    lua_getglobal(L, "score");
    const bool fn = lua_isfunction(L, -1);
    lua_pop(L, 1);
    if (!fn) {
        if (err) *err = "needs.lua: no `score` function";
        return false;
    }
    vm_ = std::move(vm);
    return true;
}

void NeedsScore::pushPerson(const Person& p) const {
    lua_State* L = luaState(*vm_);
    lua_createtable(L, 0, 7);
    lua_pushstring(L, p.want.c_str());
    lua_setfield(L, -2, "want");
    lua_pushstring(L, p.role.c_str());
    lua_setfield(L, -2, "role");
    lua_pushnumber(L, p.hour);
    lua_setfield(L, -2, "hour");
    lua_pushnumber(L, p.free);
    lua_setfield(L, -2, "free");
    const auto table = [&](const char* key, const std::vector<std::pair<std::string, float>>& kv) {
        lua_createtable(L, 0, static_cast<int>(kv.size()));
        for (const std::pair<std::string, float>& e : kv) {
            lua_pushnumber(L, e.second);
            lua_setfield(L, -2, e.first.c_str());
        }
        lua_setfield(L, -2, key);
    };
    table("meters", p.meters);
    table("low", p.lows);
    table("traits", p.traits);
    table("recent", p.recent);
    table("weather", p.weather);
}

double NeedsScore::number(const char* table, const char* key, double def) const {
    if (!vm_) return def;
    lua_State* L = luaState(*vm_);
    const int base = lua_gettop(L);
    double out = def;
    lua_getglobal(L, table);
    if (lua_istable(L, -1)) {
        lua_getfield(L, -1, key);
        if (lua_isnumber(L, -1)) out = lua_tonumber(L, -1);
    }
    lua_settop(L, base);
    return out;
}

double NeedsScore::keep(const Person& p, const std::string& place, double def, std::string* err) const {
    if (!vm_) return def;
    lua_State* L = luaState(*vm_);
    const int base = lua_gettop(L);
    lua_getglobal(L, "keep");
    if (!lua_isfunction(L, -1)) {
        lua_settop(L, base);
        return def;
    }
    pushPerson(p);
    lua_pushstring(L, place.c_str());
    double out = def;
    if (lua_pcall(L, 2, 1, 0) != 0) {
        if (err) *err = std::string("needs.lua keep: ") + (lua_isstring(L, -1) ? lua_tostring(L, -1) : "error");
    } else if (lua_isnumber(L, -1)) {
        out = lua_tonumber(L, -1);
    }
    lua_settop(L, base);
    return out;
}

std::string NeedsScore::gap(const Person& p, std::string* err) const {
    if (!vm_) return std::string();
    lua_State* L = luaState(*vm_);
    const int base = lua_gettop(L);
    lua_getglobal(L, "gap");
    if (!lua_isfunction(L, -1)) {
        lua_settop(L, base);
        return std::string();
    }
    pushPerson(p);
    std::string out;
    if (lua_pcall(L, 1, 1, 0) != 0) {
        if (err) *err = std::string("needs.lua gap: ") + (lua_isstring(L, -1) ? lua_tostring(L, -1) : "error");
    } else if (lua_type(L, -1) == LUA_TSTRING) {
        out = lua_tostring(L, -1);
    }
    lua_settop(L, base);
    return out;
}

void NeedsScore::score(const Person& p, const citysim::ActivityCatalog& catalog, const std::vector<int>& rows,
                       std::vector<double>& out, std::string* err) const {
    out.assign(rows.size(), 0.0);
    if (!vm_) return;
    lua_State* L = luaState(*vm_);
    const int base = lua_gettop(L);
    pushPerson(p);   // (the person, once)
    const int person = lua_gettop(L);
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const int di = rows[i];
        if (di < 0 || di >= static_cast<int>(catalog.defs.size())) continue;
        lua_getglobal(L, "score");
        lua_pushvalue(L, person);
        lua_pushstring(L, catalog.defs[static_cast<std::size_t>(di)].name.c_str());
        if (lua_pcall(L, 2, 1, 0) != 0) {
            if (err) *err = std::string("needs.lua score: ") + (lua_isstring(L, -1) ? lua_tostring(L, -1) : "error");
            lua_settop(L, base);
            out.assign(rows.size(), 0.0);
            return;
        }
        out[i] = lua_isnumber(L, -1) ? lua_tonumber(L, -1) : 0.0;
        lua_pop(L, 1);
    }
    lua_settop(L, base);
}

}  // namespace engine
