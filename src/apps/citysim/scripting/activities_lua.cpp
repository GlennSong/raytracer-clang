#include "activities_lua.h"

#include "../../../engine/scripting/lua_state.h"
#include "../../../engine/scripting/script_vm.h"

#include <algorithm>
#include <map>

namespace engine {

namespace {

std::string str(lua_State* L, int t, const char* key) {
    lua_getfield(L, t, key);
    std::string s = lua_isstring(L, -1) ? lua_tostring(L, -1) : "";
    lua_pop(L, 1);
    return s;
}
double num(lua_State* L, int t, const char* key, double def) {
    lua_getfield(L, t, key);
    const double v = lua_isnumber(L, -1) ? lua_tonumber(L, -1) : def;
    lua_pop(L, 1);
    return v;
}
bool flag(lua_State* L, int t, const char* key) {
    lua_getfield(L, t, key);
    const bool v = lua_toboolean(L, -1) != 0;
    lua_pop(L, 1);
    return v;
}
// {lo, hi} pair field
bool pair(lua_State* L, int t, const char* key, double& lo, double& hi) {
    lua_getfield(L, t, key);
    bool ok = true;
    if (lua_istable(L, -1)) {
        lua_rawgeti(L, -1, 1); lo = lua_tonumber(L, -1); lua_pop(L, 1);
        lua_rawgeti(L, -1, 2); hi = lua_tonumber(L, -1); lua_pop(L, 1);
    } else if (!lua_isnil(L, -1)) ok = false;
    lua_pop(L, 1);
    return ok;
}
std::vector<std::string> strings(lua_State* L, int t, const char* key) {
    std::vector<std::string> out;
    lua_getfield(L, t, key);
    if (lua_isstring(L, -1)) out.push_back(lua_tostring(L, -1));
    else if (lua_istable(L, -1)) {
        const int n = static_cast<int>(luaL_len(L, -1));
        for (int i = 1; i <= n; ++i) {
            lua_rawgeti(L, -1, i);
            if (lua_isstring(L, -1)) out.push_back(lua_tostring(L, -1));
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    return out;
}
bool knownSite(const std::string& k) {
    if (citysim::isAreaSiteKind(k)) return true;   // a pitch, a lawn, a plaza, the beach, its shore, a playground: the one list
    static const char* kinds[] = {"cafe", "restaurant", "bar", "club", "shop", "supermarket", "civic", "park", "library", "teaching", "quad",
                                  "field", "office", "seat", "bed", "stand", "loop", "watch", "street", "side_job"};
    for (const char* x : kinds) if (k == x) return true;
    return false;
}
// sorted keys of a table at the top of the stack (Lua iteration order is not stable; the catalog's must be)
std::vector<std::string> keys(lua_State* L, int t) {
    std::vector<std::string> ks;
    lua_pushnil(L);
    while (lua_next(L, t)) {
        if (lua_type(L, -2) == LUA_TSTRING) ks.push_back(lua_tostring(L, -2));
        lua_pop(L, 1);
    }
    std::sort(ks.begin(), ks.end());
    return ks;
}
bool fail(std::string* err, const std::string& why) { if (err) *err = why; return false; }

}  // namespace

bool loadActivityCatalog(ScriptVM& vm, citysim::ActivityCatalog& out, std::string* err) {
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    citysim::ActivityCatalog c;
    lua_getglobal(L, "activities");
    if (!lua_istable(L, -1)) { lua_settop(L, base); return fail(err, "activities.lua: no global `activities` table"); }
    const int at = lua_gettop(L);
    // ORDER: an `order` array names them in the order they are listed (the C++ catalog's); otherwise sorted names
    std::vector<std::string> names = strings(L, at, "order");
    if (names.empty()) names = keys(L, at);
    // (a row the order leaves out was dropped without a word: breakfast, 2026-12-17. Every row is in it.)
    for (const std::string& k : keys(L, at))
        if (k != "order" && std::find(names.begin(), names.end(), k) == names.end()) {
            lua_settop(L, base);
            return fail(err, "activities." + k + ": not in activities.order (a row left out of the order is never loaded)");
        }
    for (const std::string& name : names) {
        if (name == "order") continue;
        lua_getfield(L, at, name.c_str());
        if (!lua_istable(L, -1)) { lua_settop(L, base); return fail(err, "activities." + name + ": not a table"); }
        const int dt = lua_gettop(L);
        citysim::ActivityDef d;
        d.name = name;
        d.sites = strings(L, dt, "sites");
        for (const std::string& k : d.sites)
            if (!knownSite(k)) { lua_settop(L, base); return fail(err, "activities." + name + ": unknown site kind `" + k + "`"); }
        for (const std::string& tg : strings(L, dt, "tags")) {
            const uint32_t b = citysim::spotTagFromName(tg);
            if (!b) { lua_settop(L, base); return fail(err, "activities." + name + ": unknown tag `" + tg + "`"); }
            d.tags |= b;
        }
        for (const std::string& tg : strings(L, dt, "exclude")) {
            const uint32_t b = citysim::spotTagFromName(tg);
            if (!b) { lua_settop(L, base); return fail(err, "activities." + name + ": unknown tag `" + tg + "` in exclude"); }
            d.exclude |= b;
        }
        if (!pair(L, dt, "hours", d.hourLo, d.hourHi) || !pair(L, dt, "minutes", d.minutesLo, d.minutesHi) ||
            !pair(L, dt, "distance", d.distLo, d.distHi)) {
            lua_settop(L, base);
            return fail(err, "activities." + name + ": hours / minutes / distance must be { lo, hi }");
        }
        d.nearest = static_cast<int>(num(L, dt, "nearest", 0));
        d.walkersOnly = flag(L, dt, "walkers_only");
        d.inShift = flag(L, dt, "in_shift");
        d.anyHourByName = flag(L, dt, "any_hour_by_name");
        d.bringOwnEighths = static_cast<int>(num(L, dt, "bring_own_eighths", 0));
        d.carries = num(L, dt, "carries", 0);
        if (d.carries < 0) { lua_settop(L, base); return fail(err, "activities." + name + ": carries is a number of loads, 0 or more"); }
        { const std::string from = str(L, dt, "from");
          if (!from.empty() && from != "home" && from != "here") { lua_settop(L, base); return fail(err, "activities." + name + ": from is home or here"); }
          d.fromHome = from == "home"; }
        const std::string pf = str(L, dt, "perform");
        if (pf.empty() || pf == "inside") d.perform = citysim::Perform::Inside;
        else if (pf == "outside") d.perform = citysim::Perform::Outside;
        else if (pf == "spot") d.perform = citysim::Perform::Spot;
        else if (pf == "wander") d.perform = citysim::Perform::Wander;
        else if (pf == "roam") d.perform = citysim::Perform::Roam;
        else { lua_settop(L, base); return fail(err, "activities." + name + ": unknown perform `" + pf + "`"); }
        if (d.sites.empty()) { lua_settop(L, base); return fail(err, "activities." + name + ": no sites"); }
        // ON A BOARD: ride = { kind = "skateboard" | "scooter", pace = { lo, hi } } (times walking speed)
        lua_getfield(L, dt, "ride");
        if (lua_istable(L, -1)) {
            const int rt = lua_gettop(L);
            const std::string kind = str(L, rt, "kind");
            if (!citysim::rideFromName(kind, d.ride) || d.ride == citysim::Ride::None) {
                lua_settop(L, base);
                return fail(err, "activities." + name + ": ride.kind is skateboard or scooter, not `" + kind + "`");
            }
            if (!pair(L, rt, "pace", d.paceLo, d.paceHi) || d.paceLo < 0.5 || d.paceHi < d.paceLo || d.paceHi > 5) {
                lua_settop(L, base);
                return fail(err, "activities." + name + ": ride.pace = { lo, hi }, 0.5..5 times walking");
            }
        }
        lua_pop(L, 1);   // ride
        // A GROUP: roles = { { name, n, speed = { lo, hi }, zone }, ... }, min_players, gather_minutes, swap_at, during
        lua_getfield(L, dt, "roles");
        if (lua_istable(L, -1)) {
            const int rt = lua_gettop(L);
            const int nr = static_cast<int>(luaL_len(L, rt));
            for (int i = 1; i <= nr; ++i) {
                lua_rawgeti(L, rt, i);
                const int ri = lua_gettop(L);
                citysim::RoleDef r;
                r.name = str(L, ri, "name");
                r.n = static_cast<int>(num(L, ri, "n", 1));
                pair(L, ri, "speed", r.speedLo, r.speedHi);
                r.zone = static_cast<int>(num(L, ri, "zone", -1));
                const std::string ps = str(L, ri, "pose");
                if (ps.empty() || ps == "stand") r.pose = citysim::Pose::Stand;
                else if (ps == "sit_ground") r.pose = citysim::Pose::SitGround;
                else if (ps == "lie") r.pose = citysim::Pose::Lie;
                else { lua_settop(L, base); return fail(err, "activities." + name + ": unknown pose `" + ps + "`"); }
                // idle = "talk" | { "talk", "listen", ... }
                lua_getfield(L, ri, "idle");
                if (lua_type(L, -1) == LUA_TSTRING) r.idles.push_back(lua_tostring(L, -1));
                else if (lua_istable(L, -1)) {
                    const lua_Integer ni = static_cast<lua_Integer>(lua_rawlen(L, -1));
                    for (lua_Integer k = 1; k <= ni; ++k) {
                        lua_rawgeti(L, -1, k);
                        if (lua_type(L, -1) == LUA_TSTRING) r.idles.push_back(lua_tostring(L, -1));
                        lua_pop(L, 1);
                    }
                }
                lua_pop(L, 1);
                d.roles.push_back(r);
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);
        d.minPlayers = static_cast<int>(num(L, dt, "min_players", 0));
        d.gatherMinutes = num(L, dt, "gather_minutes", 20);
        d.swapAt = num(L, dt, "swap_at", 0);
        d.during = str(L, dt, "during");
        // formation = "roam" | "circle" | "pair" | "spread", radius
        const std::string fm = str(L, dt, "formation");
        if (fm.empty() || fm == "roam") d.formation = citysim::Formation::Roam;
        else if (fm == "circle") d.formation = citysim::Formation::Circle;
        else if (fm == "pair") d.formation = citysim::Formation::Pair;
        else if (fm == "spread") d.formation = citysim::Formation::Spread;
        else { lua_settop(L, base); return fail(err, "activities." + name + ": unknown formation `" + fm + "`"); }
        d.radius = num(L, dt, "radius", 0);
        d.spacing = num(L, dt, "spacing", 0.75);
        // WHAT IT REFILLS (ADR-0680): refills = { <meter> = amount (0..1), ... }, the meters needs.lua names
        lua_getfield(L, dt, "refills");
        if (lua_istable(L, -1)) {
            const int ft = lua_gettop(L);
            for (const std::string& k : keys(L, ft)) {
                const double v = num(L, ft, k.c_str(), -1);
                if (v < 0 || v > 1) { lua_settop(L, base); return fail(err, "activities." + name + ".refills." + k + ": an amount 0..1"); }
                d.refills.push_back({k, v});
            }
            std::sort(d.refills.begin(), d.refills.end());   // (a fixed order, whatever the table's)
        } else if (!lua_isnil(L, -1)) {
            lua_settop(L, base);
            return fail(err, "activities." + name + ".refills: a table of meter = amount");
        }
        lua_pop(L, 1);
        d.forRoles = strings(L, dt, "only_for");   // (`for` is Lua's own word)
        d.notForRoles = strings(L, dt, "not_for");
        d.first = flag(L, dt, "first");
        if (d.perform == citysim::Perform::Roam && d.roles.empty()) {
            lua_settop(L, base);
            return fail(err, "activities." + name + ": a roaming group needs its roles");
        }
        c.defs.push_back(d);
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    lua_settop(L, base);
    out = std::move(c);
    return true;
}

}  // namespace engine
