#include "travel_lua.h"

#include "../../../engine/scripting/lua_helpers.h"
#include "../../../engine/scripting/script_vm.h"

#include <algorithm>
#include <initializer_list>

namespace engine {

namespace {

bool fail(lua_State* L, int base, std::string* err, const std::string& why) {
    lua_settop(L, base);
    if (err) *err = "travel.lua: " + why;
    return false;
}

// A {lo, hi} band of metres; absent keeps the default.
bool band(lua_State* L, int t, const char* key, Real& lo, Real& hi) {
    lua_getfield(L, t, key);
    bool ok = true;
    if (lua_istable(L, -1)) {
        lua_rawgeti(L, -1, 1);
        lua_rawgeti(L, -2, 2);
        ok = lua_isnumber(L, -2) && lua_isnumber(L, -1) && lua_tonumber(L, -2) >= 0 &&
             lua_tonumber(L, -1) > lua_tonumber(L, -2);
        if (ok) { lo = lua_tonumber(L, -2); hi = lua_tonumber(L, -1); }
        lua_pop(L, 2);
    }
    lua_pop(L, 1);
    return ok;
}

}  // namespace

bool loadTravelCatalog(ScriptVM& vm, citysim::TravelCatalog& out, std::string* err) {
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    lua_getglobal(L, "travel");
    if (!lua_istable(L, -1)) return fail(L, base, err, "no global `travel` table");
    const int tt = lua_gettop(L);
    citysim::TravelCatalog cat;
    std::vector<std::string> access;
    // the traits a row can require, one bit each of what a person has
    lua_getfield(L, tt, "traits");
    if (lua_istable(L, -1)) {
        const lua_Integer nt = luaL_len(L, -1);
        for (lua_Integer i = 1; i <= nt; ++i) {
            lua_rawgeti(L, -1, i);
            const std::string name = lua_isstring(L, -1) ? lua_tostring(L, -1) : "";
            lua_pop(L, 1);
            if (name.empty()) return fail(L, base, err, "traits[" + std::to_string(i) + "] is not a name");
            if (cat.trait(name) >= 0) return fail(L, base, err, "traits: `" + name + "` is listed twice");
            cat.traits.push_back(name);
        }
        if (cat.traits.size() > static_cast<std::size_t>(citysim::kMaxTraits))
            return fail(L, base, err, "traits lists " + std::to_string(cat.traits.size()) + "; a person holds at most " +
                                          std::to_string(citysim::kMaxTraits));
    }
    lua_pop(L, 1);
    lua_getfield(L, tt, "modes");
    if (!lua_istable(L, -1)) return fail(L, base, err, "no `modes` list");
    const lua_Integer n = luaL_len(L, -1);
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_rawgeti(L, -1, i);
        const int mt = lua_gettop(L);
        if (!lua_istable(L, mt)) return fail(L, base, err, "modes[" + std::to_string(i) + "] is not a table");
        citysim::TravelMode m;
        m.name = strField(L, mt, "name");
        if (m.name.empty()) return fail(L, base, err, "modes[" + std::to_string(i) + "] has no name");
        if (cat.find(m.name) >= 0) return fail(L, base, err, "`" + m.name + "` is listed twice");
        const std::string net = strField(L, mt, "network");
        if (net != "roads" && net != "footpaths" && net != "bus" && net != "rail")
            return fail(L, base, err, "`" + m.name + "`: network must be \"roads\", \"footpaths\", \"bus\" or \"rail\", not \"" +
                                          net + "\"");
        m.roads = net == "roads";
        if (net == "bus" || net == "rail") m.transit = net;
        // a walk's speed is the table's; a drive's minutes are the router's time for its route (ADR-0416); a ride's the
        // line's timetable (ADR-0484)
        const double kmh = numField(L, mt, "speed_kmh", 0.0);
        if (m.isTransit()) {
            if (kmh != 0.0)
                return fail(L, base, err, "`" + m.name + "`: a " + net + " way has no speed_kmh -- its minutes are the line's timetable");
            m.speed = 0;
            m.stopReach = numField(L, mt, "stop_reach_m", 800.0);
            if (!(m.stopReach > 0)) return fail(L, base, err, "`" + m.name + "`: stop_reach_m must be positive");
        } else if (m.roads) {
            if (kmh != 0.0)
                return fail(L, base, err, "`" + m.name + "`: a way on the roads has no speed_kmh -- its minutes are the "
                                              "lane router's own time at each lane's posted limit");
            m.speed = 0;
        } else {
            if (!(kmh > 0)) return fail(L, base, err, "`" + m.name + "`: speed_kmh must be positive");
            m.speed = kmh / 3.6;
        }
        // THE ESTIMATE IT IS CHOSEN BY (ADR-0689): a way on the footpaths or the roads says its detour (the route's
        // metres over the straight line's, measured), and a way on the roads its estimate_kmh (the router's time over
        // the route's metres, measured) -- never assumed
        if (!m.isTransit()) {
            m.detour = numField(L, mt, "detour", 0.0);
            if (!(m.detour >= 1.0)) return fail(L, base, err, "`" + m.name + "`: detour must be given, and at least 1");
        } else if (numField(L, mt, "detour", 0.0) != 0.0) {
            return fail(L, base, err, "`" + m.name + "`: a " + net + " way has no detour -- its walks are walking's");
        }
        const double estimateKmh = numField(L, mt, "estimate_kmh", 0.0);
        if (m.roads) {
            if (!(estimateKmh > 0)) return fail(L, base, err, "`" + m.name + "`: a way on the roads needs estimate_kmh");
            m.estimateSpeed = estimateKmh / 3.6;
        } else if (estimateKmh != 0.0) {
            return fail(L, base, err, "`" + m.name + "`: only a way on the roads has estimate_kmh");
        }
        m.startMinutes = numField(L, mt, "start_minutes", 0.0);
        m.endMinutes = numField(L, mt, "end_minutes", 0.0);
        if (m.startMinutes < 0 || m.endMinutes < 0)
            return fail(L, base, err, "`" + m.name + "`: start_minutes and end_minutes cannot be negative");
        m.setOffWaitMinutes = numField(L, mt, "set_off_wait_minutes", 0.0);
        if (m.setOffWaitMinutes < 0)
            return fail(L, base, err, "`" + m.name + "`: set_off_wait_minutes cannot be negative");
        m.ownVehicle = boolField(L, mt, "own_vehicle", false);
        m.paced = boolField(L, mt, "paced", false);
        m.weight = numField(L, mt, "weight", 1.0);
        if (!(m.weight > 0)) return fail(L, base, err, "`" + m.name + "`: weight must be positive");
        m.colour = vec3Field(L, mt, "colour", m.colour);
        // rain = { per_mm_h = x, most = y }, cold = { below_c = t, per_degree = x, most = y } (ADR-0611)
        auto weatherTable = [&](const char* key, std::initializer_list<std::pair<const char*, Real*>> fields) -> bool {
            lua_getfield(L, mt, key);
            if (lua_isnil(L, -1)) { lua_pop(L, 1); return true; }
            if (!lua_istable(L, -1)) return false;
            const int wt = lua_gettop(L);
            lua_pushnil(L);
            while (lua_next(L, wt) != 0) {   // (a field it does not know is a typo, not a silent 1)
                const std::string name = lua_type(L, -2) == LUA_TSTRING ? lua_tostring(L, -2) : std::string("?");
                lua_pop(L, 1);
                bool known = false;
                for (const std::pair<const char*, Real*>& f : fields) known = known || name == f.first;
                if (!known) return false;
            }
            for (const std::pair<const char*, Real*>& f : fields) *f.second = numField(L, wt, f.first, *f.second);
            lua_pop(L, 1);
            return true;
        };
        if (!weatherTable("rain", {{"per_mm_h", &m.rainPerMmH}, {"most", &m.rainMost}}) || !(m.rainMost > 0))
            return fail(L, base, err, "`" + m.name + "`: rain is { per_mm_h = x, most = y > 0 }");
        if (!weatherTable("cold", {{"below_c", &m.coldBelowC}, {"per_degree", &m.coldPerDegree}, {"most", &m.coldMost}}) ||
            !(m.coldMost > 0))
            return fail(L, base, err, "`" + m.name + "`: cold is { below_c = t, per_degree = x, most = y > 0 }");
        if (!weatherTable("heat", {{"above_c", &m.heatAboveC}, {"per_degree", &m.heatPerDegree}, {"most", &m.heatMost},
                                   {"sun_adds_c", &m.sunAddsC}}) ||
            !(m.heatMost > 0))
            return fail(L, base, err, "`" + m.name + "`: heat is { above_c = t, per_degree = x, most = y > 0, sun_adds_c = s }");
        if (!weatherTable("heat_pace", {{"above_c", &m.heatPaceAboveC}, {"per_degree", &m.heatPacePerDegree},
                                        {"least", &m.heatPaceLeast}}) ||
            !(m.heatPaceLeast > 0))
            return fail(L, base, err, "`" + m.name + "`: heat_pace is { above_c = t, per_degree = x, least = y > 0 }");
        if (!weatherTable("carrying", {{"per_load", &m.carryPerLoad}, {"most", &m.carryMost}}) || !(m.carryMost > 0))
            return fail(L, base, err, "`" + m.name + "`: carrying is { per_load = x, most = y > 0 }");
        lua_getfield(L, mt, "weather");
        const bool oldWeather = !lua_isnil(L, -1);
        lua_pop(L, 1);
        if (oldWeather) return fail(L, base, err, "`" + m.name + "`: `weather` is gone (ADR-0611): say `rain` and `cold`");
        access.push_back(strField(L, mt, "access"));
        m.needs = strField(L, mt, "requires");
        if (!m.needs.empty()) {
            m.needsTrait = cat.trait(m.needs);
            if (m.needsTrait < 0)
                return fail(L, base, err, "`" + m.name + "`: requires `" + m.needs + "`, which `traits` does not list");
        }
        m.longestLegMinutes = numField(L, mt, "longest_leg_minutes", 0.0);
        if (m.longestLegMinutes < 0)
            return fail(L, base, err, "`" + m.name + "`: longest_leg_minutes cannot be negative");
        m.beginsIn = strField(L, mt, "begins_in");
        cat.modes.push_back(m);
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    if (cat.modes.empty()) return fail(L, base, err, "`modes` is empty");
    // a way that needs a vehicle is reached on foot: by the row it fixes (`access`), or else by any row on the
    // footpaths, of which one at least must be open to everyone
    bool anyoneOnFoot = false;
    for (const citysim::TravelMode& m : cat.modes) anyoneOnFoot = anyoneOnFoot || (!m.roads && !m.isTransit() && !m.ownVehicle && m.needs.empty());
    for (std::size_t i = 0; i < cat.modes.size(); ++i) {
        if (cat.modes[i].ownVehicle && access[i].empty() && !anyoneOnFoot)
            return fail(L, base, err, "`" + cat.modes[i].name + "` needs a vehicle, which is reached on foot, and no row "
                                          "on the footpaths is open to everyone (give it an `access` way, or add one)");
        if (access[i].empty()) continue;
        const int a = cat.find(access[i]);
        if (a < 0) return fail(L, base, err, "`" + cat.modes[i].name + "`: access `" + access[i] + "` is not a way listed");
        if (cat.modes[static_cast<std::size_t>(a)].ownVehicle)
            return fail(L, base, err, "`" + cat.modes[i].name + "`: its access way `" + access[i] +
                                          "` needs a vehicle itself");
        cat.modes[i].access = a;
    }
    // the kinds of road: each a name and the road classes it covers, a class in one kind at most
    lua_getfield(L, tt, "road_kinds");
    if (lua_istable(L, -1)) {
        const lua_Integer nk = luaL_len(L, -1);
        for (lua_Integer i = 1; i <= nk; ++i) {
            lua_rawgeti(L, -1, i);
            const int kt = lua_gettop(L);
            const std::string at = "road_kinds[" + std::to_string(i) + "]";
            if (!lua_istable(L, kt)) return fail(L, base, err, at + " is not a table");
            citysim::RoadKind k;
            k.name = strField(L, kt, "name");
            if (k.name.empty()) return fail(L, base, err, at + " has no name");
            k.one = strField(L, kt, "one");
            k.count = boolField(L, kt, "count", false);
            lua_getfield(L, kt, "colour");
            k.hasColour = lua_istable(L, -1);
            lua_pop(L, 1);
            k.colour = vec3Field(L, kt, "colour", k.colour);
            lua_getfield(L, kt, "classes");
            if (!lua_istable(L, -1)) return fail(L, base, err, "road kind `" + k.name + "` has no `classes` list");
            const lua_Integer nc = luaL_len(L, -1);
            for (lua_Integer c = 1; c <= nc; ++c) {
                lua_rawgeti(L, -1, c);
                const std::string cn = lua_isstring(L, -1) ? lua_tostring(L, -1) : "";
                lua_pop(L, 1);
                RoadClass rc;
                if (!parseRoadClass(cn, rc))
                    return fail(L, base, err, "road kind `" + k.name + "`: `" + cn + "` is not a road class");
                if (cat.roadKindOf(rc) >= 0 || std::find(k.classes.begin(), k.classes.end(), rc) != k.classes.end())
                    return fail(L, base, err, "road class `" + cn + "` is listed twice in road_kinds");
                k.classes.push_back(rc);
            }
            lua_pop(L, 1);
            cat.roadKinds.push_back(std::move(k));
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    if (!band(L, tt, "near", cat.nearMin, cat.nearMax)) return fail(L, base, err, "`near` must be {lo, hi}, lo < hi");
    if (!band(L, tt, "far", cat.farMin, cat.farMax)) return fail(L, base, err, "`far` must be {lo, hi}, lo < hi");
    lua_settop(L, base);
    out = std::move(cat);
    return true;
}

}  // namespace engine
