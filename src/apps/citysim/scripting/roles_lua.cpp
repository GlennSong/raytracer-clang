#include "roles_lua.h"

#include "../../../engine/scripting/lua_state.h"
#include "../../../engine/scripting/script_vm.h"

namespace engine {

namespace {

bool fail(std::string* err, const std::string& why) { if (err) *err = why; return false; }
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
bool flag(lua_State* L, int t, const char* key, bool def) {
    lua_getfield(L, t, key);
    const bool v = lua_isnil(L, -1) ? def : lua_toboolean(L, -1) != 0;
    lua_pop(L, 1);
    return v;
}
bool pairOf(lua_State* L, int t, const char* key, double& lo, double& hi) {
    lua_getfield(L, t, key);
    const bool ok = lua_istable(L, -1);
    if (ok) {
        lua_rawgeti(L, -1, 1); lo = lua_tonumber(L, -1); lua_pop(L, 1);
        lua_rawgeti(L, -1, 2); hi = lua_tonumber(L, -1); lua_pop(L, 1);
    }
    lua_pop(L, 1);
    return ok;
}
bool target(const std::string& s, citysim::GoalTarget& out) {
    if (s == "lunch") { out = citysim::GoalTarget::Lunch; return true; }
    if (s == "campus") { out = citysim::GoalTarget::Campus; return true; }
    if (s == "activity") { out = citysim::GoalTarget::Activity; return true; }
    return false;
}
bool label(const std::string& s, citysim::Activity& out) {
    static const char* names[] = {"AtHome", "Commuting", "AtWork", "Returning", "Shopping", "Outing", "Lunch"};
    for (int i = 0; i < 7; ++i)
        if (s == names[i]) { out = static_cast<citysim::Activity>(i); return true; }
    return false;
}

}  // namespace

bool loadRoleCatalog(ScriptVM& vm, citysim::RoleCatalog& out, std::string* err) {
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    lua_getglobal(L, "roles");
    if (!lua_istable(L, -1)) { lua_settop(L, base); return fail(err, "roles.lua: no global `roles` table"); }
    const int rt = lua_gettop(L);
    std::vector<std::string> names;
    lua_getfield(L, rt, "order");
    if (lua_istable(L, -1)) {
        const int n = static_cast<int>(luaL_len(L, -1));
        for (int i = 1; i <= n; ++i) {
            lua_rawgeti(L, -1, i);
            if (lua_isstring(L, -1)) names.push_back(lua_tostring(L, -1));
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    if (names.empty()) { lua_settop(L, base); return fail(err, "roles.lua: `roles.order` must name the roles"); }
    citysim::RoleCatalog c;
    for (const std::string& name : names) {
        lua_getfield(L, rt, name.c_str());
        if (!lua_istable(L, -1)) { lua_settop(L, base); return fail(err, "roles." + name + ": not a table"); }
        const int t = lua_gettop(L);
        citysim::ResidentRole r;
        r.name = name;
        r.nightOutShare = num(L, t, "night_out", 0);
        citysim::RoleDay& d = r.day;
        lua_getfield(L, t, "day");
        if (!lua_istable(L, -1)) { lua_settop(L, base); return fail(err, "roles." + name + ": no `day`"); }
        const int dt = lua_gettop(L);
        d.commute = flag(L, dt, "commute", true);
        d.roam = flag(L, dt, "roam", false);
        d.outingPause = num(L, dt, "outing_pause", d.outingPause);
        { const std::string om = str(L, dt, "outings"); if (!om.empty()) d.outingMenu = om; }
        d.workBeforeBreak = num(L, dt, "work_before_break", 0);
        d.errand = flag(L, dt, "errand", false);
        d.eveningMenu = str(L, dt, "evening");
        lua_getfield(L, dt, "pause");   // the break (`break` is a Lua keyword)
        if (lua_istable(L, -1)) {
            const int bt = lua_gettop(L);
            if (!target(str(L, bt, "target"), d.breakTarget)) {
                lua_settop(L, base);
                return fail(err, "roles." + name + ".day.pause: target must be lunch, campus or activity");
            }
            d.breakMenu = str(L, bt, "menu");
            const std::string lb = str(L, bt, "label");
            if (!lb.empty() && !label(lb, d.breakActivity)) {
                lua_settop(L, base);
                return fail(err, "roles." + name + ".day.pause: unknown label `" + lb + "`");
            }
            d.breakHours = num(L, bt, "hours", 0);
            d.breaksRepeat = flag(L, bt, "repeats", false);
        }
        lua_pop(L, 1);   // pause
        lua_pop(L, 1);   // day
        // job = { places = { kinds }, hours = "authored" }
        lua_getfield(L, t, "job");
        if (lua_istable(L, -1)) {
            const int jt = lua_gettop(L);
            r.job.search = true;
            lua_getfield(L, jt, "places");
            if (lua_istable(L, -1)) {
                const int n = static_cast<int>(luaL_len(L, -1));
                for (int i = 1; i <= n; ++i) {
                    lua_rawgeti(L, -1, i);
                    if (lua_isstring(L, -1)) r.job.places.push_back(lua_tostring(L, -1));
                    lua_pop(L, 1);
                }
            }
            lua_pop(L, 1);
            const std::string hours = str(L, jt, "hours");
            if (!hours.empty() && hours != "authored") {
                lua_settop(L, base);
                return fail(err, "roles." + name + ".job.hours: only \"authored\" (or none)");
            }
            r.job.authoredHours = hours == "authored";
        }
        lua_pop(L, 1);   // job
        // staff = { places = { kinds }, per_place = n, hours = "place" | { start = { lo, hi }, finish = { lo, hi } },
        //           split_over = h }
        lua_getfield(L, t, "staff");
        if (lua_istable(L, -1)) {
            const int st = lua_gettop(L);
            citysim::StaffSpec& s = r.staff;
            lua_getfield(L, st, "places");
            if (lua_istable(L, -1)) {
                const int n = static_cast<int>(luaL_len(L, -1));
                for (int i = 1; i <= n; ++i) {
                    lua_rawgeti(L, -1, i);
                    if (lua_isstring(L, -1)) s.places.push_back(lua_tostring(L, -1));
                    lua_pop(L, 1);
                }
            }
            lua_pop(L, 1);
            s.perPlace = static_cast<int>(num(L, st, "per_place", 0));
            s.splitOver = num(L, st, "split_over", s.splitOver);
            lua_getfield(L, st, "hours");
            if (lua_isstring(L, -1) && std::string(lua_tostring(L, -1)) == "place") {
                s.placeHours = true;
            } else if (lua_istable(L, -1)) {
                const int ht = lua_gettop(L);
                if (!pairOf(L, ht, "start", s.startLo, s.startHi) || !pairOf(L, ht, "finish", s.finishLo, s.finishHi)) {
                    lua_settop(L, base);
                    return fail(err, "roles." + name + ".staff.hours: { start = { lo, hi }, finish = { lo, hi } }");
                }
            } else {
                lua_settop(L, base);
                return fail(err, "roles." + name + ".staff.hours: \"place\" or { start, finish }");
            }
            lua_pop(L, 1);   // hours
            if (s.places.empty() || s.perPlace <= 0) {
                lua_settop(L, base);
                return fail(err, "roles." + name + ".staff: needs places and per_place");
            }
        }
        lua_pop(L, 1);   // staff
        // commute = { nearby = s, other_town = s, falloff_m = m, most_m = m } (ADR-0573)
        lua_getfield(L, t, "commute");
        if (lua_istable(L, -1)) {
            const int ct = lua_gettop(L);
            citysim::CommuteSpec& c = r.commute;
            c.given = true;
            c.nearby = num(L, ct, "nearby", 0);
            c.otherTown = num(L, ct, "other_town", 0);
            c.falloffM = num(L, ct, "falloff_m", 0);
            c.mostM = num(L, ct, "most_m", c.mostM);
            if (c.nearby < 0 || c.nearby > 1 || c.otherTown < 0 || c.otherTown > 1 || c.falloffM < 0 || c.mostM <= 0) {
                lua_settop(L, base);
                return fail(err, "roles." + name + ".commute: shares 0..1, falloff_m 0 or more, most_m above 0");
            }
        }
        lua_pop(L, 1);   // commute
        // side_job = { share = s, places = { kinds }, start = { lo, hi }, finish = { lo, hi }, nights = n, reach = m }
        lua_getfield(L, t, "side_job");
        if (lua_istable(L, -1)) {
            const int sj = lua_gettop(L);
            citysim::SideJobSpec& s = r.side;
            s.share = num(L, sj, "share", 0);
            lua_getfield(L, sj, "places");
            if (lua_istable(L, -1)) {
                const int n = static_cast<int>(luaL_len(L, -1));
                for (int i = 1; i <= n; ++i) {
                    lua_rawgeti(L, -1, i);
                    if (lua_isstring(L, -1)) s.places.push_back(lua_tostring(L, -1));
                    lua_pop(L, 1);
                }
            }
            lua_pop(L, 1);
            s.nights = num(L, sj, "nights", s.nights);
            s.reach = num(L, sj, "reach", s.reach);
            if (!pairOf(L, sj, "start", s.startLo, s.startHi) || !pairOf(L, sj, "finish", s.finishLo, s.finishHi) ||
                s.share <= 0 || s.share > 1 || s.places.empty() || s.nights <= 0 || s.nights > 1) {
                lua_settop(L, base);
                return fail(err, "roles." + name + ".side_job: share 0..1, places, start = { lo, hi }, finish = { lo, hi }, "
                                 "nights 0..1");
            }
        }
        lua_pop(L, 1);   // side_job
        lua_pop(L, 1);   // role
        c.roles.push_back(r);
    }
    lua_settop(L, base);
    if (const std::string wrong = c.check(); !wrong.empty()) return fail(err, "roles.lua: " + wrong);
    out = std::move(c);
    return true;
}

}  // namespace engine
