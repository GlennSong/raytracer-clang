#include "roles_lua.h"

#include <algorithm>
#include <iterator>
#include <utility>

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
    static const std::pair<const char*, citysim::GoalTarget> names[] = {
        {"home", citysim::GoalTarget::Home},   {"work", citysim::GoalTarget::Work},
        {"shop", citysim::GoalTarget::Shop},   {"lunch", citysim::GoalTarget::Lunch},
        {"campus", citysim::GoalTarget::Campus}, {"activity", citysim::GoalTarget::Activity},
        {"outing", citysim::GoalTarget::Outing}};
    for (const std::pair<const char*, citysim::GoalTarget>& n : names)
        if (s == n.first) { out = n.second; return true; }
    return false;
}
bool label(const std::string& s, citysim::Activity& out) {
    static const char* names[] = {"AtHome", "Commuting", "AtWork", "Returning", "Shopping", "Outing", "Lunch"};
    for (int i = 0; i < 7; ++i)
        if (s == names[i]) { out = static_cast<citysim::Activity>(i); return true; }
    return false;
}

// THE AGENDA (ADR-0688): the list at the top of the stack, entry by entry (see roles.lua's header).
bool agendaList(lua_State* L, int t, const std::string& where, std::vector<citysim::AgendaEntry>& out, std::string* err) {
    static const char* known[] = {"go", "want", "as", "at", "firm", "fail", "name", "stay", "till", "skip_to", "loop"};
    const int n = static_cast<int>(luaL_len(L, t));
    for (int i = 1; i <= n; ++i) {
        lua_rawgeti(L, t, i);
        const int et = lua_gettop(L);
        const std::string at = where + "[" + std::to_string(i) + "]";
        if (!lua_istable(L, et)) { lua_pop(L, 1); return fail(err, at + ": not a table"); }
        lua_pushnil(L);
        while (lua_next(L, et)) {
            const std::string key = lua_type(L, -2) == LUA_TSTRING ? lua_tostring(L, -2) : "?";
            lua_pop(L, 1);
            if (std::find(std::begin(known), std::end(known), key) == std::end(known)) {
                lua_pop(L, 2);
                return fail(err, at + ": unknown word `" + key + "`");
            }
        }
        citysim::AgendaEntry e;
        e.name = str(L, et, "name");
        const std::string as = str(L, et, "as");
        if (!as.empty()) {
            if (!label(as, e.label)) { lua_pop(L, 1); return fail(err, at + ": unknown `as` `" + as + "`"); }
            e.labelGiven = true;
        }
        e.till = str(L, et, "till");
        lua_getfield(L, et, "loop");
        const bool isLoop = lua_istable(L, -1);
        if (isLoop) {
            e.kind = citysim::AgendaEntry::Kind::Loop;
            if (!agendaList(L, lua_gettop(L), at + ".loop", e.body, err)) { lua_pop(L, 2); return false; }
            if (e.till.empty()) { lua_pop(L, 2); return fail(err, at + ": a loop needs `till`"); }
        }
        lua_pop(L, 1);
        const std::string go = str(L, et, "go");
        lua_getfield(L, et, "stay");
        const bool hasStay = !lua_isnil(L, -1);
        if (lua_isnumber(L, -1)) e.hours = lua_tonumber(L, -1);
        else if (lua_isstring(L, -1)) e.till = lua_tostring(L, -1);   // stay = "<mark>": until it
        lua_pop(L, 1);
        if (!isLoop && go.empty() == !hasStay) { lua_pop(L, 1); return fail(err, at + ": an entry is a `go`, a `stay` or a `loop`"); }
        if (!go.empty()) {
            e.kind = citysim::AgendaEntry::Kind::Go;
            if (!target(go, e.target)) {
                lua_pop(L, 1);
                return fail(err, at + ": go must be home, work, shop, lunch, campus, activity or outing, not `" + go + "`");
            }
            e.want = str(L, et, "want");
            e.at = str(L, et, "at");
            e.firm = flag(L, et, "firm", false);
            e.fail = str(L, et, "fail");
        } else if (!isLoop) {
            e.kind = citysim::AgendaEntry::Kind::Stay;
            e.skipTo = str(L, et, "skip_to");
        }
        out.push_back(std::move(e));
        lua_pop(L, 1);
    }
    return true;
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
        d.roam = flag(L, t, "roam", false);
        lua_getfield(L, t, "agenda");
        if (lua_istable(L, -1)) {
            if (!agendaList(L, lua_gettop(L), "roles." + name + ".agenda", d.agenda, err)) { lua_settop(L, base); return false; }
        } else if (!d.roam) {
            lua_settop(L, base);
            return fail(err, "roles." + name + ": no `agenda`");
        }
        lua_pop(L, 1);
        {
            std::string why;
            buildDayTable(d, &why);
            if (!why.empty()) { lua_settop(L, base); return fail(err, "roles." + name + ".agenda: " + why); }
        }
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
