#include "city_roles.h"

#include "../../log.h"
#include "../../engine/script_assets.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../../engine/scripting/script_vm.h"
#include "scripting/roles_lua.h"
#endif

#include <algorithm>
#include <cstdio>
#include <map>

namespace citysim {

namespace {


// A mark's event: the clock reading that ends a stay or starts a branch from home (CitySim::restEvents).
bool markEvent(const std::string& mark, GoalEvent& out) {
    if (mark == "shift_start") out = GoalEvent::DepartWork;
    else if (mark == "shift_end") out = GoalEvent::DepartHome;
    else if (mark == "evening") out = GoalEvent::Evening;
    else if (mark == "evening_end") out = GoalEvent::EveningOver;
    else return false;
    return true;
}

// What a go is doing on the way (its `as` when not given), and what the stay after it is doing.
Activity goLabel(GoalTarget t) {
    switch (t) {
        case GoalTarget::Work: return Activity::Commuting;
        case GoalTarget::Home: return Activity::Returning;
        case GoalTarget::Shop: return Activity::Shopping;
        case GoalTarget::Lunch: return Activity::Lunch;
        default: return Activity::Outing;
    }
}
Activity stayLabel(GoalTarget t) {
    switch (t) {
        case GoalTarget::Work: return Activity::AtWork;
        case GoalTarget::Home: return Activity::AtHome;
        case GoalTarget::Shop: return Activity::Shopping;
        case GoalTarget::Lunch: return Activity::Lunch;
        default: return Activity::Outing;
    }
}
const char* targetWord(GoalTarget t) {
    switch (t) {
        case GoalTarget::Work: return "Work";
        case GoalTarget::Home: return "Home";
        case GoalTarget::Shop: return "Shop";
        case GoalTarget::Lunch: return "Lunch";
        case GoalTarget::Campus: return "Campus";
        case GoalTarget::Activity: return "Activity";
        case GoalTarget::Outing: return "Outing";
        default: return "Somewhere";
    }
}
const char* stayWord(Activity a) {
    switch (a) {
        case Activity::AtWork: return "AtWork";
        case Activity::Shopping: return "AtShop";
        case Activity::Lunch: return "AtLunch";
        case Activity::AtHome: return "Home";
        default: return "Out";
    }
}

// THE AGENDA COMPILER (ADR-0688): states first (a name per entry), then the events joining them.
struct AgendaCompiler {
    GoalTable t;
    std::string err;
    std::map<const AgendaEntry*, std::string> stateOf;   // an entry's state (a loop's: its first entry's)
    std::map<std::string, const AgendaEntry*> byName;
    std::map<std::string, int> used;
    std::vector<std::pair<GoalEvent, std::string>> fromHome;   // the branches leaving home, for the loose end's stay too

    struct Ctx {
        bool inLoop = false;
        std::string first, exit;   // the loop's first state, and where its end goes
        GoalEvent till = GoalEvent::Count;
        bool homeOk = false;   // the loop is entered from home: an entry of it may leave home on a mark
    };

    std::string unique(const std::string& base) {
        const int n = ++used[base];
        return n == 1 ? base : base + std::to_string(n);
    }

    void fail(const std::string& why) {
        if (err.empty()) err = why;
    }

    // Pass 1: a state for every entry; `before`: the target of the go before (a stay's default label).
    void declare(const std::vector<AgendaEntry>& list, GoalTarget before) {
        for (const AgendaEntry& e : list) {
            if (!e.name.empty()) {
                if (byName.count(e.name)) fail("two entries are named `" + e.name + "`");
                byName[e.name] = &e;
            }
            if (e.kind == AgendaEntry::Kind::Loop) {
                if (e.body.empty()) { fail("a loop with nothing in it"); continue; }
                declare(e.body, before);
                stateOf[&e] = stateOf[&e.body.front()];
                before = GoalTarget::None;
                continue;
            }
            std::string name;
            if (e.kind == AgendaEntry::Kind::Go) {
                name = unique(e.name.empty() ? std::string("To") + targetWord(e.target) : e.name);
                t.addState(name, GoalAction::GoTo, e.target, e.labelGiven ? e.label : goLabel(e.target));
                if (!e.want.empty()) t.setWant(name, e.want);
                if (e.firm) t.setFirm(name);
                before = e.target;
            } else {
                const Activity label = e.labelGiven ? e.label : stayLabel(before);
                name = unique(e.name.empty() ? std::string(stayWord(label)) : e.name);
                t.addState(name, GoalAction::Rest, GoalTarget::None, label, e.hours);
            }
            stateOf[&e] = name;
        }
    }

    std::string named(const std::string& n) {
        if (n == "home") return "AtHome";
        const std::map<std::string, const AgendaEntry*>::const_iterator it = byName.find(n);
        if (it == byName.end()) {
            fail("`" + n + "` names no entry");
            return "AtHome";
        }
        return stateOf[it->second];
    }

    // The state after entry i: the next entry's, a loop's first again at its end, home after the day's last.
    std::string after(const std::vector<AgendaEntry>& list, std::size_t i, const Ctx& ctx) {
        if (i + 1 < list.size()) return stateOf[&list[i + 1]];
        return ctx.inLoop ? ctx.first : std::string("AtHome");
    }

    void add(const std::string& from, GoalEvent e, const std::string& to) {
        if (!t.addTransition(from, e, to)) fail("cannot join " + from + " to " + to);
    }

    // The last stay in `list` (a loop's: its body's), "" when none.
    std::string lastStay(const std::vector<AgendaEntry>& list) {
        for (std::size_t k = list.size(); k-- > 0;) {
            if (list[k].kind == AgendaEntry::Kind::Stay) return stateOf[&list[k]];
            if (list[k].kind == AgendaEntry::Kind::Loop) {
                const std::string in = lastStay(list[k].body);
                if (!in.empty()) return in;
            }
        }
        return std::string();
    }

    // Pass 2: the events. `rest`: the stay a go sets out from (its "stay" on failing). Returns the rest after `list`.
    std::string wire(const std::vector<AgendaEntry>& list, const Ctx& ctx, std::string rest) {
        // in a loop, a go before any stay sets out from the loop's last stay (round again)
        if (ctx.inLoop) {
            const std::string last = lastStay(list);
            if (!last.empty()) rest = last;
        }
        for (std::size_t i = 0; i < list.size(); ++i) {
            const AgendaEntry& e = list[i];
            const std::string me = stateOf[&e];
            if (e.kind == AgendaEntry::Kind::Loop) {
                GoalEvent till = GoalEvent::Count;
                if (!markEvent(e.till, till)) fail("a loop's `till` must be a mark, not `" + e.till + "`");
                Ctx inner;
                inner.inLoop = true;
                inner.first = me;
                inner.exit = after(list, i, ctx);
                inner.till = till;
                inner.homeOk = rest == "AtHome";
                rest = wire(e.body, inner, rest);
                continue;
            }
            if (e.kind == AgendaEntry::Kind::Go) {
                if (!e.at.empty()) {
                    GoalEvent at = GoalEvent::Count;
                    if (!markEvent(e.at, at)) fail("`at` must be a mark, not `" + e.at + "`");
                    else if (!(ctx.inLoop ? ctx.homeOk : rest == "AtHome")) fail("an entry with `at` must leave from home (" + me + ")");
                    else {
                        add("AtHome", at, me);
                        fromHome.push_back({at, me});
                    }
                }
                add(me, GoalEvent::Arrived, e.target == GoalTarget::Home ? std::string("AtHome") : after(list, i, ctx));
                // no way there
                std::string to;
                const std::string f = e.fail.empty() ? std::string("stay") : e.fail;
                if (f == "stay") to = rest;
                else if (f == "next") {
                    const std::size_t j = i + 1 < list.size() && list[i + 1].kind == AgendaEntry::Kind::Stay ? i + 1 : i;
                    to = after(list, j, ctx);
                } else if (f == "leave") {
                    if (!ctx.inLoop) fail("`fail = \"leave\"` outside a loop (" + me + ")");
                    to = ctx.inLoop ? ctx.exit : rest;
                } else to = named(f);
                add(me, GoalEvent::NoRoute, to);
                if (e.target == GoalTarget::Home) rest = "AtHome";
                continue;
            }
            // a stay
            const std::string next = e.skipTo.empty() ? after(list, i, ctx) : named(e.skipTo);
            if (e.hours > 0) add(me, GoalEvent::DwellDone, after(list, i, ctx));
            if (!e.till.empty()) {
                GoalEvent till = GoalEvent::Count;
                if (!markEvent(e.till, till)) fail("`till` must be a mark, not `" + e.till + "`");
                else add(me, till, next);
            }
            if (ctx.inLoop) add(me, ctx.till, ctx.exit);
            if (e.hours <= 0 && e.till.empty() && !ctx.inLoop) fail("a stay needs `hours` or `till` (" + me + ")");
            rest = me;
        }
        return rest;
    }
};

// The entry leaves home on a mark (`at`), itself or as a loop's first.
bool leavesHome(const AgendaEntry& e) {
    if (e.kind == AgendaEntry::Kind::Loop) return !e.body.empty() && leavesHome(e.body.front());
    return e.kind == AgendaEntry::Kind::Go && !e.at.empty();
}

bool goesToWorkIn(const std::vector<AgendaEntry>& list) {
    for (const AgendaEntry& e : list)
        if ((e.kind == AgendaEntry::Kind::Go && e.target == GoalTarget::Work) ||
            (e.kind == AgendaEntry::Kind::Loop && goesToWorkIn(e.body)))
            return true;
    return false;
}

}  // namespace

bool RoleDay::goesToWork() const { return goesToWorkIn(agenda); }

int RoleCatalog::jobRoleFor(const std::string& kind, bool authored) const {
    for (std::size_t i = 0; i < roles.size(); ++i) {
        const JobSpec& j = roles[i].job;
        if (!j.search || (j.authoredHours && !authored)) continue;
        if (j.places.empty() || std::find(j.places.begin(), j.places.end(), kind) != j.places.end()) return static_cast<int>(i);
    }
    return -1;
}

int RoleCatalog::catchAllJobRole() const {
    for (std::size_t i = 0; i < roles.size(); ++i)
        if (roles[i].job.search && roles[i].job.places.empty() && !roles[i].job.authoredHours) return static_cast<int>(i);
    return -1;
}

std::string RoleCatalog::check() const {
    if (roles.size() > 255) return "more than 255 roles";
    if (catchAllJobRole() < 0) return "no catch-all job role (`job = {}`): someone's job would have no role";
    return {};
}

int RoleCatalog::find(const std::string& name) const {
    for (std::size_t i = 0; i < roles.size(); ++i)
        if (roles[i].name == name) return static_cast<int>(i);
    return -1;
}

const ResidentRole* RoleCatalog::role(const std::string& name) const {
    const int i = find(name);
    return i >= 0 ? &roles[static_cast<std::size_t>(i)] : nullptr;
}

std::string RoleCatalog::describe() const {
    std::string out;
    char b[512];
    for (const ResidentRole& r : roles) {
        std::snprintf(b, sizeof b, "role %s roam=%d share=%g\n", r.name.c_str(), r.day.roam ? 1 : 0, r.nightOutShare);
        out += b;
        if (!r.day.roam) out += buildDayTable(r.day).describe();
        if (r.job.search) {
            out += "  job";
            for (const std::string& k : r.job.places) out += " " + k;
            out += r.job.authoredHours ? " authored\n" : "\n";
        }
        if (!r.staff.places.empty()) {
            out += "  staff";
            for (const std::string& k : r.staff.places) out += " " + k;
            std::snprintf(b, sizeof b, " per=%d placeHours=%d start=%g-%g finish=%g-%g split=%g\n", r.staff.perPlace,
                          r.staff.placeHours ? 1 : 0, r.staff.startLo, r.staff.startHi, r.staff.finishLo,
                          r.staff.finishHi, r.staff.splitOver);
            out += b;
        }
        if (r.commute.given) {
            std::snprintf(b, sizeof b, "  commute nearby=%g other_town=%g falloff=%g most=%g\n", r.commute.nearby, r.commute.otherTown,
                          r.commute.falloffM, r.commute.mostM);
            out += b;
        }
        if (r.side.share > 0) {
            out += "  side_job";
            for (const std::string& k : r.side.places) out += " " + k;
            std::snprintf(b, sizeof b, " share=%g start=%g-%g finish=%g-%g nights=%g reach=%g\n", r.side.share,
                          r.side.startLo, r.side.startHi, r.side.finishLo, r.side.finishHi, r.side.nights, r.side.reach);
            out += b;
        }
    }
    return out;
}

GoalTable buildDayTable(const RoleDay& d, std::string* err) {
    if (d.roam) return wanderGoals(true);   // one perpetual trip, the same table the agent lab's wander mode installs
    AgendaCompiler c;
    c.t.addState("AtHome", GoalAction::Rest, GoalTarget::None, Activity::AtHome);
    c.t.setEntry("AtHome");
    c.declare(d.agenda, GoalTarget::Home);
    // A LOOSE END (ADR-0688): from home, out for whatever a low meter wants (needs.lua `gap` names it as they set out),
    // a stop's length there, and home -- or straight off to the day's next entry when its mark comes meanwhile
    c.t.addState("NeedGo", GoalAction::GoTo, GoalTarget::Activity, Activity::Outing);
    c.t.setWant("NeedGo", "need");
    c.t.addState("NeedStay", GoalAction::Rest, GoalTarget::None, Activity::Outing, 0.05);
    c.t.addState("NeedHome", GoalAction::GoTo, GoalTarget::Home, Activity::Returning);
    AgendaCompiler::Ctx top;
    c.wire(d.agenda, top, "AtHome");
    c.add("AtHome", GoalEvent::Need, "NeedGo");
    c.add("NeedGo", GoalEvent::Arrived, "NeedStay");
    c.add("NeedGo", GoalEvent::NoRoute, "AtHome");
    for (const std::pair<GoalEvent, std::string>& b : c.fromHome) c.add("NeedStay", b.first, b.second);
    c.add("NeedStay", GoalEvent::DwellDone, "NeedHome");
    c.add("NeedHome", GoalEvent::Arrived, "AtHome");
    c.add("NeedHome", GoalEvent::NoRoute, "NeedStay");
    // the day starts at home, and each go home ends at it: the entry after either must leave on a mark (`at`), or
    // nothing ever reaches it
    for (std::size_t i = 0; i < d.agenda.size(); ++i) {
        const bool fromHome = i == 0 || (d.agenda[i - 1].kind == AgendaEntry::Kind::Go && d.agenda[i - 1].target == GoalTarget::Home);
        if (fromHome && !leavesHome(d.agenda[i])) c.fail("the entry after home needs `at` (nothing else leaves home)");
    }
    if (!d.agenda.empty()) {
        const AgendaEntry& last = d.agenda.back();
        if (last.kind != AgendaEntry::Kind::Go || last.target != GoalTarget::Home) c.fail("the day must end going home");
    }
    if (!c.err.empty()) {
        if (err) *err = c.err;
        GoalTable home;
        home.addState("AtHome", GoalAction::Rest, GoalTarget::None, Activity::AtHome);
        home.setEntry("AtHome");
        return home;
    }
    return c.t;
}

RoleCatalog defaultRoleCatalog() {
    static const RoleCatalog catalog = [] {
        RoleCatalog c;
        std::string err;
#ifdef RT_ENABLE_SCRIPTING
        const std::string code = engine::loadScriptCode("roles.lua", "");
        if (!code.empty()) {
            engine::ScriptVM vm;
            if (vm.doString(code, &err) && engine::loadRoleCatalog(vm, c, &err)) return c;
        } else {
            err = "no roles.lua";
        }
#else
        err = "built without Lua";
#endif
        LOG_WARN << "[roles] " << err << ": one role, `worker`, whose day is at home";
        c = RoleCatalog{};
        ResidentRole r;
        r.name = "worker";
        r.job.search = true;
        c.roles.push_back(r);
        return c;
    }();
    return catalog;
}

GoalTable builtinDayTable(const std::string& name) {
    const RoleCatalog c = defaultRoleCatalog();
    const ResidentRole* r = c.role(name);
    return r ? buildDayTable(r->day) : GoalTable{};
}

}  // namespace citysim
