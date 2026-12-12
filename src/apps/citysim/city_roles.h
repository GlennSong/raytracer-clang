#ifndef RAYTRACER_CITYSIM_CITY_ROLES_H
#define RAYTRACER_CITYSIM_CITY_ROLES_H

// ONE ROLE SYSTEM FOR EVERY NPC (~/.claude/plans/citysim-roles.md; Glenn, 2026-10-06: "Students and normal people
// should all have the same interface in the end. Just that students should do student things and therefore we have a
// singular system that can describe all of the npc roles" / "a unified way to define these is better than a lot of
// one offs").
//
// A ROLE is data: a name and its DAY, an agenda of loose entries (go to work at the shift's start, stay until its end,
// eat out, go home; ADR-0688). ONE compiler, buildDayTable, turns any role's agenda into its goal table: every resident
// runs a table built the same way, never a table written by hand for one kind of person.
//
// Authored in assets/scripts/roles.lua (scripting/roles_lua.h reads it); defaultRoleCatalog reads the same file (no
// C++ copy, #192). Role ids are indexes into the catalog (RoleId). The sim names no
// role in code (#172, kinds are data): a life stage names its role (people.lua), a job found names its by the place
// (JobSpec), a place hires its staff (StaffSpec).

#include "city_goals.h"

#include <cstdint>

#include <string>
#include <vector>

namespace citysim {

// THE DAY IS AN AGENDA (ADR-0688; the fluid-days plan, ~/.claude/plans/fluid-goals.md; Glenn, 2026-12-11: "the
// schedule might have to be 'start commute 8:00 to work', work until 5 pm, eat out, go home"): a role's day is a list
// of loose entries in roles.lua, each a GO (somewhere, or something wanted) or a STAY (a while, or until a mark of the
// person's own clock), and LOOPS of them (class, break, class...; stop after stop on a day out) until a mark. The
// person starts at home; `go = "home"` comes back to it; an entry with `at` leaves home when that mark comes.
//
// MARKS are each person's own times, set as now (CitySim::assignPlaces, eveningPlan): `shift_start` (leave so as to
// arrive for it), `shift_end`, `evening` (tonight's night out begins: only on a night they go out), `evening_end`.
struct AgendaEntry {
    enum class Kind : uint8_t { Go, Stay, Loop };
    Kind kind = Kind::Go;
    std::string name;            // optional: what `fail` and `skip_to` name
    Activity label = Activity::AtHome;   // what they are doing (`as`); defaulted from the go before a stay
    bool labelGiven = false;
    // GO: where -- home, work, shop, lunch, campus, activity, outing -- and what for (`want`: GoalState::want)
    GoalTarget target = GoalTarget::None;
    std::string want;
    std::string at;              // leaves home when this mark comes (the entry then starts a branch from home)
    bool firm = false;           // kept or put off by discipline (needs.lua `keep`)
    // no way there: "stay" (back to the stay they set out from: the default), "next" (on to the entry after this
    // go's stay), "home" (at home), "leave" (out of the loop it is in), or an entry's name
    std::string fail;
    // STAY: `hours` (0: until `till`), and `till`: a mark that ends it early (or ends it, with no hours), going on to
    // the entry named `skipTo` (default: the next). Inside a loop, the loop's own `till` ends every stay in it.
    double hours = 0;
    std::string till, skipTo;
    // LOOP: its entries, over and over, until the mark `till`
    std::vector<AgendaEntry> body;
};

struct RoleDay {
    std::vector<AgendaEntry> agenda;
    // ALWAYS DRIVING (the traffic lab's driver, #214): no home, work or hours -- from the start, a trip to a destination
    // and straight on to the next, for ever (the agent lab's perpetual trip, wanderGoals, as a role). Overrides the agenda.
    bool roam = false;
    // Its agenda goes to work (a commuter, whose hours are a job's or a class's) -- else a day out on its window.
    bool goesToWork() const;
};

// WHO WORKS WHERE, for a STAFF role (Glenn: "you'd need teachers for the students, managers for shops, waiters for
// restaurants"): the kinds of place it staffs ("restaurant", "teaching", ... -- CitySim::placeKind), how many each
// place takes, and its hours -- fixed windows, or the PLACE's own (opening half an hour before it opens, leaving a
// quarter after it closes; a day longer than `splitOver` hours is two shifts, early and late). Each place pulls its
// staff from the catch-all job role's holders living nearest it (CitySim::assignStaff): the population is the same, its jobs are not.
struct StaffSpec {
    std::vector<std::string> places;   // empty: not a staff role
    int perPlace = 0;
    bool placeHours = false;
    double startLo = 8, startHi = 9, finishLo = 17, finishHi = 18;   // fixed hours (placeHours false)
    double splitOver = 9;
};

// A role the JOB SEARCH hands out (assignPlaces: the job a working resident finds near home): the first role in the
// catalog whose spec takes the place found. No places: any (the catch-all, whose holders the staff are hired from).
// `authoredHours`: only a place whose hours the level wrote, and the role keeps them (opens up, closes up).
struct JobSpec {
    bool search = false;
    std::vector<std::string> places;
    bool authoredHours = false;
};

// A SECOND WORK SLOT (plan step 6; a student's evening job): `share` of the role's holders work evenings at one place
// of these kinds near home (one of the four nearest within `reach` m, open through the shift), from start to finish,
// on `nights` of the nights. A shift night is their evening (CitySim::eveningPlan), spent at that place.
struct SideJobSpec {
    double share = 0;   // 0: none
    std::vector<std::string> places;
    double startLo = 17.5, startHi = 18.5, finishLo = 21.5, finishHi = 23.0;
    double nights = 0.6;
    double reach = 1500.0;
};

// HOW FAR A JOB OF THIS ROLE IS FROM HOME (roles.lua `commute`, ADR-0573): a job role's search, a staff role's hiring.
//   nearby      the share who take the nearest suitable place (works nearby)
//   otherTown   the share willing to work in another town (another part of the walks: by train, or by car where the
//               household has one standing and the roads join them)
//   falloffM    among the rest, a place d m away counts exp(-d / falloffM) beside its floor area (0: no falloff)
//   mostM       no farther than this (straight line); a staff role's hiring reach on foot
struct CommuteSpec {
    bool given = false;
    double nearby = 0, otherTown = 0, falloffM = 0, mostM = 1500;
};

struct ResidentRole {
    std::string name;
    RoleDay day;
    double nightOutShare = 0;   // of this role, the share out on any one night (CitySim::eveningPlan)
    JobSpec job;
    StaffSpec staff;
    CommuteSpec commute;
    SideJobSpec side;
};

// AN AGENT'S ROLE (ADR-0282, #117 item 27): its index in the catalog.
using RoleId = uint8_t;

struct RoleCatalog {
    std::vector<ResidentRole> roles;   // the id is the index
    int find(const std::string& name) const;   // -1 when unknown
    const ResidentRole* role(const std::string& name) const;
    // Canonical text: two catalogs that describe identically make the same days.
    std::string describe() const;
    // The role's name, "?" past the catalog.
    const char* nameOf(RoleId id) const { return id < roles.size() ? roles[id].name.c_str() : "?"; }
    // The role of a job found at a place of `kind` (its hours authored or not): the first job role that takes it;
    // -1 when none does.
    int jobRoleFor(const std::string& kind, bool authored) const;
    // The first job role that takes any place: the job search's catch-all and the staff's pool; -1 when none.
    int catchAllJobRole() const;
    // What is wrong with it ("" when nothing): no catch-all job role, more roles than a RoleId holds.
    std::string check() const;
};

// The catalog in assets/scripts/roles.lua, read once (no C++ copy, #192). Without the file (or Lua): one catch-all
// job role whose agenda is empty -- everyone stays home -- logged.
RoleCatalog defaultRoleCatalog();

// A DAY'S GOAL TABLE, compiled from its agenda (ADR-0688): "AtHome" (the entry), then a state per entry -- a go is a
// GoTo state, a stay a Rest state -- joined by the events that end each: a go's Arrived (and NoRoute: its `fail`), a
// stay's DwellDone or its mark's event, a branch from home on its `at` mark. Every agenda also gets the loose end's
// excursion from home (Need -> "NeedGo" -> "NeedStay" -> "NeedHome", ADR-0688). `err` (when given): what is wrong
// with the agenda -- a name that names nothing, a mark that is no mark, a go that cannot be reached; the table is then
// empty but for AtHome.
GoalTable buildDayTable(const RoleDay& day, std::string* err = nullptr);
// The built-in role `name`'s table (empty table when unknown).
GoalTable builtinDayTable(const std::string& name);

}  // namespace citysim

#endif
