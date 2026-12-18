#include "test_framework.h"

#include "../src/apps/citysim/city_goals.h"
#include "../src/apps/citysim/activities.h"
#include "../src/apps/citysim/scripting/agent_goals.h"
#include "../src/apps/citysim/scripting/roles_lua.h"
#include "../src/apps/citysim/scripting/place_kinds_lua.h"
#include "../src/apps/citysim/scripting/people_lua.h"
#include "../src/apps/citysim/scripting/travel_lua.h"
#include "../src/apps/citysim/scripting/needs_lua.h"
#include "../src/engine/scripting/script_vm.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

using namespace engine;
using namespace citysim;

// The agents.lua reader (ADR-0064): the shipped asset must rebuild the C++
// default goal tables EXACTLY (describe() is the canonical dump — identical
// text means identical behaviour), custom tables must parse with their params,
// and a broken script must fail loudly at load, never misbehave at tick time.

namespace {

std::string readFile(const std::string& path) {
    std::ifstream in(path);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// A VM with the shipped assets/scripts/agents.lua loaded (global `agents`).
struct AgentsVM {
    ScriptVM vm;
    bool loaded = false;
    AgentsVM() {
        std::string src =
            readFile(std::string(RT_SOURCE_DIR) + "/assets/scripts/agents.lua");
        std::string err;
        loaded = !src.empty() && vm.doString(src, &err);
        if (!loaded) std::printf("    agents.lua load error: %s\n", err.c_str());
    }
};

}  // namespace

// THE ROLES (city_roles.h): roles.lua is the catalog (no C++ copy, #192), and every role's agenda compiles -- the
// residents' tables come from roles, not from hand-written tables in agents.lua.
TEST_CASE(roles_lua_is_the_role_catalog) {
    ScriptVM vm;
    std::string err;
    std::ifstream f("assets/scripts/roles.lua");
    std::stringstream ss;
    ss << f.rdbuf();
    CHECK(!ss.str().empty());
    CHECK(vm.doString(ss.str(), &err));
    citysim::RoleCatalog lua;
    const bool ok = loadRoleCatalog(vm, lua, &err);
    if (!ok) std::printf("    %s\n", err.c_str());
    CHECK(ok);
    CHECK(lua.describe() == citysim::defaultRoleCatalog().describe());   // (the default reads the same file)
    for (const citysim::ResidentRole& r : lua.roles) {
        std::string why;
        const citysim::GoalTable t = buildDayTable(r.day, &why);
        CHECK(why.empty());
        CHECK(t.stateCount() > 4);   // (more than home and a loose end)
    }
    // a word an agenda entry does not know is refused, not ignored
    ScriptVM typo;
    CHECK(typo.doString(ss.str() + "\nroles.child.agenda[1].stay_for = 2", &err));
    citysim::RoleCatalog typoed;
    CHECK(!loadRoleCatalog(typo, typoed, &err));
    CHECK(err.find("stay_for") != std::string::npos);
    // a job found names its role: the first that takes the place (the shopkeeper only on authored hours)
    CHECK(std::string(lua.nameOf(static_cast<citysim::RoleId>(lua.jobRoleFor("cafe", true)))) == "shopkeeper");
    CHECK(std::string(lua.nameOf(static_cast<citysim::RoleId>(lua.jobRoleFor("cafe", false)))) == "worker");
    CHECK(std::string(lua.nameOf(static_cast<citysim::RoleId>(lua.jobRoleFor("office", true)))) == "worker");
    CHECK(lua.catchAllJobRole() == lua.find("worker"));
    // every stage without a job names a role the catalog has
    for (const citysim::LifeStage& st : citysim::defaultPeopleCatalog().stages)
        CHECK(st.job || lua.find(st.role) >= 0);
    // a catalog with no catch-all job is refused: someone's job would have no role
    ScriptVM noCatchAll;
    CHECK(noCatchAll.doString(ss.str() + "\nroles.worker.job = nil", &err));
    citysim::RoleCatalog wrong;
    CHECK(!loadRoleCatalog(noCatchAll, wrong, &err));
    CHECK(err.find("catch-all") != std::string::npos);
    ScriptVM bad;
    CHECK(bad.doString("roles = { order = { 'x' }, x = { day = { pause = { target = 'moon' } } } }", &err));
    citysim::RoleCatalog none;
    CHECK(!loadRoleCatalog(bad, none, &err));
}

// THE PLACE KINDS (place_kinds.h): places.lua is the built-in catalog; a kind is found by its recipe, else by its
// type's name; a file that loses a type's kind, gives a recipe to two kinds or a mix no shares is refused.
TEST_CASE(places_lua_is_the_built_in_place_kinds) {
    ScriptVM vm;
    std::string err;
    const std::string src = readFile("assets/scripts/places.lua");
    CHECK(!src.empty());
    CHECK(vm.doString(src, &err));
    citysim::PlaceKindCatalog lua;
    const bool ok = loadPlaceKindCatalog(vm, lua, &err);
    if (!ok) std::printf("    %s\n", err.c_str());
    CHECK(ok);
    const citysim::PlaceKindCatalog cpp = citysim::defaultPlaceKindCatalog();
    if (lua.describe() != cpp.describe()) std::printf("    LUA:\n%s\n    C++:\n%s\n", lua.describe().c_str(), cpp.describe().c_str());
    CHECK(lua.describe() == cpp.describe());
    CHECK(cpp.check().empty());
    // recipes name the campus kinds; anything else is its type's kind
    CHECK(std::string(lua.nameOf(lua.kindFor("residence_hall", citysim::PlaceType::Home))) == "residence");
    CHECK(std::string(lua.nameOf(lua.kindFor("dorm_courtyard", citysim::PlaceType::Park))) == "quad");
    CHECK(std::string(lua.nameOf(lua.kindFor("glass_slab", citysim::PlaceType::Office))) == "office");
    CHECK(std::string(lua.nameOf(lua.kindFor("", citysim::PlaceType::Cafe))) == "cafe");
    // tags are bits the kinds carry
    const citysim::PlaceKind& field = lua.kinds[static_cast<std::size_t>(lua.find("field"))];
    CHECK((field.tags & lua.tag("sports")) != 0 && (field.tags & lua.tag("campus")) != 0 && (field.tags & lua.tag("beds")) == 0);
    CHECK(lua.tag("no_such_tag") == 0);
    auto refused = [&](const std::string& edit, const char* why) {
        ScriptVM bad;
        std::string e;
        CHECK(bad.doString(src + "\n" + edit, &e));
        citysim::PlaceKindCatalog c;
        CHECK(!loadPlaceKindCatalog(bad, c, &e));
        if (e.find(why) == std::string::npos) std::printf("    `%s` refused with: %s\n", edit.c_str(), e.c_str());
        CHECK(e.find(why) != std::string::npos);
    };
    refused("table.remove(places.order, 6)", "cafe");                                    // a type with no kind
    refused("places.kinds.library.recipes = { 'teaching_hall' }", "teaching_hall");      // one recipe, two kinds
    refused("places.kinds.quad.type = 'moon'", "moon");
    refused("places.dwellings.apartments.mix = { { beds = 1, m2 = 50 } }", "shares");
}

// A HOME'S DWELLINGS (place_kinds.h dwellingsOf): a house is one, sized by its floor; a row is one per house; a block
// of flats is its usable floor cut into the mix, in its shares -- never none.
TEST_CASE(a_home_is_cut_into_dwellings_by_its_use) {
    const citysim::PlaceKindCatalog c = citysim::defaultPlaceKindCatalog();
    std::vector<int> beds;
    citysim::dwellingsOf(c, *c.dwellingRule("house"), 140, 1, beds);   // a two-storey cottage, 70 m2 a floor
    CHECK(beds.size() == 1 && beds[0] == 3);
    beds.clear();
    citysim::dwellingsOf(c, *c.dwellingRule("house"), 6 * 120, 6, beds);   // a row of six
    CHECK(beds.size() == 6 && beds[0] == 3 && beds[5] == 3);
    beds.clear();
    citysim::dwellingsOf(c, *c.dwellingRule("house"), 400, 1, beds);   // a villa
    CHECK(beds.size() == 1 && beds[0] == 5);
    // flats: 10,000 m2, 75% usable, a mean of 66.5 m2 -> 113, in shares 15/35/35/15
    beds.clear();
    citysim::dwellingsOf(c, *c.dwellingRule("apartments"), 10000, 1, beds);
    CHECK(beds.size() == 113);
    int by[4] = {0};
    for (int b : beds) ++by[b];
    std::printf("    10,000 m2 of flats: %zu dwellings, studio %d 1-bed %d 2-bed %d 3-bed %d\n", beds.size(), by[0], by[1], by[2], by[3]);
    CHECK(by[0] == 17 && by[1] == 40 && by[2] == 39 && by[3] == 17);   // the remainders .95, .95, .55 go first
    // a sliver of a home is still one; an unknown use takes the flats' rule
    beds.clear();
    citysim::dwellingsOf(c, *c.dwellingRule("apartments"), 10, 1, beds);
    CHECK(beds.size() == 1);
    CHECK(c.dwellingRule("hotel") == c.dwellingRule("apartments"));
}

// THE PEOPLE: people.lua is defaultPeopleCatalog, and a catalog that would leave a dwelling with no household to fit
// it, or name a band or stage that is not there, is refused.
TEST_CASE(people_lua_is_the_built_in_people) {
    ScriptVM vm;
    std::string err;
    const std::string src = readFile("assets/scripts/people.lua");
    CHECK(!src.empty());
    CHECK(vm.doString(src, &err));
    citysim::PeopleCatalog lua;
    const bool ok = loadPeopleCatalog(vm, lua, &err);
    if (!ok) std::printf("    %s\n", err.c_str());
    CHECK(ok);
    const citysim::PeopleCatalog cpp = citysim::defaultPeopleCatalog();
    if (lua.describe() != cpp.describe()) std::printf("    LUA:\n%s\n    C++:\n%s\n", lua.describe().c_str(), cpp.describe().c_str());
    CHECK(lua.describe() == cpp.describe());
    CHECK(cpp.check().empty());
    CHECK(lua.stages[static_cast<std::size_t>(lua.stage("child"))].walks && !lua.stages[static_cast<std::size_t>(lua.stage("child"))].job);
    CHECK(lua.stages[static_cast<std::size_t>(lua.hallStage)].beds);
    auto refused = [&](const std::string& edit, const char* why) {
        ScriptVM bad;
        std::string e;
        CHECK(bad.doString(src + "\n" + edit, &e));
        citysim::PeopleCatalog c;
        CHECK(!loadPeopleCatalog(bad, c, &e));
        if (e.find(why) == std::string::npos) std::printf("    `%s` refused with: %s\n", edit.c_str(), e.c_str());
        CHECK(e.find(why) != std::string::npos);
    };
    refused("people.bands.adult.stages = { working = 1, on_the_moon = 1 }", "on_the_moon");
    refused("people.households.family.members[2].bands = { toddler = 1 }", "toddler");
    refused("people.households.single.beds = { 0, 0 }; people.households.couple.beds = { 0, 0 }; "
            "people.households.seniors.beds = { 0, 0 }; people.households.single_parent.beds = { 2, 3 }", "1 bedrooms");
    refused("people.halls.stage = 'working'", "beds");
    refused("people.households.couple.share = 0", "share");
    refused("people.ties.parent.other = 'sibling'", "does not answer");
    refused("people.households.family.ties = { { 1, 'parent', 3 } }", "group it has not got");
    refused("people.households.family.ties = { { 2, 'cousin', 2 } }", "cousin");
    refused("people.households.couple.ties = { { 1, 'parent', 1 } }", "its own other side");
    refused("people.bands.child.height = { 0.1, 0.9 }", "height");
    // a child grows: about five eighths of an adult's height at five, nearly all of it at 17; an adult is full height;
    // a senior a little shorter
    CHECK(std::fabs(cpp.heightAt(5) - 0.62) < 1e-9 && std::fabs(cpp.heightAt(17) - 0.97) < 1e-9);
    CHECK(cpp.heightAt(8) > 0.62 && cpp.heightAt(8) < cpp.heightAt(12));
    CHECK(std::fabs(cpp.heightAt(30) - 1.0) < 0.01 && cpp.heightAt(80) < cpp.heightAt(30));
}

// THE WAYS OF TRAVELLING (travel.lua, ADR-0415, ADR-0440): the shipped table reads -- walk, the car reached on foot, and
// the two small wheels for people who have them -- and a table that would leave the planner guessing is refused with
// the reason. (There is no C++ copy to keep equal.)
TEST_CASE(trip_plan_travel_lua_reads_and_refuses_what_it_cannot_plan_with) {
    ScriptVM vm;
    std::string err;
    CHECK(vm.doString(readFile(std::string(RT_SOURCE_DIR) + "/assets/scripts/travel.lua"), &err));
    TravelCatalog cat;
    const bool ok = loadTravelCatalog(vm, cat, &err);
    if (!ok) std::printf("    %s\n", err.c_str());
    CHECK(ok);
    CHECK(cat.modes.size() == 6 && cat.find("walk") == 0 && cat.find("car") == 1);
    CHECK(cat.find("skateboard") == 2 && cat.find("scooter") == 3 && cat.find("bus") == 4);   // (the bus: ADR-0484)
    if (cat.modes.size() != 5) return;
    CHECK(!cat.modes[0].roads && !cat.modes[0].ownVehicle && cat.modes[0].access == -1);
    // the car fixes no way of reaching it: the cheapest way on foot the person has is used (ADR-0440)
    CHECK(cat.modes[1].roads && cat.modes[1].ownVehicle && cat.modes[1].access == -1);
    // the small wheels: on the footpaths, no vehicle to return to, only for people with the trait, and not for long
    CHECK(cat.traits.size() == 2 && cat.traits[0] == "has_board" && cat.traits[1] == "has_scooter");
    CHECK(!cat.modes[2].roads && !cat.modes[2].ownVehicle && cat.modes[2].needs == "has_board" && cat.modes[2].needsTrait == 0);
    CHECK(!cat.modes[3].roads && !cat.modes[3].ownVehicle && cat.modes[3].needs == "has_scooter" && cat.modes[3].needsTrait == 1);
    CHECK(cat.modes[2].longestLegMinutes == 15.0 && cat.modes[3].longestLegMinutes == 20.0);
    CHECK(cat.modes[0].needsTrait == -1 && cat.modes[0].longestLegMinutes == 0.0);
    CHECK(cat.modes[0].beginsIn == "walking" && cat.modes[1].beginsIn == "pulling_out" &&
          cat.modes[2].beginsIn == "on_small_wheels" && cat.modes[3].beginsIn == "on_small_wheels");
    // a walk's speed is the table's; a drive has none (its minutes are the router's time by road class, ADR-0416)
    CHECK(std::fabs(cat.modes[0].speed - 5.0 / 3.6) < 1e-9 && cat.modes[1].speed == 0);
    // the kinds of road a drive is told apart by: every class the router drives in one of them, the freeway its own
    for (engine::RoadClass k : {engine::RoadClass::Freeway, engine::RoadClass::Arterial, engine::RoadClass::Collector,
                                engine::RoadClass::Local, engine::RoadClass::Ramp})
        CHECK(cat.roadKindOf(k) >= 0);
    CHECK(cat.roadKindOf(engine::RoadClass::Freeway) != cat.roadKindOf(engine::RoadClass::Local));
    CHECK(cat.roadKinds[static_cast<std::size_t>(cat.roadKindOf(engine::RoadClass::Freeway))].hasColour);
    CHECK(cat.nearMin < cat.nearMax && cat.nearMax <= cat.farMin && cat.farMin < cat.farMax);
    auto refused = [&](const std::string& edit, const std::string& why) {
        ScriptVM bad;
        std::string e;
        CHECK(bad.doString(readFile(std::string(RT_SOURCE_DIR) + "/assets/scripts/travel.lua") + "\n" + edit, &e));
        TravelCatalog c;
        CHECK(!loadTravelCatalog(bad, c, &e));
        if (e.find(why) == std::string::npos) std::printf("    `%s` refused with: %s\n", edit.c_str(), e.c_str());
        CHECK(e.find(why) != std::string::npos);
    };
    refused("travel.modes[2].access = 'teleport'", "teleport");
    // `access` is optional now; a table that fixes one still reads, and the planner uses it
    {
        ScriptVM fixed;
        std::string e;
        CHECK(fixed.doString(readFile(std::string(RT_SOURCE_DIR) + "/assets/scripts/travel.lua") +
                                 "\ntravel.modes[2].access = 'walk'", &e));
        TravelCatalog c;
        CHECK(loadTravelCatalog(fixed, c, &e) && c.modes.size() == 5 && c.modes[1].access == 0);
    }
    // ...but a car with no fixed way to it needs SOME way on foot that everyone has
    refused("travel.modes[1].requires = 'has_board'", "open to everyone");
    refused("travel.modes[3].requires = 'has_wings'", "has_wings");
    refused("travel.traits = { 'has_board', 'has_board', 'has_scooter' }", "listed twice");
    refused("travel.modes[3].longest_leg_minutes = -1", "longest_leg_minutes");
    refused("travel.modes[1].network = 'canals'", "canals");
    refused("travel.modes[1].speed_kmh = 0", "speed_kmh");
    refused("travel.modes[2].speed_kmh = 30", "router");
    refused("travel.road_kinds[1].classes = { 'boulevard' }", "boulevard");
    refused("travel.road_kinds[1].classes = { 'freeway' }", "listed twice");
    refused("travel.modes[2].access = 'car'", "needs a vehicle itself");
    refused("travel.far = { 900, 100 }", "far");
}


TEST_CASE(agents_lua_rebuilds_the_wander_tables) {
    AgentsVM a;
    CHECK(a.loaded);
    GoalTable d, p;
    CHECK(loadGoalTable(a.vm, "wander_driver", d));
    CHECK(d.describe() == wanderGoals(true).describe());
    CHECK(loadGoalTable(a.vm, "wander_pedestrian", p));
    CHECK(p.describe() == wanderGoals(false).describe());
}

TEST_CASE(agents_lua_custom_table_carries_action_params) {
    // A behaviour authored from scratch in Lua — "go somewhere random, browse
    // two hours, repeat" — arrives with its params (target, activity, dwell).
    ScriptVM vm;
    std::string err;
    CHECK(vm.doString(R"lua(
        agents = {
            errands = {
                entry = "Errand",
                states = {
                    { name = "Errand", action = "goto", target = "random",
                      activity = "Commuting" },
                    { name = "Browse", action = "rest", activity = "AtWork",
                      dwell = 2 },
                },
                transitions = {
                    { from = "Errand", event = "arrived",   to = "Browse" },
                    { from = "Browse", event = "dwellDone", to = "Errand" },
                },
            },
        }
    )lua", &err));
    GoalTable t;
    bool ok = loadGoalTable(vm, "errands", t, &err);
    if (!ok) std::printf("    %s\n", err.c_str());
    CHECK(ok);
    int errand = t.findState("Errand");
    int browse = t.findState("Browse");
    CHECK(t.entry() == errand);
    CHECK(t.state(errand).action == GoalAction::GoTo);
    CHECK(t.state(errand).target == GoalTarget::Random);
    CHECK(t.state(browse).action == GoalAction::Rest);
    CHECK(t.state(browse).activity == Activity::AtWork);
    CHECK(t.state(browse).dwellHours == 2.0);
    CHECK(t.onEvent(errand, GoalEvent::Arrived) == browse);
    CHECK(t.onEvent(browse, GoalEvent::DwellDone) == errand);
}

TEST_CASE(agents_lua_reader_rejects_malformed_tables) {
    ScriptVM vm;
    std::string err;
    CHECK(vm.doString(R"lua(
        agents = {
            noentry  = { states = { { name = "A", action = "rest" } } },
            badevent = { entry = "A",
                         states = { { name = "A", action = "rest" } },
                         transitions = { { from = "A", event = "teleported",
                                           to = "A" } } },
            badstate = { entry = "A",
                         states = { { name = "A", action = "levitate" } } },
        }
    )lua", &err));
    GoalTable t;
    CHECK(!loadGoalTable(vm, "missing", t, &err));    // no such archetype
    CHECK(!err.empty());
    CHECK(!loadGoalTable(vm, "noentry", t, &err));    // entry is mandatory
    CHECK(!loadGoalTable(vm, "badevent", t, &err));   // unknown event name
    CHECK(!loadGoalTable(vm, "badstate", t, &err));   // unknown action name
}

// WHAT A STOP WANTS (ADR-0680): a goto state that is chosen, not fixed, names its want in Lua -- a meter, an activity,
// or "any" -- and the one chooser serves it (CitySim::chooseActivity).
TEST_CASE(agents_lua_names_what_a_stop_wants) {
    ScriptVM vm;
    std::string err;
    CHECK(vm.doString(R"lua(
        agents = {
            loafer = {
                entry = "Find",
                states = {
                    { name = "Find", action = "goto", target = "activity", activity = "Outing", want = "hunger" },
                    { name = "Sit", action = "rest", activity = "Outing", dwell = 0.2 },
                },
                transitions = {
                    { from = "Find", event = "arrived", to = "Sit" },
                    { from = "Find", event = "noRoute", to = "Sit" },
                    { from = "Sit", event = "dwellDone", to = "Find" },
                },
            },
        }
    )lua", &err));
    GoalTable t;
    const bool ok = loadGoalTable(vm, "loafer", t, &err);
    if (!ok) std::printf("    %s\n", err.c_str());
    CHECK(ok);
    const GoalState& f = t.state(t.findState("Find"));
    CHECK(f.target == GoalTarget::Activity);
    CHECK(f.want == "hunger");
    CHECK(citysim::goalWant(f) == "hunger");
    // (unnamed, a target says its own: lunch is the lunch row, the shop the errand, an outing anything)
    GoalState g;
    g.target = GoalTarget::Lunch;
    CHECK(citysim::goalWant(g) == "lunch");
    g.target = GoalTarget::Shop;
    CHECK(citysim::goalWant(g) == "errand");
    g.target = GoalTarget::Outing;
    CHECK(citysim::goalWant(g) == "any");
    g.target = GoalTarget::Home;
    CHECK(citysim::goalWant(g).empty());
}

// THE ACTIVITY CATALOG IN LUA (activities framework; ADR-0680): assets/scripts/activities.lua reads as written -- no
// C++ copy (#192) -- each row with what it refills and who may take it; an unknown site kind, or a refill outside 0..1,
// is refused, not guessed.
#include "../src/apps/citysim/scripting/activities_lua.h"
TEST_CASE(activities_lua_reads_and_refuses_what_is_wrong) {
    ScriptVM vm;
    std::string err;
    CHECK(vm.doString(readFile("assets/scripts/activities.lua"), &err));
    citysim::ActivityCatalog lua;
    const bool ok = loadActivityCatalog(vm, lua, &err);
    if (!ok) std::printf("    %s\n", err.c_str());
    CHECK(ok);
    const auto row = [&](const char* name) -> const citysim::ActivityDef& {
        static const citysim::ActivityDef none;
        const int i = lua.find(name);
        CHECK(i >= 0);
        return i >= 0 ? lua.defs[static_cast<std::size_t>(i)] : none;
    };
    // (the refills sorted by meter name, whatever the table's order)
    const citysim::ActivityDef& coffee = row("coffee");
    CHECK(coffee.refills.size() == 3 && coffee.refills[0].first == "energy" && coffee.refills[1].first == "hunger" &&
          coffee.refills[1].second == 0.3);
    CHECK(row("side_job").first && row("side_job").refills.empty());
    CHECK(row("play").forRoles == std::vector<std::string>{"child"});
    CHECK(row("drinks").notForRoles == std::vector<std::string>{"child"});
    // every row but a `first` one refills something (a row that refills nothing is only ever asked for by name)
    for (const citysim::ActivityDef& d : lua.defs) {
        if (d.first || d.name == "errand" || d.name == "lunch") continue;
        if (d.refills.empty()) std::printf("    %s refills nothing\n", d.name.c_str());
        CHECK(!d.refills.empty());
    }
    for (const char* bad : {"activities = { x = { sites = { \"moon\" } } }",
                            "activities = { x = { sites = { \"cafe\" }, refills = { hunger = 1.5 } } }",
                            "activities = { x = { sites = { \"cafe\" }, refills = 3 } }"}) {
        ScriptVM b;
        citysim::ActivityCatalog c;
        CHECK(b.doString(bad, &err));
        CHECK(!loadActivityCatalog(b, c, &err));
    }
}

// GETTING OUT OF A CAR'S WAY IS DATA (ADR-0355): people.lua's `people.dodge` reaches the catalog the walkers read,
// equal to the rules' defaults, and an edit to it is what they get.
TEST_CASE(people_lua_carries_the_dodge_tuning) {
    ScriptVM vm;
    std::string err;
    const std::string src = readFile("assets/scripts/people.lua");
    CHECK(vm.doString(src + "\npeople.dodge.reaction_hi = 0.9\npeople.dodge.freeze = 0", &err));
    citysim::PeopleCatalog c;
    CHECK(loadPeopleCatalog(vm, c, &err));
    CHECK_APPROX(c.dodge.reactionHi, 0.9, 1e-12);
    CHECK_APPROX(c.dodge.freezeShare, 0.0, 1e-12);
    CHECK_APPROX(c.dodge.lookahead, engine::DodgeTuning().lookahead, 1e-12);
    ScriptVM plain;
    CHECK(plain.doString(src, &err));
    citysim::PeopleCatalog d;
    CHECK(loadPeopleCatalog(plain, d, &err));
    CHECK_APPROX(d.dodge.freezeShare, engine::DodgeTuning().freezeShare, 1e-12);
    CHECK_APPROX(d.dodge.throwCap, engine::DodgeTuning().throwCap, 1e-12);
}

// A PERSON'S METERS (needs.h, ADR-0679): needs.lua reads as written; a broken file refuses.
TEST_CASE(needs_lua_reads_and_refuses_what_is_wrong) {
    ScriptVM vm;
    std::string err;
    std::ifstream f("assets/scripts/needs.lua");
    std::stringstream ss;
    ss << f.rdbuf();
    CHECK(!ss.str().empty());
    CHECK(vm.doString(ss.str(), &err));
    citysim::NeedsCatalog lua;
    const bool ok = loadNeedsCatalog(vm, lua, &err);
    if (!ok) std::printf("    %s\n", err.c_str());
    CHECK(ok);
    CHECK(lua.need("energy") == 0 && lua.need("hunger") == 1 && lua.need("social") == 2 && lua.need("fun") == 3);
    CHECK(lua.trait("discipline") == 0 && lua.traits[0].lo == 0.2f && lua.traits[0].mostly == 0.85f);
    // (a rate the file does not name is its default: hunger at work drains at -0.15 an hour)
    CHECK(lua.needs[1].perHour[static_cast<int>(citysim::Activity::AtWork)] == -0.15f);
    // IN THE HEAT (ADR-0728): energy drains faster out and about when it feels hot, not at home or work
    {
        const citysim::NeedDef& e = lua.needs[0];
        const int out = static_cast<int>(citysim::Activity::Outing), home = static_cast<int>(citysim::Activity::AtHome),
                  work = static_cast<int>(citysim::Activity::AtWork);
        CHECK(e.rate(out, 20.0f) == e.perHour[out]);
        CHECK(e.rate(out, 35.0f) < e.perHour[out] * 1.3f);         // (drains: more negative)
        CHECK(e.rate(out, 60.0f) >= e.perHour[out] * e.heatMost - 1e-6f);
        CHECK(e.rate(work, 35.0f) == e.perHour[work] && e.rate(home, 35.0f) == e.perHour[home]);
    }
    // refused: an activity that does not exist, a mark outside 0..1, a meter listed twice
    for (const char* bad : {"needs = { order = {'x'}, x = { per_hour = { at_the_moon = 1 } } }",
                            "needs = { order = {'x'}, x = { low = 1.5 } }",
                            "needs = { order = {'x', 'x'}, x = {} }",
                            "needs = { order = {} }"}) {
        ScriptVM v;
        std::string e;
        citysim::NeedsCatalog c;
        CHECK(v.doString(bad, &e));
        CHECK(!loadNeedsCatalog(v, c, &e));
    }
    // a new meter is a line of Lua
    ScriptVM v;
    std::string e;
    citysim::NeedsCatalog c;
    CHECK(v.doString("needs = { order = {'hygiene'}, hygiene = { low = 0.2, per_hour = { default = -0.1, at_home = 0.5 } } }", &e));
    CHECK(loadNeedsCatalog(v, c, &e) && c.needs.size() == 1 && c.needs[0].perHour[0] == 0.5f && c.needs[0].perHour[2] == -0.1f);
}

namespace {
citysim::NeedsCatalog shippedNeeds() {
    ScriptVM vm;
    std::string err;
    citysim::NeedsCatalog c;
    CHECK(vm.doString(readFile("assets/scripts/needs.lua"), &err) && loadNeedsCatalog(vm, c, &err));
    return c;
}
}  // namespace

TEST_CASE(meters_run_on_by_what_a_person_does) {
    citysim::Needs n;
    n.setCatalog(shippedNeeds());
    n.resize(1000);
    const int hunger = n.catalog().need("hunger"), energy = n.catalog().need("energy");
    const int discipline = n.catalog().trait("discipline");
    for (std::size_t who = 0; who < 1000; ++who) n.begin(who, static_cast<uint32_t>(who * 2654435761u), 8.0, citysim::Activity::AtWork);
    // the same person, the same start
    citysim::Needs m;
    m.setCatalog(shippedNeeds());
    m.resize(1);
    m.begin(0, 7u * 2654435761u, 8.0, citysim::Activity::AtWork);
    CHECK(m.value(0, hunger, 8.0) == n.value(7, hunger, 8.0) && m.trait(0, discipline) == n.trait(7, discipline));
    // traits in their range, most near `mostly`
    double sum = 0;
    for (std::size_t who = 0; who < 1000; ++who) {
        const float d = n.trait(who, discipline);
        CHECK(d >= 0.2f && d <= 1.0f);
        sum += d;
    }
    CHECK(sum / 1000.0 > 0.6 && sum / 1000.0 < 0.8);   // (a triangle on 0.2..1 peaking at 0.85: mean 0.68)
    // at work hunger drains at its default rate; it never goes below 0
    m.set(0, hunger, 0.8f, 8.0);
    CHECK(std::fabs(m.value(0, hunger, 10.0) - (0.8f - 2 * 0.15f)) < 1e-4);
    CHECK(m.value(0, hunger, 30.0) == 0.0f);
    // when it will be low: (0.8 - 0.3) / 0.15 hours from 8:00
    CHECK(std::fabs(m.lowAt(0, hunger, 8.0) - (8.0 + 0.5 / 0.15)) < 1e-4);
    // at home it comes back a little; the change is settled at the moment they switch (a meal out refills it on
    // arrival instead: activities.lua `refills`, CityBrain)
    m.setActivity(0, citysim::Activity::AtHome, 10.0);
    CHECK(std::fabs(m.value(0, hunger, 12.0) - (0.5f + 2 * 0.05f)) < 1e-4);
    // at home energy comes back, and it is not falling there: never low at this rate
    m.set(0, energy, 0.2f, 20.0);
    m.setActivity(0, citysim::Activity::AtHome, 20.0);
    CHECK(m.low(0, energy, 20.0) && !m.low(0, energy, 21.0));
    CHECK(m.lowAt(0, energy, 21.0) > 1e30);
    CHECK(n.census(8.0).find("hunger mean") != std::string::npos);
}
