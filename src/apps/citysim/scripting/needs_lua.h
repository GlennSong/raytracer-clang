#ifndef RAYTRACER_CITYSIM_NEEDS_LUA_H
#define RAYTRACER_CITYSIM_NEEDS_LUA_H

// A person's needs and traits from Lua (assets/scripts/needs.lua; ADR-0679): globals `needs` = { order = { names },
// <name> = { low, start = {lo, hi}, per_hour = { <activity> = r, default = r } } } and `traits` = { order = { names },
// <name> = { range = {lo, hi}, mostly = m } }. Refused (false, `err` says why) on an order without names, a name
// listed twice or with no table, a mark or a start outside 0..1, a start or range whose ends are out of order, or a
// per_hour key that names no activity.

#include "../activities.h"
#include "../needs.h"

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace engine {
class ScriptVM;
bool loadNeedsCatalog(ScriptVM& vm, citysim::NeedsCatalog& out, std::string* err);

// THE CHOOSER'S WEIGHING (ADR-0680): needs.lua's `score(person, activity)`, run in its own VM that holds activities.lua
// too (so the function reads a row's `refills` from the file itself). Called only at a decision moment -- a person
// choosing where to go next -- once per row they could take, and only on the thread that runs the brain's days.
//   person = { want = "any" | <meter> | <activity>, role = "<roles.lua name>", hour = h,
//              meters = { <meter> = value, ... }, low = { <meter> = mark, ... }, traits = { <trait> = value, ... } }
// It returns a weight (0 or less: not this). A Lua error or a missing function is reported and weighs every row 0.
class NeedsScore {
public:
    struct Person {
        std::string want, role;
        double hour = 0;
        std::vector<std::pair<std::string, float>> meters, lows, traits;
        std::vector<std::pair<std::string, float>> recent;   // activities.lua rows done lately: minutes since (ADR-0725)
        // the weather where they are (ADR-0728): feels_like (C, the humidity in), rain (mm/h), sun (0..1), humidity
        std::vector<std::pair<std::string, float>> weather;
        double free = 0;   // (gap) hours with nothing in their day
    };
    NeedsScore();
    ~NeedsScore();
    NeedsScore(NeedsScore&&) noexcept;
    NeedsScore& operator=(NeedsScore&&) noexcept;
    // Both files' code into one VM; refused without a `score` function.
    bool load(const std::string& activitiesCode, const std::string& needsCode, std::string* err);
    bool loaded() const { return vm_ != nullptr; }
    // Each of `rows` (indices into `catalog`): its weight for this person.
    void score(const Person& p, const citysim::ActivityCatalog& catalog, const std::vector<int>& rows,
               std::vector<double>& out, std::string* err) const;

    // THE AGENDA'S QUESTIONS (ADR-0688): needs.lua `keep(person, place)` -- the chance (0..1) they keep a firm entry
    // now; `def` when there is no such function or it fails (err says why) -- and `gap(person)` -- the meter a loose
    // end at home is for, "" to stay in (or with no function).
    double keep(const Person& p, const std::string& place, double def, std::string* err) const;
    std::string gap(const Person& p, std::string* err) const;
    // A NUMBER the file sets, `table.key` (e.g. choosing.place_again_after); `def` when it sets none.
    double number(const char* table, const char* key, double def) const;

private:
    void pushPerson(const Person& p) const;
    std::unique_ptr<ScriptVM> vm_;
};
}  // namespace engine

#endif
