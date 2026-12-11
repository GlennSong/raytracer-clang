#ifndef RAYTRACER_APPS_CITYSIM_NEEDS_H
#define RAYTRACER_APPS_CITYSIM_NEEDS_H

#include "city_goals.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace citysim {

// A PERSON'S NEEDS AND TRAITS (ADR-0679; the fluid-days plan, ~/.claude/plans/fluid-goals.md; Glenn, 2026-12-11: "we
// should have meters like the ones in the sims... energy (tiredness), social (meeting up with people), hunger (go out
// to cafes), fun (shopping, sunbathing, etc)" and "a discipline for doing the necessary things in life").
//
// WHAT A METER IS: a number from 0 (empty) to 1 (full) for each person, rising or falling at a rate per hour that
// depends on what they are doing (their day's Activity), and with a LOW MARK below which the need presses. WHAT A
// TRAIT IS: a fixed number per person drawn with the population (discipline: most people steady, some not).
//
// WHICH meters and traits there are, and their numbers, are DATA: assets/scripts/needs.lua names them (a new meter is a
// line of Lua). This file is only the machinery, and stores every person's meters together.
//
// LAZY, so it costs nothing a tick (the island's 100k+): each person's meters are stored as their values at one moment
// with the activity they were doing since. A value is read as the stored one plus the rate times the hours since,
// clamped to 0..1; a change of activity settles the meters up to then and starts the new rates. When a meter will
// cross its low mark is a sum, not a search (lowAt).

constexpr int kActivityKinds = 7;   // Activity's values, AtHome .. Lunch
// The data name of each Activity (needs.lua `per_hour` keys): at_home, commuting, at_work, returning, shopping,
// outing, lunch. "default" stands for every one a need does not name.
const char* activityKey(Activity a);

struct NeedDef {
    std::string name;
    float low = 0.3f;                              // below this the need presses
    float startLo = 0.5f, startHi = 1.0f;          // a person's first value, drawn between these
    float perHour[kActivityKinds] = {0, 0, 0, 0, 0, 0, 0};   // the change an hour while doing each (negative: drains)
};

struct TraitDef {
    std::string name;
    float lo = 0, hi = 1;     // the range a person's value is drawn in
    float mostly = 0.5f;      // where most people are: the peak of a triangular spread over lo..hi
};

struct NeedsCatalog {
    std::vector<NeedDef> needs;
    std::vector<TraitDef> traits;
    int need(const std::string& name) const;     // -1: none
    int trait(const std::string& name) const;    // -1: none
    std::string describe() const;                // the canonical dump (the Lua file and the built-in agree by test)
};

// The built-in catalog: what needs.lua says, for builds and runs without the file (a test keeps them equal).
NeedsCatalog defaultNeedsCatalog();

// Every person's meters and traits.
class Needs {
public:
    void setCatalog(NeedsCatalog c) { catalog_ = std::move(c); }
    const NeedsCatalog& catalog() const { return catalog_; }
    std::size_t needCount() const { return catalog_.needs.size(); }
    std::size_t traitCount() const { return catalog_.traits.size(); }

    // Room for `people`; each is begun by `begin`.
    void resize(std::size_t people);
    std::size_t people() const { return activity_.size(); }
    // A person's first values, drawn from `seed` (who they are: the same person, the same draws), at `nowHours` (the
    // sim's total hours), doing `a`.
    void begin(std::size_t who, uint32_t seed, double nowHours, Activity a);
    // They do `a` from `nowHours`: the meters are settled up to now at the old rates, then run at the new.
    void setActivity(std::size_t who, Activity a, double nowHours);
    // Set a meter outright (a meal eaten all at once; a test).
    void set(std::size_t who, int need, float value, double nowHours);

    float value(std::size_t who, int need, double nowHours) const;
    float trait(std::size_t who, int t) const { return traits_[who * traitCount() + static_cast<std::size_t>(t)]; }
    Activity activity(std::size_t who) const { return static_cast<Activity>(activity_[who]); }
    bool low(std::size_t who, int need, double nowHours) const {
        return value(who, need, nowHours) < catalog_.needs[static_cast<std::size_t>(need)].low;
    }
    // The sim hour (total) at which this meter crosses its low mark at its present rate: now if it is already below,
    // a huge number if it is not falling.
    double lowAt(std::size_t who, int need, double nowHours) const;
    // "energy 0.72, hunger 0.31 (low), ... | discipline 0.85": for brain?
    std::string line(std::size_t who, double nowHours) const;

    // ACROSS EVERYONE (needs?): each meter's mean and how many are low, each trait's mean.
    std::string census(double nowHours) const;

private:
    void settle(std::size_t who, double nowHours);
    NeedsCatalog catalog_;
    std::vector<float> values_;     // people x needs: the values at stamp_
    std::vector<double> stamp_;     // per person: the sim hour the values were settled at
    std::vector<uint8_t> activity_; // per person: what they have been doing since
    std::vector<float> traits_;     // people x traits
};

}  // namespace citysim

#endif
