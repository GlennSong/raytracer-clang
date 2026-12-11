// WHY SO FEW RIDE THE BUSES (a study, 2026-12-02; Glenn's question after ADR-0577: 17 riders on 160 buses at 07:57).
// A level (ci_town since ADR-0670; RT_STUDY_LEVEL=island_8_nature.json for the island) with every household on the
// agent brain, from 07:30 for RT_STUDY_MINUTES (default 20) of the sim's
// time, every plan the planner makes watched (CityBrain::watchPlans): where from, where to, each way's minutes or why
// not, and the choice. It prints, and checks nothing but that it ran:
//   - the choices, and what the bus said on each trip (possible, no stop near both ends, no quicker, ...);
//   - for a trip the bus could take but did not: the bus's minutes over the chosen way's;
//   - for "no quicker" (the bus never routed): its least, by the same journey search the planner uses, over the walk;
//   - each line's priced wait (half its timetable headway) against the headway its buses keep (its lap over its buses);
//   - the trips within one town and between towns, by the town of each end (the town of the nearest local stop), and
//     whether the regional lines' stops are near both ends of a trip between towns.
//
//   RT_TEST_FILTER=level_bus_study ./build-viewer/level_tests
//
// On the island, a HEAVY level case: its lots must be baked first.

#include "test_framework.h"

#include "crowd_test_rig.h"
#include "level_heavy.h"
#include "../src/apps/citysim/city_car.h"
#include "../src/apps/citysim/trip_plan.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

using namespace engine;

namespace {

constexpr Real kStep = 1.0 / 60.0;

struct Seen {
    Vec2 from, to;
    std::string reason;
};

// "walk 15.6 min" -> 15.6; "bus -- no quicker" -> -1 (and the why)
struct Way {
    bool possible = false;
    double minutes = 0;
    std::string why;
};
std::map<std::string, Way> parseReason(const std::string& reason, std::string& choice) {
    std::map<std::string, Way> out;
    const std::size_t colon = reason.rfind(": ");
    choice = colon == std::string::npos ? std::string() : reason.substr(colon + 2);
    const std::string body = colon == std::string::npos ? reason : reason.substr(0, colon);
    std::size_t at = 0;
    int depth = 0;
    std::string part;
    auto flush = [&]() {
        const std::size_t sp = part.find(' ');
        if (sp != std::string::npos) {
            Way w;
            const std::string name = part.substr(0, sp), rest = part.substr(sp + 1);
            if (rest.rfind("-- ", 0) == 0) {
                w.why = rest.substr(3);
            } else {
                w.possible = true;
                w.minutes = std::atof(rest.c_str());
            }
            out[name] = w;
        }
        part.clear();
    };
    for (; at < body.size(); ++at) {
        const char ch = body[at];
        if (ch == '(') ++depth;
        if (ch == ')') --depth;
        if (depth == 0 && ch == ',' && at + 1 < body.size() && body[at + 1] == ' ') { flush(); ++at; continue; }
        part += ch;
    }
    flush();
    return out;
}

}  // namespace

TEST_CASE(level_bus_study) {
    if (leveltests::nightlyOnly("level_bus_study")) return;   // a study, ~14 min: nightly (ADR-0670)
    const char* studyLevel = std::getenv("RT_STUDY_LEVEL");
    const std::string level = studyLevel ? std::string(studyLevel) : std::string("ci_town.json");
    if (leveltests::skippedAsHeavy(level)) return;   // a heavy level: nightly only (ADR-0600)
    crowdtest::LoadedCrowd lc(level, [](CitySimConfig& c) {
        c.brainPeople = -1;
        c.startHour = 7.5f;
    });
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    citysim::CityBrain* bp = sim.brain();
    CHECK(bp != nullptr);
    if (!bp) return;
    // (the weather held for the run, ADR-0611: RT_STUDY_RAIN mm an hour and RT_STUDY_TEMP C everywhere, the wind
    // RT_STUDY_WIND m/s; left out: fair -- dry, 15 C, still)
    {
        citysim::CitySim::Weather w;
        if (const char* r = std::getenv("RT_STUDY_RAIN")) w.rainMmH = static_cast<float>(std::atof(r));
        if (const char* t = std::getenv("RT_STUDY_TEMP")) w.air.meanC = static_cast<float>(std::atof(t));
        if (const char* v = std::getenv("RT_STUDY_WIND")) w.windMs = static_cast<float>(std::atof(v));
        sim.holdWeather(w);
        const Vec2 at = level == "island_8_nature.json" ? Vec2(-4057.9, -439.6) : Vec2(0, 0);   // (Saltwood, or the city's centre)
        const citysim::CitySim::WeatherHere here = sim.weatherAt(at);
        std::printf("    [study] the weather: rain %.1f mm/h, %.1f C, wind %.1f m/s: feels like %.1f C\n", w.rainMmH, w.air.meanC,
                    w.windMs, here.feelsLikeC);
    }
    std::vector<Seen> seen;
    bp->watchPlans([&](Vec2 from, Vec2 to, const std::string& reason) { seen.push_back({from, to, reason}); });
    const int minutes = std::getenv("RT_STUDY_MINUTES") ? std::atoi(std::getenv("RT_STUDY_MINUTES")) : 20;
    const Vec2 player(-4057.9, -439.6);
    const int ticksPerMinute = static_cast<int>(60.0 / kStep + 0.5);
    for (int t = 0; t < minutes * ticksPerMinute; ++t) {
        sim.setTierCenter(player);
        lc.city.step(lc.world, kStep);
    }
    bp->watchPlans(nullptr);
    std::printf("    [study] %d minutes from 07:30 (now %.2f h): %zu plans watched\n", minutes, sim.clockHours(), seen.size());

    const citysim::TransitTimetable& tt = sim.transit();
    const engine::RoadModel* model = sim.roads();
    // THE TOWN OF A POINT: the town of the nearest local bus stop (its line's id without the number)
    std::vector<std::pair<Vec2, std::string>> localStops;
    std::vector<Vec2> regionalStops;
    std::vector<std::string> lineName(tt.lines.size());
    for (std::size_t L = 0; L < tt.lines.size(); ++L) {
        const citysim::TransitTimetable::Line& line = tt.lines[L];
        if (line.network != "bus" || !model || line.source < 0 || line.source >= static_cast<int>(model->busLines.size())) continue;
        const std::string id = model->busLines[static_cast<std::size_t>(line.source)].id;
        lineName[L] = id;
        std::string town = id;
        while (!town.empty() && town.back() >= '0' && town.back() <= '9') town.pop_back();
        const bool regional = id.size() <= 3 && id[0] == 'X';
        for (const citysim::TransitTimetable::Stop& s : line.stops) {
            if (regional) regionalStops.push_back(s.wait);
            else localStops.push_back({s.wait, town});
        }
    }
    auto townOf = [&](Vec2 p, Real* dist = nullptr) {
        Real best = 1e30;
        std::string t = "?";
        for (const std::pair<Vec2, std::string>& s : localStops) {
            const Real d = (s.first - p).length();
            if (d < best) { best = d; t = s.second; }
        }
        if (dist) *dist = best;
        return t;
    };
    auto nearRegional = [&](Vec2 p) {
        for (const Vec2& s : regionalStops) if ((s - p).length() <= 800.0) return true;
        return false;
    };

    // THE CHOICES and THE BUS'S ANSWER
    std::map<std::string, int> chosen, busWhy, chosenLocal, chosenAcross, busWhyLocal, busWhyAcross;
    std::map<std::string, std::map<std::string, int>> chosenByTown, busWhyByTown;
    std::vector<double> gapPossible, gapNoQuicker, walkWhenNoQuicker;
    int across = 0, acrossBothRegional = 0, acrossOneRegional = 0, local = 0;
    for (const Seen& s : seen) {
        std::string choice;
        const std::map<std::string, Way> ways = parseReason(s.reason, choice);
        ++chosen[choice];
        const std::map<std::string, Way>::const_iterator bus = ways.find("bus");
        const std::string why = bus == ways.end() ? "not offered" : bus->second.possible ? "possible" : bus->second.why;
        ++busWhy[why];
        const std::string ta = townOf(s.from), tb = townOf(s.to);
        if (ta == tb) {
            ++local;
            ++chosenLocal[choice];
            ++busWhyLocal[why];
            ++chosenByTown[ta][choice];
            ++busWhyByTown[ta][why];
        } else {
            ++across;
            ++chosenAcross[choice];
            ++busWhyAcross[why];
            const bool ra = nearRegional(s.from), rb = nearRegional(s.to);
            acrossBothRegional += ra && rb ? 1 : 0;
            acrossOneRegional += ra != rb ? 1 : 0;
        }
        const std::map<std::string, Way>::const_iterator ch = ways.find(choice);
        if (bus != ways.end() && bus->second.possible && choice != "bus" && ch != ways.end() && ch->second.possible)
            gapPossible.push_back(bus->second.minutes - ch->second.minutes);
        if (why == "no quicker") {
            const citysim::TransitJourney jr = citysim::bestJourney(tt, {{"bus", 800.0}}, s.from, s.to, 1.4, 3);
            const std::map<std::string, Way>::const_iterator walk = ways.find("walk");
            if (jr.found() && walk != ways.end() && walk->second.possible) {
                gapNoQuicker.push_back(jr.estimate / 60.0 - walk->second.minutes);
                walkWhenNoQuicker.push_back(walk->second.minutes);
            }
        }
    }
    auto printMap = [](const char* what, const std::map<std::string, int>& m) {
        std::string s;
        for (const auto& kv : m) s += (s.empty() ? "" : ", ") + kv.first + " " + std::to_string(kv.second);
        std::printf("    [study] %s: %s\n", what, s.c_str());
    };
    auto median = [](std::vector<double> v) {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
    };
    auto pct = [](std::vector<double> v, double p) {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        return v[std::min(v.size() - 1, static_cast<std::size_t>(p * static_cast<double>(v.size())))];
    };
    printMap("chosen", chosen);
    printMap("the bus said", busWhy);
    std::printf("    [study] within one town %d, between towns %d\n", local, across);
    printMap("  within a town, chosen", chosenLocal);
    printMap("  within a town, the bus said", busWhyLocal);
    printMap("  between towns, chosen", chosenAcross);
    printMap("  between towns, the bus said", busWhyAcross);
    std::printf("    [study]   between towns: both ends within 800 m of a regional stop %d, one end only %d, neither %d\n",
                acrossBothRegional, acrossOneRegional, across - acrossBothRegional - acrossOneRegional);
    std::printf("    [study] the bus possible but not chosen: %zu trips; its minutes over the choice's: median %.1f, 10%% %.1f, 90%% %.1f\n",
                gapPossible.size(), median(gapPossible), pct(gapPossible, 0.1), pct(gapPossible, 0.9));
    std::printf("    [study] 'no quicker': %zu trips searched; the bus's least over the walk: median %.1f min, 10%% %.1f, 90%% %.1f; "
                "the walk median %.1f min, 90%% %.1f\n",
                gapNoQuicker.size(), median(gapNoQuicker), pct(gapNoQuicker, 0.1), pct(gapNoQuicker, 0.9), median(walkWhenNoQuicker),
                pct(walkWhenNoQuicker, 0.9));
    for (const auto& kv : chosenByTown) {
        std::string s, w;
        for (const auto& c : kv.second) s += (s.empty() ? "" : ", ") + c.first + " " + std::to_string(c.second);
        for (const auto& c : busWhyByTown[kv.first]) w += (w.empty() ? "" : ", ") + c.first + " " + std::to_string(c.second);
        std::printf("    [study]   %s: chosen %s | the bus: %s\n", kv.first.c_str(), s.c_str(), w.c_str());
    }

    // THE WAIT PRICED against THE HEADWAY KEPT: each line's lap (its stops' legs as timed) over its buses
    std::map<uint32_t, int> busesOn;
    lc.world.each<citysim::CityBusRuns>([&](Entity, citysim::CityBusRuns& r) { ++busesOn[r.line]; });
    for (std::size_t L = 0; L < tt.lines.size(); ++L) {
        const citysim::TransitTimetable::Line& line = tt.lines[L];
        if (line.network != "bus") continue;
        Real lap = 0;
        for (const citysim::TransitTimetable::Stop& s : line.stops) lap += s.toNextSeconds;
        const int n = busesOn[static_cast<uint32_t>(line.source)];
        std::printf("    [study] line %-18s %2zu stops, lap %5.1f min, %d buses: kept headway %5.1f min, priced wait %4.1f (half of %4.1f)\n",
                    lineName[L].c_str(), line.stops.size(), lap / 60.0, n, n > 0 ? lap / 60.0 / n : 0.0, 0.25 * line.headwaySeconds / 30.0,
                    line.headwaySeconds / 60.0);
    }
    CHECK(!seen.empty());
}
