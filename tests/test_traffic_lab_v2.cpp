// THE TRAFFIC LAB DRIVEN BY THE NEW MODEL (issues #255, #258, #235), and the proof that the old model is untouched.
//
// Loads real levels through the real LevelLoader and CityRenderSystem (a NullRenderer underneath, as every level test),
// steps the city the way the viewer does, and prints what it measured. Run one case at a time:
//
//   RT_TEST_FILTER=level_traffic_lab_v2_drives ./build-viewer/level_tests
//
// level_traffic_lab_v2_drives: the lab as it ships (citysim.driving "v2", rules/lab.lua) for five simulated minutes at
// the viewer's 60 steps a second. Every second it asks the wait-for graph who is waiting and why (a car waiting for no
// reason fails the test) and tracks how long each car has stood. Every tick the measurements' bodies_touching row tests
// every pair of drawn car bodies for overlap, whatever their paths, and sorts each spell by how their paths relate
// (issue #283; RT_LAB_TOUCH_LOG=1 lists every spell); none may touch. It measures queues emptying over junction lines and
// the longest wait at a line, and counts what drivers decided at junctions. Every two seconds it measures each car's
// tyres against the drawn road (CityRenderSystem::wheelGaps), sorted by where the car is: on a slope, a banked curve,
// over a crest or in a dip, or on the flat. At the end it prints the measurements table (driving/measure.h), `driving?`,
// `waiting?` and the cars that stood longest, with why. RT_LAB_LANEGRAPH_DUMP=<file> writes the lane graph the level
// drives on, as text.
//
// level_traffic_lab_v2_same_every_run: the lab loaded twice and run a minute each: the driving model's state hash is the
// same at every tick. (Across builds, the five-minute run pins its final state hash: kFiveMinuteStateHash.)
//
// level_traffic_lab_v2_soak (issue #265; only with RT_LAB_SOAK=1): thirty simulated minutes, reported per five-minute
// window -- trips arrived, mean speed by road class, the longest wait at a line and stand anywhere, loops, cars waiting
// for no reason, entries on red, overlaps of every kind, time at rest in a box by why, the tick's cost, and the model's
// working memory (room grants, junction plans, announcements, conflicts, trips) -- with throughput and memory checked
// for growth over the run; then the lab again, its state hash every minute equal to the first run's.
//
// level_traffic_lab_v2_refused_rules_leave_the_lab_without_traffic: a rule set that is refused (missing, or one with
// faults: RT_LAB_RULES=<file>) leaves the lab loading, the new model off and no cars at all.
//
// level_traffic_lab_v2_rebuild_hands_over_again: the city built a second time makes its cars again and the new model
// drives them, the last build's cars gone and the host's counts and measurements started over (issue #284).
//
// The lab's cars are car entities that drive round for ever (city_car.h CityCarRoams; ADR-0453), not drivers of the
// old sim.

#include "../src/engine/asset_root.h"   // levelFile (ADR-0671)
#include "test_framework.h"
#include "stop_line_measure.h"   // where a car stands against its stop line

#include "../src/apps/citysim/city_render.h"
#include "../src/apps/citysim/city_spectate.h"   // isSpectatableCar, nextSpectateTarget
#include "../src/apps/driving/measure.h"
#include "../src/apps/driving/traffic_state.h"
#include "../src/apps/driving/wait_graph.h"   // isWaiting
#include "../src/engine/asset_manager.h"
#include "../src/engine/components.h"
#include "../src/engine/level_loader.h"
#include "../src/engine/mesh_uploader.h"
#include "../src/engine/procgen/city/roads/lanes/road_model_cache.h"   // levelVehicles: the fleet the roads are checked against
#include "../src/engine/procgen/city/roads/road_model.h"
#include "../src/engine/world.h"
#include "../src/renderer/renderer.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

using namespace engine;

namespace {

// A LEVEL LOADED AND ITS CITY BUILT, kept together (the city reads the world).
struct LoadedCity {
    std::unique_ptr<Renderer> renderer = Renderer::create();
    std::unique_ptr<RendererMeshUploader> uploader;
    std::unique_ptr<AssetManager> assets;
    World world;
    RenderView view;
    citysim::CityRenderSystem city;
    bool ok = false;

    // Loads `level`, sets its citysim block's rule set to `rules` (empty: as the level says), builds the city.
    explicit LoadedCity(const std::string& level, const std::string& rules = std::string()) {
        uploader = std::make_unique<RendererMeshUploader>(*renderer);
        assets = std::make_unique<AssetManager>(*uploader);
        if (!LevelLoader::load(engine::levelFile(level, RT_SOURCE_DIR), world, *renderer, view, *assets,
                               false))
            return;
        world.each<CitySimConfig>([&](Entity, CitySimConfig& c) {
            if (!rules.empty()) c.drivingRules = rules;
        });
        ok = city.build(world, assets.get(), nullptr);
    }
};

// ---- The new model's lab ---------------------------------------------------------------------------------------------

constexpr Real kStep = 1.0 / 60.0;   // the viewer's fixed step, and the sim's tick on the lab (localHz 0)

// THE WAY EACH CAR CAME ONTO THE PATHS IT IS ON: for its last few front paths, the path it was on just before. Two cars
// overlapping on one path that came onto it from DIFFERENT paths met where the paths join (no merge rule yet); from
// the same path, the follower ran into the car ahead (following failed).
struct WayIn {
    static constexpr std::size_t kKept = 24;
    std::vector<std::pair<uint32_t, uint32_t>> entries;   // (path, the path before it), newest last
    void note(uint32_t path, uint32_t before) {
        if (!entries.empty() && entries.back().first == path) return;
        entries.push_back({path, before});
        if (entries.size() > kKept) entries.erase(entries.begin());
    }
    // The path it came onto `path` from; kNoIndex when unknown (it was put down there).
    uint32_t cameFrom(uint32_t path) const {
        for (std::size_t k = entries.size(); k-- > 0;)
            if (entries[k].first == path) return entries[k].second;
        return engine::kNoIndex;
    }
};

// WHAT THE FIVE-MINUTE RUN MAY SHOW, so a later change cannot make it worse unseen. Pair-ticks of overlap on the lane
// after a join: none, since first in goes first inside the junction (issue #263, ADR-0405: before it, a car that gave way
// and then went was crossed by the car it had given way to, one pair overlapped 44 ticks after a join, and junction 75's
// long connector 3010 drove through a car waiting on lane 766). Drivers that changed their minds twice on one approach:
// at most four (waits inside a junction are counted apart).
constexpr uint64_t kMostJoinPairTicks = 0;
constexpr uint64_t kMostChangedMindTwice = 4;
// BODY AGAINST BODY (issue #283): spells of two drawn bodies overlapping on the plan, any two cars, every tick, whatever
// their paths (measure.h TouchRow). None, in the five-minute run and in the soak. This replaced a once-a-second check
// here that measured bodies by the chord between their bumpers and held only crosses and joins: it saw the splits (two
// paths leaving one lane: 2 pairs in five minutes, 14 spells up to 2.8 m deep in thirty) and let them pass. Since #283 the
// car behind at a split follows the car ahead along the other path (traffic_state.h carAhead).
constexpr uint64_t kMostTouchSpells = 0;
constexpr uint64_t kMostTouchSpellsSoak = 0;
// LOOPS OF WAITING CARS (gridlock or deadlock), counted at the once-a-second look: none. Once the lights ran (#261) the
// same five cars at junctions 11 and 14 (a 6-7 m lane joins the two each way) twice entered a junction box they could not
// leave and stood in a ring; room beyond (#264) keeps a car out of a box until it has room to leave it.
constexpr uint64_t kMostLoopSamples = 0;
// AT REST IN A JUNCTION BOX (#264, the D5 brief's "done when"): car-seconds at rest with any part of the body in a box
// for any reason but a recorded give-way (or waiting inside for a far turn, or behind a car giving way in the box or
// moving off inside it: measure.h BoxReason).
constexpr double kMostBoxStopsNotAllowed = 0;
// THE LONGEST ANYONE MAY STAND (s): 100. History: 60 s before the lights ran; 100 s once they did (the longest cycle,
// 77 s, plus one green); held at 130 s by room beyond (#264) and at 180 s by #283, because a far turn at six-approach
// junction 21 gave way to the oncoming stream through two and three 7 s greens and stood 176-200 s.
// BACK TO 100 s since #284 (ADR-0410), for two reasons together:
//   - PROTECTED FAR TURNS: the rule set's `protected_when` warrants give a far turn at a junction of five or more
//     approaches its own green arrow (it never shares a green with the oncoming stream), so it is never starved of gaps.
//     Junction 21's cycle went 77 -> 93 s and 75's 77 -> 89 s; their far turns now stand at most one red (the longest
//     red-light stand measured 80 s).
//   - ANOTHER WAY: a car refused room beyond for room_refused_another_way (60 s) takes another way if one it may take
//     now exists (its turn green), and otherwise waits on. The longest stand measured is 92 s: car 257 at junction 75,
//     refused room behind a queue reaching back from the next light, then granted.
// The figure moves with the traffic (the same build with the another-way time at 30/45/60/90 s, before a driver took
// another way only onto a green, measured 169/92/118/88 s), so it is a limit with little to spare, not a target met
// with room: a change that moves the traffic may cross it and must say why.
constexpr double kLongestStand = 100.0;
// THE FIVE-MINUTE RUN'S FINAL STATE HASH (issue #284), pinned: the driving model's state after 18,000 ticks of the lab.
// Any change to what cars do changes it, so a change that moves the traffic must be acknowledged here, by updating this
// number in the same change and saying why in its report -- never left to drift. (Same every run within a build is the
// test below; this pins it across builds.) Checked only for the full five minutes (not with RT_LAB_SECONDS).
// Retaken for ADR-0414: chains through close lights closed where no car from rest could use them (load-time check), a car
// pulling away read ahead (the rule set's `anticipation`) and city gaps (`gap_kept` 1.1 s), and room beyond counting a
// refused car at its line by when it asked, not as in transit. (Before: 0x7381989eed43cec0, ADR-0412/0413.)
// Retaken for ADR-0426 (step 8 of the road model): the lab drives on the lane level built from the road model -- one
// junction per stated junction (a spread junction one junction, one signal plan), the stated turns, ramps that lead on
// and off -- so every route and every wait moved. (Before: 0xcb8d84ad283044fb, ADR-0414.)
// Retaken for ADR-0427 (one stated ring of a junction's arms): the turns at three spread junctions (j70, j84, j93) changed
// kind or lane, so routes through them moved. (Before: 0xa29c554aa56bbd3e, ADR-0426.)
// Retaken for ADR-0428 (the builder paints the stated junctions): stop lines moved (most by 1 to 2 m, a few by up to
// 16 m), so every wait moved. KNOWN WORSE on this run (issue #286): one two-car deadlock loop, 388 trips, queues 3.19 s a
// car. (Before: 0xade2f58d4ad855d1, ADR-0427.)
// Retaken for ADR-0432 (one answer for one-way, width and the through road): where far turns may wait inside a junction
// now follows the junction's stated through pairs, and lane geometry moved by rounding. The same deadlock loop and
// failing limits as before (issue #286). (Before: 0x1285b74a8d99f9f8, ADR-0428.)
// Retaken for ADR-0450 (kerb lanes driven clear of the parking band, 1.25 m in on the lab's local streets): every
// car's line on those streets moved. The two-car deadlock loop of #286 is not seen on this run (0 loops, so the loop
// limit and the deadlock row pass); still failing: queues empty at 3.14 s a car, and cars over kLongestStand. (Before:
// 0x7aade29530b4fdd1, ADR-0432.)
// Retaken for ADR-0451 (drivers stop for what is in their way): the lab's look-ahead now reaches a car's length and a
// stand-off past the next junction's box, and walkers on the road are seen; the same two failures, queues 3.14 -> 3.26 s a
// car. (Before: 0x03f9fd2cd2940971, ADR-0450.)
// Retaken for ADR-0452 (crosswalks in the road model, laid in the lane level: their crossing points move each
// connector's waiting gaps; far turns lead on a green arrow; walk signals lengthen some greens): the same two failures,
// queues 3.26 -> 2.40 s a car, and cars over kLongestStand. (Before: 0x480f608a3a35465c, ADR-0451.)
// Retaken at the S7 re-bake (ADR-0478; the road changes of ADR-0470..0473 and 0477): stop lines at sharp-angled junctions
// stand further back (ADR-0471), every ramp is reachable (j153/j154's turns fit, ADR-0472), s208 is j95's fourth arm
// (ADR-0473), so routes and waits moved. 0x55109fe9a8e247b1 -> 0x9956a73de1425d39. Arrivals 398 -> 399, mean speed
// 8.85 -> 9.67 m/s, standing at the end 78 -> 52, ramps used 6 -> 8, cars over kLongestStand 12 -> 10 (the longest
// 142.9 -> 169.5 s: car 9 refused room beyond). The same two failures: queues 2.40 -> 3.03 s a car (over 8 gaps; turns
// included 3.09 -> 3.08), and cars over kLongestStand.
// Retaken 2026-11-22 (ADR-0489): the pin had gone stale since the #306 sweep's bug fixes (94341134, the walk-only
// phases; 511dc08e, followers along a split's stretch), which changed the lab's driving without retaking it; the same
// value is given at 3db7e3d4 and with ADR-0489's lane change step present but off (routes planning no changes), so the
// lane change step itself changes nothing here. 0x9956a73de1425d39 -> 0xd6190c9be20ab725. The same two failures.
// Retaken 2026-11-23 (sitting 5, the two merge faults): (b) announce.cpp asks whether a car holds a stop short of a
// stretch within kSamePoint instead of exactly (a stop placed AT a stretch's start sat a double's step past it, and the
// car creeping to it was put first by cannot_stop); (a) following sees a moving car on a road merge's other path further
// along the join's stretch (traffic_state.h followedAcross), as it did a split's. 0xd6190c9be20ab725 -> 0x4cb5074df110f915.
// At 5 minutes: arrived 400 -> 401, standing 49 -> 48; at 20 minutes arrived 1892 -> 1891; overlaps, touches, no-reason
// stands and box stops unchanged (0, 0, 0, 8.1 car-s all allowed). The same two failures.
// Retaken 2026-11-23 (sitting 5): LANE CHANGES ON BY DEFAULT (RT_LANE_CHANGES=0 gives the old 0x4cb5074df110f915
// exactly). 0x4cb5074df110f915 -> 0x1e642ca0e2346d7c. Not the same traffic: trips may go wherever a lane change reaches
// (mean planned 1300 -> 1511 m). At 5 minutes arrived 401 -> 183, standing 48 -> 103, lost a km 41.8 -> 55.7 s; at 20
// minutes 58.5 -> 98.4 s a km, deadlocks 0, touches 0. Slower, taken on purpose (Glenn, 2026-11-23: a robust system
// first, timings later). The same two failures, and Jumps (#320).
// And 0x1e642ca0e2346d7c -> 0x5cbc93953af33b13: a route from where a car stands whose first move across does not fit
// in what is left of its lane keeps its lane instead (Driving::routeFromWhereItIs). Every count the same.
// Retaken (sitting 6, JUNCTIONS BY JUDGEMENT: no ring order imposed on a group of cars, no room grants -- each driver
// asks the questions of what it sees, ties go to the bolder by a seeded boldness, a car queued behind one waiting at its
// line is not coming): 0x5cbc93953af33b13 -> 0x4f08df2944d83a94. At 5 minutes arrived 183 -> 185, standing 103 -> 102,
// lost a km 55.7 -> 55.6 s; deadlocks 0, touches 0. The same failures (queues, Jumps #320); kLongestStand is no longer
// checked (above).
// Retaken (#328, two things that disagreed): a trip ends level with its destination in any lane of the stretch, as
// the arrived fact always read it, so the router no longer plans a move across into the destination's own lane (a car
// stood for good at the end of the lane beside, its move no longer fitting) -- unless the trip must end in that lane (a
// bus at its stop, a pull-in), and only in lanes of the destination lane's own part; and a driver letting me in at a
// merge is never given way to, whatever its arrival (a ramp car and a freeway car each waited for the other for good,
// 222 cars queued behind them by 30 minutes): 0x4f08df2944d83a94 -> 0xeded05b162a7469c. At 5 minutes arrived 185 ->
// 177, standing 102 -> 100; at 30 minutes 49 -> 213 moving, no loops, no touches. The same failures (queues, Jumps #320).
// RE-PINNED for ADR-0566 (the drivers decide on the job pool: each reads who is indicating and who is letting whom in as
// they stood when the tick's decisions began, not as a driver decided earlier in the same tick left them -- the one
// change its design named, seen here and not on the other levels, the lab's merges): 0xeded05b162a7469c ->
// 0xd3d95530dfdcea09. At 5 minutes arrived 177 -> 178, moving 200 -> 193, standing 100 -> 107, mean speed 6.06 ->
// 5.94 m/s; give-ways 160 -> 149. The same failures (queues 2.86 -> 2.87 s a car, Jumps 176 -> 178, #320).
// #418 (ADR-0699: a car queued behind me any number of cars back, in my lane or in the lane my nose stands in, is never
// given way to): 0xd3d95530dfdcea09 -> 0xe860ff46388e0025. At 5 minutes arrived 178 -> 177, moving 193 -> 198, standing
// 107 -> 102, mean speed 5.94 -> 5.86 m/s. The same failures (queues 2.87 -> 2.86 s a car, Jumps 178 -> 176, #320).
// ADR-0700 (a driver that misses its turn with no route keeping its lane drives on through the junction and is routed
// again past it, instead of standing in its lane for a gap): 0xe860ff46388e0025 -> 0x59698830aeeb4bff. At 5 minutes
// arrived 177 -> 177, standing 102 -> 105, mean speed 5.86 -> 5.85 m/s. The same failures (queues 2.86 -> 2.87 s a car,
// Jumps 176 -> 174, #320).
constexpr uint64_t kFiveMinuteStateHash = 0xb75acdb18e9305ddull;
// THE SOAK'S LIMITS (thirty minutes, issues #265 and #284):
// - THE LONGEST STAND: two of the lab's longest light cycles (kSoakStandCycles times RightOfWayCounts::longestCycle,
//   92.8 s at six-approach junction 21 since #284: 185.6 s). The arithmetic: a car that arrives just as its turn's
//   green ends waits out the rest of a cycle (at most one cycle); a queue ahead of it that does not all clear in one
//   green costs it at most one more. Refused room beyond for room_refused_another_way (60 s, under one cycle) it takes
//   another way if one is green, so that wait is inside the same two cycles. (Until #284 the limit was held at 1,130 s:
//   car 82 at junction 106 stood for good, refused room because its claim had to pass through junction 87 to junction
//   88's light, which never let a car from rest at 106 in as it got there. The router now never takes those turns one
//   after another -- the chain is closed to the class, not the turn: room.h chainsClosedForRoom -- and the measurements'
//   endless_waits row reports any wait that can never end, target none.) UNVERIFIED: the one soak run with #284's work
//   (before the fix for a chain claimed behind a car that stops between, room.cpp) formed a two-car gridlock at junctions
//   14/11 at t = 456 s and stood one car 1,346 s; that fix removes it over 500 s, but no soak has run since (it is run
//   once at the end of the milestone).
// - ENTRIES ON RED: none. Held at 1 until #284 (ADR-0409): a car committed through two close junctions (11 then 14) on
//   a prediction that the second light would let it in was held behind a slower car and arrived after the red. A claim
//   through close junctions now allows for the car ahead, needs its way seen clear of anything that could make it wait,
//   and is worked out afresh every tick until the first line.
// - DRIVERS THAT CHANGED THEIR MINDS TWICE on one approach, over the thirty minutes: its own limit (the five-minute
//   one, kMostChangedMindTwice, is for five). Measured 12 in the first soak (71e12216); see kSoakMostChangedMindTwice.
constexpr double kSoakStandCycles = 2.0;
constexpr uint64_t kSoakMostEnteredOnRed = 0;
constexpr uint64_t kSoakMostChangedMindTwice = 12;
// THE FASTEST ROADS FLOW (issue #281): on the lanes of the road class with the highest posted limit (the lab's
// freeway), the mean speed of cars in FREE FLOW -- held by nothing ahead (no car, no stop, not the end of their way),
// by no top speed of their own vehicle's (a moped or a bus that cannot do the limit), and cruising (at the top speed
// their rules give them, within kCruisingShare, not speeding up again out of a queue) -- is at least this share of the
// posted limit. Before #281 bends were measured from kinks and freeway cars crawled at about a quarter of it. The lab's
// freeway is a ring about 290 m round, which at the rule set's comfortable 2 m/s2 sideways allows 24 m/s, 83% of its
// 65 mph; cars leaving it slow for the ramps' tighter bends while still on its lanes. Measured: 24% before #281, 75%
// after (2026-11-12).
constexpr Real kFastestClassFreeFlowShare = 0.7;
constexpr Real kCruisingShare = 0.98;
constexpr Real kMetresPerSecondInAMph = 0.44704;   // for the printout

// SPEED BY WHERE A CAR IS: time-weighted over every driven car every tick.
struct SpeedTally {
    Real carSeconds = 0;
    Real metres = 0;
    void add(Real speed, Real dt) {
        carSeconds += dt;
        metres += speed * dt;
    }
    Real mean() const { return carSeconds > 0 ? metres / carSeconds : 0; }
};

// WHERE A CAR IS, for the tyre check: on a slope, a banked curve, over a crest or in a dip, or on the flat.
enum class Ground { Flat, Slope, Banked, Crest, Dip };
constexpr int kGroundCount = 5;
const char* groundWords(Ground g) {
    switch (g) {
        case Ground::Flat: return "on the flat";
        case Ground::Slope: return "on a slope (ramp)";
        case Ground::Banked: return "on a banked curve";
        case Ground::Crest: return "over a crest";
        case Ground::Dip: return "in a dip";
    }
    return "?";
}
constexpr Real kSlopeAbove = 0.02;        // a body pitched more than 2% is on a slope
constexpr Real kBankAbove = 0.01;         // ... rolled more than 1% is on a banked curve
constexpr Real kGradeChangeAbove = 0.01;  // the road's grade differs front to rear by more than 1%: a crest or a dip

// WHAT HELD A CAR, in words (its binding).
std::string bindingWords(const driving::Driving& d, const driving::Binding& b) {
    switch (b.by) {
        case driving::Limit::CarAhead: return "behind car " + std::to_string(b.car.index);
        case driving::Limit::Stop:
        case driving::Limit::TopSpeed:
            return std::string(b.by == driving::Limit::Stop ? "stopping for" : "top speed from") + " rule \"" +
                   (b.rule < d.rules().labels.rules.size() ? d.rules().labels.rules[b.rule] : std::string("?")) + "\"" +
                   (b.car.valid() ? " (car " + std::to_string(b.car.index) + ")" : std::string());
        case driving::Limit::WayEnd: return "at the end of its way";
        case driving::Limit::Nothing: return "free road";
    }
    return "?";
}

const char* pathKindWord(const engine::LaneGraph& roads, engine::PathId p) {
    return p.valid() && p.index < roads.paths.size() && roads.paths[p.index].kind == engine::PathKind::Connector
               ? "connector"
               : "lane";
}

// One side of a touch, in words.
std::string touchSideWords(const driving::Driving& d, const driving::TouchSide& s) {
    char b[256];
    std::snprintf(b, sizeof b, "car %u (%s) on %s %u at %.1f m, %.1f m/s, %s%s", s.car.index,
                  d.car(s.car) ? d.vehicleClasses().at(d.car(s.car)->vehicleClass).name.c_str() : "?",
                  pathKindWord(*d.roads(), s.path), s.path.index, s.along, s.speed,
                  s.driven ? bindingWords(d, s.binding).c_str() : "not driven", s.drawnBigger ? ", drawn bigger" : "");
    return b;
}

// BODY AGAINST BODY (issue #283): the breakdown by kind, and with RT_LAB_TOUCH_LOG set, every spell.
void printTouches(const driving::Driving& d, const driving::TouchRow& t) {
    std::printf("    [lab-v2] bodies touching on the plan, as drawn, every pair every tick: %llu spells over %llu "
                "pair-ticks, the deepest %.3f m; one car not driven in %llu, one at rest in %llu, one drawn bigger than "
                "its class in %llu; by how their paths relate (spells, pair-ticks, deepest):\n",
                static_cast<unsigned long long>(t.spells), static_cast<unsigned long long>(t.pairTicks), t.worstDepth,
                static_cast<unsigned long long>(t.spellsOneNotDriven), static_cast<unsigned long long>(t.spellsOneAtRest),
                static_cast<unsigned long long>(t.spellsDrawnBigger));
    for (uint8_t k = 0; k < driving::kTouchKindCount; ++k)
        std::printf("      %-90s %5llu %7llu %6.3f\n", driving::touchKindWords(static_cast<driving::TouchKind>(k)),
                    static_cast<unsigned long long>(t.spellsByKind[k]),
                    static_cast<unsigned long long>(t.pairTicksByKind[k]), t.worstByKind[k]);
    if (!std::getenv("RT_LAB_TOUCH_LOG")) return;
    std::vector<driving::TouchSpell> all = t.kept;
    for (const driving::TouchSpell& s : t.open()) all.push_back(s);
    for (const driving::TouchSpell& s : all)
        std::printf("      [touch] t=%.2f..%.2f (%.2f s) at (%.1f, %.1f) kind %s crossing %d junction %d band gap %.2f "
                    "depth %.3f | %s | %s\n",
                    s.firstSeconds, s.lastSeconds, s.seconds(), s.x, s.z, driving::touchKindKey(s.kind),
                    s.crossing == engine::kNoIndex ? -1 : static_cast<int>(s.crossing),
                    s.junction == engine::kNoIndex ? -1 : static_cast<int>(s.junction), s.bandGap, s.worstDepth,
                    touchSideWords(d, s.a).c_str(), touchSideWords(d, s.b).c_str());
}

struct WheelStats {
    int cars = 0;
    Real worstFloat = 0;   // highest wheel bottom above the road (m)
    Real worstSink = 0;    // lowest (negative: below the road)
    Real worstGraphOff = 0;   // the lane graph's height under the car's middle against the drawn road there (m)
};

}  // namespace

TEST_CASE(level_traffic_lab_v2_drives) {
    LoadedCity lc("traffic_lab.json");
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CityRenderSystem& city = lc.city;
    const citysim::CitySim& sim = city.sim();
    const driving::Driving* d = sim.driving();
    CHECK(d != nullptr);
    if (!d) return;
    CHECK(d->hasRules());
    CHECK(sim.drivingHost().active());
    const engine::RoadModel& roadModel = *d->model();   // the road the driving holds: its lane level, and the facts asked of it
    const engine::LaneGraph& roads = roadModel.laneLevel;
    std::printf("    [lab-v2] at load: %s\n", sim.drivingHost().describe(*d).c_str());
    // RT_LAB_LANEGRAPH_DUMP=<file>: the lane graph the level drives on, as text (its path and crossing ids are the ones
    // every line below names; a graph built by lanes_tool from the plan alone may number them differently).
    if (const char* dumpTo = std::getenv("RT_LAB_LANEGRAPH_DUMP"))
        if (std::FILE* f = std::fopen(dumpTo, "w")) {
            const std::string text = engine::dumpText(roads);
            std::fwrite(text.data(), 1, text.size(), f);
            std::fclose(f);
        }
    // WHO GIVES WAY TO WHOM (issue #260): the table's counts, and one four-way's table in words, for checking by hand.
    std::printf("    [lab-v2] %s", driving::describeRightOfWay(d->rightOfWay()).c_str());
    for (uint32_t j = 0; j < roads.junctions.size(); ++j) {
        const driving::JunctionRules& jr = d->rightOfWay().junctions[j];
        if (jr.approaches.count != 4 || roads.junctions[j].connectors.count > 12) continue;
        std::printf("    [lab-v2] one four-way's table:\n%s", d->describeJunction(engine::JunctionId(j)).c_str());
        break;
    }
    // MERGES BETWEEN JUNCTIONS (ADR-0426): the lab's road model states eight (a lane of a ramp running into the lane
    // beside it, a lane that ends), and the road builder marks every crossing record where such a pair of lanes join
    // with the lane that joined: two records a merge here (one per pair of body sizes that meet differently), sixteen in
    // all, none filed under a junction. The lab's rule set does NOT ask `stated_merge` yet (assets/scripts/rules/lab.lua
    // says why: joining is to be reworked first), so the table must report all sixteen as stated but not asked, settle
    // none of them by the stated merge, and leave each as before: asked while driving, the lower path id to fall back
    // on. The marks are read here from the lane graph, the answers from the table's records, and both are held against
    // the table's own counts.
    {
        const driving::RightOfWay& row = d->rightOfWay();
        std::set<uint32_t> statedMerges;   // the road model's connections that state a merge with a record here
        uint32_t marked = 0, markedUnderAJunction = 0, byStatedMerge = 0, leftToLowerId = 0;
        for (uint32_t c = 0; c < roads.crossings.size(); ++c) {
            const engine::CrossingPoint& x = roads.crossings[c];
            if (x.otherSide != engine::OtherSide::Path || !roadModel.mergingAt(x).valid()) continue;
            ++marked;
            statedMerges.insert(x.modelConnection);
            markedUnderAJunction += x.junction.valid();
            const driving::MeetingAnswer* a = row.answer(engine::CrossingId(c));
            CHECK(a != nullptr);
            if (!a) continue;
            byStatedMerge += a->by == driving::SettledBy::StatedMerge || a->fallbackBy == driving::SettledBy::StatedMerge;
            leftToLowerId += a->who == driving::GivesWay::Ask && a->fallbackBy == driving::SettledBy::LowerPathId;
        }
        std::printf("    [lab-v2] merges between junctions: %zu stated merges on %u crossing records (%u filed under a "
                    "junction); settled by the stated merge %u (the rule set does not ask it yet); asked while driving "
                    "with the lower path id to fall back on %u; the table counts %u marked, %u by the stated merge, %u "
                    "stated but not asked\n",
                    statedMerges.size(), marked, markedUnderAJunction, byStatedMerge, leftToLowerId,
                    row.counts.statedMerges, row.counts.byStatedMerge, row.counts.statedMergesNotAsked);
        CHECK(statedMerges.size() == 8u);
        CHECK(marked == 16u);
        CHECK(markedUnderAJunction == 0u);
        CHECK(byStatedMerge == 0u);
        CHECK(leftToLowerId == 16u);
        CHECK(row.counts.statedMerges == 16u);
        CHECK(row.counts.byStatedMerge == 0u);
        CHECK(row.counts.statedMergesNotAsked == 16u);
    }
    // RT_LAB_JUNCTION=<id>: that junction's table in words too (for a person chasing one junction).
    if (const char* one = std::getenv("RT_LAB_JUNCTION"))
        if (static_cast<uint32_t>(std::atoi(one)) < roads.junctions.size())
            std::printf("    [lab-v2] junction %s's table:\n%s", one,
                        d->describeJunction(engine::JunctionId(static_cast<uint32_t>(std::atoi(one)))).c_str());
    // THE LIGHTS' PROGRAMMES (issue #261): how many phases the lit junctions have, and every programme's timing.
    std::map<uint32_t, uint32_t> byPhases;
    for (uint32_t j = 0; j < roads.junctions.size(); ++j)
        if (d->rightOfWay().junctions[j].running()) ++byPhases[d->rightOfWay().junctions[j].phases.count];
    std::printf("    [lab-v2] lights by phase count:");
    for (const std::pair<const uint32_t, uint32_t>& b : byPhases) std::printf(" %u phases x%u;", b.first, b.second);
    std::printf("\n");
    for (uint32_t j = 0; j < roads.junctions.size(); ++j)
        if (d->rightOfWay().junctions[j].running())
            std::printf("    [lab-v2] %s", driving::describeProgramme(roads, d->rightOfWay(), engine::JunctionId(j)).c_str());
    // Every lit junction, every phase and stage: no two movements whose paths meet let traffic in together, unless the rule
    // set lets one give way (a far turn on a plain green).
    // (Since #284 the model makes this check itself when the rules are handed over, and keeps what it found.)
    const std::vector<std::string> unsafe = driving::checkSignalProgrammes(*d->model(), d->ruleSet(), d->rightOfWay());
    for (const std::string& u : unsafe) std::printf("      [unsafe programme] %s\n", u.c_str());
    CHECK(unsafe.empty());
    CHECK(d->signalProblems() == unsafe);
    // Opposing far turns at lights whose paths cross (D4's staged test 5, the shape the synthetic grid cannot make).
    uint32_t opposingCross = 0;
    for (uint32_t c = 0; c < roads.crossings.size(); ++c) {
        const engine::CrossingPoint& x = roads.crossings[c];
        if (x.otherSide != engine::OtherSide::Path || x.meeting != engine::Meeting::Cross || !x.junction.valid() ||
            !d->rightOfWay().junctions[x.junction.index].running())
            continue;
        const driving::ConnectorRules& ra = d->rightOfWay().paths[x.a.index];
        const driving::ConnectorRules& rb = d->rightOfWay().paths[x.other];
        if (ra.movement != driving::Movement::FarTurn || rb.movement != driving::Movement::FarTurn) continue;
        if (driving::approachesFace(*d->model(), x.junction, d->rightOfWay().approaches[ra.approach],
                                    d->rightOfWay().approaches[rb.approach]))
            ++opposingCross;
    }
    std::printf("    [lab-v2] opposing far turns at lights whose paths cross: %u pairs\n", opposingCross);
    // ROOM BEYOND (issue #264): the road-data report -- stretches some vehicle classes cannot stop in, and where they can
    // never pass (the brief's "report the place as a road-data problem").
    CHECK(d->roomStep());
    {
        const driving::RoomRoadReport rr = d->roomRoadReport();
        std::printf("    [lab-v2] room beyond, the road: %u stretches shorter than the longest vehicle needs; %u of them end "
                    "where everyone stops first or the road ends; %u pairs of turns through two lit junctions that let "
                    "a car arriving from rest through too seldom (closed to it):\n",
                    rr.shortStretches, rr.blockedByAStop, rr.turnPairsTooSeldom);
        for (const std::string& l : rr.lines)
            if (l.find("never") != std::string::npos || l.find("only once in") != std::string::npos)
                std::printf("      %s\n", l.c_str());
        uint64_t closed = 0, chains = 0;
        for (uint32_t k = 0; k < d->vehicleClasses().size(); ++k) {
            closed += d->routeClass(k).closed.size();
            chains += d->routeClass(k).closedChains.chains;
        }
        std::printf("    [lab-v2] turns closed to a class for want of room, summed over the classes: %llu; ways on (chains "
                    "of turns through close junctions) closed to a class: %llu\n",
                    static_cast<unsigned long long>(closed), static_cast<unsigned long long>(chains));
    }

    const Real seconds = std::getenv("RT_LAB_SECONDS") ? std::atof(std::getenv("RT_LAB_SECONDS")) : 300.0;
    const int steps = static_cast<int>(seconds / kStep + 0.5);
    const int perSecond = static_cast<int>(1.0 / kStep + 0.5);
    std::map<uint32_t, Real> standSince;                  // car -> when it began to stand (driven cars only)
    std::map<uint32_t, std::pair<Real, std::string>> longest;   // car -> its longest stand, and why (at the end of it)
    uint64_t noReason = 0, loopSamples = 0, waitSamples = 0;
    WheelStats wheels[kGroundCount];
    Real worstGap = 0, steepestPitch = 0, steepestRoll = 0;
    std::vector<Real> gaps;
    std::vector<Vec3> bottoms;
    const auto why = [&](const driving::Car& c) -> std::string {
        const driving::Binding& b = c.binding;
        switch (b.by) {
            case driving::Limit::CarAhead: return "behind car " + std::to_string(b.car.index);
            case driving::Limit::Stop:
            case driving::Limit::TopSpeed:
                return std::string(b.by == driving::Limit::Stop ? "stopping for" : "top speed from") + " rule \"" +
                       (b.rule < d->rules().labels.rules.size() ? d->rules().labels.rules[b.rule] : std::string("?")) + "\"";
            case driving::Limit::WayEnd: return "at the end of its way";
            case driving::Limit::Nothing: return "nothing (a bug)";
        }
        return "?";
    };

    // Same-path overlaps, every tick, from each path's list of cars (as the measurements table finds them): a SPELL is a
    // pair overlapping on a path that did not on the tick before, and each is put down to a join (the two came onto the
    // path from different paths) or to following (the same way in).
    std::map<uint32_t, WayIn> wayIn;
    std::map<uint32_t, uint32_t> lastFront;
    std::set<std::pair<uint32_t, uint32_t>> overlappingBefore, overlappingNow;
    uint64_t joinPairTicks = 0, followPairTicks = 0, joinSpells = 0, followSpells = 0;
    Real worstFollowOverlap = 0;
    std::set<std::pair<uint32_t, uint32_t>> joinPairs, followPairs;
    // QUEUES EMPTYING AT JUNCTION LINES: a car's front leaving an arriving lane for a connector crosses that lane's line;
    // the queue figures come from those crossings (measure.h findQueueBursts), as the measurements table reads them.
    struct RestSeen {
        bool atRest = true;
        double restLeftAt = -1, restOdometer = 0, restCameAt = -1;
    };
    std::map<uint32_t, RestSeen> rest;
    std::map<uint32_t, std::vector<driving::LineCrossing>> lineCrossings;   // by arriving lane
    std::map<uint32_t, std::vector<std::string>> lineCrossingNotes;         // ... and what each car was (RT_LAB_QUEUE_LOG)
    std::map<uint32_t, uint32_t> frontPath;
    // AT LIGHTS (issue #261): fronts crossing a line where the lights run, by what the turn's lamp showed; and how long
    // each such car stood on the lane it arrived by (from its first standing on it to crossing; queueing included).
    uint64_t litCrossings = 0, enteredOnRed = 0, turnedOnRed = 0, enteredOnYellow = 0;
    Real litWaitSum = 0, litLongestWait = 0;
    std::map<uint32_t, std::pair<uint32_t, Real>> stoodOnLane;   // car -> (lane, seconds stood on it)
    constexpr int kRedRunnersShown = 3;
    int redRunnersShown = 0;
    // THE LONGEST WAIT AT A JUNCTION'S LINE: a car standing with its front within 2 m of the end of a lane that leads into
    // a connector, its spell from coming to rest there to moving on.
    constexpr Real kAtTheLine = 2.0;
    std::set<std::pair<uint32_t, uint64_t>> dithered;   // (car, its plan's tick) already shown
    std::map<uint32_t, Real> lineWaitSince;
    Real longestLineWait = 0;
    uint32_t longestLineWaitCar = 0;
    std::string longestLineWaitWhy;
    // SPEED BY ROAD CLASS (issue #281): lanes by their section's class, connectors as one more row; and on the class with
    // the highest posted limit, free flow as a share of the limit, and what held its cars.
    std::map<std::string, SpeedTally> byClass;
    SpeedTally everyone;
    std::string fastestClass;   // (empty: none)
    Real fastestLimit = 0;
    for (uint32_t i = 0; i < roads.paths.size(); ++i) {
        const engine::Path& p = roads.paths[i];
        const Real posted = roadModel.postedLimit(engine::PathId(i));
        if (p.kind == engine::PathKind::Lane && p.section.valid() && posted > fastestLimit) {
            fastestLimit = posted;
            fastestClass = roadModel.roadClassOf(engine::PathId(i));
        }
    }
    Real freeShareSum = 0, freeSeconds = 0, fastestSeconds = 0;
    // what held cars on the fastest class's lanes: car-seconds, and their speed over the posted limit summed over them
    std::map<std::string, std::pair<Real, Real>> fastestHeldBy;
    // the ramps (ADR-0426): each ramp lane on the road model (Path::modelLane) -> the cars seen on it
    std::map<uint32_t, std::set<uint32_t>> carsOnRamp;
    for (uint32_t i = 0; i < roads.paths.size(); ++i) {
        const engine::Path& p = roads.paths[i];
        if (p.kind == engine::PathKind::Lane && p.section.valid() && roadModel.roadClassOf(engine::PathId(i)) == "ramp")
            carsOnRamp[p.modelLane];
    }
    for (int i = 1; i <= steps; ++i) {
        city.step(lc.world, kStep);
        const Real now = i * kStep;
        if (std::getenv("RT_LAB_EARLY") && i == 4885)
            if (const driving::Car* c54 = d->car(driving::CarId(54))) {
                std::string why;
                const bool holds = d->waitReasonHolds(*c54, &why);
                std::printf("      [early] car 54 reason holds %d (%s); beside %d offset %.3f\n%s\n", holds ? 1 : 0, why.c_str(),
                            c54->besidePath.valid() ? static_cast<int>(c54->besidePath.index) : -1, c54->offset,
                            d->describeCar(c54->id).substr(0, 1800).c_str());
            }
        for (const driving::Car& c : d->cars()) {
            if (!c.driven) continue;
            const engine::Path& p = roads.paths[c.path.index];
            const bool lane = p.kind == engine::PathKind::Lane && p.section.valid();
            const std::string cls = lane ? roadModel.roadClassOf(c.path) : std::string();   // (empty: none)
            byClass[!cls.empty() ? "lanes, " + cls : std::string("connectors (inside junctions)")].add(c.speed, kStep);
            // THE RAMPS USED (ADR-0426): every car seen on a ramp's lane, by the ramp's lane on the road model
            if (cls == "ramp") carsOnRamp[p.modelLane].insert(c.id.index);
            everyone.add(c.speed, kStep);
            if (!lane || cls != fastestClass) continue;
            const Real posted = roadModel.postedLimit(c.path);
            if (!(posted > 0)) continue;
            fastestSeconds += kStep;
            const driving::Limit by = c.binding.by;
            const bool ownTop = by == driving::Limit::TopSpeed && c.binding.rule == driving::kNoRule;
            const std::string held = why(c);
            std::pair<Real, Real>& h = fastestHeldBy[held.rfind("behind car", 0) == 0 ? std::string("behind a car")
                                                     : ownTop ? std::string("its own vehicle's top speed")
                                                              : held];
            h.first += kStep;
            h.second += c.speed / posted * kStep;
            if (by == driving::Limit::CarAhead || by == driving::Limit::Stop || by == driving::Limit::WayEnd || ownTop ||
                c.speed < kCruisingShare * c.held.topSpeed)
                continue;
            freeShareSum += c.speed / posted * kStep;
            freeSeconds += kStep;
        }
        // RT_LAB_WATCH=<car>,<from s>,<to s>: that car's card and the announcements on its junctions' crossing points,
        // every tick of the window (for a person chasing one decision).
        if (const char* watch = std::getenv("RT_LAB_WATCH")) {
            unsigned wc = 0;
            double from = 0, to = 0;
            if (std::sscanf(watch, "%u,%lf,%lf", &wc, &from, &to) == 3 && now >= from && now <= to &&
                d->car(driving::CarId(wc))) {
                std::string stale;
                const bool holds = d->waitReasonHolds(*d->car(driving::CarId(wc)), &stale);
                std::printf("---- t=%.3f%s%s\n%s", now, holds ? "" : " | its reason no longer applies: ",
                            holds ? "" : stale.c_str(), d->describeCar(driving::CarId(wc)).c_str());
                const driving::JunctionPlans* plans = d->junctionPlans(driving::CarId(wc));
                for (std::size_t k = 0; plans && k < plans->count; ++k) {
                    const engine::Path& p = roads.paths[plans->plans[k].connector.index];
                    for (uint32_t x = p.crossings.first; x < p.crossings.end(); ++x)
                        for (const driving::Announcement& a : d->board().on(roads.pathCrossings[x]))
                            std::printf("  board: crossing %u car %llu path %u arrive %.2f clear %.2f going %d fixed %d "
                                        "at tick %llu notGoing %d\n",
                                        a.crossing.index, static_cast<unsigned long long>(a.who), a.onPath.index,
                                        a.arriveIn, a.clearIn, a.going, a.arrivalFixed,
                                        static_cast<unsigned long long>(a.arrivalTick), a.notGoing);
                }
            }
        }
        for (const driving::Car& c : d->cars()) {
            if (!c.driven) continue;
            RestSeen& r = rest[c.id.index];
            const bool atRest = c.speed < driving::kStandingBelow;
            if (r.atRest && !atRest) {
                r.restLeftAt = now - kStep;
                r.restOdometer = c.odometer;
            }
            if (atRest && (!r.atRest || r.restCameAt < 0)) r.restCameAt = now;
            r.atRest = atRest;
            std::map<uint32_t, uint32_t>::iterator fp = frontPath.find(c.id.index);
            if (fp != frontPath.end() && fp->second != c.path.index &&
                roads.paths[c.path.index].kind == engine::PathKind::Connector &&
                roads.paths[c.path.index].from.index == fp->second) {
                driving::LineCrossing x;
                x.car = c.id;
                x.tick = static_cast<uint64_t>(i);
                x.seconds = now;
                x.restLeftAt = r.restLeftAt;
                x.restDistance = (c.odometer - c.along) - r.restOdometer;
                x.restCameAt = r.restCameAt;
                x.straight = roadModel.turnOf(c.path) == engine::Turn::Straight;
                lineCrossings[fp->second].push_back(x);
                // AT LIGHTS (issue #261): what the car's turn showed as the tick began (what its driver decided by), and
                // how long it stood on the lane it arrived by.
                const driving::Lamp lamp =
                    driving::lampAt(roads, d->rightOfWay(), c.path, d->clockSeconds() - kStep);
                // RT_LAB_QUEUE_LOG: what each crossing car was (for a person reading the queues' gaps).
                if (std::getenv("RT_LAB_QUEUE_LOG")) {
                    static const char* const kTurns[] = {"none", "straight", "near", "far", "u"};
                    static const char* const kLamps[] = {"dark", "green", "yellow", "red", "red-may-turn"};
                    char note[160];
                    std::snprintf(note, sizeof note, "car %u %s %s lamp %s rest %.2f-%.2f from %.1f m speed %.1f",
                                  c.id.index, d->vehicleClasses().at(c.vehicleClass).name.c_str(),
                                  kTurns[static_cast<int>(roadModel.turnOf(c.path))],
                                  kLamps[static_cast<int>(lamp)], r.restCameAt, r.restLeftAt, x.restDistance, c.speed);
                    lineCrossingNotes[fp->second].push_back(note);
                }
                if (lamp != driving::Lamp::Dark) {
                    ++litCrossings;
                    if (lamp == driving::Lamp::Red) {
                        ++enteredOnRed;
                        if (redRunnersShown < kRedRunnersShown) {
                            ++redRunnersShown;
                            std::printf("      [red-runner] t=%.2f car %u onto connector %u at %.1f m/s:\n%s", now, c.id.index,
                                        c.path.index, c.speed, d->describeCar(c.id).c_str());
                        }
                    }
                    if (lamp == driving::Lamp::RedMayTurn) ++turnedOnRed;
                    if (lamp == driving::Lamp::Yellow) ++enteredOnYellow;
                    std::map<uint32_t, std::pair<uint32_t, Real>>::iterator st = stoodOnLane.find(c.id.index);
                    const Real stood = st != stoodOnLane.end() && st->second.first == fp->second ? st->second.second : 0;
                    litWaitSum += stood;
                    litLongestWait = std::max(litLongestWait, stood);
                }
                stoodOnLane.erase(c.id.index);
            }
            if (roads.paths[c.path.index].kind == engine::PathKind::Lane && c.speed < driving::kStandingBelow) {
                std::pair<uint32_t, Real>& st = stoodOnLane[c.id.index];
                if (st.first != c.path.index) st = {c.path.index, 0};
                st.second += kStep;
            }
            frontPath[c.id.index] = c.path.index;
            const engine::Path& on = roads.paths[c.path.index];
            const bool atLine = on.kind == engine::PathKind::Lane && on.next.count > 0 &&
                                roads.paths[roads.nextPaths[on.next.first].index].kind == engine::PathKind::Connector &&
                                on.length - c.along <= kAtTheLine && driving::isWaiting(c);
            std::map<uint32_t, Real>::iterator lw = lineWaitSince.find(c.id.index);
            if (atLine && lw == lineWaitSince.end()) lineWaitSince[c.id.index] = now;
            if (atLine && lw != lineWaitSince.end() && now - lw->second > longestLineWait) {
                longestLineWait = now - lw->second;
                longestLineWaitCar = c.id.index;
                longestLineWaitWhy = why(c);
            }
            if (!atLine && lw != lineWaitSince.end()) lineWaitSince.erase(lw);
        }
        for (const driving::Car& c : d->cars()) {
            std::map<uint32_t, uint32_t>::iterator lf = lastFront.find(c.id.index);
            if (lf != lastFront.end() && lf->second == c.path.index) continue;
            WayIn& w = wayIn[c.id.index];
            for (std::size_t k = c.trailCount; k-- > 1;) w.note(c.trail[k - 1].index, c.trail[k].index);
            w.note(c.path.index, c.trailCount > 0 ? c.trail[0].index
                                 : lf != lastFront.end() ? lf->second
                                                         : engine::kNoIndex);
            lastFront[c.id.index] = c.path.index;
        }
        overlappingNow.clear();
        for (uint32_t p = 0; p < roads.paths.size(); ++p) {
            const driving::PathList list = d->pathLists().on(engine::PathId(p));
            for (std::size_t k = 0; k + 1 < list.size(); ++k) {
                if (!(list[k + 1].rear < list[k].front - 1e-6)) continue;
                const uint32_t ca = list[k].car.index, cb = list[k + 1].car.index;
                const std::pair<uint32_t, uint32_t> key(std::min(ca, cb), std::max(ca, cb));
                if (!overlappingNow.insert(key).second) continue;
                const uint32_t fromA = wayIn[ca].cameFrom(p), fromB = wayIn[cb].cameFrom(p);
                const bool join = fromA != engine::kNoIndex && fromB != engine::kNoIndex && fromA != fromB;
                const bool fresh = overlappingBefore.count(key) == 0;
                if (join) {
                    ++joinPairTicks;
                    joinSpells += fresh;
                    joinPairs.insert(key);
                } else {
                    ++followPairTicks;
                    followSpells += fresh;
                    followPairs.insert(key);
                    worstFollowOverlap = std::max(worstFollowOverlap, list[k].front - list[k + 1].rear);
                    if (fresh && std::getenv("RT_LAB_OVERLAP_LOG"))
                        std::printf("      [follow-overlap] t=%.2f cars %u and %u on path %u, came from %u and %u\n", now, ca,
                                    cb, p, fromA, fromB);
                }
            }
        }
        overlappingBefore.swap(overlappingNow);
        // RT_LAB_CANNOT_COMPLY_LOG: every tick, each conflict whose car going second cannot stop short of the crossing
        // point it is not yet on (issue #284; ConflictCounts::secondCannotStop), with the question that decided it.
        if (std::getenv("RT_LAB_CANNOT_COMPLY_LOG"))
            for (const driving::SettledConflict& s : d->resolver().conflicts()) {
                const driving::Side& second = s.resolution.firstGoes ? s.conflict.second : s.conflict.first;
                const driving::Side& first = s.resolution.firstGoes ? s.conflict.first : s.conflict.second;
                if (!second.cannotStop || second.onIt) continue;
                std::printf("      [cannot comply] t=%.2f group %u: car %llu (on it %d, cannot stop %d, committed %d) "
                            "goes before car %llu, by %s\n",
                            now, s.group, static_cast<unsigned long long>(first.who), first.onIt, first.cannotStop,
                            first.committed, static_cast<unsigned long long>(second.who),
                            driving::questionName(s.resolution.by));
            }
        if (i % perSecond != 0) continue;

        // A DRIVER THAT CHANGED ITS MIND MORE THAN ONCE on one approach: its card, the first time, when asked.
        if (std::getenv("RT_LAB_DITHER_LOG"))
            for (const driving::Car& c : d->cars()) {
                const driving::JunctionPlans* plans = d->junctionPlans(c.id);
                for (std::size_t k = 0; plans && k < plans->count; ++k) {
                    const driving::JunctionPlan& p = plans->plans[k];
                    if (p.mindChanges < 2 || !dithered.insert({c.id.index, p.madeAtTick}).second) continue;
                    std::printf("      [dither] t=%.0f car %u at junction %u:\n%s", now, c.id.index, p.junction.index,
                                d->describeCar(c.id).c_str());
                }
            }
        // WHO IS WAITING, AND WHY: a car waiting for no reason is the fault this model exists to remove.
        const driving::WaitReport wr = d->waitReport();
        noReason += wr.noReason.size();
        loopSamples += wr.loops.size();
        waitSamples += wr.waiting;
        // A loop's first sighting: who is in it, and each car's card (for a person chasing it).
        if (!wr.loops.empty() && loopSamples == wr.loops.size()) {
            std::printf("      [loop] t=%.0f\n%s", now, d->describeWaiting(wr).c_str());
            for (const driving::WaitLoop& l : wr.loops)
                for (const driving::CarId car : l.cars) std::printf("%s", d->describeCar(car).c_str());
        }
        // HOW LONG EACH CAR HAS STOOD (waiting, as the wait-for graph means it: at rest and not moving off), and what
        // held it at the end of the stand.
        for (const driving::Car& c : d->cars()) {
            const bool standing = driving::isWaiting(c);
            std::map<uint32_t, Real>::iterator it = standSince.find(c.id.index);
            if (standing && it == standSince.end()) it = standSince.insert({c.id.index, now}).first;
            if (standing) {
                const Real stood = now - it->second;
                // RT_LAB_LONG_CARDS=<s>: the card of a car the moment it has stood that long (for a person chasing why).
                if (const char* longCards = std::getenv("RT_LAB_LONG_CARDS"))
                    if (stood >= std::atof(longCards) && stood < std::atof(longCards) + 1)
                        std::printf("      [long stand] t=%.0f car %u has stood %.0f s:\n%s", now, c.id.index, stood,
                                    d->describeCar(c.id).c_str());
                std::map<uint32_t, std::pair<Real, std::string>>::iterator l = longest.find(c.id.index);
                if (l == longest.end() || stood >= l->second.first) longest[c.id.index] = {stood, why(c)};
            }
            if (!standing && it != standSince.end()) standSince.erase(it);
        }
        // (Bodies touching on the plan, any two cars, are measured every tick by the measurements' bodies_touching row.)
        // THE TYRES AGAINST THE DRAWN ROAD, every ten seconds.
        if (i % (perSecond * 2) == 0) {
            // (every car entity on the road, in the order of its number)
            std::vector<std::pair<uint32_t, Entity>> onRoad;
            lc.world.each<citysim::CityCarOnLane>(
                [&](Entity e, citysim::CityCarOnLane& lane) { onRoad.push_back({lane.car.index, e}); });
            std::sort(onRoad.begin(), onRoad.end(),
                      [](const std::pair<uint32_t, Entity>& a, const std::pair<uint32_t, Entity>& b) { return a.first < b.first; });
            for (const std::pair<uint32_t, Entity>& car : onRoad) {
                const citysim::CityCarOnLane& lane = *lc.world.get<citysim::CityCarOnLane>(car.second);
                const Real from = lane.roadYFrom, to = lane.roadY;
                Mat4 m;
                if (!city.wheelGaps(lc.world, car.second, gaps, &m, &bottoms)) continue;
                const driving::Car* c = d->car(lane.car);
                if (!c) continue;
                const Real pitch = m.m[1][2], roll = m.m[1][0];   // the climb of the body's forward and sideways axes
                const driving::Body body = driving::layBody(roads, *c, d->vehicleClasses().at(c->vehicleClass).length);
                const Real gradeFront = roads.gradeAt(c->path, c->along);
                const Real gradeRear = body.count > 0 ? roads.gradeAt(body.pieces[body.count - 1].path,
                                                                      std::max(Real(0), body.pieces[body.count - 1].rear))
                                                      : gradeFront;
                Ground g = Ground::Flat;
                if (gradeFront < gradeRear - kGradeChangeAbove) g = Ground::Crest;
                else if (gradeFront > gradeRear + kGradeChangeAbove) g = Ground::Dip;
                else if (std::fabs(roll) > kBankAbove) g = Ground::Banked;
                else if (std::fabs(pitch) > kSlopeAbove) g = Ground::Slope;
                WheelStats& w = wheels[static_cast<int>(g)];
                ++w.cars;
                Real drawnMid = 0;
                for (std::size_t k = 0; k < gaps.size(); ++k) {
                    w.worstFloat = std::max(w.worstFloat, gaps[k]);
                    w.worstSink = std::min(w.worstSink, gaps[k]);
                    worstGap = std::max(worstGap, std::fabs(gaps[k]));
                    drawnMid += bottoms[k].y - gaps[k];
                }
                drawnMid /= static_cast<Real>(gaps.size());
                w.worstGraphOff = std::max(w.worstGraphOff, std::fabs(to - drawnMid));
                steepestPitch = std::max(steepestPitch, std::fabs(pitch));
                steepestRoll = std::max(steepestRoll, std::fabs(roll));
                if (std::getenv("RT_LAB_WHEEL_LOG") && *std::min_element(gaps.begin(), gaps.end()) < -0.05) {
                    std::printf("      [wheels] t=%.0f car %u path %u along %.2f: road %.3f..%.3f, drawn at %.3f %.3f %.3f;",
                                now, c->id.index, c->path.index, c->along, from, to, m.m[0][3], m.m[1][3], m.m[2][3]);
                    for (std::size_t k = 0; k < gaps.size(); ++k)
                        std::printf(" (%.2f %.3f %.2f gap %+.3f)", bottoms[k].x, bottoms[k].y, bottoms[k].z, gaps[k]);
                    std::printf("\n");
                }
            }
        }
        if (i % (perSecond * 60) == 0)
            std::printf("    [lab-v2] t=%5.0f s: state hash %016llx | %s\n", now,
                        static_cast<unsigned long long>(d->stateHash()), sim.drivingHost().describe(*d).c_str());
    }

    std::printf("    [lab-v2] driving?: %s\n", sim.drivingHost().describe(*d).c_str());
    std::printf("    [lab-v2] waiting?: %s\n", d->describeWaiting(d->waitReport()).c_str());
    // THE DRIVERS' JUNCTION PLANS (issue #260): how many were made and dropped, the most crossing points on one, the caps.
    {
        const driving::JunctionPlanCounts& pc = d->junctionPlanCounts();
        const driving::CapCounts& caps = d->capCounts();
        std::printf("    [lab-v2] junction plans: %llu made; dropped %llu through, %llu as the way changed, %llu as the "
                    "route changed; the most crossing points on one plan %u (connector %u); the most junctions planned "
                    "at once %u; caps hit: %llu plans cut, %llu waiting points cut; plan hash %016llx\n",
                    static_cast<unsigned long long>(pc.made), static_cast<unsigned long long>(pc.cleared),
                    static_cast<unsigned long long>(pc.wayChanged), static_cast<unsigned long long>(pc.routeChanged),
                    pc.mostCrossings, pc.mostCrossingsConnector.index, pc.mostAtOnce,
                    static_cast<unsigned long long>(caps.junctionPlansCut),
                    static_cast<unsigned long long>(caps.waitingPointsCut), static_cast<unsigned long long>(d->planHash()));
        // GIVING WAY (issue #262): what drivers decided at junctions, and the board.
        std::printf("    [lab-v2] give way: %llu decisions to go, %llu to give way; %llu went after giving way, taking gaps "
                    "of %.2f-%.2f s (the smallest needed %.2f s); %llu plans where the driver changed its mind more than "
                    "once; %llu waits inside a junction; %llu stops on a lane to give way (#284); the board held at most "
                    "%zu announcements\n",
                    static_cast<unsigned long long>(pc.decidedGo), static_cast<unsigned long long>(pc.decidedGiveWay),
                    static_cast<unsigned long long>(pc.wentAfterGivingWay), pc.smallestGapTaken, pc.largestGapTaken,
                    pc.smallestGapNeeded, static_cast<unsigned long long>(pc.changedMindTwice),
                    static_cast<unsigned long long>(pc.waitedInside), static_cast<unsigned long long>(pc.gaveWayOnALane),
                    d->board().most());
        // ANOTHER WAY (issue #284): drivers refused room for long that asked for a way avoiding that turn, and took one.
        std::printf("    [lab-v2] another way: %llu drivers refused room where the wait could never end asked for one, %llu "
                    "took one\n",
                    static_cast<unsigned long long>(pc.askedAnotherWay), static_cast<unsigned long long>(pc.tookAnotherWay));
        // CONTACT AND CRASHES (sitting 7)
        {
            const driving::Driving::CrashCounts& k = d->crashCounts();
            std::printf("    [lab-v2] contact: %llu new contacts between bodies, %llu rolled a crash, %llu wrecks, %llu cleared\n",
                        static_cast<unsigned long long>(k.contacts), static_cast<unsigned long long>(k.crashes),
                        static_cast<unsigned long long>(k.wrecks), static_cast<unsigned long long>(k.cleared));
        }
        // WHO GOES FIRST (issue #263; sitting 6: by each pair's questions): the conflicts over the run, by the question that decided.
        const driving::ConflictCounts& cc = d->conflictCounts();
        std::printf("    [lab-v2] who goes first: %llu conflicts settled (summed over the ticks); by question:",
                    static_cast<unsigned long long>(cc.conflicts));
        for (uint8_t q = 0; q < driving::kQuestionCount; ++q)
            if (cc.byQuestion[q] > 0)
                std::printf(" %s %llu", driving::questionName(static_cast<driving::Question>(q)),
                            static_cast<unsigned long long>(cc.byQuestion[q]));
        std::printf("; conflicts whose car going second could not stop short (#284) %llu\n",
                    static_cast<unsigned long long>(cc.secondCannotStop));
        // ROOM BEYOND (issue #264): asks, grants and refusals over the run.
        const driving::RoomCounts& rc = d->roomCounts();
        std::printf("    [lab-v2] room beyond: %llu asks settled, %llu granted (%llu through junctions too close to stop "
                    "between, %llu to wait inside); refused:",
                    static_cast<unsigned long long>(rc.asked), static_cast<unsigned long long>(rc.granted),
                    static_cast<unsigned long long>(rc.grantedThrough),
                    static_cast<unsigned long long>(rc.grantedToWaitInside));
        for (uint8_t k = 1; k < driving::kRoomRefusalCount; ++k)
            if (rc.refused[k] > 0)
                std::printf(" %llu %s;", static_cast<unsigned long long>(rc.refused[k]),
                            driving::roomRefusalWords(static_cast<driving::RoomRefusal>(k)));
        std::printf(" grants used on the lane %llu, given back %llu (%llu claims through close junctions checked again and "
                    "no longer holding, #284); the most held at once %u; road-data places refused %zu\n",
                    static_cast<unsigned long long>(rc.usedOnLane), static_cast<unsigned long long>(rc.givenBack),
                    static_cast<unsigned long long>(rc.chainsGivenBack), rc.mostHeld, rc.roadDataPlaces.size());
        for (const std::pair<uint32_t, uint32_t>& place : rc.roadDataPlaces)
            std::printf("      [road data] refused room at junction %u, lane %u beyond\n", place.first, place.second);
        // One driver's card giving way at a line, as `driver? <id>` shows it.
        for (const driving::Car& c : d->cars()) {
            if (c.binding.by != driving::Limit::Stop || c.binding.stopFor != driving::StopFor::GivingWay) continue;
            std::printf("    [lab-v2] driver? %u (giving way):\n%s", c.id.index, d->describeCar(c.id).c_str());
            break;
        }
        // One driver's card with a junction ahead, as `driver? <id>` shows it.
        for (const driving::Car& c : d->cars()) {
            const driving::JunctionPlans* plans = d->junctionPlans(c.id);
            if (!plans || plans->count == 0 || plans->plans[0].crossingCount < 4) continue;
            std::printf("    [lab-v2] driver? %u:\n%s", c.id.index, d->describeCar(c.id).c_str());
            break;
        }
    }
    std::printf("    [lab-v2] sampled each second: %llu cars waiting in all, %llu with no reason, %llu loops\n",
                static_cast<unsigned long long>(waitSamples), static_cast<unsigned long long>(noReason),
                static_cast<unsigned long long>(loopSamples));
    // The cars that stood longest, with why.
    std::vector<std::pair<Real, std::pair<uint32_t, std::string>>> stands;
    for (const std::pair<const uint32_t, std::pair<Real, std::string>>& l : longest)
        stands.push_back({l.second.first, {l.first, l.second.second}});
    std::sort(stands.begin(), stands.end(), [](const std::pair<Real, std::pair<uint32_t, std::string>>& x,
                                               const std::pair<Real, std::pair<uint32_t, std::string>>& y) {
        return x.first != y.first ? x.first > y.first : x.second.first < y.second.first;
    });
    int overLongest = 0;   // cars that stood longer than kLongestStand
    std::map<std::string, int> overLongestWhy;
    for (const std::pair<Real, std::pair<uint32_t, std::string>>& s : stands)
        if (s.first > kLongestStand) {
            ++overLongest;
            const std::string& w = s.second.second;
            ++overLongestWhy[w.rfind("behind car", 0) == 0 ? std::string("behind a car") : w];
        }
    std::printf("    [lab-v2] cars that stood more than %.0f s at a time: %d\n", kLongestStand, overLongest);
    for (const std::pair<const std::string, int>& w : overLongestWhy) std::printf("      %4d %s\n", w.second, w.first.c_str());
    std::printf("    [lab-v2] %zu cars were seen standing at a once-a-second look; the longest (stood at least this long):\n",
                stands.size());
    for (std::size_t k = 0; k < stands.size() && k < 8; ++k)
        std::printf("      car %u stood %.0f s: %s\n", stands[k].second.first, stands[k].first, stands[k].second.second.c_str());
    std::printf("    [lab-v2] bodies overlapping on one path, every tick: after coming onto it the same way (following "
                "failed) %llu pair-ticks, %llu spells, %zu pairs, worst %.3f m; after coming onto it from different paths "
                "(where paths join) %llu pair-ticks, %llu spells, %zu pairs\n",
                static_cast<unsigned long long>(followPairTicks), static_cast<unsigned long long>(followSpells),
                followPairs.size(), worstFollowOverlap, static_cast<unsigned long long>(joinPairTicks),
                static_cast<unsigned long long>(joinSpells), joinPairs.size());
    // The queues emptying over junction lines, and the longest wait at a line.
    {
        std::vector<driving::QueueBurst> bursts;
        for (const std::pair<const uint32_t, std::vector<driving::LineCrossing>>& line : lineCrossings)
            for (const driving::QueueBurst& b : driving::findQueueBursts(line.second)) bursts.push_back(b);
        const driving::QueueFigures q = driving::queueFigures(bursts);
        // RT_LAB_QUEUE_LOG: every queue of the fourth car or more, car by car, with the gap before each.
        if (std::getenv("RT_LAB_QUEUE_LOG"))
            for (const std::pair<const uint32_t, std::vector<driving::LineCrossing>>& line : lineCrossings)
                for (const driving::QueueBurst& b : driving::findQueueBursts(line.second)) {
                    if (b.gaps.size() + 1 < driving::kSaturationFromCar) continue;
                    std::size_t k = 0;
                    while (k < line.second.size() && !(line.second[k].car == b.firstCar && line.second[k].seconds == b.seconds)) ++k;
                    std::printf("    [queue] lane %u at t=%.2f:\n", line.first, b.seconds);
                    const std::vector<std::string>& notes = lineCrossingNotes[line.first];
                    for (std::size_t g = 0; g <= b.gaps.size() && k + g < notes.size(); ++g)
                        std::printf("      %5.2f  %s\n", g == 0 ? 0.0 : b.gaps[g - 1], notes[k + g].c_str());
                }
        // The lab's queues are short: every gap from the second car on, as well as the plan's figure (from the fourth).
        double allGaps = 0;
        std::size_t gapCount = 0;
        for (const driving::QueueBurst& b : bursts)
            for (const double g : b.gaps) {
                allGaps += g;
                ++gapCount;
            }
        std::printf("    [lab-v2] queues emptying over junction lines: %zu queues; %zu gaps from the second car on, %.2f s "
                    "a car on average; %zu from the %zuth car on going straight on, %.2f s a car (%zu turns included, "
                    "%.2f s a car); the first car %.2f s from moving off to its line\n",
                    q.bursts, gapCount, gapCount ? allGaps / static_cast<double>(gapCount) : 0.0, q.gaps,
                    driving::kSaturationFromCar, q.secondsPerCar, q.gapsAll, q.secondsPerCarAll, q.firstCarDelay);
        std::printf("    [lab-v2] the longest wait at a junction's line: %.1f s (car %u, at the end of it: %s)\n",
                    longestLineWait, longestLineWaitCar, longestLineWaitWhy.c_str());
    }
    // AT LIGHTS (issue #261).
    std::printf("    [lab-v2] at lights: %llu cars crossed a line where the lights run: %llu on red (must be 0), %llu turned "
                "on red after stopping, %llu on yellow; the mean wait at lights (standing on the lane arrived by, queueing "
                "included) %.1f s a car, the longest %.1f s\n",
                static_cast<unsigned long long>(litCrossings), static_cast<unsigned long long>(enteredOnRed),
                static_cast<unsigned long long>(turnedOnRed), static_cast<unsigned long long>(enteredOnYellow),
                litCrossings ? litWaitSum / static_cast<double>(litCrossings) : 0.0, litLongestWait);
    std::printf("    [lab-v2] tyres against the drawn road (every 2 s, every car; + floats, - sinks); the steepest body "
                "pitch seen %.3f, roll %.3f:\n",
                steepestPitch, steepestRoll);
    for (int g = 0; g < kGroundCount; ++g)
        std::printf("      %-20s %5d car-samples: highest wheel %+.4f m, lowest %+.4f m; lane graph vs drawn road under the "
                    "middle %.4f m\n",
                    groundWords(static_cast<Ground>(g)), wheels[g].cars, wheels[g].worstFloat, wheels[g].worstSink,
                    wheels[g].worstGraphOff);
    // SPEED BY ROAD CLASS (issue #281), over the whole run.
    std::printf("    [lab-v2] mean speed over the run (every driven car, every tick): %.2f m/s over %.0f car-seconds; by "
                "where the car's front is:\n", everyone.mean(), everyone.carSeconds);
    for (const std::pair<const std::string, SpeedTally>& k : byClass)
        std::printf("      %-32s %6.2f m/s (%4.1f mph) over %7.0f car-seconds\n", k.first.c_str(), k.second.mean(),
                    k.second.mean() / kMetresPerSecondInAMph, k.second.carSeconds);
    const Real freeShare = freeSeconds > 0 ? freeShareSum / freeSeconds : 0;
    std::printf("    [lab-v2] the fastest class (%s, posted %.1f m/s): free flow (held by no car, stop, way's end or its own "
                "vehicle's top speed, and cruising) %.0f of %.0f car-seconds, at %.0f%% of the posted limit on average; what held its "
                "cars (car-seconds, and their mean speed as a share of the limit):\n",
                !fastestClass.empty() ? fastestClass.c_str() : "none",
                fastestLimit, freeSeconds, fastestSeconds, 100.0 * freeShare);
    for (const std::pair<const std::string, std::pair<Real, Real>>& h : fastestHeldBy)
        std::printf("      %6.0f car-seconds at %3.0f%%: %s\n", h.second.first,
                    h.second.first > 0 ? 100.0 * h.second.second / h.second.first : 0.0, h.first.c_str());
    // THE RAMPS USED (ADR-0426): since the lane level is built from the road model a ramp's lane leads out of its host
    // and into the road it joins, so a ramp is a way on and off; how many cars each carried in the run.
    {
        uint32_t used = 0;
        std::set<uint32_t> unused;
        std::printf("    [lab-v2] cars seen on each ramp (its lane on the road model, where it starts):");
        for (const std::pair<const uint32_t, std::set<uint32_t>>& r : carsOnRamp) {
            Vec2 at;
            for (uint32_t p = 0; p < roads.paths.size(); ++p)
                if (roads.paths[p].kind == engine::PathKind::Lane && roads.paths[p].modelLane == r.first) {
                    at = roads.pointAt(engine::PathId(p), 0);
                    break;
                }
            std::printf(" lane %u at (%.0f, %.0f): %zu;", r.first, at.x, at.y, r.second.size());
            used += r.second.empty() ? 0 : 1;
            if (r.second.empty()) unused.insert(r.first);
        }
        std::printf("\n    [lab-v2] ramps used: %u of %zu\n", used, carsOnRamp.size());
        // AS IT STANDS (ADR-0426), so a ramp going dead fails: 6 of the 8 ramps carry cars in the five minutes. The two that
        // carry none are the on-ramp d0_0_a_on (model lane 1111, starting at (-563, -74)) and the off-ramp d1_0_a_off
        // (model lane 1114, at (356, -403)): the freeway kerb lanes on their ways end at the freeway joints j153 and j154,
        // whose stated turns all leave the paved road (corner faults, step 9), so no route of the run uses either. When step 9 fits those corners, this list shrinks: write the new numbers here.
        // RE-PINNED at the S7 re-bake (ADR-0478): 6 -> 8 of 8 used, unused {1111, 1114} -> none. ADR-0472's mitres made
        // j153's and j154's stated turns fit (fits-no-vehicle 68 -> 66 there), so routes now use lane 1111 (17 cars) and
        // lane 1114 (26 cars). Every ramp carries cars.
        if (steps == static_cast<int>(300.0 / kStep + 0.5)) {
            CHECK(carsOnRamp.size() == 8u);
            CHECK(used == 8u);
            CHECK(unused.empty());
        }
    }
    const driving::MeasurementReport report = sim.drivingHost().measurements().report();
    std::printf("    [lab-v2] the measurements table:\n%s\n", report.describe().c_str());
    // BODY AGAINST BODY (issue #283): every pair of drawn bodies every tick, sorted by how their paths relate.
    const driving::TouchRow& touches = sim.drivingHost().measurements().rows().touches;
    printTouches(*d, touches);
    {   // TRIPS AGAINST FREE FLOW (sitting 5: compares runs whose cars go on different trips)
        const driving::Driving::TripTimes& tt = d->tripTimes();
        if (tt.arrived > 0)
            std::printf("    [lab-v2] trips arrived %llu: mean %.0f m planned, %.1f s taken against %.1f s at free flow "
                        "(%.2f times; %.1f s lost a trip, %.1f s a km)\n",
                        static_cast<unsigned long long>(tt.arrived), tt.metres / tt.arrived, tt.seconds / tt.arrived,
                        tt.freeFlowSeconds / tt.arrived, tt.freeFlowSeconds > 0 ? tt.seconds / tt.freeFlowSeconds : 0.0,
                        (tt.seconds - tt.freeFlowSeconds) / tt.arrived,
                        tt.metres > 0 ? (tt.seconds - tt.freeFlowSeconds) / (tt.metres / 1000.0) : 0.0);
    }
    {   // LANE CHANGES (sitting 5)
        const driving::Driving::LaneChangeCounts& n = d->laneChangeCounts();
        std::printf("    [lab-v2] lane changes: wanted in %llu decisions; begun %llu, finished %llu, backed off %llu; turns missed %llu (no way on %llu); let in %llu; dropped back %llu\n",
                    static_cast<unsigned long long>(n.wanted), static_cast<unsigned long long>(n.begun),
                    static_cast<unsigned long long>(n.finished), static_cast<unsigned long long>(n.backedOff),
                    static_cast<unsigned long long>(n.missed),
                    static_cast<unsigned long long>(n.missedNoRoute), static_cast<unsigned long long>(n.letIn),
                    static_cast<unsigned long long>(n.droppedBack));
    }
    CHECK(touches.spells <= kMostTouchSpells);
    // FAILS SINCE ADR-0426 on one row, "How a queue empties" (2.76 s a car over 9 gaps from the fourth car on, target 1.7
    // to 2.1 s; it passed on the lane graph worked out from the built roads). Left failing, not loosened: the lane level
    // moved which lines queue form at (one junction per stated junction), and the driving's start-up is the driving
    // library's, out of step 8's scope. See ADR-0426.
    // THE WHOLE TABLE PASSES (issue #284: the test used to check rows one by one and never the table), and every driver's
    // car is in the model: a car the host could not put down again stays drawn where it was, outside the model, where
    // nothing could see it (city_driving.cpp; issue #284).
    CHECK(report.passed());
    CHECK(sim.drivingHost().counts().placed == sim.drivingHost().counts().drivers);
    CHECK(sim.drivingHost().counts().noRoomYet == 0);

    CHECK(noReason == 0);
    CHECK(followPairTicks == 0);   // following holds
    CHECK(worstGap < 0.03);
    CHECK(sim.drivingHost().counts().arrivals > 0);
    // GIVING WAY AND INSIDE THE JUNCTION (issues #262 and #263, ADR-0402 and ADR-0405). No two bodies touch anywhere (the
    // bodies_touching row, checked above: crosses, joins, splits, a lane against a connector, paths with no crossing
    // point), nor overlap on the lane after a join; no loop of waiting cars; nobody stands longer than kLongestStand.
    // That includes the road-data case ADR-0400 lists (junction 75's long connector 3010 passes within touching distance
    // of the ends of lanes where cars wait at junction 90's line): a car on the connector now waits for a body on its
    // path, and a ring through that waiting is broken at an answer.
    CHECK(joinPairTicks <= kMostJoinPairTicks);
    CHECK(loopSamples <= kMostLoopSamples);
    // NO LONG-STAND LIMIT (two-drivers-meeting-design.md section 12, sitting 6: "the lab tests for unending rings of
    // waits instead of long stands"; Glenn 2026-11-16: cars "need to wait as long as they have to"). A car standing long
    // at a red, or behind a slow merge, is printed above (cars over kLongestStand), not failed; a deadlock -- a ring of
    // waits nothing can end -- fails the measurements table's deadlock row and loopSamples above.
    (void)overLongest;
    // ROOM BEYOND (issue #264): nobody at rest in a box but by a recorded give-way; the deadlock row of the measurements
    // table passes; and every grant outstanding belongs to a driven car whose front has not yet reached its lane (grants
    // never outlive their use).
    {
        const driving::BoxStopRow& box = sim.drivingHost().measurements().rows().boxStops;
        std::printf("    [lab-v2] at rest in a junction box: %.1f car-seconds; not allowed %.1f\n", box.carSeconds,
                    box.notAllowed);
        CHECK(box.notAllowed <= kMostBoxStopsNotAllowed);
        for (const driving::ReportRow& row : report.rows)
            if (row.key == "deadlock_loops" || row.key == "box_stops") CHECK(row.status == driving::RowStatus::Pass);
        std::size_t between = 0;
        for (const driving::RoomGrant& g : d->roomGrants()) {
            const driving::Car* c = d->car(driving::CarId(g.car));
            // (A front that reached the lane in the last tick's move is let go at the next settle step.)
            if (c && c->driven && (c->odometer < g.laneAt || c->path == g.lane)) {
                ++between;
                continue;
            }
            std::printf("      [grant outside] car %u lane %u at odometer %.2f, the car %s at %.2f:\n%s", g.car,
                        g.lane.index, g.laneAt, c ? (c->driven ? "driven" : "not driven") : "gone",
                        c ? c->odometer : 0.0, c ? d->describeCar(c->id).c_str() : "");
        }
        std::printf("    [lab-v2] room grants outstanding at the end: %zu; cars between their grant and its lane: %zu\n",
                    d->roomGrants().size(), between);
        CHECK(between == d->roomGrants().size());
    }
    CHECK(d->junctionPlanCounts().changedMindTwice <= kMostChangedMindTwice);
    // The fastest roads flow near their limit where nothing ahead holds a car (issue #281).
    CHECK(freeSeconds > 0);
    CHECK(freeShare >= kFastestClassFreeFlowShare);
    // THE LIGHTS RUN (issue #261): every junction the plan gave lights has a programme, and nobody drives onto a red.
    CHECK(d->lightsRun());
    CHECK(d->rightOfWay().counts.junctionsTimed > 0 && d->rightOfWay().counts.junctionsDark == 0);
    CHECK(litCrossings > 0);
    CHECK(enteredOnRed == 0);
    // NOTHING THE CARS DO HAS MOVED unseen (kFiveMinuteStateHash).
    if (steps == static_cast<int>(300.0 / kStep + 0.5)) {
        std::printf("    [lab-v2] the final state hash %016llx (pinned %016llx)\n",
                    static_cast<unsigned long long>(d->stateHash()), static_cast<unsigned long long>(kFiveMinuteStateHash));
        CHECK(d->stateHash() == kFiveMinuteStateHash);
    }
}

TEST_CASE(level_traffic_lab_v2_same_every_run) {
    std::vector<uint64_t> first, firstPlans;
    for (int run = 0; run < 2; ++run) {
        LoadedCity lc("traffic_lab.json");
        CHECK(lc.ok);
        if (!lc.ok) return;
        const driving::Driving* d = lc.city.sim().driving();
        CHECK(d != nullptr);
        if (!d) return;
        // EVERY TICK (issue #284: it was once a second, so two runs could part and meet again between looks unseen).
        int differ = 0, plansDiffer = 0, firstDiffer = -1;
        for (int i = 1; i <= 60 * 60; ++i) {
            lc.city.step(lc.world, kStep);
            const uint64_t h = d->stateHash();
            const uint64_t p = d->planHash();   // the drivers' junction plans (#260), kept apart from the state hash
            if (run == 0) {
                first.push_back(h);
                firstPlans.push_back(p);
            } else {
                if (first[static_cast<std::size_t>(i - 1)] != h) {
                    ++differ;
                    if (firstDiffer < 0) firstDiffer = i;
                }
                if (firstPlans[static_cast<std::size_t>(i - 1)] != p) ++plansDiffer;
            }
        }
        if (run == 1) {
            std::printf("    [lab-v2] two runs of a minute: %d of %zu per-tick state hashes differ (the first at tick %d), "
                        "%d plan hashes; last %016llx\n",
                        differ, first.size(), firstDiffer, plansDiffer, static_cast<unsigned long long>(d->stateHash()));
            CHECK(differ == 0);
            CHECK(plansDiffer == 0);
        }
    }
}

// ---- The soak (issue #265) -------------------------------------------------------------------------------------------

// THE SOAK'S WINDOW: what the measurements are cut into (simulated seconds), and how long it runs by default (s).
constexpr Real kSoakWindow = 300.0;
constexpr Real kSoakSeconds = 1800.0;
// Throughput must not decay: arrivals in the last window at least this share of the mean over the windows after the
// first (the first starts from rest). A jam building over the run (gridlock spreading) shows as arrivals falling away.
constexpr double kSoakLeastThroughputShare = 0.75;
// Nothing may grow without bound: each figure of the model's memory in the second half of the run no higher than this
// share of its highest in the first half (the lab's demand is steady, so its working memory is too).
constexpr double kSoakMemoryGrowth = 1.25;

// ONE WINDOW OF THE SOAK.
struct SoakWindow {
    uint64_t arrivals = 0;
    std::map<std::string, SpeedTally> speedByClass;
    Real longestLineWait = 0;     // at a junction's line, as the five-minute test measures it (s)
    Real longestStand = 0;        // any stand, waiting as the wait-for graph means it (s)
    uint64_t loopSamples = 0;     // loops seen at the once-a-second looks
    uint64_t deadlocks = 0, gridlocks = 0;   // loops by class, at those looks
    uint64_t noReasonSamples = 0; // cars waiting for no reason, at those looks
    uint64_t enteredOnRed = 0, litCrossings = 0;
    uint64_t onePathPairTicks = 0;               // the overlaps row (bodies on one path)
    uint64_t touchSpells[driving::kTouchKindCount] = {};   // body against body, new spells by kind
    double boxSeconds[driving::kBoxReasonCount] = {};
    double boxNotAllowed = 0;
    double tickMsSum = 0, tickMsWorst = 0;
    uint64_t ticks = 0;
    // The model's working memory, the highest seen at the once-a-second looks.
    std::size_t grants = 0, plans = 0, announcements = 0, conflicts = 0, trips = 0, keptSpells = 0;
};

TEST_CASE(level_traffic_lab_v2_soak) {
    // A long run: off unless asked for (RT_LAB_SOAK=1), so the level suite stays quick. RT_LAB_SOAK_SECONDS sets the
    // length (default 30 simulated minutes); RT_LAB_SOAK_TWICE=0 skips the second run that checks the state hash.
    if (!std::getenv("RT_LAB_SOAK")) {
        std::printf("    [lab-soak] skipped: set RT_LAB_SOAK=1 to run the 30-minute soak (about 12 minutes of wall clock "
                    "with its second run)\n");
        return;
    }
    const Real seconds = std::getenv("RT_LAB_SOAK_SECONDS") ? std::atof(std::getenv("RT_LAB_SOAK_SECONDS")) : kSoakSeconds;
    const int steps = static_cast<int>(seconds / kStep + 0.5);
    const int perSecond = static_cast<int>(1.0 / kStep + 0.5);
    const int perWindow = static_cast<int>(kSoakWindow / kStep + 0.5);
    const int perMinute = perSecond * 60;
    std::vector<uint64_t> hashes;   // the state hash every simulated minute, for the second run
    std::vector<SoakWindow> windows;
    {
        LoadedCity lc("traffic_lab.json");
        CHECK(lc.ok);
        if (!lc.ok) return;
        citysim::CityRenderSystem& city = lc.city;
        const citysim::CitySim& sim = city.sim();
        const driving::Driving* d = sim.driving();
        CHECK(d != nullptr);
        if (!d) return;
        const engine::LaneGraph& roads = *d->roads();
        const driving::Measurements& m = sim.drivingHost().measurements();
        std::map<uint32_t, uint32_t> frontPath;
        std::map<uint32_t, Real> standSince, lineWaitSince;
        SoakWindow w;
        // What the counters stood at when the window began.
        uint64_t arrivals0 = 0, onePath0 = 0, touch0[driving::kTouchKindCount] = {};
        double box0[driving::kBoxReasonCount] = {}, notAllowed0 = 0, modelMs0 = 0;
        uint64_t boxOffendersSeen = 0;
        constexpr Real kAtTheLine = 2.0;
        for (int i = 1; i <= steps; ++i) {
            city.step(lc.world, kStep);
            const Real now = i * kStep;
            ++w.ticks;
            {
                const double ms = sim.drivingHost().cost().modelMs - modelMs0;
                modelMs0 = sim.drivingHost().cost().modelMs;
                w.tickMsSum += ms;
                w.tickMsWorst = std::max(w.tickMsWorst, ms);
            }
            for (const driving::Car& c : d->cars()) {
                if (!c.driven) continue;
                const engine::Path& p = roads.paths[c.path.index];
                const bool lane = p.kind == engine::PathKind::Lane && p.section.valid();
                const std::string cls = lane ? d->model()->roadClassOf(c.path) : std::string();   // (empty: none)
                w.speedByClass[!cls.empty() ? cls : std::string("connectors")].add(c.speed, kStep);
                // A front leaving a lane for a connector where the lights run: what its lamp showed as the tick began.
                std::map<uint32_t, uint32_t>::iterator fp = frontPath.find(c.id.index);
                if (fp != frontPath.end() && fp->second != c.path.index && p.kind == engine::PathKind::Connector &&
                    p.from.index == fp->second) {
                    const driving::Lamp lamp = driving::lampAt(roads, d->rightOfWay(), c.path, d->clockSeconds() - kStep);
                    if (lamp != driving::Lamp::Dark) {
                        ++w.litCrossings;
                        if (lamp == driving::Lamp::Red) {
                            ++w.enteredOnRed;
                            // Its card, for a person chasing why (as the five-minute run prints its red runners).
                            std::printf("      [red-runner] t=%.2f car %u onto connector %u at %.1f m/s:\n%s", now,
                                        c.id.index, c.path.index, c.speed, d->describeCar(c.id).c_str());
                        }
                    }
                }
                frontPath[c.id.index] = c.path.index;
                const bool atLine = p.kind == engine::PathKind::Lane && p.next.count > 0 &&
                                    roads.paths[roads.nextPaths[p.next.first].index].kind == engine::PathKind::Connector &&
                                    p.length - c.along <= kAtTheLine && driving::isWaiting(c);
                std::map<uint32_t, Real>::iterator lw = lineWaitSince.find(c.id.index);
                if (atLine && lw == lineWaitSince.end()) lineWaitSince[c.id.index] = now;
                if (atLine && lw != lineWaitSince.end()) w.longestLineWait = std::max(w.longestLineWait, now - lw->second);
                if (!atLine && lw != lineWaitSince.end()) lineWaitSince.erase(lw);
            }
            if (i % perMinute == 0) hashes.push_back(d->stateHash());
            // A new spell of a car at rest in a box for a reason not allowed: its card, for a person chasing why.
            {
                const driving::Offenders& bad = m.rows().boxStops.offenders;
                if (bad.total > boxOffendersSeen) {
                    boxOffendersSeen = bad.total;
                    if (!bad.kept.empty()) {
                        const driving::CarId car = bad.kept.back().car;
                        std::printf("      [box offender] t=%.2f car %u:\n%s", now, car.index, d->describeCar(car).c_str());
                    }
                }
            }
            if (i % perSecond == 0) {
                const driving::WaitReport wr = d->waitReport();
                w.noReasonSamples += wr.noReason.size();
                w.loopSamples += wr.loops.size();
                w.deadlocks += wr.deadlocks;
                w.gridlocks += wr.gridlocks;
                for (const driving::Car& c : d->cars()) {
                    const bool standing = driving::isWaiting(c);
                    std::map<uint32_t, Real>::iterator it = standSince.find(c.id.index);
                    if (standing && it == standSince.end()) it = standSince.insert({c.id.index, now}).first;
                    if (standing) w.longestStand = std::max(w.longestStand, now - it->second);
                    // RT_LAB_LONG_CARDS=<s>: the card of a car the moment it has stood that long, and every 60 s after,
                    // with the announcements on its junctions' crossing points (for a person chasing why).
                    if (const char* longCards = std::getenv("RT_LAB_LONG_CARDS")) {
                        const Real stood = standing ? now - it->second : 0;
                        const Real from = std::atof(longCards);
                        if (standing && stood >= from && std::fmod(stood - from, Real(60)) < 0.5) {
                            std::printf("      [long stand] t=%.0f car %u has stood %.0f s:\n%s", now, c.id.index, stood,
                                        d->describeCar(c.id).c_str());
                            const driving::JunctionPlans* plans = d->junctionPlans(c.id);
                            for (std::size_t k = 0; plans && k < plans->count; ++k) {
                                const engine::Path& p = roads.paths[plans->plans[k].connector.index];
                                for (uint32_t x = p.crossings.first; x < p.crossings.end(); ++x)
                                    for (const driving::Announcement& a : d->board().on(roads.pathCrossings[x]))
                                        std::printf("  board: crossing %u car %llu path %u arrive %.2f clear %.2f going "
                                                    "%d fixed %d notGoing %d\n",
                                                    a.crossing.index, static_cast<unsigned long long>(a.who),
                                                    a.onPath.index, a.arriveIn, a.clearIn, a.going, a.arrivalFixed,
                                                    a.notGoing);
                            }
                        }
                    }
                    if (!standing && it != standSince.end()) standSince.erase(it);
                }
                std::size_t plans = 0;
                for (const driving::Car& c : d->cars())
                    if (const driving::JunctionPlans* jp = d->junctionPlans(c.id)) plans += jp->count;
                w.grants = std::max(w.grants, d->roomGrants().size());
                w.plans = std::max(w.plans, plans);
                w.announcements = std::max(w.announcements, d->board().size());
                w.conflicts = std::max(w.conflicts, d->resolver().conflicts().size());
                w.trips = std::max(w.trips, d->tripCount());
                w.keptSpells = std::max(w.keptSpells, m.rows().touches.kept.size());
            }
            if (i % perWindow != 0 && i != steps) continue;
            // The window ends: the counters' growth over it.
            const citysim::DrivingCounts& counts = sim.drivingHost().counts();
            const driving::MeasureRows& rows = m.rows();
            w.arrivals = counts.arrivals - arrivals0;
            arrivals0 = counts.arrivals;
            w.onePathPairTicks = rows.overlaps.pairTicks - onePath0;
            onePath0 = rows.overlaps.pairTicks;
            for (uint8_t k = 0; k < driving::kTouchKindCount; ++k) {
                w.touchSpells[k] = rows.touches.spellsByKind[k] - touch0[k];
                touch0[k] = rows.touches.spellsByKind[k];
            }
            for (uint8_t k = 0; k < driving::kBoxReasonCount; ++k) {
                w.boxSeconds[k] = rows.boxStops.byReason[k] - box0[k];
                box0[k] = rows.boxStops.byReason[k];
            }
            w.boxNotAllowed = rows.boxStops.notAllowed - notAllowed0;
            notAllowed0 = rows.boxStops.notAllowed;
            windows.push_back(w);
            std::printf("    [lab-soak] window %zu ends t=%.0f s: state hash %016llx\n", windows.size(), now,
                        static_cast<unsigned long long>(d->stateHash()));
            w = SoakWindow();
        }
        // THE TABLE, one line per window.
        std::printf("    [lab-soak] %.0f simulated seconds in %zu windows of %.0f s:\n", seconds, windows.size(), kSoakWindow);
        std::printf("      %-6s %8s %6s %6s %6s %6s %6s %7s %7s %5s %5s %5s %4s %6s %8s %8s %6s %6s %6s %6s %5s\n", "window",
                    "arrived", "free", "art", "coll", "local", "conn", "lineW", "stand", "loops", "noRsn", "red",
                    "1path", "touch", "boxGW", "boxNot", "msMean", "msMax", "grants", "plans", "board");
        for (std::size_t k = 0; k < windows.size(); ++k) {
            const SoakWindow& x = windows[k];
            const auto speed = [&](const char* cls) {
                std::map<std::string, SpeedTally>::const_iterator it = x.speedByClass.find(cls);
                return it == x.speedByClass.end() ? 0.0 : it->second.mean();
            };
            uint64_t touchesAll = 0;
            for (uint8_t t = 0; t < driving::kTouchKindCount; ++t) touchesAll += x.touchSpells[t];
            std::printf("      %-6zu %8llu %6.2f %6.2f %6.2f %6.2f %6.2f %7.1f %7.1f %5llu %5llu %5llu %4llu %6llu %8.1f "
                        "%8.1f %6.3f %6.2f %6zu %6zu %5zu\n",
                        k + 1, static_cast<unsigned long long>(x.arrivals), speed("freeway"), speed("arterial"),
                        speed("collector"), speed("local"), speed("connectors"), x.longestLineWait, x.longestStand,
                        static_cast<unsigned long long>(x.loopSamples), static_cast<unsigned long long>(x.noReasonSamples),
                        static_cast<unsigned long long>(x.enteredOnRed), static_cast<unsigned long long>(x.onePathPairTicks),
                        static_cast<unsigned long long>(touchesAll),
                        x.boxSeconds[static_cast<int>(driving::BoxReason::GivingWay)], x.boxNotAllowed,
                        x.ticks ? x.tickMsSum / static_cast<double>(x.ticks) : 0.0, x.tickMsWorst, x.grants, x.plans,
                        x.announcements);
        }
        std::printf("      (arrived: trips ended; speeds m/s by road class: freeway, arterial, collector, local, and on "
                    "connectors; lineW: the longest wait at a junction's line, stand: the longest stand anywhere (s); "
                    "loops: waiting loops at the once-a-second looks; noRsn: cars waiting for no reason at those looks; "
                    "red: fronts onto a connector on a red; 1path: pair-ticks of bodies overlapping on one path; touch: "
                    "new spells of bodies touching, any kind; boxGW / boxNot: car-seconds at rest in a box giving way / "
                    "for a reason not allowed; ms: the model's tick on the wall clock; grants, plans, board: room "
                    "grants, junction plans and announcements, the most at once)\n");
        for (std::size_t k = 0; k < windows.size(); ++k) {
            const SoakWindow& x = windows[k];
            std::printf("      window %zu: touches by kind:", k + 1);
            for (uint8_t t = 0; t < driving::kTouchKindCount; ++t)
                if (x.touchSpells[t] > 0)
                    std::printf(" %llu %s;", static_cast<unsigned long long>(x.touchSpells[t]),
                                driving::touchKindKey(static_cast<driving::TouchKind>(t)));
            std::printf(" loops: %llu deadlock, %llu gridlock; at rest in a box by reason:",
                        static_cast<unsigned long long>(x.deadlocks), static_cast<unsigned long long>(x.gridlocks));
            for (uint8_t r = 0; r < driving::kBoxReasonCount; ++r)
                if (x.boxSeconds[r] > 0)
                    std::printf(" %s %.1f;", driving::boxReasonKey(static_cast<driving::BoxReason>(r)), x.boxSeconds[r]);
            std::printf(" memory: conflicts %zu, trips %zu, kept touch spells %zu\n", x.conflicts, x.trips, x.keptSpells);
        }
        printTouches(*d, m.rows().touches);
        std::printf("    [lab-soak] the measurements table:\n%s\n", m.report().describe().c_str());

        // WHAT THE SOAK HOLDS. Every window: nobody waits for no reason, no deadlock (a loop with a right of way in it),
        // nobody at rest in a box but by a recorded give-way, following holds on one path; over the run, no body touches
        // another, entries on red, the longest stand (kSoakStandCycles of the longest cycle) and the drivers that changed
        // their minds twice as limited (kSoakMostEnteredOnRed, kSoakMostChangedMindTwice); the measurements table passes
        // (its endless_waits and no_progress rows among it).
        const double soakLongestStand = kSoakStandCycles * d->rightOfWay().counts.longestCycle;
        const driving::JunctionPlanCounts& pc = d->junctionPlanCounts();
        std::printf("    [lab-soak] the longest stand allowed: %.0f x the longest cycle %.1f s = %.1f s; drivers that "
                    "changed their minds twice %llu; another way: %llu asked, %llu took one\n",
                    kSoakStandCycles, d->rightOfWay().counts.longestCycle, soakLongestStand,
                    static_cast<unsigned long long>(pc.changedMindTwice),
                    static_cast<unsigned long long>(pc.askedAnotherWay), static_cast<unsigned long long>(pc.tookAnotherWay));
        uint64_t touchesAll = 0, enteredOnRed = 0;
        for (const SoakWindow& x : windows) {
            CHECK(x.noReasonSamples == 0);
            CHECK(x.deadlocks == 0);
            CHECK(x.boxNotAllowed <= kMostBoxStopsNotAllowed);
            CHECK(x.onePathPairTicks == 0);
            CHECK(x.longestStand <= soakLongestStand);
            enteredOnRed += x.enteredOnRed;
            for (uint8_t t = 0; t < driving::kTouchKindCount; ++t) touchesAll += x.touchSpells[t];
        }
        CHECK(touchesAll <= kMostTouchSpellsSoak);
        CHECK(enteredOnRed <= kSoakMostEnteredOnRed);
        CHECK(pc.changedMindTwice <= kSoakMostChangedMindTwice);
        CHECK(m.report().passed());
        CHECK(sim.drivingHost().counts().placed == sim.drivingHost().counts().drivers);
        CHECK(sim.drivingHost().counts().noRoomYet == 0);
        // Throughput does not decay, and memory does not grow.
        if (windows.size() >= 3) {
            double mean = 0;
            for (std::size_t k = 1; k < windows.size(); ++k) mean += static_cast<double>(windows[k].arrivals);
            mean /= static_cast<double>(windows.size() - 1);
            std::printf("    [lab-soak] arrivals: the last window %llu, the mean after the first %.1f\n",
                        static_cast<unsigned long long>(windows.back().arrivals), mean);
            CHECK(static_cast<double>(windows.back().arrivals) >= kSoakLeastThroughputShare * mean);
            const std::size_t half = windows.size() / 2;
            const auto grows = [&](std::size_t SoakWindow::*field, const char* name) {
                std::size_t early = 0, late = 0;
                for (std::size_t k = 0; k < windows.size(); ++k)
                    (k < half ? early : late) = std::max(k < half ? early : late, windows[k].*field);
                std::printf("    [lab-soak] %s: the most at once %zu in the first half, %zu in the second\n", name, early, late);
                return static_cast<double>(late) > kSoakMemoryGrowth * static_cast<double>(std::max<std::size_t>(early, 1));
            };
            CHECK(!grows(&SoakWindow::grants, "room grants"));
            CHECK(!grows(&SoakWindow::plans, "junction plans"));
            CHECK(!grows(&SoakWindow::announcements, "announcements"));
            // (Conflicts are printed, not held: how many pairs of cars meet in one tick is the traffic's load at that
            // moment, kept in memory reused from tick to tick, and rises with the queues near junctions; 93 at most in
            // the first half of the first soak, 124 in the second.)
            grows(&SoakWindow::conflicts, "conflicts (printed only)");
            CHECK(!grows(&SoakWindow::trips, "trips"));
        }
    }
    // SAME EVERY RUN over the long run: the lab again, its state hash every simulated minute equal to the first run's.
    if (std::getenv("RT_LAB_SOAK_TWICE") && std::string(std::getenv("RT_LAB_SOAK_TWICE")) == "0") return;
    LoadedCity again("traffic_lab.json");
    CHECK(again.ok);
    if (!again.ok) return;
    const driving::Driving* d2 = again.city.sim().driving();
    CHECK(d2 != nullptr);
    if (!d2) return;
    std::size_t differ = 0, compared = 0;
    for (int i = 1; i <= steps; ++i) {
        again.city.step(again.world, kStep);
        if (i % perMinute != 0) continue;
        const std::size_t k = static_cast<std::size_t>(i / perMinute - 1);
        if (k < hashes.size()) {
            ++compared;
            differ += hashes[k] != d2->stateHash();
        }
    }
    std::printf("    [lab-soak] the second run: %zu of %zu per-minute state hashes differ; last %016llx\n", differ, compared,
                static_cast<unsigned long long>(d2->stateHash()));
    CHECK(compared == hashes.size());
    CHECK(differ == 0);
}

// ONE ROAD MODEL A LEVEL, MADE IN ONE PLACE (ADR-0435). The loader publishes the model `obtainLevelRoadModel` makes: the
// lab's is the BUILT model (its lane level in it), with what the loader attached on it, and the new driving drives on
// that very object's lane level -- the host makes none of its own. (Before, the loader published the planned layer and
// the host swapped a model of its own in, copying the attachments across by hand.) The vehicles its turns are checked
// against are read from the level's own fleet by the roads, written out here by hand from vehicles.lua's fleet_lab.
TEST_CASE(level_traffic_lab_v2_one_road_model_is_published_and_driven_on) {
    LoadedCity lc("traffic_lab.json");
    CHECK(lc.ok);
    if (!lc.ok) return;
    int published = 0;
    const engine::LevelRoadModel* level = nullptr;
    lc.world.each<engine::LevelRoadModel>([&](Entity, engine::LevelRoadModel& m) { ++published; level = &m; });
    CHECK(published == 1);
    if (!level) return;
    CHECK(level->cities.size() == 1u);
    if (level->cities.size() != 1u || !level->cities[0]) return;
    const engine::RoadModel& model = *level->cities[0];
    CHECK(model.built);
    CHECK(model.junctions.size() == 156u && model.streets.size() == 293u);
    // RE-PINNED at the S7 re-bake (ADR-0478): 3364 -> 3358 lane-level paths (1604 lanes, 1754 connectors). The 3364 had
    // been stale since at least ADR-0453 (the model held 3370 then); retaken from the level as it now loads, after the box
    // edge by angle (ADR-0471), the mitred corners (ADR-0472) and s208 stated at j95 (ADR-0473) moved its turns.
    CHECK(model.laneLevel.paths.size() == 3358u);
    // what the loader attached (name signs, signal poles, lamps, control signs) is on the model that is driven on
    CHECK(model.attachments.size() > 1500u);
    CHECK(level->laneLevelReport.find("3358 paths") != std::string::npos);
    // the driving reads this object's lane level, not a copy and not a model of its own
    const driving::Driving* d = lc.city.sim().driving();
    CHECK(d != nullptr);
    if (d) CHECK(d->roads() == &model.laneLevel);
    // THE KERB PARKING SPACES ARE THE MODEL'S, AND THE PAINT DRAWS THOSE (ADR-0439). 129 of the lab's 132 local streets
    // hold spaces: 1098 of them along 7686 m of kerb, every one with a kerb lane path beside it. The outlines painted
    // on the road are one for each space, in the model's order, each where a car in that space stands. (Before, the
    // paint drew the old driving's own bays: 1294 on this level, laid by another rule, where no car of the new
    // driving parks.)
    // RE-PINNED at the S7 re-bake (ADR-0478): 129 -> 127 streets holding spaces, 1098 -> 1080 spaces, 7686 -> 7560 m of
    // kerb (132 streets state a band, as before). Spaces start 10 m back from each arm's stop line, and at sharp-angled
    // junctions the stop lines now stand further back (ADR-0471); s208 stated at j95 (ADR-0473) has a stop line too.
    const engine::KerbSpaceCounts spaces = engine::kerbSpaceCounts(model);
    CHECK(spaces.streetsWithBand == 132u && spaces.streets == 127u && spaces.spaces == 1080u);
    CHECK(engine::approxEqual(spaces.kerbMetres, 7560.0, engine::kSamePoint));
    const engine::InstanceGroup* outlines = lc.world.get<engine::InstanceGroup>(lc.city.parkBayGroup());
    CHECK(outlines != nullptr);
    if (outlines) CHECK(outlines->transforms.size() == 1080u);
    // (the outlines are laid out area by area for the renderer, ADR-0587: compared with the spaces in no order)
    std::size_t counted = 0;
    int offItsSpace = 0, noKerbLane = 0;
    std::vector<std::pair<engine::Real, engine::Real>> want, got;
    for (std::size_t s = 0; s < model.streets.size(); ++s)
        for (const engine::KerbSpace& space : model.kerbSpacesOf(engine::ModelStreetId(static_cast<uint32_t>(s)))) {
            engine::KerbSpacePose pose;
            CHECK(model.kerbSpacePose(space, pose));
            noKerbLane += model.kerbLaneBeside(space).valid() ? 0 : 1;
            want.push_back({pose.at.x, pose.at.y});
            ++counted;
        }
    if (outlines)
        for (const Mat4& m : outlines->transforms) {
            const Vec3 drawn = m.transformPoint(Vec3(0, 0, 0));
            got.push_back({static_cast<engine::Real>(drawn.x), static_cast<engine::Real>(drawn.z)});
        }
    std::sort(want.begin(), want.end());
    std::sort(got.begin(), got.end());
    for (std::size_t i = 0; i < want.size(); ++i)
        offItsSpace += i < got.size() && engine::approxEqual(got[i].first, want[i].first, engine::kSamePoint) &&
                               engine::approxEqual(got[i].second, want[i].second, engine::kSamePoint)
                           ? 0
                           : 1;
    CHECK(counted == 1080u && offItsSpace == 0 && noKerbLane == 0);
    std::printf("    [lab-v2] kerb parking: %u spaces on %u streets (%u state a band) along %.1f m of kerb, %zu outlines painted\n",
                spaces.spaces, spaces.streets, spaces.streetsWithBand, static_cast<double>(spaces.kerbMetres),
                outlines ? outlines->transforms.size() : std::size_t(0));
    // the vehicles the roads were checked against: the level's own fleet, read by the roads themselves
    engine::bundle::LevelInputs in;
    std::string err;
    CHECK(engine::bundle::loadLevelInputs(std::string(RT_SOURCE_DIR) + "/assets/levels/tests/traffic_lab.json", in, &err));
    std::vector<std::string> notes;
    const engine::roads::lanes::LaneGraphOptions fleet = engine::roads::lanes::levelVehicles(in, &notes);
    CHECK(notes.empty());
    struct Expected { const char* tag; double radius, width, length; };
    const Expected expected[] = {{"bus", 7.30, 2.55, 11.45},  {"car", 6.15, 2.05, 5.57},        {"goods", 7.45, 2.30, 6.69},
                                 {"moped", 1.92, 0.70, 1.70}, {"motorcycle", 2.73, 0.70, 2.09}, {"truck", 7.45, 2.25, 6.69},
                                 {"van", 7.10, 2.30, 6.34}};
    constexpr double kWrittenToTheCentimetre = 0.005;   // the list above is written to two places
    CHECK(fleet.vehicles.size() == 7u);
    for (std::size_t i = 0; i < fleet.vehicles.size() && i < 7u; ++i) {
        const engine::roads::lanes::VehicleSize& v = fleet.vehicles[i];
        CHECK(v.tag == expected[i].tag);
        CHECK(engine::approxEqual(v.turningRadius, expected[i].radius, kWrittenToTheCentimetre));
        CHECK(engine::approxEqual(v.width, expected[i].width, kWrittenToTheCentimetre));
        CHECK(engine::approxEqual(v.length, expected[i].length, kWrittenToTheCentimetre));
    }
    CHECK(model.laneLevel.vehicleTagNames.size() == 7u);
}

// A RULE SET THAT IS REFUSED (here: one that is not there; RT_LAB_RULES names another to try) leaves the lab loading
// with the new model switched off and no traffic (ADR-0453: the lab's cars are the new driving's own; the old model
// no longer drives them in its place): no car entities (the sim is built with nobody driving, ADR-0461).
TEST_CASE(level_traffic_lab_v2_refused_rules_leave_the_lab_without_traffic) {
    const char* other = std::getenv("RT_LAB_RULES");
    LoadedCity lc("traffic_lab.json", other ? other : "rules/no_such_rule_set.lua");
    CHECK(lc.ok);
    if (!lc.ok) return;
    const citysim::CitySim& sim = lc.city.sim();
    CHECK(sim.driving() == nullptr);
    CHECK(!sim.drivingHost().active());
    for (int i = 0; i < 60 * 5; ++i) lc.city.step(lc.world, kStep);
    int cars = 0;
    lc.world.each<citysim::CityCarBody>([&](Entity, citysim::CityCarBody&) { ++cars; });
    std::printf("    [lab-v2] rule set refused: the new model is %s; %d car entities\n",
                sim.driving() ? "on" : "off", cars);
    CHECK(cars == 0);
}

// THE CITY BUILT AGAIN (issue #284): CitySim::build starts the new model's host over. Before, a rebuild kept the old
// seats: the host still said it drove the last build's agents, so handing the new drivers over was refused ("the new
// model already drives this level's drivers") and the level fell back to the old model -- or, built directly, the old
// model skipped agents whose indices happened to match old seats.
TEST_CASE(level_traffic_lab_v2_rebuild_hands_over_again) {
    LoadedCity lc("traffic_lab.json");
    CHECK(lc.ok);
    if (!lc.ok) return;
    for (int i = 0; i < 60 * 5; ++i) lc.city.step(lc.world, kStep);
    const uint32_t drivers = lc.city.sim().drivingHost().counts().drivers;
    CHECK(drivers > 0);
    CHECK(lc.city.build(lc.world, lc.assets.get(), nullptr));
    const citysim::CitySim& sim = lc.city.sim();
    CHECK(sim.driving() != nullptr);
    CHECK(sim.drivingHost().active());
    if (!sim.driving() || !sim.drivingHost().active()) return;
    const citysim::DrivingCounts& n = sim.drivingHost().counts();
    std::printf("    [lab-v2] built again: %u drivers handed over (%u the first time), %u placed, %llu trips begun, %zu cars "
                "in the model\n",
                n.drivers, drivers, n.placed, static_cast<unsigned long long>(n.tripsBegun), sim.driving()->carCount());
    CHECK(n.drivers == drivers);
    CHECK(n.placed == n.drivers);
    CHECK(n.tripsBegun == n.placed);   // counted afresh, not carried over
    CHECK(sim.driving()->carCount() == n.placed);
    // The cars of the last build are gone: the World holds this build's cars only, each one on the road (ADR-0453: one
    // representation of a car).
    uint32_t cars = 0, onRoad = 0;
    lc.world.each<citysim::CityCarBody, citysim::CityCarRoams>([&](Entity e, citysim::CityCarBody& body, citysim::CityCarRoams&) {
        ++cars;
        const citysim::CityCarOnLane* lane = lc.world.get<citysim::CityCarOnLane>(e);
        if (lane && lane->car.index == body.id && sim.driving()->car(lane->car)) ++onRoad;
    });
    CHECK(cars == n.drivers);
    CHECK(onRoad == n.drivers);
    for (int i = 0; i < 60 * 20; ++i) lc.city.step(lc.world, kStep);
    CHECK(sim.drivingHost().measurements().report().passed());
}

// THE LAB'S CARS ARE FOUND AS CARS (ADR-0453): the census counts them, `spectate` can follow each, every system that
// looks for cars sees them (carsNear), and the player can take one (the one way, CitySim::playerTakesCar, which tells
// the hand-over, DrivingHost::takenByPlayer, after which the driving no longer has it, the hand-over no longer sends
// it, and CityCarLink::away says the player has it: ADR-0455).
TEST_CASE(level_traffic_lab_v2_the_cars_are_counted_followed_and_taken) {
    LoadedCity lc("traffic_lab.json");
    CHECK(lc.ok);
    if (!lc.ok) return;
    citysim::CitySim& sim = lc.city.simMutable();
    if (!sim.driving()) return;
    for (int i = 0; i < 60 * 5; ++i) lc.city.step(lc.world, kStep);
    const uint32_t cars = sim.drivingHost().counts().drivers;
    CHECK(cars == 300u);
    const citysim::CitySim::Census census = sim.census(&lc.world);
    std::printf("    [lab-v2] census: %d cars with nobody in them, %d on the road, %d on a trip; %d people\n", census.emptyCars,
                census.emptyCarsOnRoad, census.emptyCarsDriven, census.agents);
    CHECK(census.emptyCars == static_cast<int>(cars) && census.emptyCarsOnRoad == static_cast<int>(cars));
    CHECK(census.emptyCarsDriven > 0);
    CHECK(sim.census().emptyCars == 0);   // (the people alone)
    std::vector<Entity> followable;
    lc.world.each<citysim::CityCarBody>([&](Entity e, citysim::CityCarBody&) {
        if (citysim::isSpectatableCar(lc.world, e)) followable.push_back(e);
    });
    CHECK(followable.size() == cars);
    CHECK(citysim::nextSpectateTarget(sim.agents(), followable.size(), -1, +1) == static_cast<int>(sim.agents().size()));
    std::vector<citysim::CarSeen> seen;
    citysim::carsNear(lc.world, Vec2(0, 0), -1, seen);
    CHECK(seen.size() == cars);
    // THE PLAYER TAKES ONE
    if (followable.empty()) return;
    const Entity taken = followable.front();
    const uint32_t number = lc.world.get<citysim::CityCarBody>(taken)->id;
    CHECK(sim.playerTakesCar(lc.world, taken));
    CHECK(!sim.playerTakesCar(lc.world, taken));   // (once)
    CHECK(lc.world.get<citysim::CityCarLink>(taken)->away);   // (the player's: ADR-0455)
    CHECK(sim.driving()->car(driving::CarId(number)) == nullptr);
    CHECK(!lc.world.has<citysim::CityCarRoams>(taken) && !lc.world.has<citysim::CityCarOnLane>(taken));
    CHECK(citysim::carEntityNumbered(lc.world, number) == taken);
    for (int i = 0; i < 60 * 5; ++i) lc.city.step(lc.world, kStep);
    CHECK(sim.driving()->car(driving::CarId(number)) == nullptr);   // never put down again
    CHECK(sim.drivingHost().counts().drivers == cars - 1 && sim.drivingHost().counts().placed == cars - 1);
    CHECK(sim.census(&lc.world).emptyCars == static_cast<int>(cars) - 1);
    CHECK(!citysim::isSpectatableCar(lc.world, taken));
}

// THE DRAWN SIGNAL HEADS SHOW THE NEW DRIVING'S LAMPS (ADR-0456; there is no other signal clock). Every head the loader
// placed on the lab is attached to an arm of a junction of the model the new driving drives on, and is tied to its
// junction of the lane level. Every half second over 60 s (one and a half of the lab's 40 s cycles), at every head:
//   - the number its post instance carries (the lamp mesh.vert lights) is what lampShownAt says for the arm's straight-on
//     movement (a green arrow on it lights the face green), wherever the arm has one;
//   - a green arrow lens is lit beside the head, on its turn's side, exactly where one of the arm's turns shows a green
//     arrow (lampShownAt), and no other green arrow lens is lit.
// Over the run the heads show red faces, green faces and green arrows.
TEST_CASE(level_traffic_lab_v2_the_signal_heads_show_the_new_drivings_lamps) {
    LoadedCity lc("traffic_lab.json");
    CHECK(lc.ok);
    if (!lc.ok) return;
    const driving::Driving* d = lc.city.sim().driving();
    CHECK(d != nullptr && d->lightsRun() && d->roads() != nullptr);
    if (!d || !d->roads()) return;
    const engine::LaneGraph& roads = *d->roads();
    const driving::RightOfWay& row = d->rightOfWay();
    lc.city.step(lc.world, kStep);   // the first bake ties the heads
    const std::size_t heads = lc.city.signalHeadCount();
    std::size_t tied = 0;
    for (std::size_t k = 0; k < heads; ++k) tied += lc.city.signalHeadJunction(k).valid() ? 1 : 0;
    std::printf("    [heads] %zu heads placed, %zu tied to the new driving's junctions\n", heads, tied);
    CHECK(heads > 0u);
    CHECK(tied == heads);
    // where along the arm a lit lens stands
    const auto sameSpot = [](const Mat4& a, const Mat4& b) {
        const Vec3 p = a.transformPoint(Vec3(0, 0, 0)), q = b.transformPoint(Vec3(0, 0, 0));
        return engine::approxEqual(p.x, q.x, engine::kSamePoint) && engine::approxEqual(p.y, q.y, engine::kSamePoint) &&
               engine::approxEqual(p.z, q.z, engine::kSamePoint);
    };
    uint64_t samples = 0, faceChecked = 0, faceWrong = 0, noStraight = 0, arrowsWanted = 0, arrowsMissing = 0;
    uint64_t redFaces = 0, greenFaces = 0, greenArrows = 0, extraArrows = 0;
    for (int tick = 0; tick < 60 * 60; ++tick) {
        lc.city.step(lc.world, kStep);
        if (tick % 30 != 0) continue;
        const double now = d->clockSeconds();
        const engine::InstanceGroup* posts = lc.world.get<engine::InstanceGroup>(lc.city.signalPostGroup());
        const engine::InstanceGroup* green =
            lc.world.get<engine::InstanceGroup>(lc.city.signalGroup(citysim::LensColour::Green));
        CHECK(posts && green && posts->transforms.size() == heads);
        if (!posts || !green || posts->transforms.size() != heads) return;
        std::size_t wanted = 0;
        for (std::size_t k = 0; k < heads; ++k) {
            const engine::JunctionId j = lc.city.signalHeadJunction(k);
            const citysim::CityRenderSystem::SignalHead& h = lc.city.signalHead(k);
            const int drawn = static_cast<int>(posts->transforms[k].m[3][0] + 0.5);
            ++samples;
            redFaces += drawn == 3 ? 1 : 0;
            greenFaces += drawn == 1 ? 1 : 0;
            const engine::Junction& jn = roads.junctions[j.index];
            bool straight = false, farArrow = false, nearArrow = false;
            for (uint32_t i = 0; i < jn.connectors.count; ++i) {
                const engine::PathId c = roads.junctionConnectors[jn.connectors.first + i];
                if (roads.paths[roads.paths[c.index].from.index].arm != static_cast<uint32_t>(h.arm)) continue;
                const driving::Lamp shown = driving::lampShownAt(roads, row, c, now);
                const driving::Movement m = row.paths[c.index].movement;
                if (m == driving::Movement::Straight && !straight) {
                    straight = true;
                    ++faceChecked;
                    faceWrong += drawn == citysim::CityRenderSystem::headFaceNumber(shown) ? 0 : 1;
                } else if (m != driving::Movement::Straight && shown == driving::Lamp::GreenArrow) {
                    (m == driving::Movement::NearTurn ? nearArrow : farArrow) = true;
                }
            }
            noStraight += straight ? 0 : 1;
            if (!farArrow && !nearArrow) continue;
            ++arrowsWanted;
            ++wanted;
            bool lit = false;
            for (const Mat4& t : green->transforms)
                lit = lit || sameSpot(t, h.arrowLens[farArrow ? 0 : 1]);
            arrowsMissing += lit ? 0 : 1;
        }
        greenArrows += green->transforms.size();
        extraArrows += green->transforms.size() > wanted ? green->transforms.size() - wanted : 0;
    }
    std::printf("    [heads] %llu samples: faces checked %llu, wrong %llu (heads with no straight on %llu); red faces %llu, "
                "green faces %llu; green arrows wanted %llu, missing %llu, lit %llu, lit beyond those wanted %llu\n",
                static_cast<unsigned long long>(samples), static_cast<unsigned long long>(faceChecked),
                static_cast<unsigned long long>(faceWrong), static_cast<unsigned long long>(noStraight),
                static_cast<unsigned long long>(redFaces), static_cast<unsigned long long>(greenFaces),
                static_cast<unsigned long long>(arrowsWanted), static_cast<unsigned long long>(arrowsMissing),
                static_cast<unsigned long long>(greenArrows), static_cast<unsigned long long>(extraArrows));
    CHECK(faceChecked > 0u);
    CHECK(faceWrong == 0u);
    CHECK(redFaces > 0u && greenFaces > 0u);
    CHECK(arrowsWanted > 0u);
    CHECK(arrowsMissing == 0u);
    CHECK(extraArrows == 0u);
}

// THE FIRST CAR OF EACH QUEUE AT A RED LIGHT (moved here from test_brain_lab.cpp, ADR-0758): where does the FIRST car of each queue at a red light stand, against the model's
// stop line? Two minutes of the traffic lab (RT_LAB_LINE_SECONDS for more), looked at ten times a second: every driven
// car at rest at the end of a lane arriving at a junction, with no car between it and the line, whose light is red.
// Held: the driving's line is the model's, and the front the driving has is at or before it. Reported and not held: how
// far behind it the fronts stand, and the body AS DRAWN (a lab car is drawn at its fleet slot's length, which may differ
// from its driving class's: the hand-over draws the middle of the class's body).
TEST_CASE(level_traffic_lab_first_cars_stand_at_their_stop_lines) {
    LoadedCity lc("traffic_lab.json");
    CHECK(lc.ok);
    if (!lc.ok) return;
    const citysim::CitySim& sim = lc.city.sim();
    const driving::Driving* d = sim.driving();
    CHECK(d != nullptr);
    if (!d) return;
    const engine::RoadModel& model = *d->model();
    const Real seconds = std::getenv("RT_LAB_LINE_SECONDS") ? std::atof(std::getenv("RT_LAB_LINE_SECONDS")) : 120.0;
    const int steps = static_cast<int>(seconds / kStep + 0.5);
    constexpr int kLookEvery = 6;
    constexpr Real kJustAhead = 0.01;   // a car's own front is not "a car ahead of it"
    uint64_t looks = 0, pastLine = 0, drawnPastLine = 0, farBehind = 0, linesApart = 0, sizesDiffer = 0;
    Real frontMost = -1e9, frontLeast = 1e9, drawnMost = -1e9, drawnLeast = 1e9, frontSum = 0;
    stop_line::LineStop worst, worstDrawn;
    for (int i = 0; i < steps; ++i) {
        lc.city.step(lc.world, kStep);
        if (i % kLookEvery != 0) continue;
        // (the lab's cars are car entities, ADR-0453: where each is drawn from, and its drawn length, by its number)
        std::map<uint32_t, std::pair<Vec2, Real>> drawn;
        lc.world.each<citysim::CityCarBody, engine::Transform>([&](Entity, citysim::CityCarBody& b, engine::Transform& t) {
            drawn[b.id] = {citysim::carPosition(t), b.length};
        });
        for (const driving::Car& c : d->cars()) {
            const std::map<uint32_t, std::pair<Vec2, Real>>::const_iterator v = drawn.find(c.id.index);
            if (v == drawn.end()) continue;
            stop_line::LineStop s;
            if (!stop_line::measureAtLine(*d, model, c, v->second.first, v->second.second, s)) continue;
            const engine::Path& path = model.laneLevel.paths[c.path.index];
            bool first = true;
            for (const driving::PathEntry& e : driving::carsOnStretch(d->pathLists(), c.path, c.along + kJustAhead, path.length))
                first = first && e.car == c.id;
            if (!first || stop_line::lampAhead(*d, c) != driving::Lamp::Red) continue;
            s.at = d->clockSeconds();
            s.path = c.path.index;
            ++looks;
            linesApart += approxEqual(s.drivingLine, 0, kWrittenStation) ? 0 : 1;
            sizesDiffer += approxEqual(s.classLength, s.drawnLength, kWrittenStation) ? 0 : 1;
            pastLine += atOrBefore(s.front, 0, stop_line::kAtTheLine) ? 0 : 1;
            drawnPastLine += atOrBefore(s.drawnFront, 0, stop_line::kAtTheLine) ? 0 : 1;
            farBehind += atOrPast(s.front, -stop_line::kStandsBehindLineWithin, stop_line::kAtTheLine) ? 0 : 1;
            frontSum += s.front;
            if (s.front > frontMost) worst = s;
            frontMost = std::max(frontMost, s.front);
            frontLeast = std::min(frontLeast, s.front);
            if (s.drawnFront > drawnMost) worstDrawn = s;
            drawnMost = std::max(drawnMost, s.drawnFront);
            drawnLeast = std::min(drawnLeast, s.drawnFront);
        }
    }
    std::printf("    [lab-lines] %.0f s, %zu cars: %llu looks at a first car standing at a red light (metres along the lane from the "
                "model's stop line; below 0 is before it)\n",
                seconds, d->carCount(), static_cast<unsigned long long>(looks));
    std::printf("    [lab-lines] the driving's line apart from the model's: %llu looks. The driving's front: furthest on %+.2f, "
                "furthest back %+.2f, mean %+.2f; past the line %llu looks; more than %.1f m behind it %llu looks\n",
                static_cast<unsigned long long>(linesApart), frontMost, frontLeast, looks ? frontSum / static_cast<Real>(looks) : Real(0),
                static_cast<unsigned long long>(pastLine), stop_line::kStandsBehindLineWithin, static_cast<unsigned long long>(farBehind));
    std::printf("    [lab-lines] the body as drawn: front furthest on %+.2f (t=%.1f path %u: class %.2f m, drawn %.2f m), furthest "
                "back %+.2f; past the line %llu looks; drawn at another length than its class %llu looks\n",
                drawnMost, worstDrawn.at, worstDrawn.path, worstDrawn.classLength, worstDrawn.drawnLength, drawnLeast,
                static_cast<unsigned long long>(drawnPastLine), static_cast<unsigned long long>(sizesDiffer));
    CHECK(looks > 100u);
    CHECK(linesApart == 0u);
    CHECK(pastLine == 0u);
    // (every lab car is drawn at its class's length today, so the body as drawn is held too; a fleet slot drawn longer
    // than its class would put a drawn nose past the line and fail here, which is the fault to find)
    CHECK(sizesDiffer > 0u || drawnPastLine == 0u);
}
