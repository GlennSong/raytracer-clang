#ifndef RAYTRACER_APPS_DRIVING_THINGS_H
#define RAYTRACER_APPS_DRIVING_THINGS_H

// WHAT IS IN MY WAY (two-drivers-meeting-design.md sections 5 and 6; ADR-0451). One question every driver asks at each
// decision: what is ahead of me, along the way I mean to go, whatever it is, and how is it moving? The WORLD answers it;
// the driver never asks "is it a person".
//
// Words: a THING is anything that stands or moves on the road that is not a car the driving drives (those it sees by
// itself: traffic_state.h carAhead). A person crossing, the player on foot, a crate, a car nobody here drives, a wreck.
// What a driver knows of the thing ahead of it is a THING AHEAD: how far along its way, how fast it moves along it, how
// far to the side of its line it is and how wide.
//
// WHO ANSWERS:
//   - a MIDDLE car (a lane car): the driving, from the things the host says stand on the roads this tick (RoadThing, one
//     list the world writes to: Driving::setThingsOnRoad). Each is looked for along the car's own way ahead
//     (findThingAhead): a thing whose middle is closer to the car's line than the two half widths and a clearance is in
//     its way.
//   - a NEAR car (a physics car the host carries): the host, from physics: a box the car's width swept along the line it
//     means to drive (Driving::seeAhead, before the tick). Physics also says whether there is room to go round it.
//
// WHAT A DRIVER DOES WITH IT is the rule set's (rules/lab.lua): the facts below, the action `horn` and the intentions
// `pass` (swerve) and `way` (another), registered here (registerThingAnswers). The move step acts on them
// (driving.cpp). Nothing here names a kind of thing.

#include "apps/driving/notice.h"
#include "apps/driving/decide.h"
#include "engine/procgen/city/roads/lane_graph.h"
#include "engine/procgen/city/roads/road_model.h"   // the crosswalks (ADR-0452)
#include "rt_math.h"

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace driving {

using engine::Real;

// ONE THING STANDING OR MOVING ON THE ROAD, as the host writes it each tick: its middle on the plan, how far it reaches
// across (a person's shoulders, half a crate) and how it moves. `id`: the host's number for it (the same thing keeps its
// number from tick to tick, so a driver can tell it has stood still).
// A car nobody here drives, standing on a lane, is a thing too (the driving adds it: Driving::plan), numbered with this bit
// set over its car id so it never shares a host thing's number.
constexpr uint32_t kCarThingBit = 0x80000000u;
struct RoadThing {
    uint32_t id = 0;
    engine::Vec2 at;
    Real halfAcross = 0;
    engine::Vec2 velocity;
    // WHERE IT STANDS AGAINST A CROSSWALK (ADR-0452), as the world sees it: the road model's crosswalk it is on, or
    // stands at the kerb end of plainly about to cross (kNoIndex: neither), and which. A person waiting at a kerb for a
    // walk signal to change is not about to cross: the world says nothing of them.
    uint32_t crosswalk = engine::kNoIndex;
    bool onCrosswalk = false;
    // SOMEONE, not something: a walker or the player, who moves on by themselves. A crate, a road block or a car left
    // standing does not (thing_stays).
    bool person = false;
};

// ---- PEOPLE ON CROSSWALKS (ADR-0452) ----------------------------------------------------------------------------------
// Drivers give way to a person on a crosswalk their way crosses, and to one at its kerb plainly about to cross where no
// lights run it (the UK's zebra rule; Japan's Road Traffic Act article 38). The crosswalks and the paths over them are
// the road model's (road_model.h ModelCrosswalk, RoadModel::crossersOf); the people, the world's (RoadThing).
// THE CROSSWALK AHEAD WITH SOMEONE ON IT OR ABOUT TO STEP ON IT: the nearest along my way whose stretch on my path I
// have not yet reached, within `reach`. `stopAt`: my front to where that stretch begins (m).
struct CrosswalkAhead {
    bool found = false;
    uint32_t crosswalk = engine::kNoIndex;   // the road model's
    Real stopAt = 0;
    engine::PathId path;                     // the path the stretch is on
    bool someoneOn = false;                  // someone is on it (else: waiting at its kerb)
};
// WHO IS ON OR AT EACH CROSSWALK this tick, from the things on the road: by the road model's crosswalk id.
struct CrosswalkPeople {
    std::vector<uint8_t> on, waiting;
    void fill(const std::vector<RoadThing>& things, std::size_t crosswalks);
};
// Along my path from `along` and then `pathsAfter`, no further than `reach`: the nearest crossing point of a crosswalk
// (the lane level's records, each naming the model's crosswalk) whose stretch on my path begins ahead of my front, with
// someone on that crosswalk, or someone waiting at its kerb where its control is not lights and I can still stop before
// it braking at `comfortDecel` from `mySpeed`.
CrosswalkAhead findCrosswalkAhead(const engine::RoadModel& model, engine::PathId path, Real along,
                                  const std::vector<engine::PathId>& pathsAfter, Real reach, Real mySpeed, Real comfortDecel,
                                  const CrosswalkPeople& people);

// A thing slower than this (m/s) stands still: what a driver watching it judges (thing_stood counts from then).
constexpr Real kThingStillBelow = 0.2;
// How fast a lane car eases to the side of its line going round something (m/s): about a lane's width in three
// seconds, an unhurried move across. [~] a judgement, as the design's "move across over a few seconds" (section 6).
constexpr Real kSwerveSideSpeed = 1.0;

// WHAT ONE DRIVER SEES IN ITS WAY: the nearest thing along its way ahead, within its look-ahead.
struct ThingAhead {
    bool found = false;
    uint32_t id = 0;
    Real distance = 0;     // my front bumper to the near side of it, along my way (m; below zero: already against it)
    Real speed = 0;        // how fast it moves along my way (m/s; below zero: toward me)
    Real moves = 0;        // how fast it moves at all (m/s): a person crossing moves, though not along my way
    Real side = 0;         // its middle's distance from my line (m; + toward the kerb side)
    Real halfAcross = 0;   // how far it reaches either side of its middle (m)
    bool person = false;   // someone (RoadThing::person; a near car: the character it hit), not something
    engine::PathId path;   // the path it stands on (another way goes round that)
    // ROOM TO GO ROUND IT: worked out with the thing (a lane car: by the lane's width; a near car: by physics), and the
    // sideways offset from my line that clears it (+ toward the kerb side).
    bool roomToPass = false;
    Real passOffset = 0;
};

// THE NEAREST POINT OF A PATH'S CENTRE LINE to `p`: how far along it, how far `p` is from it, and how far to its kerb
// side (+, the driver's left: the world drives on the left) or offside (-). `away` < 0: the path has no line.
struct OnLine {
    Real along = 0, away = 0, side = 0;
};
// `within` (>= 0): only a nearest point no farther than this is wanted -- segments whose box lies farther off are
// passed over unmeasured, and a line nowhere within it answers away -1, as a path with no segment does. The answer
// within reach is the same as without it (ADR-0677).
OnLine nearestOn(const engine::LaneGraph& roads, engine::PathId path, const engine::Vec2& p, Real within = -1);

// THE THING AHEAD OF A LANE CAR, from the things on the road: along my path from `along` and then `pathsAfter`, no
// further than `reach` metres from my front, the nearest whose middle lies within `myHalfWidth` + its half across +
// `clearance` of my line (moved `myOffset` to the side). `stillSpeed`: below this a thing stands. Room to pass: within
// my lane (the path's width), a sideways offset that leaves `clearance` either side of it and of the lane's edges.
// A thing NOT YET in my way is in it all the same when it is COMING INTO IT: within kComingWiden more to the side, moving
// toward my line, and reaching my side of it before I reach it (at `mySpeed`), or within kComingMargin after.
// THE THINGS BY WHERE THEY ARE (ADR-0534): each thing's index in its list, by the square cell its middle lies in, made
// once a tick from the list the drivers look along. `near` names, ascending, the things in the cells a circle's box
// touches: every thing within the circle, and some beyond it. False (and `out` left as it is): the box covers so many
// cells that looking at every thing is cheaper. With it, each lane path's box (made once for the road): a thing farther
// from a path's box than it could be from the path and still matter is not measured against the path.
class ThingGrid {
public:
    // m: a cell (8 m cells, nearer the reach a thing is looked for across a line, were slower: twice the grid's making
    // and more cells looked up a path, for no fewer things beside it -- the people on the pavement, ADR-0564)
    static constexpr Real kCell = 32.0;
    // m: the coarse cell the paths given lists are chosen by (build's `around`)
    static constexpr Real kAroundCell = 128.0;
    // `driverReach`: the most any driver reaches across its line (half its width and the clearance it keeps). Given
    // (>= 0), the build also measures each thing against the paths near it, once (onPath); below zero it does not.
    // `around` (with `aroundReach`): where the drivers are -- lists are made only for the paths with a cell within
    // aroundReach of one of these points, and the things near those paths; every other path has none (onPath null: the
    // driver looks along it the old way, nearPath, and finds the same). Null: every path's list. (On the island, about
    // forty cars drive round the player while a thousand people walk the whole island: measuring them all against every
    // lane beside them was most of the driving's tick, for lists no driver read.)
    void build(const std::vector<RoadThing>& things, const engine::LaneGraph& roads, Real driverReach = -1,
               const std::vector<engine::Vec2>* around = nullptr, Real aroundReach = 0);
    // THE THINGS BESIDE EACH PATH, MEASURED ONCE A TICK (#395): every thing whose middle lies within the build's
    // driverReach + its own half across + kComingWiden of path `path`'s centre line, with where it lies on that line
    // (nearestOn), ascending by index. A driver looking along the path reads these instead of measuring each thing
    // again: before, every car measured every thing near each path it looked along (most of ci_town's tick). Null when
    // the build made no lists, made none for this path (not near `around`), or `reach` (the asking driver's half width
    // and clearance) is more than it made them for.
    struct OnPath {
        uint32_t thing = 0;
        OnLine on;
    };
    const std::vector<OnPath>* onPath(engine::PathId path, Real reach) const;
    // THE THINGS NEAR A PATH'S LINE (ADR-0564): every thing in a cell that some segment of path `path`'s centre line
    // reaches within `reach` (each segment's box, widened by `reach`), ascending, each once. False where those are more
    // cells than there are things (the caller looks at them all).
    bool nearPath(engine::PathId path, Real reach, std::vector<uint32_t>& out) const;
    Real widest() const { return widest_; }
    // What the last build cost on the wall clock (ms): its cells, and its lists. Reporting only.
    double lastIndexMs() const { return lastIndexMs_; }
    double lastListsMs() const { return lastListsMs_; }   // the most any thing reaches either side of its middle (m)
    // Is `p` farther than `reach` from every point of path `path`'s centre line (measured to the line's box)? False when
    // it may be within reach, or the path has no box.
    bool beyond(engine::PathId path, engine::Vec2 p, Real reach) const;

private:
    const engine::LaneGraph* roads_ = nullptr;
    std::size_t pathCount_ = 0;
    struct PathBox {
        engine::Vec2 lo = engine::Vec2(Real(1e30), Real(1e30)), hi = engine::Vec2(Real(-1e30), Real(-1e30));
    };
    std::vector<PathBox> pathBoxes_;
    static uint64_t key(int64_t x, int64_t z) { return (static_cast<uint64_t>(x) << 32) ^ static_cast<uint64_t>(z & 0xffffffff); }
    std::unordered_map<uint64_t, std::vector<uint32_t>> cells_;
    // (the one cell walk: the cells of the box [x0, x1] x [z0, z1], their keys appended)
    static void boxCells(int64_t x0, int64_t x1, int64_t z0, int64_t z1, std::vector<uint64_t>& keys);
    // ...and the things in `keys`' cells (each key once), ascending
    void thingsIn(std::vector<uint64_t>& keys, std::vector<uint32_t>& out) const;
    std::size_t count_ = 0;
    Real widest_ = 0;
    // (the lists: the paths by the cells their segments' boxes touch, made once for the road; the lists themselves,
    // per path, and the paths given one this tick, to clear them by)
    std::unordered_map<uint64_t, std::vector<uint32_t>> pathCells_;
    std::unordered_map<uint64_t, std::vector<uint32_t>> pathCoarse_;   // (the same, by kAroundCell cells)
    std::vector<std::vector<OnPath>> onPath_;
    std::vector<uint32_t> listed_;
    std::vector<uint32_t> stamp_;
    uint32_t stampNow_ = 0;
    Real driverReach_ = -1;
    double lastIndexMs_ = 0, lastListsMs_ = 0;
    // (with `around`: the paths given lists this build, by the build's number)
    bool everyPath_ = true;
    std::vector<uint32_t> pathListed_;
    uint32_t buildNo_ = 0;
    bool listedThisBuild(uint32_t p) const { return everyPath_ || pathListed_[p] == buildNo_; }
};

constexpr Real kComingWiden = 5.0;      // m: what a person walking covers in the few seconds a car takes to stop
constexpr Real kComingMargin = 1.0;     // s
constexpr Real kComingSlowest = 0.5;    // m/s (a car standing reaches nothing)
ThingAhead findThingAhead(const engine::LaneGraph& roads, engine::PathId path, Real along,
                          const std::vector<engine::PathId>& pathsAfter, Real reach, Real myHalfWidth, Real myOffset,
                          Real clearance, const std::vector<RoadThing>& things, Real mySpeed = 0,
                          const ThingGrid* grid = nullptr);
// (`grid`: the things by where they are, made from `things`; each path is looked along for the things near it only, in
// the list's order, so the same thing is found.)

// ---- The facts -------------------------------------------------------------------------------------------------------

constexpr const char* kFactThingAhead = "thing_ahead";     // yes/no: something in my way within my look-ahead
constexpr const char* kFactThingGap = "thing_gap";         // m: my front to it (about its path)
constexpr const char* kFactThingStop = "thing_stop";       // place: where I stop short of it (thing_stand_off before it;
                                                           // at the line of a junction beyond which it leaves me no room)
constexpr const char* kFactThingSpeed = "thing_speed";     // m/s: how fast it moves along my way
constexpr const char* kFactThingStood = "thing_stood";     // s: how long it has stood still in my way (0 moving)
// yes/no: the thing in my way stands still and will not move by itself -- something, not someone: a crate, a road block,
// a car nobody drives (a wreck, a car left in the lane) -- or someone standing who did not move when I sounded my horn.
// A driver acts on it at once (Glenn, 2026-12-14: no artificial waits; ADR-0708, ADR-0710). Someone moving moves on.
constexpr const char* kFactThingStays = "thing_stays";
constexpr const char* kFactRoomToPass = "room_to_pass";    // yes/no: there is room to go round it
constexpr const char* kFactWaited = "waited_for_it";       // s: how long I have stood behind it (0 moving)
constexpr const char* kFactCrosswalkPerson = "person_at_crosswalk";   // yes/no: someone on, or about to step on, a
                                                                      // crosswalk ahead of me (CrosswalkAhead)
constexpr const char* kFactCrosswalkStop = "crosswalk_stop";          // place: crosswalk_stand_off before it
constexpr const char* kNumberCrosswalkStandOff = "crosswalk_stand_off";   // m: how far short of a crosswalk a driver stops
constexpr const char* kNumberCrosswalkDecel = "crosswalk_deceleration";   // m/s2: the braking a driver stops at for a
                                                                          // person waiting at a kerb (no more)
// The rule-set numbers the facts read.
constexpr const char* kNumberThingStandOff = "thing_stand_off";   // m: how far short of a thing a driver stops
constexpr const char* kNumberPassClearance = "pass_clearance";    // m: the gap left beside a thing when going round it
// The answers (registerThingAnswers): the action and the intention kinds, with their words.
constexpr const char* kActionHorn = "horn";
constexpr const char* kIntentionPass = "pass";
constexpr const char* kWordSwerve = "swerve";
constexpr const char* kIntentionWay = "way";
constexpr const char* kWordAnother = "another";

// What the driving adds to a driver's view for these facts (DriverView::thing): the thing ahead, and how long it has
// stood in my way.
struct ThingView {
    ThingAhead thing;
    Real stood = 0;
    Real waited = 0;
    bool honkedAt = false;   // I have sounded my horn at it (and it is still the thing in my way)
    Real standOff = 0;
    // The nearest junction line ahead and the end of that junction's box beyond it (m from my front; < 0: none): a thing
    // just beyond a junction that leaves no room for me past the box is stopped for at the line.
    Real lineAt = -1, boxEndsAt = -1;
    Real myLength = 0;
    // A CROSSWALK AHEAD with someone on it or about to step on it (ADR-0452), and how far short of it I stop.
    CrosswalkAhead crosswalk;
    Real crosswalkStandOff = 0;
};

// Adds the facts above (and the reader of the numbers the driving reads for them). False with the reasons when one is
// refused (only when a name was registered before).
bool registerThingFacts(FactRegistry& registry, std::vector<std::string>* problems = nullptr);
// Adds the action `horn`, the intention `pass` (swerve) and the intention `way` (another).
bool registerThingAnswers(AnswerVocabulary& vocabulary, std::string* why = nullptr);
// Does the registry hold them (the driving looks for things only then)?
bool hasThingStep(const FactRegistry& registry);

}  // namespace driving

#endif
