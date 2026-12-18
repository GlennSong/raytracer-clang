#ifndef RAYTRACER_APPS_DRIVING_RIGHT_OF_WAY_H
#define RAYTRACER_APPS_DRIVING_RIGHT_OF_WAY_H

// WHO GIVES WAY TO WHOM, WORKED OUT AT LOAD (driving-model-design.md 6.1 b and 9.1; docs/driving-briefs/D1; issue #260).
//
// When the rules are handed to the model, every junction's crossing points (the lane graph's CrossingPoint records,
// ADR-0400), its control (a name in the graph, bound to a row of the rule set's `control` table) and the rule set's
// `movement_rank` are combined into one table: for every meeting of two turns, who gives way. Drivers look the answer
// up; they never work it out (task D3 reads it; nothing reads it yet, so building it changes nothing a car does).
//
// HOW A PAIR IS SETTLED. The control's `settle` list is asked in written order; the first question that tells the two turns
// apart decides (rule_set.h SettleQuestion):
//   - light (lights only, per phase): a green goes before a red; a turn the control allows on red gives way to every
//     other turn, green or red; two greens, or two reds, go on to the next question;
//   - sign_rank: the sign each turn's approach carries at its end (a regulation on the arriving lane whose device has a
//     rank); the rank listed first in RuleSet::ranks goes first, and an approach with no ranked sign shares it;
//   - movement: by RuleSet::movementRank;
//   - kerb_side: the one whose approach is ON THE OTHER'S KERB SIDE goes first. "On my kerb side" is the first other
//     approach found turning from my direction of travel toward the kerb, within the half turn on that side (at a
//     five-way, only the nearest one is). Two approaches facing each other are on neither's kerb side;
//   - arrived_first: answered while driving. The answer is "ask while driving", and the rest of the list is still
//     asked, to find the answer to fall back on if asking ties;
//   - stated_merge: where one of the two paths joined the other's lane by a merge the roads state (a ramp lane running
//     into the lane beside it, a lane that ends into its neighbour: the road model's own "lane A merges into lane
//     B", asked of it by RoadModel::mergingAt), the one that joined gives way. It says nothing of any other
//     meeting. Nothing here measures or guesses which lane joined: the model says, or the question passes.
// If the list runs out with nothing decided, the LOWER PATH ID GIVES WAY, and the table notes the pair.
//
// KINDS OF MEETING. A cross or a join is settled as above. A split (two turns from one lane) is settled by nobody: the
// car behind follows the car ahead. A meeting filed under no junction (two junctions' paths, or a connector and a lane,
// crowded together; ADR-0400) has no junction control to ask: it is settled by the rule set's `between_junctions` list,
// asked of the meeting's stated merge and of each path's own sign and movement (a lane: no sign, straight on; issue
// #284), or, where the rule set has none,
// "ask while driving", falling back on the lower path id. A crosswalk's or a track's crossing point gets no answer here: people and trains announce (design 4).
//
// LIGHTS. A control whose settle list asks `light` has a signal programme: PHASES, each a set of turns that are green
// together. Two turns may be green in one phase only if they don't meet, or come from approaches facing each other and
// one of them is a movement the control lets go on a plain green giving way (`gives_way_on_green`, the far turn). The
// grouping is the old signal controller's (colouring what conflicts, ADR-0060, ADR-0109), applied first to whole
// approaches (so a plain four-way gets its classic two phases), then to single turns: any turn that meets nothing
// already green in a phase is added to it. A movement in the control's `arrow` list that would have to give way in its
// phase gets an ARROW PHASE of its own just before it, green for those turns only (then it may still go on the plain
// green, giving way). PROTECTED TURNS (issue #284): a `gives_way_on_green` movement for which one of the control's
// `protected_when` warrants holds at this junction (rule_set.h ArrowWarrant: the oncoming lanes it crosses, their
// limit, the junction's approaches -- the road's facts) is never green with what it would give way to: the colouring
// above treats the pair as conflicting, so the turn's green comes in a phase of its own approach's, with nothing it
// crosses from the approach facing it (a green arrow; counted in RightOfWayCounts::protectedTurns and named in the
// report's notes -- the lights are the one statement of it). A turn the control allows on red
// (`turn_on_red`) is "red, may turn" in every phase where it is not green. Phases are in order; their timing and the clock
// that walks them are signal_programme.h's (task D2, #261), which fills the timing fields below.
//
// WHERE A CAR CAN WAIT on a connector (for the junction plan, junction_plan.h): the stretches of its crossing points
// (crosses, joins, crosswalks; not splits, where the car behind follows) are merged along it; the GAPS between them are
// the places a body can stand inside the junction without being in anyone's stretch, if it is short enough to fit.
//
// Same result every run: built in path id order (junctions, their connectors and crossing points in id order), and
// nothing here walks an unordered container.
//
// Units: metres.

#include "engine/procgen/city/roads/road_model.h"
#include "apps/driving/road_rules.h"
#include "apps/driving/rule_set.h"

#include <cstdint>
#include <string>
#include <vector>

namespace driving {

using engine::Real;

// WHO GIVES WAY at one meeting: the record's side A (CrossingPoint::a), its other side, neither (a split: the car
// behind follows), or asked while driving (then MeetingAnswer::fallback says who if asking ties).
enum class GivesWay : uint8_t { A, Other, Neither, Ask };
constexpr uint8_t kGivesWayCount = 4;

// WHAT DECIDED IT: one of the settle questions (the same numbers as SettleQuestion), the fall-back on path ids, the
// shape of a split, or a meeting filed under no junction.
enum class SettledBy : uint8_t {
    Light = static_cast<uint8_t>(SettleQuestion::Light),
    SignRank = static_cast<uint8_t>(SettleQuestion::SignRank),
    Movement = static_cast<uint8_t>(SettleQuestion::Movement),
    KerbSide = static_cast<uint8_t>(SettleQuestion::KerbSide),
    ArrivedFirst = static_cast<uint8_t>(SettleQuestion::ArrivedFirst),
    StatedMerge = static_cast<uint8_t>(SettleQuestion::StatedMerge),   // the one that joined the other's lane gives way
    LowerPathId,       // nothing told them apart: the lower path id gives way
    Split,             // two turns from one lane: nobody gives way
    AcrossJunctions,   // filed under no junction: ask while driving
};
constexpr uint8_t kSettledByCount = 9;

// THE ANSWER FOR ONE MEETING AT ONE PHASE.
struct MeetingAnswer {
    GivesWay who = GivesWay::Ask;
    SettledBy by = SettledBy::LowerPathId;
    // When `who` is Ask: who gives way if asking ties (A or Other), and what decided that.
    GivesWay fallback = GivesWay::A;
    SettledBy fallbackBy = SettledBy::LowerPathId;
};
bool operator==(const MeetingAnswer& a, const MeetingAnswer& b);
inline bool operator!=(const MeetingAnswer& a, const MeetingAnswer& b) { return !(a == b); }

// WHAT A TURN'S LIGHT SHOWS in one phase.
enum class Light : uint8_t {
    Green,
    Red,
    RedMayTurn,   // red, but the control allows this turn on red, giving way to everything
};
constexpr uint8_t kLightCount = 3;

// "No such thing" in the table's indexes.
constexpr uint32_t kNoControl = 0xFFFFFFFFu;
constexpr uint32_t kNoApproach = 0xFFFFFFFFu;

// TWO APPROACHES RUN ALONGSIDE EACH OTHER when their directions of travel point more nearly the same way than this (the
// dot of the two unit directions is above it: within about 37 degrees of each other): neither is on the other's kerb
// side. The junction states no fact for this (its arms have through pairs, not "these two arrive side by side"), so it
// is the one angle the right-of-way table still measures. Which approaches FACE each other is not measured: see
// approachesFace below.
constexpr Real kAlongsideDot = 0.8;

// ONE APPROACH TO A JUNCTION: the arriving lanes of one section (a lane in no section is an approach of its own), the
// way its traffic points as it reaches the junction, and the sign it carries.
struct Approach {
    engine::SectionId section;      // not valid for a lane in no section
    engine::PathId firstLane;       // the first of its lanes that a connector leaves (lowest id)
    engine::Vec2 heading;           // unit: the direction of travel at the end of that lane
    int signRank = 0;               // its sign's place in RuleSet::ranks; 0 (shares the first) when it has none
};

// DO TWO APPROACHES TO ONE JUNCTION FACE EACH OTHER (their traffic meets head on)? The road model's one answer
// (RoadModel::facing): yes where junction `junction` states their two arms as one road carrying on through. Asked of
// each approach's first lane (every lane of an approach arrives by the same arm). Never the angle between them.
inline bool approachesFace(const engine::RoadModel& model, engine::JunctionId junction, const Approach& a, const Approach& b) {
    return a.firstLane.valid() && b.firstLane.valid() && model.facing(junction, a.firstLane, b.firstLane);
}

// ONE PHASE of a junction's lights: the light each of its connectors shows, in the junction's connector order.
struct Phase {
    bool arrow = false;             // an arrow phase (only `arrow` movements green)
    engine::Range lights;           // into RightOfWay::lights
    // ITS TIMING (signal_programme.h, task D2): seconds of green, then of yellow and of all-red for the movements losing
    // their green as the next phase begins (both 0 when none does). All 0 while no programme runs.
    Real green = 0, yellow = 0, allRed = 0;
    Real length() const { return green + yellow + allRed; }
};

// ONE JUNCTION'S PART OF THE TABLE.
struct JunctionRules {
    uint32_t control = kNoControl;  // its control, an index into RuleSet::controls (kNoControl: the rule set has none)
    engine::Range approaches;       // into RightOfWay::approaches, in order of their first connector
    engine::Range phases;           // into RightOfWay::phases; none when the control has no lights
    // ITS PROGRAMME (signal_programme.h): one pass through every phase, seconds (0: no programme runs: no lights, or the
    // lights are dark), and how far its cycle is shifted, seconds (the green wave).
    Real cycle = 0;
    Real offset = 0;
    uint32_t phaseCount() const { return phases.count > 0 ? phases.count : 1; }   // a junction with no lights has one
    // ITS WALKS (ADR-0452): the crosswalks of a junction with lights, into RightOfWay::walks
    engine::Range walks;
    bool running() const { return cycle > 0 && phases.count > 0; }
    // LIGHTS THAT ANSWER THE TRAFFIC (ADR-0729; the control's `timing = "actuated"`): its phases are served by its
    // controller (signal_programme.h stepSignals, RightOfWay::live) as cars and walkers call them, not by the clock.
    // `cycle` stays its fixed programme's length (what it would run at without them).
    bool actuated = false;
    // EACH MOVEMENT'S YELLOW AND ALL-RED should it lose its green (in connector order, into RightOfWay::clears): any
    // change from one phase to another clears what loses its green, by the longest of these (signal_programme.h)
    engine::Range clears;
};

// WHERE A JUNCTION'S LIGHTS ARE (signal_programme.h signalAt): the green of a phase, then the yellow and all-red of the
// movements losing their green as the next phase begins.
enum class Stage : uint8_t { Green, Yellow, AllRed };

// ONE STAGE AN ACTUATED JUNCTION WAS IN (its history: what it showed a moment ago is asked too).
struct LiveStage {
    uint32_t phase = 0, next = 0;
    Stage stage = Stage::Green;
    double start = 0, end = 0;
};
// AN ACTUATED JUNCTION'S CONTROLLER (ADR-0729): the stage it is in -- its phase, the phase it changes to next, when the
// stage began and when it ends as things stand (a green's end moves later while cars keep coming, up to `maxEnd`) --
// and the last few stages, newest last. Stepped once a tick (stepSignals) before anyone reads it.
struct LiveSignal {
    LiveStage now;
    double maxEnd = 0;          // the latest this green may last (its start + the longest green)
    bool walkServed = false;    // this green serves its crosswalks' walk (a walker called it before it began)
    bool committed = false;     // the walk is in its clearance: the green ends at `now.end`, extended no more
    static constexpr int kHistory = 6;
    LiveStage history[kHistory];
    int historyCount = 0;
    void push(const LiveStage& s) {
        if (historyCount == kHistory) {
            for (int i = 1; i < kHistory; ++i) history[i - 1] = history[i];
            --historyCount;
        }
        history[historyCount++] = s;
    }
};

// ONE CONNECTOR'S PART: its approach, its movement, and where a body can stand inside the junction.
struct ConnectorRules {
    uint32_t approach = kNoApproach;   // an index into RightOfWay::approaches
    uint32_t indexInJunction = 0;      // its place in its junction's connectors
    Movement movement = Movement::Straight;   // the connector's own stated turn (B2's), never worked out again
    engine::Range gaps;                // into RightOfWay::gaps: the clear stretches between its crossing stretches
    Real firstStretchAt = 0;           // where its first crossing stretch begins (its length when it has none)
    // WHERE A FAR TURN MAY WAIT INSIDE THE JUNCTION on its green, giving way (the road builder's Path::waitInsideAt, kept
    // only at lights running a programme and only where the check at load passes: signal_programme.h). kNoWaitInside:
    // nowhere.
    Real waitInsideAt = engine::kNoWaitInside;
    // A PROTECTED TURN here (protected_when): its green is always an arrow (ADR-0452: what its lamp shows)
    bool protectedTurn = false;
};

// A WALK SIGNAL: THE SIGNAL OF ONE CROSSWALK OF A JUNCTION WITH LIGHTS (ADR-0452). The crosswalk is the road model's
// (road_model.h ModelCrosswalk: which arm it lies across, its length kerb to kerb), and so are the paths that cross it
// (RoadModel::crossersOf: what the road build's crossing finder found over its outline); nothing here works either out.
// Each crosswalk under lights where people reach it (its `pavements`) gets its own signal: WALK, then FLASHING DON'T WALK
// (the clearance: long enough to finish crossing from the kerb at the clearance walking speed), then DON'T WALK. Of the
// connectors crossing it, those whose lane ARRIVES BY ITS ARM (Path::arm, the arm the model states) leave across it; the
// rest turn into its arm across it. It WALKS in a phase where every movement green across it gives way to it: a turn
// into its arm from another arm on a plain green (never straight on, never on an arrow, never a protected turn, never a
// turn leaving by its own arm). It shows WALK from the start of a run of such phases, FLASHING DON'T WALK for the
// clearance before the run's last green ends, and DON'T WALK through that phase's yellow and all-red and every phase
// after, until the next run. A pure function of the clock, as the lamps (signal_programme.h walkAt).
struct WalkSignalRules {
    uint32_t junction = 0;                // the lane level's junction
    uint32_t crosswalk = engine::kNoIndex;   // the road model's crosswalk (RoadModel::crosswalks)
    engine::Range crossedBy;              // into RightOfWay::walkCrossers: the connectors whose paths cross it
    engine::Range phases;                 // into RightOfWay::walkPhases: per phase of its junction, 1 where it may walk
    Real walk = 0, clearance = 0;         // its timing (signal_programme.h): the walk interval and the clearance (s)
};
// Does a connector crossing a crosswalk leave by the crosswalk's own arm (its lane arrives by that arm)?
bool leavesAcross(const engine::RoadModel& model, engine::PathId connector, const engine::ModelCrosswalk& crosswalk);

// A STRETCH OF A CONNECTOR clear of every crossing stretch, between two of them: a body standing wholly inside it is
// in nobody's way.
struct ClearGap {
    Real from = 0, to = 0;   // metres along the connector
};

// HOW BUILDING THE TABLE WENT, counted.
struct RightOfWayCounts {
    uint32_t junctions = 0;
    uint32_t junctionsWithLights = 0;
    uint32_t phases = 0;               // over the junctions with lights
    uint32_t protectedTurns = 0;       // turns going only on their own green arrow (rule_set.h ArrowWarrant)
    uint32_t walks = 0;                // crosswalks with their own signal (ADR-0452)
    uint32_t walksNever = 0;           // ... of which walk in no phase (a junction whose phases leave none clear of them)
    uint32_t meetings = 0;             // path-to-path crossing records answered
    uint32_t settledAtLoad = 0;        // ... where one gives way, at every phase
    uint32_t askWhileDriving = 0;      // ... asked while driving at some phase
    uint32_t splits = 0;
    uint32_t acrossJunctions = 0;      // filed under no junction
    uint32_t byLowerPathId = 0;        // ... decided (or their fall-back decided) by the lower path id, at some phase
    // STATED MERGES (RoadModel::mergingAt): the meetings where the road model says which path joined; of them, those the
    // one that joined gives way at (or would, if asking while driving ties), by the stated_merge question; and those
    // whose settle list never asks it (each noted when filed under a junction), settled as any other meeting.
    uint32_t statedMerges = 0;
    uint32_t byStatedMerge = 0;
    uint32_t statedMergesNotAsked = 0;
    uint32_t junctionsWithoutControl = 0;   // the rule set has no row for their control
    uint32_t junctionsDark = 0;             // lights with no programme running, treated as their `when_dark` row
    // THE PROGRAMMES (signal_programme.h timeSignalProgrammes).
    uint32_t junctionsTimed = 0;            // lights running a programme
    Real shortestCycle = 0, longestCycle = 0;
    uint32_t waitInsidePoints = 0;          // far turns that may wait inside on their green
    uint32_t waitInsideDropped = 0;         // ... places the builder marked that the check at load refused
};

// THE WHOLE TABLE.
struct RightOfWay {
    std::vector<JunctionRules> junctions;     // by junction id
    std::vector<ConnectorRules> paths;        // by path id (lanes have the defaults)
    std::vector<Approach> approaches;
    std::vector<Phase> phases;
    std::vector<Light> lights;
    std::vector<ClearGap> gaps;
    std::vector<WalkSignalRules> walks;       // ADR-0452: junction by junction
    // THE WALK SIGNAL OF EACH OF THE ROAD MODEL'S CROSSWALKS (by its id; kNoIndex: it has none -- no lights there): an
    // index into `walks`
    std::vector<uint32_t> walkOfCrosswalk;
    std::vector<engine::PathId> walkCrossers;
    std::vector<uint8_t> walkPhases;
    // (ADR-0729) each lit junction's movements' yellow and all-red, in connector order (JunctionRules::clears)
    std::vector<std::pair<Real, Real>> clears;
    // ...and each ACTUATED junction's controller, by junction id (empty where none is actuated)
    std::vector<LiveSignal> live;
    // Per crossing record (by CrossingId): its answers in `answers`, one per phase of its junction (one when filed under
    // no junction); none (count 0) for a crosswalk's or a track's.
    std::vector<engine::Range> answersOf;
    std::vector<MeetingAnswer> answers;
    RightOfWayCounts counts;
    // What the loader noted, one plain line each, in id order: junctions whose control the rule set lacks, pairs left
    // to the lower path id, and a stated merge filed under a junction whose control never asks stated_merge.
    std::vector<std::string> notes;
    // EVERY PROTECTED TURN (issue #284), one line each in junction then connector order: the warrant that protected it and
    // the facts it was asked of.
    std::vector<std::string> protectedNotes;

    // The answer for crossing record `crossing` at phase `phase` of its junction (0 for a junction with no lights); null
    // for an unknown record, one with no answer, or a phase out of range.
    const MeetingAnswer* answer(engine::CrossingId crossing, uint32_t phase = 0) const;
    // The light connector `connector` shows in phase `phase` of its junction: Green when its junction has no lights.
    Light light(const engine::LaneGraph& roads, engine::PathId connector, uint32_t phase) const;
};

// BUILDS THE TABLE for every junction of the road model's lane level. `roadRules` is buildRoadRules' binding (it says
// which control row each junction's stated control is, and what each regulation kind means). What each connector's
// turn is and which path joins by a stated merge are asked of the model (RoadModel::turnOf, mergingAt).
RightOfWay buildRightOfWay(const engine::RoadModel& model, const RuleSet& rules, const RoadRules& roadRules);

// (The phase a junction's table is read at, a pure function of the clock, is signal_programme.h's currentPhase.)

// FROM ONE PATH'S SIDE: at crossing record `crossing`, does a car on `path` give way? GivesWay::A/Other read from its
// side: `mine` is Ask, Neither, or whether I give way (true) or the other does (false). The other path is put in
// `otherPath` (not valid for a crosswalk's or a track's).
enum class MyTurn : uint8_t { GiveWay, GoFirst, Neither, Ask };
constexpr uint8_t kMyTurnCount = 4;
MyTurn myTurn(const engine::LaneGraph& roads, const MeetingAnswer& a, engine::CrossingId crossing, engine::PathId path,
              engine::PathId* otherPath = nullptr);

// WHETHER APPROACH `a` IS ON APPROACH `b`'S KERB SIDE among the approaches `all` (unit headings of travel) of one
// junction, for traffic keeping to `drivesOn`'s side: `a` is the first approach found turning from b's direction of
// travel toward its kerb, within the half turn on that side; approaches facing `b` or running alongside it are passed
// over. `faces`: which of them face each other, all.size() rows of all.size() (row x, column y: approachesFace of the
// two; the stated fact, not an angle). Exposed for the five-way test.
bool onKerbSideOf(const std::vector<engine::Vec2>& all, const std::vector<uint8_t>& faces, std::size_t a, std::size_t b,
                  DrivesOn drivesOn);

// ---- Words -------------------------------------------------------------------------------------------------------------

// A movement as a driver says it: "straight on", "the near turn", "the far turn", "the U-turn".
const char* movementPhrase(Movement m);
// Where an approach comes from, as a compass point on the plan ("the north", "the south-east"): north is -z, as the
// world's compass reads it (watch_system.h).
std::string fromWords(const engine::Vec2& heading);
// What decided an answer, in words ("by the lights", "by movement", ...).
const char* settledByWords(SettledBy by);
// A path as the table sees it: "the far turn from the north (connector 345)", or "lane 12".
std::string pathTurnWords(const engine::LaneGraph& roads, const RightOfWay& row, engine::PathId p);

// ONE JUNCTION'S TABLE AS TEXT: its control and phases, then every meeting of two turns in id order, in words ("the far
// turn from the north (connector 345) gives way to straight on from the south (connector 350), by movement"). For the
// driver card and for checking by hand. Same table, same text.
std::string describeJunctionRules(const engine::RoadModel& model, const RuleSet& rules, const RightOfWay& row,
                                  engine::JunctionId junction);
// The counts and the notes, as text.
std::string describeRightOfWay(const RightOfWay& row);

}  // namespace driving

#endif
