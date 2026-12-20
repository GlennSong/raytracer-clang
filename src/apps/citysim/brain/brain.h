#ifndef RAYTRACER_APPS_CITYSIM_BRAIN_BRAIN_H
#define RAYTRACER_APPS_CITYSIM_BRAIN_BRAIN_H

// THE AGENT BRAIN'S MACHINE (docs/agent-brain-design.md; ADR-0440). It holds every person's record (brain_record.h),
// takes events in, and moves each person from state to state as the table says (brain_table.h). It names no state, no
// event and no way of travelling: those are rows of brain.lua and travel.lua.
//
// ONE TICK (tick()): the events posted since the last tick are put in order -- by person, lowest first, then in the
// order they came -- and each is answered by its person's current state. Then every person is stepped at their level
// of detail. A NEAR person's skills are running, and report by events. A FAR person has no skill: the state's planned
// end time passing stands for the skill's report. A person whose state ends by the clock at every level (pulling out,
// parking) is moved on by the clock at every level. A state entered because the clock ran out is entered AT the time
// it ran out, not at the time the machine noticed, so a far person visited late has the same history as one visited
// on time.
//
// A NEW INTENT THAT A STATE DID NOT ACT ON IS NOT LOST (ADR-0442): the plan under way then no longer leads where the
// person wants to be (its last leg ends somewhere else). On entering each later state of that trip the intent's event
// is delivered again, and that state's row says what happens: a driver who was told while pulling out is redirected as
// the drive begins; one told while parking plans again as they step out of the car. A trip whose every later state
// ignores it is finished, and the person goes on from where it ends.
//
// A HOST WITH A CLOCK QUEUE need not call tick() for far people: nextAttention() says when a person next needs a
// visit, and step() visits one. tick() itself visits everybody, which is simple and is what the tests use.
//
// NOT IN THIS CLASS: Lua (the table is compiled before it is handed over), routes (a skill's), bodies (a skill's).
// Nothing is allocated per person, and a transition allocates nothing; planning again calls the planner, which may.

#include "brain_record.h"
#include "brain_skills.h"
#include "brain_table.h"
#include "../../../sim_phase.h"   // the tick's plans at once (ADR-0560)

#include <cstdint>
#include <string>
#include <deque>
#include <vector>

namespace citysim {
namespace brain {

// What the machine has done, for tests and for a host's own checks.
struct BrainCounts {
    uint64_t transitions = 0;    // states entered
    uint64_t plans = 0;          // plans made
    uint64_t noPlans = 0;        // times there was no way there
    uint64_t arrivals = 0;       // intents satisfied
    uint64_t refused = 0;        // events that should not have come (the table's `refuse`)
    uint64_t errors = 0;         // things the machine could not do (lastError says the latest)
    uint64_t events = 0;         // events answered
    uint64_t redirects = 0;      // legs under way sent somewhere else (the verb `redirect`)
    uint64_t redirectsLeft = 0;  // ...asked for and not made (no plan in the vehicle): the old trip carries on
    // WHERE THE PLANS COME FROM (ADR-0529's count): each event answered by planning again, by why, its whole answer
    // timed (the planner, and the first leg's skill begun in it)
    enum PlanWhy : uint8_t { kSetOut, kNewIntentOnTheWay, kTryAgain, kAfterFailedLeg, kRedirect, kPlanWhyCount };
    struct PlanCost { uint64_t n = 0; double ms = 0, worstMs = 0; };
    PlanCost planWhy[kPlanWhyCount];
    // THE PLANNING QUEUE (ADR-0529): entries queued and served, the most waiting at once, the longest wait (sim ms)
    uint64_t planQueued = 0, planServed = 0;
    uint64_t planQueueMost = 0;
    BrainTime planWaitWorst = 0;
    BrainTime planWaitWorstNear = 0;   // ...of the near people's
    uint64_t planDeferredEvents = 0;   // events answered after the batch: their person's plan was in it (ADR-0560)
    // CHECK-INS (ADR-0690): people sent the late event, by the state they were in; and of those, how many went on by
    // another way (the leg under way after the answer is of a different way: a change of gear)
    uint64_t lateIn[kMaxStates] = {};
    uint64_t lateWayChanged = 0;
    // NEARING (step 4): people sent the near event, by state; spaces chosen near the end, of those how many were not the
    // one the plan had named (the drive sent on to another), and how many found no free space (parking deals with it)
    uint64_t nearIn[kMaxStates] = {};
    uint64_t spacesChosenNear = 0, spacesMovedNear = 0, noSpaceNear = 0;
    // ...and places looked at again near the end (the trip's last leg), and of those how many were changed for another
    uint64_t placesCheckedNear = 0, placesChangedNear = 0;
    // LEGS AGAINST THEIR PLAN (fluid days step 7): a near person's leg that its skill ended, timed against the time its
    // plan gave it (state due - entered), by state, in kLegTimeBins bins of taken / planned: under 0.75, 1, 1.25, 1.5, 2,
    // 3, and 3 or more. (A far person's leg takes its planned time by the clock: not counted.)
    static constexpr int kLegTimeBins = 7;
    uint64_t legTime[kMaxStates][kLegTimeBins] = {};
};
// the upper edge of each kLegTimeBins bin but the last, as a share of the planned time
constexpr double kLegTimeEdges[BrainCounts::kLegTimeBins - 1] = {0.75, 1.0, 1.25, 1.5, 2.0, 3.0};
const char* planWhyName(int why);

// One state entered: who, which, and at what time. What a trace is a list of.
struct Transition {
    AgentId agent = kNoAgent;
    StateId state = kNoId;
    BrainTime at = 0;
};

class Machine {
public:
    // Every state entered from now on is added to `out` (null: stop). For tests and for watching one person; the
    // list is the caller's and grows as the caller lets it.
    void traceTo(std::vector<Transition>* out) { trace_ = out; }

    // The table must already be compiled and its ways bound. The skills may be null for a machine whose people are all
    // far (no skill is ever asked).
    Machine(const BrainTable& table, World& world, Planner& planner, WalkSkill* walk, DriveSkill* drive);
    // THE RIDE SKILL (ADR-0484): who carries people on buses. Null (the default): nobody near rides; a near person given a
    // bus leg is told it cannot be done.
    void setRide(RideSkill* ride) { ride_ = ride; }

    // A NEW PERSON at `home`, wanting to be there (intent `kind`) and there already: in that intent's arriving state
    // (indoors at a building, standing at a place with none), or the table's start state where that is not built.
    AgentId addAgent(PlaceRef home, IntentKind kind, uint8_t traits, CarRef car, Detail detail);
    std::size_t agentCount() const { return agents_.size(); }
    const AgentBrain& agent(AgentId id) const { return agents_[id]; }
    // WHAT A PERSON HAS, changed (they were given a board, or lost it): bit i for travel.lua traits[i]. Read when they
    // next plan; a trip under way is not planned again for it. They are told something changed (notifyChanged).
    void setTraits(AgentId who, uint8_t traits);
    // SOMETHING `who` PLANS WITH HAS CHANGED (ADR-0443: their household's car became free or was moved; a trait). The
    // table's changed event is posted to them; their state's row says what follows (a person with no way there plans
    // again; anyone else carries on). Nothing when the data names no such event.
    void notifyChanged(AgentId who);

    // A NEW INTENT: `who` now wants `kind` at `target`. The ways ruled out for the last intent are allowed again. It
    // arrives as the table's intent event, so the person's current state says what happens.
    void setIntent(AgentId who, IntentKind kind, PlaceRef target);
    // ALREADY THERE (ADR-0678): they want to be at `target` and are, in the intent's arriving state, as addAgent puts a
    // new person at home -- no event, no plan. For a day already under way when the level starts.
    void placeAt(AgentId who, IntentKind kind, PlaceRef target);
    // AN EVENT for `who`, answered at the next tick.
    void post(AgentId who, EventId kind, uint32_t payload = 0);
    // The same by the event's name in the data. False: no such event.
    bool post(AgentId who, const std::string& event, uint32_t payload = 0);

    // Answer the posted events, then step everybody, at the world's time.
    void tick();
    // THE PLANNING BUDGET (ADR-0529; the table's planBudgetMs). Each tick, the queue of people waiting to plan is
    // served first (near people first, then far in the order they asked) until the budget is spent, at least one; then
    // the posted events. An event whose answer plans (Replan, ReplanAfresh, Redirect) for a person at a place, once the
    // budget is spent, waits its turn in the queue; so does any later event of someone with an entry waiting. A HOST's
    // plan (a day setting out) asks planTurn first: false, it queues it (queueHostPlan) and is called back with
    // World::hostPlan when its turn comes. Each turn is spent at the data's estimate (BrainTable::planEstimateMs), never
    // the wall clock: what a tick plans is the same however fast the machine is (the runs are reproducible, ADR-0002).
    bool planTurn(AgentId who) const;
    void queueHostPlan(AgentId who);
    // A SET-OUT AND ITS PLAN ARE ONE TURN: the host has set `who` out in their turn (a new intent posted); that intent
    // is answered when it comes, whatever is left of the budget, so nobody stands set out and waiting to plan
    void promisePlan(AgentId who);
    // Whether `who`'s newest intent is not answered yet: waiting their turn in the queue, or set out in their turn and
    // their intent not yet answered (a day must not take them for arrived meanwhile)
    bool intentPending(AgentId who) const {
        return (who < plansWaiting_.size() && plansWaiting_[who] > 0) || (who < planPromised_.size() && planPromised_[who]);
    }
    std::size_t planQueueLength() const { return nearPlans_.size() + farPlans_.size(); }
    // the oldest entry's wait so far (sim ms), 0 with none
    BrainTime planQueueOldest() const;
    // A HOST WITH ITS OWN ATTENTION (a clock queue): answer the posted events only; the host then steps whom it will.
    // Returns everyone an event was answered for, lowest first, each once (their next attention may have moved).
    const std::vector<AgentId>& answerEvents();
    // Visit one person at `level`. A change of level is carried out first: raised to near, the state is taken up
    // part-way with the fraction of its planned time already gone; lowered, its skill is stopped.
    void step(AgentId who, Detail level);
    // When `who` next needs a visit if no event comes first: the time a clock-ended state is due. kNever: not until an
    // event. (A near person in a state a skill ends is waiting for that skill's event.)
    BrainTime nextAttention(AgentId who) const;
    // WHERE `who` IS at `at`, as far as the brain can say (a far person part-way along a leg: on the straight line
    // between its ends, by the share of its planned time gone; otherwise their place, or a leg's end).
    Vec2 whereIs(AgentId who, BrainTime at) const;
    // HOW MUCH OF THEIR STATE IS DONE at `at` (0..1): the share of the time from entering it to when it is due to end
    // (its due time as it stands, re-timed or not). 0 when its end is not known. (What a host drawing a far drive on the
    // clock asks, ADR-0747: it worked it out itself.)
    Real stateShareDone(const AgentBrain& a, BrainTime at) const;

    // ONE LINE about a person: intent, plan, the leg under way, state, since when, waiting for what.
    std::string describe(AgentId who) const;
    // Every record, hashed (the repo's FNV-1a): the same calls give the same number.
    uint64_t stateHash() const;

    const BrainCounts& counts() const { return counts_; }
    const char* lastError() const { return lastError_; }
    const BrainTable& table() const { return table_; }

    // FOR THE STATES' FUNCTIONS (brain_states.cpp): where the leg under way starts and ends.
    bool legStart(const AgentBrain& a, Vec2& out) const;
    bool legEnd(const AgentBrain& a, Vec2& out) const;
    // The place the leg under way starts at, when a leg before it says so (not valid for the first leg, which starts
    // at the plan's origin).
    PlaceRef legStartPlace(const AgentBrain& a) const;

private:
    StepContext contextFor(AgentId who, BrainTime at) const;
    void answer(AgentId who, EventId kind, uint32_t payload, BrainTime at, int depth);
    // Enter `target` afresh at `at`. False: it is not built.
    bool enterState(AgentId who, StateId target, BrainTime at, int depth);
    void leaveState(AgentId who, ExitWhy why, BrainTime at);
    void beginLeg(AgentId who, BrainTime at, int depth);
    void arrive(AgentId who, BrainTime at, int depth);
    void replan(AgentId who, bool ruleOutThisWay, bool leave, BrainTime at, int depth);
    void redirect(AgentId who, BrainTime at, int depth);
    // THE SPACE CHOSEN NEAR THE END (the verb `choose_space`, fluid days step 4): the free space nearest the door the
    // leg's walk goes to, now; held from now, and the drive sent there when it is not the one it was heading for.
    void chooseSpace(AgentId who, BrainTime at, int depth);
    // THE PLACE CHOSEN AGAIN NEAR THE END (the verb `choose_place`, step 4): on the trip's last leg, the world is asked
    // whether the place is still good; when it names another, that is their new intent (answered as any new intent).
    void choosePlace(AgentId who, BrainTime at);
    // `legs` become the person's plan, from its first leg. (No space is held: a space is chosen and held near the end.)
    void takePlan(AgentId who, const PlanLegs& legs);
    void resume(AgentId who, BrainTime at, int depth);
    void runClock(AgentId who, bool nearNow);
    // A near person's check-in (ADR-0690): past their state's late mark, they are sent the late event
    void checkIn(AgentId who, BrainTime now);
    // Nearing (step 4): within their state's `near` metres of the leg's end, they are sent the near event once
    void checkNear(AgentId who, BrainTime now);
    BrainTime lastsOf(const StepContext& ctx, const AgentBrain& a) const;
    Real fractionDone(const StepContext& ctx, const AgentBrain& a) const;
    void fail(AgentId who, const char* what, const char* name);
    void noteEntered(AgentId who, StateId state, BrainTime at);

    const BrainTable& table_;
    World& world_;
    Planner& planner_;
    WalkSkill* walk_;
    DriveSkill* drive_;
    RideSkill* ride_ = nullptr;
    std::vector<AgentBrain> agents_;
    // CHECK-INS (ADR-0690), per person, beside the record: the state entry the late mark was worked out for, and the mark
    std::vector<BrainTime> lateEntered_, lateNext_;
    std::vector<StateId> lateState_;
    std::vector<BrainTime> timedEntered_;   // (the state entry whose leg was timed against its plan: counted once)
    // NEARING, per person: the state entry and the leg end the near event was sent for (once each)
    std::vector<BrainTime> nearEntered_;
    std::vector<uint32_t> nearEnd_;
    std::vector<BrainEvent> incoming_, draining_;
    std::vector<AgentId> answered_;
    uint32_t posted_ = 0;
    BrainCounts counts_;
    char lastError_[160] = {0};
    std::vector<Transition>* trace_ = nullptr;
    // THE PLANNING QUEUE (ADR-0529)
    struct PlanEntry {
        AgentId who = kNoAgent;
        EventId kind = kNoId;
        uint32_t payload = 0;
        bool host = false;
        bool nearAsked = false;   // near when it was queued
        BrainTime since = 0;
    };
    std::deque<PlanEntry> nearPlans_, farPlans_;
    std::vector<uint16_t> plansWaiting_;   // per person: entries in the queue
    std::vector<uint8_t> planPromised_;    // per person: a set-out's intent, to be answered in its turn (promisePlan)
    double planSpentMs_ = 0;
    bool servingPlan_ = false;
    void enqueuePlan(const PlanEntry& e, bool first = false);
    void servePlans();
    // whether an event at depth 0 waits in the queue instead of being answered now
    bool plansLater(AgentId who, EventId kind) const;
    // THE TICK'S PLANS AT ONCE (ADR-0560): the plans answered while the events are, decided together on the pool
    // (engine::sim_phase), taken up in agent order
    struct PlanTurn {
        AgentId who = kNoAgent;
        EventId kind = kNoId;
        uint32_t payload = 0;
        BrainTime at = 0;
        int why = 0;
        bool afresh = false;
        Vec2 from;
        PlanAsk ask;
        PlanLegs legs;
        PlanNote note;
    };
    bool batching_ = false;
    std::vector<PlanTurn> batch_;
    std::vector<uint8_t> inBatch_;
    std::vector<BrainEvent> afterBatch_;   // later events of someone in the batch, answered once it is taken up
    bool batchable(AgentId who, int depth) const;
    void batchPlan(AgentId who, EventId kind, uint32_t payload, BrainTime at, int why, bool afresh);
    void runPlanBatch();
    PlanAsk askFor(AgentId who, Vec2 from, CarRef car) const;
    void takeUpPlan(AgentId who, bool ok, const PlanLegs& legs, BrainTime at, int depth);
};

// A place's plan point in the record's whole centimetres, and back.
int32_t toCentimetres(Real metres);
Real fromCentimetres(int32_t centimetres);

}  // namespace brain
}  // namespace citysim

#endif
