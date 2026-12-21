#include "brain.h"

#include <chrono>
#include <cstdlib>

#include "../../../engine/bundle/bundle.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace citysim {
namespace brain {

namespace {

// How many transitions one event may set off at one instant (a leg that cannot begin plans again, whose first leg
// cannot begin either, ...). Each planning again rules a way out or starts from a real state, so a healthy table stays
// far under it; reaching it is reported and the person stays where they are.
constexpr int kMaxChain = 16;
constexpr Real kCentimetresPerMetre = 100;

std::string secondsText(BrainTime t) {
    char b[32];
    std::snprintf(b, sizeof(b), "%.1f s", static_cast<double>(t) / kMillisPerSecond);
    return b;
}

}  // namespace

int32_t toCentimetres(Real metres) { return static_cast<int32_t>(std::lround(metres * kCentimetresPerMetre)); }
Real fromCentimetres(int32_t centimetres) { return static_cast<Real>(centimetres) / kCentimetresPerMetre; }

Machine::Machine(const BrainTable& table, World& world, Planner& planner, WalkSkill* walk, DriveSkill* drive)
    : table_(table), world_(world), planner_(planner), walk_(walk), drive_(drive) {}

void Machine::fail(AgentId who, const char* what, const char* name) {
    std::snprintf(lastError_, sizeof(lastError_), "brain: agent %u: `%s` %s", who, name, what);
    ++counts_.errors;
}

void Machine::noteEntered(AgentId who, StateId state, BrainTime at) {
    ++counts_.transitions;
    if (!trace_) return;
    Transition t;
    t.agent = who;
    t.state = state;
    t.at = at;
    trace_->push_back(t);
}

AgentId Machine::addAgent(PlaceRef home, IntentKind kind, uint8_t traits, CarRef car, Detail detail) {
    AgentBrain a;
    std::memset(&a, 0, sizeof(a));
    const BrainTime now = world_.now();
    a.intentKind = kind;
    a.intentTarget = home.id;
    a.intentBegan = now;
    // they are where they want to be: in their intent's arriving state (the table's start state when that is not built)
    const StateId there = kind < table_.intents.size() ? table_.intents[kind].arrive : kNoId;
    a.state = there != kNoId && table_.states[there].fns.built ? there : table_.start;
    a.stateEntered = now;
    a.stateDue = kNever;
    a.heldState = kNoId;
    a.traits = traits;
    a.car = car.id;
    a.detail = static_cast<uint8_t>(detail);
    Vec2 at;
    if (world_.positionOf(home, at)) {
        a.originX = toCentimetres(at.x);
        a.originZ = toCentimetres(at.y);
    }
    agents_.push_back(a);
    lateEntered_.push_back(kNever);
    lateNext_.push_back(kNever);
    lateState_.push_back(kNoId);
    timedEntered_.push_back(kNever);
    nearEntered_.push_back(kNever);
    nearEnd_.push_back(PlaceRef::kNone);
    // room for a few events a person a tick in both lists, so answering events does not allocate once the crowd is in
    const std::size_t room = agents_.capacity() * 4;
    if (incoming_.capacity() < room) incoming_.reserve(room);
    if (draining_.capacity() < room) draining_.reserve(room);
    const AgentId who = static_cast<AgentId>(agents_.size() - 1);
    world_.arrived(who, home, kNoId);   // (the day starts there: their first visit, with no trip before it)
    return who;
}

void Machine::setIntent(AgentId who, IntentKind kind, PlaceRef target) {
    AgentBrain& a = agents_[who];
    if (a.intentTarget != target.id && a.intentTarget != PlaceRef::kNone) world_.setOff(who, PlaceRef{a.intentTarget});
    a.intentKind = kind;
    a.intentTarget = target.id;
    a.intentBegan = world_.now();
    a.ruledOut = 0;
    post(who, table_.intentEvent);
}

void Machine::placeAt(AgentId who, IntentKind kind, PlaceRef target) {
    engine::sim_phase::guard("Machine::placeAt");
    AgentBrain& a = agents_[who];
    const BrainTime now = world_.now();
    if (a.intentTarget != target.id && a.intentTarget != PlaceRef::kNone) world_.setOff(who, PlaceRef{a.intentTarget});
    a.intentKind = kind;
    a.intentTarget = target.id;
    a.intentBegan = now;
    a.ruledOut = 0;
    const StateId there = kind < table_.intents.size() ? table_.intents[kind].arrive : kNoId;
    a.state = there != kNoId && table_.states[there].fns.built ? there : table_.start;
    a.stateEntered = now;
    a.stateDue = kNever;
    a.heldState = kNoId;
    a.legCount = 0;
    a.legNow = 0;
    Vec2 at;
    if (world_.positionOf(target, at)) {
        a.originX = toCentimetres(at.x);
        a.originZ = toCentimetres(at.y);
    }
    world_.arrived(who, target, kNoId);   // (put there: a visit with no trip before it)
}

void Machine::post(AgentId who, EventId kind, uint32_t payload) {
    engine::sim_phase::guard("Machine::post");
    BrainEvent e;
    e.agent = who;
    e.kind = kind;
    e.payload = payload;
    e.order = posted_++;
    incoming_.push_back(e);
}

bool Machine::post(AgentId who, const std::string& event, uint32_t payload) {
    const int e = table_.event(event);
    if (e < 0) return false;
    post(who, static_cast<EventId>(e), payload);
    return true;
}

StepContext Machine::contextFor(AgentId who, BrainTime at) const {
    StepContext ctx;
    ctx.machine = const_cast<Machine*>(this);
    ctx.table = &table_;
    ctx.world = &world_;
    ctx.walk = walk_;
    ctx.drive = drive_;
    ctx.ride = ride_;
    ctx.agent = who;
    ctx.now = at;
    ctx.skillsRun = static_cast<Detail>(agents_[who].detail) != Detail::Far;
    return ctx;
}

BrainTime Machine::lastsOf(const StepContext& ctx, const AgentBrain& a) const {
    const StateRow& row = table_.states[a.state];
    if (row.fns.lasts) return row.fns.lasts(ctx, a);
    // a state whose time is the data's own (brain.lua `seconds`)
    return row.fixedMillis > 0 ? row.fixedMillis : kNever;
}

void Machine::setTraits(AgentId who, uint8_t traits) {
    if (agents_[who].traits == traits) return;
    agents_[who].traits = traits;
    notifyChanged(who);
}

void Machine::notifyChanged(AgentId who) {
    if (table_.changedEvent != kNoId) post(who, table_.changedEvent);
}

Real Machine::fractionDone(const StepContext& ctx, const AgentBrain& a) const {
    const BrainTime lasts = lastsOf(ctx, a);
    if (lasts == kNever || lasts == 0 || ctx.now <= a.stateEntered) return 0;
    const BrainTime elapsed = std::min(ctx.now - a.stateEntered, lasts);
    return static_cast<Real>(elapsed) / static_cast<Real>(lasts);
}

Real Machine::stateShareDone(const AgentBrain& a, BrainTime at) const {
    if (a.stateDue == kNever || a.stateDue <= a.stateEntered || at <= a.stateEntered) return 0;
    if (at >= a.stateDue) return 1;
    return static_cast<Real>(at - a.stateEntered) / static_cast<Real>(a.stateDue - a.stateEntered);
}

PlaceRef Machine::legStartPlace(const AgentBrain& a) const {
    PlaceRef p;
    if (a.legNow > 0 && a.legNow <= a.legCount) p.id = a.legEnd[a.legNow - 1];
    return p;
}

bool Machine::legStart(const AgentBrain& a, Vec2& out) const {
    if (a.legNow == 0) {
        out = Vec2(fromCentimetres(a.originX), fromCentimetres(a.originZ));
        return true;
    }
    return world_.positionOf(legStartPlace(a), out);
}

bool Machine::legEnd(const AgentBrain& a, Vec2& out) const {
    if (!a.travelling()) return false;
    PlaceRef p;
    p.id = a.legEnd[a.legNow];
    return world_.positionOf(p, out);
}

// Where the person is at `at`: their body when they have one, or else worked out from the plan and the state.
Vec2 Machine::whereIs(AgentId who, BrainTime at) const {
    const AgentBrain& a = agents_[who];
    Vec2 p;
    const StepContext ctx = contextFor(who, at);
    if (ctx.skillsRun && world_.bodyPosition(who, p)) return p;
    const Vec2 origin(fromCentimetres(a.originX), fromCentimetres(a.originZ));
    if (!a.travelling()) return origin;
    // a held person is where the state that was interrupted had got to
    const StateRow& now = table_.states[a.state];
    const bool held = now.holds && a.heldState != kNoId;
    AgentBrain as = a;
    Real fraction = 0;
    if (held) {
        as.state = a.heldState;
        const BrainTime lasts = lastsOf(ctx, as);
        if (lasts != kNever && lasts > 0 && a.payload.remaining != kNever)
            fraction = Real(1) - static_cast<Real>(std::min(a.payload.remaining, lasts)) / static_cast<Real>(lasts);
    } else {
        fraction = fractionDone(ctx, a);
    }
    Vec2 from = origin, to = origin;
    legStart(a, from);
    if (!legEnd(a, to)) to = from;
    switch (table_.states[as.state].where) {
        case Where::Place: return origin;
        case Where::LegStart: return from;
        case Where::LegEnd: return to;
        case Where::AlongLeg: return from + (to - from) * fraction;
    }
    return origin;
}

void Machine::leaveState(AgentId who, ExitWhy why, BrainTime at) {
    AgentBrain& a = agents_[who];
    const StateFns& fns = table_.states[a.state].fns;
    if (!fns.exit) return;
    StepContext ctx = contextFor(who, at);
    fns.exit(ctx, a, why);
}

bool Machine::enterState(AgentId who, StateId target, BrainTime at, int depth) {
    const StateRow& row = table_.states[target];
    if (!row.fns.built) return false;
    AgentBrain& a = agents_[who];
    a.state = target;
    a.stateEntered = at;
    if (!row.holds) {
        a.heldState = kNoId;
        a.payload.word = 0;
    }
    StepContext ctx = contextFor(who, at);
    const BrainTime lasts = lastsOf(ctx, a);
    a.stateDue = lasts == kNever ? kNever : at + lasts;
    noteEntered(who, target, at);
    const EventId raised = row.fns.enter ? row.fns.enter(ctx, a) : kNoId;
    if (raised != kNoId) {
        answer(who, raised, 0, at, depth + 1);
        return true;
    }
    // A NEW INTENT THAT AN EARLIER STATE OF THIS TRIP DID NOT ACT ON (the plan no longer leads where the person wants to
    // be) is delivered again to the state just entered, whose row says what happens (the top of brain.h).
    const AgentBrain& now = agents_[who];
    if (now.state == target && now.travelling() && now.legEnd[now.legCount - 1] != now.intentTarget) {
        const Verb verb = table_.on[target][table_.intentEvent].verb;
        if (verb != Verb::Ignore && verb != Verb::Refuse) answer(who, table_.intentEvent, 0, at, depth + 1);
    }
    return true;
}

void Machine::beginLeg(AgentId who, BrainTime at, int depth) {
    AgentBrain& a = agents_[who];
    const WayId way = a.legWay(a.legNow);
    if (way >= table_.ways.size()) {
        fail(who, "is a way the table does not have", "leg");
        enterState(who, table_.noPlan, at, depth);
        return;
    }
    const WayRow& row = table_.ways[way];
    if (enterState(who, row.begins, at, depth)) return;
    // the way begins in a state that is not built: it cannot be travelled, so it is ruled out and the trip planned again
    fail(who, "is not built yet, so its way is ruled out", table_.states[row.begins].name.c_str());
    a.ruledOut = static_cast<uint16_t>(a.ruledOut | (1u << way));
    replan(who, false, false, at, depth + 1);
}

void Machine::arrive(AgentId who, BrainTime at, int depth) {
    AgentBrain& a = agents_[who];
    PlaceRef last;
    if (a.legCount > 0) last.id = a.legEnd[a.legCount - 1];
    a.legNow = a.legCount;
    Vec2 p;
    if (last.valid() && world_.positionOf(last, p)) {
        a.originX = toCentimetres(p.x);
        a.originZ = toCentimetres(p.y);
    }
    // the intent changed on the way (in a state that does not act on a new intent): go on from here to the new place
    if (last.valid() && last.id != a.intentTarget) {
        replan(who, false, false, at, depth + 1);
        return;
    }
    ++counts_.arrivals;
    {
        // the way the visit was come by: the leg that used a vehicle or a line, else the last (a car trip ends with a
        // walk from the space to the door)
        WayId came = a.legCount > 0 ? a.legWay(a.legCount - 1) : kNoId;
        for (int k = 0; k < a.legCount; ++k)
            if (a.legHandle(k) != kNoHandle) {
                came = a.legWay(k);
                break;
            }
        world_.arrived(who, PlaceRef{a.intentTarget}, came);
    }
    const StateId there = table_.intents[a.intentKind].arrive;
    if (enterState(who, there, at, depth)) return;
    fail(who, "is not built yet (an intent arrives in it)", table_.states[there].name.c_str());
    enterState(who, table_.noPlan, at, depth);
}

// Plan again from where the person stands. With `leave` the state they are in is left (its skill stopped); without,
// the caller has already left it.
void Machine::replan(AgentId who, bool ruleOutThisWay, bool leave, BrainTime at, int depth) {
    AgentBrain& a = agents_[who];
    if (depth > kMaxChain) {
        fail(who, "planned again too many times at one instant", table_.states[a.state].name.c_str());
        return;
    }
    if (ruleOutThisWay) a.ruledOut = static_cast<uint16_t>(a.ruledOut | (1u << a.legWay(a.legNow)));
    // where they stand is asked BEFORE the state is left: leaving a car changes what "their body" means
    const Vec2 from = whereIs(who, at);
    if (leave) leaveState(who, ExitWhy::Abandoned, at);
    // which of the household's cars they would take now (asked once the old plan's car has been let go)
    {
        CarRef has;
        has.id = a.car;
        a.car = world_.carOffered(who, has, from).id;
    }
    const PlanAsk ask = askFor(who, from, CarRef{a.car});
    a.originX = toCentimetres(from.x);
    a.originZ = toCentimetres(from.y);
    a.legCount = 0;
    a.legNow = 0;
    a.heldState = kNoId;
    // the space the dropped plan held for its car is let go before the new plan is priced, so it can be chosen again
    world_.dropHold(who);
    PlanLegs legs;
    PlanNote note;
    note.ok = planner_.plan(ask, legs, note);
    planner_.noted(ask, note);
    takeUpPlan(who, note.ok, legs, at, depth);
}

PlanAsk Machine::askFor(AgentId who, Vec2 from, CarRef car) const {
    const AgentBrain& a = agents_[who];
    PlanAsk ask;
    ask.agent = who;
    ask.from = from;
    ask.to.id = a.intentTarget;
    ask.traits = a.traits;
    ask.ruledOut = a.ruledOut;
    ask.car = car;
    return ask;
}

// A plan made (or not) becomes the person's: none, they have no way there; else its legs, the first begun.
void Machine::takeUpPlan(AgentId who, bool ok, const PlanLegs& legs, BrainTime at, int depth) {
    if (!ok || legs.count > kMaxLegs) {
        ++counts_.noPlans;
        enterState(who, table_.noPlan, at, depth);
        return;
    }
    ++counts_.plans;
    takePlan(who, legs);
    if (agents_[who].legCount == 0) arrive(who, at, depth);
    else beginLeg(who, at, depth);
}

// THE TICK'S PLANS AT ONCE (ADR-0560). DECIDE, in parallel (engine::sim_phase): each person's plan, from where they are
// and the car they would take, priced against the live world (read-only meanwhile). APPLY, by agent id: their state
// left and the plan taken up exactly as replan does one alone. (No space is held by a plan, so none is refused: a space
// is chosen and held near the end of the drive, fluid days step 4.)
void Machine::runPlanBatch() {
    if (batch_.empty()) return;
    std::vector<PlanTurn>& b = batch_;
    // (in agent order: the order apply goes in, and the one rule for who wins a space)
    std::sort(b.begin(), b.end(), [](const PlanTurn& x, const PlanTurn& y) { return x.who < y.who; });
    engine::sim_phase::decide(static_cast<int>(b.size()), [this, &b](int i) {
        PlanTurn& t = b[static_cast<std::size_t>(i)];
        const AgentBrain& a = agents_[t.who];
        t.from = whereIs(t.who, t.at);
        CarRef has;
        has.id = a.car;
        t.ask = askFor(t.who, t.from, world_.carOffered(t.who, has, t.from));
        if (t.afresh) t.ask.ruledOut = 0;
        t.note.ok = planner_.plan(t.ask, t.legs, t.note);
    });
    batching_ = false;
    for (PlanTurn& t : b) {
        inBatch_[t.who] = 0;
        AgentBrain& a = agents_[t.who];
        BrainCounts::PlanCost& k = counts_.planWhy[t.why];
        ++k.n;
        k.ms += t.note.ms;
        k.worstMs = std::max(k.worstMs, t.note.ms);
        if (t.afresh) a.ruledOut = 0;
        leaveState(t.who, ExitWhy::Abandoned, t.at);
        a.car = t.ask.car.id;
        a.originX = toCentimetres(t.from.x);
        a.originZ = toCentimetres(t.from.y);
        a.legCount = 0;
        a.legNow = 0;
        a.heldState = kNoId;
        world_.dropHold(t.who);
        planner_.noted(t.ask, t.note);
        takeUpPlan(t.who, t.note.ok, t.legs, t.at, 0);
    }
    b.clear();
}

void Machine::takePlan(AgentId who, const PlanLegs& legs) {
    engine::sim_phase::guard("Machine::takePlan");
    AgentBrain& a = agents_[who];
    for (int i = 0; i < kMaxLegs; ++i) {
        a.legEnd[i] = i < legs.count ? legs.end[i] : 0;
        a.legUse[i] = i < legs.count ? legs.use[i] : 0;
        a.legSeconds[i] = i < legs.count ? legs.seconds[i] : 0;
    }
    a.legCount = legs.count;
    a.legNow = 0;
    // (A LEG THAT USES A VEHICLE ENDS AT A SPACE the plan named as an estimate, nearest the door when it was made. It is
    // not held: it is chosen again, and held, as the car nears it (`choose_space`, fluid days step 4; until then
    // ADR-0441 held it from the plan on, which kept a space from everyone for a whole drive).)
}

// STAY IN THIS STATE AND THIS VEHICLE, AND GO SOMEWHERE ELSE IN IT (the verb `redirect`, ADR-0442). The plan is made
// again with the person at the wheel: its first leg must be the leg under way (the same way, the same vehicle) with a
// new end. Then the old plan's space is let go and the new one held, the state begins its time afresh, and its
// behaviour tells its skill where the leg now ends. When there is no such plan (no free space near the new place, no
// vehicle on this leg) nothing changes: the old trip carries on, and the new intent is taken up when it ends.
void Machine::redirect(AgentId who, BrainTime at, int depth) {
    AgentBrain& a = agents_[who];
    const StateRow& row = table_.states[a.state];
    if (!a.travelling() || !row.fns.retarget) {
        ++counts_.refused;
        return;
    }
    const uint32_t use = a.legUse[a.legNow];
    PlanLegs legs;
    bool planned = false;
    const Vec2 from = whereIs(who, at);
    if (a.legHandle(a.legNow) != kNoHandle) {
        PlanAsk ask;
        ask.agent = who;
        ask.from = from;
        ask.to.id = a.intentTarget;
        ask.traits = a.traits;
        ask.ruledOut = a.ruledOut;
        ask.car.id = a.legHandle(a.legNow);
        ask.atTheWheel = true;
        // (the same door as the drive under way: keep the space it drives to)
        const uint32_t door = a.legNow + 1 < a.legCount ? a.legEnd[a.legCount - 1] : a.intentTarget;
        if (door == a.intentTarget) ask.aimAt.id = a.legEnd[a.legNow];
        PlanNote note;
        note.ok = planner_.plan(ask, legs, note);
        planner_.noted(ask, note);
        planned = note.ok && legs.count > 0 && legs.count <= kMaxLegs && legs.use[0] == use;
    }
    if (!planned) {
        ++counts_.redirectsLeft;
        return;   // the old plan stands

    }
    ++counts_.plans;
    ++counts_.redirects;
    a.originX = toCentimetres(from.x);
    a.originZ = toCentimetres(from.y);
    takePlan(who, legs);
    // the state's planned time runs from here, to the new end
    a.stateEntered = at;
    StepContext ctx = contextFor(who, at);
    const BrainTime lasts = lastsOf(ctx, a);
    a.stateDue = lasts == kNever ? kNever : at + lasts;
    noteEntered(who, a.state, at);
    const EventId raised = row.fns.retarget(ctx, a);
    if (raised != kNoId) answer(who, raised, 0, at, depth + 1);
}

// Leave a state that holds and carry on with what was interrupted, from where it had got to.
void Machine::resume(AgentId who, BrainTime at, int depth) {
    AgentBrain& a = agents_[who];
    const StateId back = a.heldState;
    if (back == kNoId) {
        fail(who, "has nothing to carry on with", table_.states[a.state].name.c_str());
        return;
    }
    const BrainTime remaining = a.payload.remaining;
    leaveState(who, ExitWhy::Done, at);
    a.state = back;
    a.heldState = kNoId;
    a.payload.word = 0;
    StepContext ctx = contextFor(who, at);
    const BrainTime lasts = lastsOf(ctx, a);
    Real fraction = 0;
    if (lasts == kNever || remaining == kNever) {
        a.stateEntered = at;
        a.stateDue = kNever;
    } else {
        const BrainTime left = std::min(remaining, lasts);
        const BrainTime gone = lasts - left;
        a.stateEntered = at >= gone ? at - gone : 0;
        a.stateDue = at + left;
        fraction = lasts > 0 ? static_cast<Real>(gone) / static_cast<Real>(lasts) : Real(1);
    }
    noteEntered(who, back, at);
    const StateFns& fns = table_.states[back].fns;
    const EventId raised = ctx.skillsRun && fns.enterMidLeg ? fns.enterMidLeg(ctx, a, fraction) : kNoId;
    if (raised != kNoId) answer(who, raised, 0, at, depth + 1);
}

const char* planWhyName(int why) {
    static const char* const kNames[BrainCounts::kPlanWhyCount] = {"setting out", "a new intent on the way", "trying again",
                                                                   "after a leg failed", "redirected"};
    return why >= 0 && why < BrainCounts::kPlanWhyCount ? kNames[why] : "?";
}

void Machine::answer(AgentId who, EventId kind, uint32_t payload, BrainTime at, int depth) {
    AgentBrain& a = agents_[who];
    const StateRow& row = table_.states[a.state];
    if (depth > kMaxChain) {
        fail(who, "set off too many transitions at one instant", row.name.c_str());
        return;
    }
    if (kind >= table_.events.size()) {
        fail(who, "was sent an event the table does not have", row.name.c_str());
        return;
    }
    // SOMEONE WHOSE PLAN WAITS IN THIS TICK'S BATCH (ADR-0560): any later event of theirs this tick -- from the drain, or
    // a second entry of theirs served from the queue -- is answered right after the batch is taken up, in order, against
    // the state their plan leaves them in (as it would have been, the plan made on the spot)
    if (depth == 0 && batching_ && who < inBatch_.size() && inBatch_[who]) {
        ++counts_.planDeferredEvents;
        BrainEvent e;
        e.agent = who;
        e.kind = kind;
        e.payload = payload;
        afterBatch_.push_back(e);
        return;
    }
    // A NEAR LEG ENDED BY ITS SKILL, timed against its plan (step 7's measure), once per state entry
    if (kind == row.clock && row.ends == Ends::Skill && static_cast<Detail>(a.detail) != Detail::Far && a.stateDue != kNever &&
        a.stateDue > a.stateEntered && at >= a.stateEntered && timedEntered_[who] != a.stateEntered) {
        timedEntered_[who] = a.stateEntered;
        const double share = static_cast<double>(at - a.stateEntered) / static_cast<double>(a.stateDue - a.stateEntered);
        int bin = 0;
        while (bin < BrainCounts::kLegTimeBins - 1 && share >= kLegTimeEdges[bin]) ++bin;
        ++counts_.legTime[a.state][bin];
    }
    // THE PLANNING QUEUE (ADR-0529): an answer that plans, once the tick's budget is spent, waits its turn; so does
    // anything after it for the same person
    bool promised = false;
    if (depth == 0 && kind == table_.intentEvent && who < planPromised_.size() && planPromised_[who] &&
        !(who < plansWaiting_.size() && plansWaiting_[who] > 0)) {
        planPromised_[who] = 0;   // (a set-out's intent, answered in its turn: promisePlan)
        promised = true;
    } else if (depth == 0 && !servingPlan_ && plansLater(who, kind)) {
        PlanEntry e;
        e.who = who;
        e.kind = kind;
        e.payload = payload;
        e.since = world_.now();   // (its wait from now: a clock event's `at` is when it was due, maybe long before)
        enqueuePlan(e);
        return;
    }
    ++counts_.events;
    if (row.fns.onEvent) {
        StepContext ctx = contextFor(who, at);
        BrainEvent e;
        e.agent = who;
        e.kind = kind;
        e.payload = payload;
        row.fns.onEvent(ctx, a, e);
    }
    const Answer ans = table_.on[a.state][kind];
    // (where the plans come from, and how long each answer takes: ADR-0529's count)
    int why = -1;
    if (ans.verb == Verb::Replan) why = row.group == "at_place" ? BrainCounts::kSetOut : BrainCounts::kNewIntentOnTheWay;
    else if (ans.verb == Verb::ReplanAfresh) why = BrainCounts::kTryAgain;
    else if (ans.verb == Verb::ReplanWithout) why = BrainCounts::kAfterFailedLeg;
    else if (ans.verb == Verb::Redirect) why = BrainCounts::kRedirect;
    struct PlanTimer {
        BrainCounts& c;
        int why;
        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        ~PlanTimer() {
            if (why < 0) return;
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            BrainCounts::PlanCost& k = c.planWhy[why];
            ++k.n;
            k.ms += ms;
            k.worstMs = std::max(k.worstMs, ms);
        }
    } planTimer{counts_, depth == 0 ? why : -1};
    // (a plan answered at once is spent from the tick's budget at the data's estimate: ADR-0529)
    if (depth == 0 && why >= 0 && !servingPlan_ && !promised) planSpentMs_ += table_.planEstimateMs;
    switch (ans.verb) {
        case Verb::Refuse:
            ++counts_.refused;
            return;
        case Verb::Ignore:
            return;
        case Verb::Go: {
            const StateRow& target = table_.states[ans.state];
            if (!target.fns.built) {
                fail(who, "is not built yet", target.name.c_str());
                return;
            }
            if (target.holds && !row.holds) {
                // what is interrupted, and how much of its planned time was left
                const StateId interrupted = a.state;
                const BrainTime left = a.stateDue == kNever ? kNever : (a.stateDue > at ? a.stateDue - at : 0);
                leaveState(who, ExitWhy::Held, at);
                a.heldState = interrupted;
                a.payload.remaining = left;
            } else {
                // (from one holding state to another, what was interrupted stays as it was noted)
                leaveState(who, ExitWhy::Done, at);
            }
            enterState(who, ans.state, at, depth);
            return;
        }
        case Verb::NextLeg:
            if (!a.travelling()) {
                ++counts_.refused;
                return;
            }
            leaveState(who, ExitWhy::Done, at);
            a.legNow = static_cast<uint8_t>(a.legNow + 1);
            if (a.travelling()) beginLeg(who, at, depth);
            else arrive(who, at, depth);
            return;
        case Verb::Replan:
            if (batchable(who, depth)) {   // (with the tick's other plans, at once: ADR-0560)
                planTimer.why = -1;
                batchPlan(who, kind, payload, at, why, false);
                return;
            }
            replan(who, false, true, at, depth);
            return;
        case Verb::ReplanWithout:
            // with no leg under way there is no way to rule out: the event should not have come
            if (!a.travelling()) {
                ++counts_.refused;
                return;
            }
            replan(who, true, true, at, depth);
            return;
        case Verb::ReplanAfresh:
            if (batchable(who, depth)) {
                planTimer.why = -1;
                batchPlan(who, kind, payload, at, why, true);
                return;
            }
            a.ruledOut = 0;
            replan(who, false, true, at, depth);
            return;
        case Verb::Resume:
            resume(who, at, depth);
            return;
        case Verb::Redirect:
            redirect(who, at, depth);
            return;
        case Verb::ChooseSpace:
            chooseSpace(who, at, depth);
            return;
        case Verb::ChoosePlace:
            choosePlace(who, at);
            return;
    }
}

// The clock: while the person's state is one the clock ends (for a far person, one a skill would end too) and its
// time is up, raise the state's clock event AT that time.
void Machine::runClock(AgentId who, bool nearNow) {
    const BrainTime now = world_.now();
    for (int i = 0; i < kMaxChain; ++i) {
        AgentBrain& a = agents_[who];
        const StateRow& row = table_.states[a.state];
        const bool byClock = row.ends == Ends::Clock || (row.ends == Ends::Skill && !nearNow);
        if (!byClock || a.stateDue == kNever || a.stateDue > now) return;
        if (who < plansWaiting_.size() && plansWaiting_[who] > 0) return;   // (waiting their turn to plan: ADR-0529)
        const StateId stateBefore = a.state;
        const BrainTime dueBefore = a.stateDue, enteredBefore = a.stateEntered;
        answer(who, row.clock, 0, a.stateDue, 0);
        if (who < plansWaiting_.size() && plansWaiting_[who] > 0) return;   // (its clock event queued to plan)
        if (a.state == stateBefore && a.stateDue == dueBefore && a.stateEntered == enteredBefore) {
            // the table did nothing with the state's own clock event: stop the clock so it is not raised for ever
            fail(who, "did not answer its own clock event", table_.states[stateBefore].name.c_str());
            a.stateDue = kNever;
            return;
        }
    }
}

void Machine::step(AgentId who, Detail level) {
    AgentBrain& a = agents_[who];
    const BrainTime now = world_.now();
    const bool wasNear = static_cast<Detail>(a.detail) != Detail::Far;
    const bool nearNow = level != Detail::Far;   // Middle is not built: it runs as Near
    if (nearNow && !wasNear) {
        // RAISED: brought up to date by the clock as a far person, then the state is taken up part-way
        runClock(who, false);
        agents_[who].detail = static_cast<uint8_t>(level);
        AgentBrain& r = agents_[who];
        StepContext ctx = contextFor(who, now);
        const StateFns& fns = table_.states[r.state].fns;
        if (fns.enterMidLeg) {
            const EventId raised = fns.enterMidLeg(ctx, r, fractionDone(ctx, r));
            if (raised != kNoId) answer(who, raised, 0, now, 0);
        }
    } else if (!nearNow && wasNear) {
        // LOWERED: the skill stops; the state carries on by the clock, from its planned end (or from now, when the
        // skill was running late)
        leaveState(who, ExitWhy::Lowered, now);
        a.detail = static_cast<uint8_t>(level);
        if (table_.states[a.state].ends == Ends::Skill && a.stateDue != kNever && a.stateDue < now) a.stateDue = now;
    }
    agents_[who].detail = static_cast<uint8_t>(level);
    const StateFns& fns = table_.states[agents_[who].state].fns;
    if (nearNow && fns.step) {
        StepContext ctx = contextFor(who, now);
        fns.step(ctx, agents_[who]);
    }
    if (nearNow) checkIn(who, now);
    if (nearNow) checkNear(who, now);
    runClock(who, nearNow);
}

// A CHECK-IN (ADR-0690): a near person in a state that checks in (brain.lua `late`) and still in it at its planned time
// times the factor, plus the slack, is sent the table's late event; again every `again_seconds` while they stay in it.
// Their row answers (plan again from here, route the drive again, give up the bus). A far person is never late: the
// clock stands for their trip.
void Machine::checkIn(AgentId who, BrainTime now) {
    const AgentBrain& a = agents_[who];
    const StateRow& row = table_.states[a.state];
    if (row.lateFactor <= 0 || table_.lateEvent == kNoId || a.stateDue == kNever || a.stateDue < a.stateEntered) return;
    if (lateEntered_[who] != a.stateEntered || lateState_[who] != a.state) {
        lateEntered_[who] = a.stateEntered;
        lateState_[who] = a.state;
        const double planned = static_cast<double>(a.stateDue - a.stateEntered);
        lateNext_[who] = a.stateEntered + static_cast<BrainTime>(std::lround(planned * row.lateFactor)) + row.lateSlackMillis;
    }
    if (now < lateNext_[who]) return;
    lateNext_[who] = now + row.lateAgainMillis;
    ++counts_.lateIn[a.state];
    const WayId before = a.travelling() ? a.legWay(a.legNow) : kNoId;
    answer(who, table_.lateEvent, 0, now, 0);
    const AgentBrain& after = agents_[who];
    if (after.travelling() && after.legWay(after.legNow) != before) ++counts_.lateWayChanged;
}

// NEARING (fluid days step 4): a near person in a state with `near` comes within its metres of the leg's end (from
// where their body is: a driver's is the car's) and is sent the table's near event, once per leg end and state entry
// (again after a redirect, or when the leg's end is changed). Their row answers: a driver chooses the space now.
void Machine::checkNear(AgentId who, BrainTime now) {
    const AgentBrain& a = agents_[who];
    const StateRow& row = table_.states[a.state];
    if (row.nearMetres <= 0 || table_.nearEvent == kNoId || !a.travelling()) return;
    const uint32_t end = a.legEnd[a.legNow];
    if (nearEntered_[who] == a.stateEntered && nearEnd_[who] == end) return;
    Vec2 body, there;
    PlaceRef endPlace;
    endPlace.id = end;
    if (!world_.bodyPosition(who, body) || !world_.positionOf(endPlace, there)) return;
    if ((there - body).length() > row.nearMetres) return;
    nearEntered_[who] = a.stateEntered;
    nearEnd_[who] = end;
    ++counts_.nearIn[a.state];
    answer(who, table_.nearEvent, 0, now, 0);
}

void Machine::chooseSpace(AgentId who, BrainTime at, int depth) {
    AgentBrain& a = agents_[who];
    const StateRow& row = table_.states[a.state];
    if (!a.travelling() || a.legHandle(a.legNow) == kNoHandle || !row.fns.retarget) {
        ++counts_.refused;
        return;
    }
    PlaceRef door, space;
    door.id = a.legNow + 1 < a.legCount ? a.legEnd[a.legNow + 1] : a.intentTarget;
    CarRef car;
    car.id = a.legHandle(a.legNow);
    if (!world_.nextSpace(door, car, who, PlaceRef{}, space) || !space.valid()) {
        ++counts_.noSpaceNear;   // (drive on to the one named: parking takes another or says it cannot park)
        return;
    }
    world_.holdSpace(space, who);
    ++counts_.spacesChosenNear;
    if (space.id == a.legEnd[a.legNow]) return;
    ++counts_.spacesMovedNear;
    a.legEnd[a.legNow] = space.id;
    nearEnd_[who] = space.id;   // (the near event is not sent again for the space just chosen)
    StepContext ctx = contextFor(who, at);
    const EventId raised = row.fns.retarget(ctx, a);
    if (raised != kNoId) answer(who, raised, 0, at, depth + 1);
}

void Machine::choosePlace(AgentId who, BrainTime at) {
    (void)at;
    AgentBrain& a = agents_[who];
    if (!a.travelling() || a.legNow + 1 != a.legCount) return;   // (only on the leg that ends at the place)
    ++counts_.placesCheckedNear;
    PlaceRef to;
    if (!world_.placeAgain(who, to) || !to.valid() || to.id == a.intentTarget) return;
    ++counts_.placesChangedNear;
    setIntent(who, a.intentKind, to);
}

void Machine::promisePlan(AgentId who) {
    if (planPromised_.size() < agents_.size()) planPromised_.resize(agents_.size(), 0);
    planPromised_[who] = 1;
    // (the set-out and its plan spent now from this tick's budget, at the data's estimate: the plan itself is answered
    // next tick without asking the budget again. A served turn was spent as it was served.)
    if (!servingPlan_) planSpentMs_ += table_.planEstimateMs;
}

bool Machine::plansLater(AgentId who, EventId kind) const {
    if (who < plansWaiting_.size() && plansWaiting_[who] > 0) return true;   // (behind their own entry)
    if (who < planPromised_.size() && planPromised_[who] && kind == table_.intentEvent) return false;   // (its turn came)
    if (table_.planBudgetMs <= 0 || planSpentMs_ < table_.planBudgetMs) return false;
    const AgentBrain& a = agents_[who];
    if (table_.states[a.state].group != "at_place") return false;   // (on the way: answered at once, as a failed leg is)
    const Verb v = table_.on[a.state][kind].verb;
    return v == Verb::Replan || v == Verb::ReplanAfresh || v == Verb::Redirect;
}

bool Machine::planTurn(AgentId who) const {
    if (servingPlan_) return true;   // (the entry being served has its turn)
    if (who < plansWaiting_.size() && plansWaiting_[who] > 0) return false;
    return table_.planBudgetMs <= 0 || planSpentMs_ < table_.planBudgetMs;
}

void Machine::queueHostPlan(AgentId who) {
    PlanEntry e;
    e.who = who;
    e.host = true;
    e.since = world_.now();
    enqueuePlan(e);
}

void Machine::enqueuePlan(const PlanEntry& e, bool first) {
    engine::sim_phase::guard("Machine::enqueuePlan");
    if (plansWaiting_.size() < agents_.size()) plansWaiting_.resize(agents_.size(), 0);
    ++plansWaiting_[e.who];
    // (near by the host's ring, not by how they are stepped: at load everyone is stepped near until the attention has
    // gone round, and the whole island's morning was a near queue)
    const bool nearNow = world_.nearPlayer(e.who, static_cast<Detail>(agents_[e.who].detail) != Detail::Far);
    std::deque<PlanEntry>& q = nearNow ? nearPlans_ : farPlans_;
    if (first) q.push_front(e);   // (refused in apply: first again at its next turn, ADR-0560)
    else q.push_back(e);
    (first ? q.front() : q.back()).nearAsked = nearNow;
    ++counts_.planQueued;
    counts_.planQueueMost = std::max<uint64_t>(counts_.planQueueMost, planQueueLength());
}

BrainTime Machine::planQueueOldest() const {
    const BrainTime now = world_.now();
    BrainTime oldest = 0;
    if (!nearPlans_.empty()) oldest = std::max(oldest, now - nearPlans_.front().since);
    if (!farPlans_.empty()) oldest = std::max(oldest, now - farPlans_.front().since);
    return oldest;
}

// THE QUEUE'S TURN: near people first, then far in the order they asked, until the tick's budget is spent (at least
// one entry a tick)
void Machine::servePlans() {
    const BrainTime now = world_.now();
    int served = 0;
    while (!nearPlans_.empty() || !farPlans_.empty()) {
        if (served > 0 && table_.planBudgetMs > 0 && planSpentMs_ >= table_.planBudgetMs) break;
        std::deque<PlanEntry>& q = !nearPlans_.empty() ? nearPlans_ : farPlans_;
        const PlanEntry e = q.front();
        q.pop_front();
        --plansWaiting_[e.who];
        ++counts_.planServed;
        counts_.planWaitWorst = std::max(counts_.planWaitWorst, now - e.since);
        if (e.nearAsked) counts_.planWaitWorstNear = std::max(counts_.planWaitWorstNear, now - e.since);
        servingPlan_ = true;
        if (e.host) world_.hostPlan(e.who);
        else answer(e.who, e.kind, e.payload, now, 0);
        servingPlan_ = false;
        planSpentMs_ += table_.planEstimateMs;
        answered_.push_back(e.who);
        ++served;
    }
}

// Whether this answer's plan joins the tick's batch: an event answered at once (depth 0), while the events are being
// answered, for someone at a place (on the way, a plan is answered at once: their state needs it now)
bool Machine::batchable(AgentId who, int depth) const {
    // (RT_PLANS_ONE_BY_ONE=1: each plan made on the spot, as before -- the A/B switch that told the batch's own effect
    // on a run from that of anything else)
    static const bool oneByOne = std::getenv("RT_PLANS_ONE_BY_ONE") != nullptr;
    if (oneByOne) return false;
    return batching_ && depth == 0 && table_.states[agents_[who].state].group == "at_place";
}

void Machine::batchPlan(AgentId who, EventId kind, uint32_t payload, BrainTime at, int why, bool afresh) {
    if (inBatch_.size() < agents_.size()) inBatch_.resize(agents_.size(), 0);
    inBatch_[who] = 1;
    PlanTurn t;
    t.who = who;
    t.kind = kind;
    t.payload = payload;
    t.at = at;
    t.why = why < 0 ? BrainCounts::kSetOut : why;
    t.afresh = afresh;
    batch_.push_back(std::move(t));
}

const std::vector<AgentId>& Machine::answerEvents() {
    const BrainTime now = world_.now();
    answered_.clear();
    planSpentMs_ = 0;
    batching_ = true;
    servePlans();
    draining_.swap(incoming_);
    std::sort(draining_.begin(), draining_.end(), [](const BrainEvent& x, const BrainEvent& y) {
        return x.agent != y.agent ? x.agent < y.agent : x.order < y.order;
    });
    for (const BrainEvent& e : draining_) {
        if (e.agent >= agents_.size()) continue;
        answer(e.agent, e.kind, e.payload, now, 0);
        answered_.push_back(e.agent);
    }
    draining_.clear();
    runPlanBatch();
    batching_ = false;
    // (the events kept back for someone whose plan was in the batch, now answered, in the order they came)
    std::vector<BrainEvent> after;
    after.swap(afterBatch_);
    for (const BrainEvent& e : after) {
        answer(e.agent, e.kind, e.payload, now, 0);
        answered_.push_back(e.agent);
    }
    std::sort(answered_.begin(), answered_.end());   // (lowest first, each once: the queue's served among them)
    answered_.erase(std::unique(answered_.begin(), answered_.end()), answered_.end());
    return answered_;
}

void Machine::tick() {
    answerEvents();
    for (std::size_t i = 0; i < agents_.size(); ++i)
        step(static_cast<AgentId>(i), static_cast<Detail>(agents_[i].detail));
}

BrainTime Machine::nextAttention(AgentId who) const {
    const AgentBrain& a = agents_[who];
    const StateRow& row = table_.states[a.state];
    const bool nearNow = static_cast<Detail>(a.detail) != Detail::Far;
    const bool byClock = row.ends == Ends::Clock || (row.ends == Ends::Skill && !nearNow);
    return byClock ? a.stateDue : kNever;
}

std::string Machine::describe(AgentId who) const {
    const AgentBrain& a = agents_[who];
    const StateRow& row = table_.states[a.state];
    std::string s = "agent " + std::to_string(who) + ": wants " + table_.intents[a.intentKind].name + " place " +
                    std::to_string(a.intentTarget) + " since " + secondsText(a.intentBegan) + " | plan: ";
    if (a.legCount == 0) s += "none";
    for (int i = 0; i < a.legCount; ++i) {
        const WayId way = a.legWay(i);
        s += (i ? ", " : "") + (way < table_.ways.size() ? table_.ways[way].name : std::string("?")) + " to " +
             std::to_string(a.legEnd[i]);
        if (a.legHandle(i) != kNoHandle) s += " (vehicle " + std::to_string(a.legHandle(i)) + ")";
    }
    if (a.travelling()) s += " | leg " + std::to_string(a.legNow + 1) + " of " + std::to_string(a.legCount);
    else if (a.legCount > 0) s += " | plan done";
    s += " | " + row.name + " since " + secondsText(a.stateEntered);
    if (a.stateDue != kNever) s += ", due " + secondsText(a.stateDue);
    const bool nearNow = static_cast<Detail>(a.detail) != Detail::Far;
    if (row.ends == Ends::Skill && nearNow)
        s += ", waiting for " + table_.events[row.clock] + " from the " + row.skill + " skill";
    else if (row.ends != Ends::Never)
        s += ", waiting for the clock (" + table_.events[row.clock] + ")";
    else
        s += ", waiting for an event";
    if (row.holds && a.heldState != kNoId) {
        s += ", holding " + table_.states[a.heldState].name;
        if (a.payload.remaining != kNever) s += " with " + secondsText(a.payload.remaining) + " left";
    }
    s += nearNow ? " | near" : " | far";
    return s;
}

uint64_t Machine::stateHash() const {
    return agents_.empty() ? engine::bundle::kFnvOffset
                           : engine::bundle::fnv1a(agents_.data(), agents_.size() * sizeof(AgentBrain));
}

}  // namespace brain
}  // namespace citysim
