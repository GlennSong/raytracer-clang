#include "apps/driving/driving.h"

#include "apps/driving/act.h"
#include "apps/driving/measure.h"
#include "sim_phase.h"   // the drivers decide on the job pool (ADR-0566)
#include "engine/bundle/bundle.h"   // Fnv: the repo's 64-bit hash folded field by field

#include <algorithm>
#include <array>
#include <chrono>
#include <set>
#include <string>
#include <tuple>

namespace driving {

bool eventBefore(const Event& a, const Event& b) {
    return std::make_tuple(a.car.index, static_cast<uint8_t>(a.kind), a.trip.index, a.trip.generation, a.tick, a.person) <
           std::make_tuple(b.car.index, static_cast<uint8_t>(b.kind), b.trip.index, b.trip.generation, b.tick, b.person);
}

Driving::Driving(const engine::RoadModel* model) : model_(model), roads_(model ? &model->laneLevel : nullptr) {
    if (model_) routeBounds_ = studyRoads(*model_);
}

namespace {
// Milliseconds since `t`, and `t` moved on to now: the tick's parts timed one after another (tickParts).
double lap(std::chrono::steady_clock::time_point& t) {
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(now - t).count();
    t = now;
    return ms;
}
}  // namespace

void Driving::tick(Real dt) {
    std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now();
    if (listsStale_ && roads_) rebuildPathLists(*roads_, vehicleClasses_, cars_, pathLists_);   // (a lane change began)
    listsStale_ = false;
    horns_.clear();
    tickParts_.lists += lap(t);
    if (hasRules_ && roads_ && dt > 0) {
        step_ = dt;
        // (lights that answer the traffic move on first, so every reader this tick reads one state: ADR-0729)
        if (lightsRun_ && !rightOfWay_.live.empty()) {
            callSignals();
            stepSignals(rightOfWay_, lightTiming_, signalCalls_, clockSeconds_);
        }
        plan();   // (times its own parts)
        t = std::chrono::steady_clock::now();
        if (listsStale_ && roads_) rebuildPathLists(*roads_, vehicleClasses_, cars_, pathLists_);   // (a lane change began)
        listsStale_ = false;
        tickParts_.lists += lap(t);
        settleClaims();
        tickParts_.settle += lap(t);
        move(dt);
        tickParts_.move += lap(t);
        if (crashesOn_) crash();
        const uint64_t look = std::max<uint64_t>(1, static_cast<uint64_t>(std::llround(1.0 / static_cast<double>(dt))));
        if (tickCount_ % look == 0) {
            breakRings();
            seeTraffic();
            weighWays();
        }
        tickParts_.crash += lap(t);
    }
    ++tickParts_.ticks;
    ++tickCount_;
    clockSeconds_ += dt;
    if (measurements_) measurements_->observe(*this);   // it only watches
}

// ---- WHAT CALLS THE LIGHTS (ADR-0729) -----------------------------------------------------------------------------------
// Every driven car's next line ahead, within the detection distance at an actuated junction, calls the phases its
// movement is green in; one whose movement is green now holds that green (a loop in the road at the line and one
// upstream, as the lab has every car's place: no detector is modelled). Every walker the host handed in calls the
// phases its crosswalk walks in.
void Driving::callSignals() {
    signalCalls_.reset(rightOfWay_.junctions.size());
    findTripsOfRecords();   // (each car's trip, as plan() finds them: the cars may have changed since the last tick)
    const Real detect = lightTiming_.detectDistance;
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        const Car& c = cars_[i];
        const Trip* t = trips_.get(tripOfRecord_[i]);
        if (!c.driven || !t) continue;
        const JunctionPlans& plans = t->junctions;
        for (std::size_t k = 0; k < plans.count; ++k) {
            const JunctionPlan& p = plans.plans[k];
            if (!(p.startOdometer > c.odometer - 0.5) || !p.connector.valid() || !p.junction.valid()) continue;
            if (p.startOdometer - c.odometer > detect) break;
            const uint32_t j = p.junction.index;
            if (j >= rightOfWay_.junctions.size() || !rightOfWay_.junctions[j].actuated) break;
            if (p.connector.index >= rightOfWay_.paths.size()) break;
            const uint32_t green = greenPhases(rightOfWay_, j, rightOfWay_.paths[p.connector.index].indexInJunction);
            signalCalls_.phases[j] |= green;
            const SignalNow s = signalAt(rightOfWay_, p.junction, clockSeconds_);
            if (s.stage == Stage::Green && (green >> s.phase & 1u)) signalCalls_.holding[j] = 1;
            break;   // (its next line only)
        }
    }
    for (const uint32_t cw : walkCalls_) {
        if (cw >= rightOfWay_.walkOfCrosswalk.size()) continue;
        const uint32_t w = rightOfWay_.walkOfCrosswalk[cw];
        if (w >= rightOfWay_.walks.size()) continue;
        const uint32_t j = rightOfWay_.walks[w].junction;
        if (j >= rightOfWay_.junctions.size() || !rightOfWay_.junctions[j].actuated) continue;
        const uint32_t bits = walkPhasesOf(rightOfWay_, w);
        signalCalls_.phases[j] |= bits;
        signalCalls_.walkers[j] |= bits;
    }
}

// ---- CONTACT AND CRASHES (sitting 7) -----------------------------------------------------------------------------------

void Driving::crash() {
    // 1. Wrecks whose time is up are cleared: off the road, and the host told.
    for (std::map<CarId, Wreck>::iterator w = wrecks_.begin(); w != wrecks_.end();) {
        if (tickCount_ < w->second.clearAtTick) {
            ++w;
            continue;
        }
        const CarId id = w->first;
        const PersonId person = w->second.person;
        w = wrecks_.erase(w);
        if (car(id) && tripOfCar_.count(id) == 0) removeCar(id);
        queueEvent(EventKind::WreckCleared, id, TripId{}, person);
        ++crashCounts_.cleared;
    }
    // 2. Every body against every other (contact.h), at the class's size.
    crashBodies_.clear();
    crashBodyRecord_.clear();
    for (std::size_t r = 0; r < cars_.size(); ++r) {
        const Car& c = cars_[r];
        if (!c.path.valid() || c.path.index >= roads_->paths.size() || c.vehicleClass >= vehicleClasses_.size()) continue;
        const VehicleClass& cls = vehicleClasses_.at(c.vehicleClass);
        crashBodies_.push_back(planBody(c.id, carPose(*roads_, vehicleClasses_, ruleSet_, c), cls.length, cls.width));
        crashBodyRecord_.push_back(r);
    }
    findContacts(crashBodies_, crashSweep_, crashContacts_);
    // 3. A new contact is counted and rolled for: a crash leaves its driven cars as wrecks.
    std::set<std::pair<uint32_t, uint32_t>> now;
    std::vector<CarId> crashed;
    for (const BodyContact& k : crashContacts_) {
        const Car& a = cars_[crashBodyRecord_[k.a]];
        const Car& b = cars_[crashBodyRecord_[k.b]];
        const std::pair<uint32_t, uint32_t> key(a.id.index, b.id.index);
        now.insert(key);
        if (touching_.count(key) != 0) continue;   // (the same contact, going on)
        if (!a.driven && !b.driven) continue;      // (two cars nobody drives: placed so by the host)
        ++crashCounts_.contacts;
        engine::bundle::Fnv h;
        h.pod(key.first);
        h.pod(key.second);
        h.pod(tickCount_);
        const double roll = static_cast<double>(h.h >> 11) * (1.0 / 9007199254740992.0);   // [0, 1)
        if (!(roll < static_cast<double>(crashChance_))) continue;
        ++crashCounts_.crashes;
        if (a.driven) crashed.push_back(a.id);
        if (b.driven) crashed.push_back(b.id);
    }
    touching_.swap(now);
    for (const CarId id : crashed)
        if (Car* c = findPlaced(id); c && c->driven) wreck(*c);
}

// ---- RINGS OF WAITS (dynamic driving step 2, ADR-0705) ----------------------------------------------------------------

void Driving::breakRings() {
    const std::vector<WaitingCar> waiting = waitingCars(cars_);
    const std::vector<WaitLoop> loops = findLoops(waiting);
    // (a car waved through keeps its nod until it moves off -- then it is going, and needs none -- or is gone)
    for (std::set<CarId>::iterator w = waved_.begin(); w != waved_.end();) {
        const Car* c = car(*w);
        w = c && c->driven && c->speed < kStandingBelow ? std::next(w) : waved_.erase(w);
    }
    // a stuck driver takes another way if it has one, avoiding the turn it waits at (once that turn)
    const auto goAround = [&](CarId id) {
        Car* c = findPlaced(id);
        const std::map<CarId, TripId>::const_iterator ti = tripOfCar_.find(id);
        Trip* t = c && ti != tripOfCar_.end() ? trips_.get(ti->second) : nullptr;
        if (!t) return false;
        const engine::PathId turn = nextTurn(*c, *t);
        if (!turn.valid() || !takeWayAvoiding(*c, *t, turn)) return false;
        ++ringCounts_.wentAround;
        return true;
    };
    // THE CARS QUEUED INTO A RING OF SPACE (a jam: room beyond, the car ahead, a body in the way -- not a ring of
    // give-ways, which a nod clears at once): each waiting car has at most one arrow; follow it until a ring car
    bool anyJam = false;
    for (const WaitLoop& l : loops) anyJam = anyJam || classifyLoop(l.arrows) == LoopClass::Gridlock;
    if (anyJam) {
        std::map<CarId, CarId> waitsOn;
        for (const WaitingCar& w : waiting)
            if (w.why.sort == ReasonSort::Arrow) waitsOn[w.car] = w.why.toCar;
        std::set<CarId> inRing;
        for (const WaitLoop& l : loops)
            if (classifyLoop(l.arrows) == LoopClass::Gridlock) inRing.insert(l.cars.begin(), l.cars.end());
        for (const WaitingCar& w : waiting) {
            if (inRing.count(w.car)) continue;
            CarId at = w.car;
            for (std::size_t hop = 0; hop < waiting.size(); ++hop) {
                const std::map<CarId, CarId>::const_iterator n = waitsOn.find(at);
                if (n == waitsOn.end()) break;
                at = n->second;
                if (inRing.count(at)) { goAround(w.car); break; }
            }
        }
    }
    std::map<std::vector<uint32_t>, uint64_t> standing;
    const uint64_t breakAfter = static_cast<uint64_t>(std::ceil(kRingBreakSeconds / step_));
    for (const WaitLoop& l : loops) {
        std::vector<uint32_t> key;
        for (const CarId id : l.cars) key.push_back(id.index);
        std::sort(key.begin(), key.end());
        const std::map<std::vector<uint32_t>, uint64_t>::const_iterator was = ringsSeen_.find(key);
        const uint64_t since = was != ringsSeen_.end() ? was->second : tickCount_;
        if (was == ringsSeen_.end()) ++ringCounts_.seen;
        if (tickCount_ - since < breakAfter) {
            standing[key] = since;
            continue;
        }
        // A RING OF GIVE-WAYS (ADR-0712): each car right by its own pair, the ring wrong -- the junction 38 standoff in
        // ci_town, cars 222, 316 and bus 694 for 200 s. One is waved through, as drivers nod one another on: of those
        // waiting by right of way (not for a body in their way: a nod does not move it), the one that reached its line
        // first; a tie, the lowest id.
        if (classifyLoop(l.arrows) == LoopClass::Deadlock) {
            CarId pick;
            uint64_t pickArrival = ~uint64_t(0);
            for (std::size_t k = 0; k < l.cars.size() && k < l.arrows.size(); ++k) {
                if (l.arrows[k] != ArrowKind::GivingWay) continue;
                const Car* c = car(l.cars[k]);
                const std::map<CarId, TripId>::const_iterator ti = tripOfCar_.find(l.cars[k]);
                const Trip* t = c && ti != tripOfCar_.end() ? trips_.get(ti->second) : nullptr;
                if (!t) continue;
                bool byBody = false;
                uint64_t arrival = ~uint64_t(0);
                for (std::size_t j = 0; j < t->junctions.count && j < kMaxJunctionPlans; ++j) {
                    const JunctionPlan& p = t->junctions.plans[j];
                    if (!p.connector.valid()) continue;
                    byBody = p.judged.by == Question::OnIt || p.judged.by == Question::CannotStop;
                    if (p.arrivalFixed) arrival = p.arrivalTick;
                    break;   // (the nearest junction: where it waits)
                }
                if (byBody) continue;
                if (!pick.valid() || arrival < pickArrival || (arrival == pickArrival && l.cars[k] < pick)) {
                    pick = l.cars[k];
                    pickArrival = arrival;
                }
            }
            if (pick.valid()) {
                waved_.insert(pick);
                if (Car* c = findPlaced(pick)) c->held.decided = false;   // (it decides afresh, with the nod)
                ++ringCounts_.waved;
                ++ringCounts_.broken;
                continue;
            }
        }
        // Of its cars waiting for room beyond a junction (the arrow out of cars[k] is arrows[k]), the one whose claim at
        // its line is oldest: it came first, so it goes first.
        JunctionPlan* first = nullptr;
        for (std::size_t k = 0; k < l.cars.size() && k < l.arrows.size(); ++k) {
            if (l.arrows[k] != ArrowKind::NoRoomBeyond) continue;
            const Car* c = car(l.cars[k]);
            const std::map<CarId, TripId>::const_iterator ti = tripOfCar_.find(l.cars[k]);
            Trip* t = c && ti != tripOfCar_.end() ? trips_.get(ti->second) : nullptr;
            if (!t) continue;
            for (std::size_t j = 0; j < t->junctions.count && j < kMaxJunctionPlans; ++j) {
                JunctionPlan& p = t->junctions.plans[j];
                if (!p.connector.valid() || p.startOdometer - c->odometer < -roomNumbers_.atLineWithin) continue;
                if (p.room.state == RoomState::Refused && p.room.asked &&
                    (!first || p.room.askedTick < first->room.askedTick))
                    first = &p;
                break;
            }
        }
        // EVERY DRIVER IN IT LOOKS FOR ANOTHER WAY (ADR-0712; Glenn, 2026-12-14, at a deadlock in ci_town: "there are
        // perpendicular lanes that a car could turn on to ... our driving simulation is TOO RIGID"): a car stuck in a
        // ring is stuck for good on the turn it waits at, a fact, so it takes any other way it has from where it stands
        // (the side street, another lane), at once. So does every car whose waits lead into the ring (stuck behind it).
        bool wentAround = false;
        for (const CarId id : l.cars) wentAround = goAround(id) || wentAround;
        if (first) {
            first->room.forced = true;
            ++ringCounts_.broken;   // (the ring is forgotten: if it forms again, it is timed again)
        } else if (wentAround) {
            ++ringCounts_.broken;
        } else {
            ++ringCounts_.unbroken;
            standing[key] = since;
        }
    }
    ringsSeen_.swap(standing);
}

// THE LIVE TRAFFIC PICTURE (ADR-0712; Glenn, 2026-12-14: "The drivers need to be agile and come up with alternate routes
// ... they should just start taking alternate routes instead of being stuck"): what a phone's map shows -- each section's
// time to get through it NOW, as measured by the cars that did: when a car leaves a section, the seconds it spent on it
// (waiting at its light included) join the section's running mean. A red light costs what it really costs, a wait of a
// cycle at most; only a road cars truly take long to get through looks slow. A car on a section longer than that mean
// counts too (a jam nobody has come out of yet is not free). Sections no car left in kLiveForgetSeconds are free flow
// again (0: the router's own time), and so is any section measured no slower than free flow.
void Driving::seeTraffic() {
    constexpr uint32_t kOffSection = 0xFFFFFFFFu;   // (on a connector, or a lane in no section)
    if (!roads_ || !model_) return;
    const std::size_t n = roads_->sections.size();
    if (sectionClock_.size() != n) sectionClock_.assign(n, SectionClock());
    const Real now = clockSeconds_;
    std::vector<Real> longestOn(n, 0);
    std::set<uint32_t> seen;
    for (const Car& c : cars_) {
        if (!c.driven || c.path.index >= roads_->paths.size()) continue;
        seen.insert(c.id.index);
        const engine::Path& p = roads_->paths[c.path.index];
        const uint32_t sec = p.kind == engine::PathKind::Lane && p.section.valid() && p.section.index < n
                                 ? p.section.index : kOffSection;
        OnSection& on = carOnSection_[c.id.index];
        if (on.section != sec) {
            if (on.section < n && on.wholeOfIt) {
                SectionClock& sc = sectionClock_[on.section];
                const Real took = now - on.entered;
                sc.mean = now - sc.lastExit < kLiveForgetSeconds ? sc.mean + kLiveMeanWeight * (took - sc.mean) : took;
                sc.lastExit = now;
            }
            // (timed only if it drove on: a car first seen part way along -- the level just loaded, or it pulled out of a
            // space -- is not; one looked at once a second is timed to within a second)
            on.wholeOfIt = on.seenBefore;
            on.section = sec;
            on.entered = now;
        }
        on.seenBefore = true;
        if (sec < n) longestOn[sec] = std::max(longestOn[sec], now - on.entered);
    }
    for (std::map<uint32_t, OnSection>::iterator it = carOnSection_.begin(); it != carOnSection_.end();)
        it = seen.count(it->first) ? std::next(it) : carOnSection_.erase(it);   // (parked, or gone: not timed)
    liveSeconds_.assign(n, 0);
    const RouteClass anyCar = routeClass(0);
    for (std::size_t s = 0; s < n; ++s) {
        const SectionClock& sc = sectionClock_[s];
        const Real measured = std::max(now - sc.lastExit < kLiveForgetSeconds ? sc.mean : Real(0), longestOn[s]);
        if (!(measured > 0)) continue;
        const engine::LaneSection& sec = roads_->sections[s];
        if (sec.lanes.count == 0 || sec.lanes.first >= roads_->sectionLanes.size()) continue;
        const engine::PathId lane = roads_->sectionLanes[sec.lanes.first];
        if (lane.index >= roads_->paths.size()) continue;
        const Real speed = freeFlowSpeed(*model_, anyCar, lane);
        const Real free = speed > 0 ? roads_->paths[lane.index].length / speed : Real(0);
        if (measured > free * kLiveSlowerThanFree) liveSeconds_[s] = measured;
    }
}

std::vector<engine::Vec2> Driving::routeLine(const Car& c, const Route& r, uint32_t fromLeg) const {
    std::vector<engine::Vec2> line;
    if (!roads_ || c.path.index >= roads_->paths.size()) return line;
    line.push_back(roads_->pointAt(c.path, c.along));
    const auto along = [&](engine::PathId path, Real from, Real to) {
        if (path.index >= roads_->paths.size()) return;
        if (path == c.path) from = std::max(from, c.along);
        for (Real s = from; s < to; s += 4) line.push_back(roads_->pointAt(path, s));
        if (to > from) line.push_back(roads_->pointAt(path, to));
    };
    for (std::size_t k = fromLeg; k < r.legs.size(); ++k) {
        const RouteLeg& leg = r.legs[k];
        if (leg.lane.index >= roads_->paths.size()) continue;
        const Real length = roads_->paths[leg.lane.index].length;
        along(leg.lane, leg.enterFraction * length, leg.leaveFraction * length);
        if (k < r.turns.size()) {
            const engine::PathId turn = r.turns[k].connector;
            if (turn.index < roads_->paths.size()) along(turn, 0, roads_->paths[turn.index].length);
        }
    }
    return line;
}

std::string Driving::slowestSections(std::size_t count) const {
    std::vector<std::pair<Real, std::size_t>> order;
    for (std::size_t s = 0; s < liveSeconds_.size(); ++s)
        if (liveSeconds_[s] > 0) order.push_back({liveSeconds_[s], s});
    std::sort(order.rbegin(), order.rend());
    std::string out;
    for (std::size_t k = 0; k < order.size() && k < count; ++k) {
        const std::size_t s = order[k].second;
        uint32_t longest = 0, on = 0;
        Real since = clockSeconds_;
        for (const std::pair<const uint32_t, OnSection>& e : carOnSection_)
            if (e.second.section == s) {
                ++on;
                if (e.second.entered < since) {
                    since = e.second.entered;
                    longest = e.first;
                }
            }
        char b[200];
        std::snprintf(b, sizeof b, "%ssection %zu %.0f s (mean of those through %.0f s), %u cars on it, car %u there %.0f s",
                      out.empty() ? "" : "; ", s, static_cast<double>(order[k].first),
                      static_cast<double>(s < sectionClock_.size() ? sectionClock_[s].mean : 0), on, longest,
                      static_cast<double>(clockSeconds_ - since));
        out += b;
    }
    return out;
}

Real Driving::trafficSlowdown() const {
    if (recentTrips_.size() < kLeastRecentTrips) return 1;
    double took = 0, free = 0;
    for (const std::pair<double, double>& r : recentTrips_) {
        took += r.first;
        free += r.second;
    }
    return free > 0 ? static_cast<Real>(std::max(1.0, took / free)) : Real(1);
}

Real Driving::secondsLeft(const Car& c, const Trip& t) const {
    if (!roads_) return 0;
    Real total = 0;
    for (std::size_t k = t.legReached; k < t.route.legs.size(); ++k) {
        const RouteLeg& leg = t.route.legs[k];
        Real secs = leg.seconds;
        if (leg.section.valid() && leg.section.index < liveSeconds_.size() && liveSeconds_[leg.section.index] > 0 &&
            leg.lane.index < roads_->paths.size() && roads_->paths[leg.lane.index].length > 0)
            secs = liveSeconds_[leg.section.index] * leg.metres / roads_->paths[leg.lane.index].length;
        // (the first leg: only what is left of it)
        if (k == t.legReached && leg.lane == c.path && leg.metres > 0) {
            const Real left = std::max(Real(0), roads_->paths[c.path.index].length * leg.leaveFraction - c.along);
            secs *= std::min(Real(1), left / leg.metres);
        }
        total += secs;
    }
    for (std::size_t k = t.legReached; k < t.route.turns.size(); ++k) total += t.route.turns[k].seconds;
    return total;
}

// A DRIVER COME TO REST WEIGHS ITS WAY (ADR-0712): once each time it stops, as a driver in a jam does, it prices the rest
// of its route by the live traffic and the best way from where it stands, and takes the other if it is clearly quicker
// (kWayClearlyQuicker of the time and kWaySecondsSaved seconds at least). On a lane only: in a junction it drives on.
void Driving::weighWays() {
    if (!roads_ || liveSeconds_.empty()) return;
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        Car& c = cars_[i];
        if (!c.driven) continue;
        const std::map<CarId, TripId>::const_iterator ti = tripOfCar_.find(c.id);
        Trip* t = ti != tripOfCar_.end() ? trips_.get(ti->second) : nullptr;
        if (!t || !t->route.found) continue;
        if (c.speed >= kStandingBelow) {
            t->lookedThisStop = false;
            t->restSince = -1;
            t->gaveUp.clear();
            continue;
        }
        if (t->restSince < 0) t->restSince = clockSeconds_;
        if (c.path.index >= roads_->paths.size() ||
            roads_->paths[c.path.index].kind != engine::PathKind::Lane || t->waitToChange || t->driveOnTo.valid())
            continue;
        // (held by another car -- a line ahead of it, a car it gives way to, no room beyond: traffic. The head of a line at
        // a red light, a stop sign or its own destination is held by the road, which lets it go: it does not weigh)
        const WaitReason why = waitReasonOf(c);
        if (why.sort != ReasonSort::Arrow) continue;
        // AT THE HEAD OF ITS LINE, WAITING ON ITS OWN TURN (giving way, for a body, for room beyond): the turn costs at
        // least as long again as it has waited at it so far -- what a driver sitting at a blocked turn concludes -- and the
        // way it weighs against avoids that turn. Behind a car, every way from its lane goes through the line: the wait
        // is no turn's, and it weighs the roads only.
        const bool atItsTurn = why.arrow != ArrowKind::Behind;
        const Real waited = atItsTurn ? clockSeconds_ - t->restSince : Real(0);
        const Real now = secondsLeft(c, *t) + waited;
        // (once a stop, and again each time its way has grown dearer by kWayClearlyQuicker since it last looked: the
        // live picture changed, or its wait at the turn grew)
        if (t->lookedThisStop && !(now > t->weighedCost * (1 + kWayClearlyQuicker))) continue;
        t->lookedThisStop = true;
        t->weighedCost = now;
        ++wayChoiceCounts_.looked;
        // (from its own lane: at rest in a line it turns off ahead, it does not move across from rest beside a queue)
        RouteClass cls = routeClass(c.vehicleClass, t->exactLane);
        cls.keepLaneAtStart = true;
        const engine::PathId turn = nextTurn(c, *t);
        // (nor any turn it gave up on earlier in this stop: back to the blocked turn it left is no new way)
        std::vector<engine::PathId> avoid = t->gaveUp;
        if (atItsTurn && turn.valid()) avoid.push_back(turn);
        for (const engine::PathId shut : avoid) {
            const std::vector<engine::PathId>::iterator at = std::lower_bound(cls.closed.begin(), cls.closed.end(), shut);
            if (at == cls.closed.end() || *at != shut) cls.closed.insert(at, shut);
        }
        Route best = routeFromWhereItIs(c, cls, t->destination, &liveSeconds_);
        if (!best.found || !(best.cost < now * (1 - kWayClearlyQuicker)) || !(now - best.cost >= kWaySecondsSaved)) continue;
        best.vehicle = routeClass(c.vehicleClass, t->exactLane);
        std::vector<engine::Vec2> oldLine = routeLine(c, t->route, t->legReached);
        if (atItsTurn && turn.valid()) {
            const std::vector<engine::PathId>::iterator at = std::lower_bound(t->gaveUp.begin(), t->gaveUp.end(), turn);
            if (at == t->gaveUp.end() || *at != turn) t->gaveUp.insert(at, turn);
        }
        t->route = std::move(best);
        t->legReached = 0;
        c.held.decided = false;
        dropPlansForNewRoute(*t);
        ++wayChoiceCounts_.switched;
        wayChoiceCounts_.recent.push_back({c.id, clockSeconds_, now - t->route.cost, std::move(oldLine), routeLine(c, t->route, 0)});
        if (wayChoiceCounts_.recent.size() > 8) wayChoiceCounts_.recent.erase(wayChoiceCounts_.recent.begin());
    }
}

bool Driving::strike(CarId id, Real closing) {
    Car* c = findPlaced(id);
    if (!c || !c->driven || struckAt_ < 0 || closing < struckAt_) return false;
    ++crashCounts_.struck;
    wreck(*c);
    return true;
}

void Driving::wreck(Car& c) {
    const std::map<CarId, TripId>::iterator ti = tripOfCar_.find(c.id);
    PersonId person = 0;
    if (ti != tripOfCar_.end()) {
        if (const Trip* t = trips_.get(ti->second)) person = t->person;
        queueEvent(EventKind::Crashed, c.id, ti->second, person);
        trips_.erase(ti->second);
        tripOfCar_.erase(ti);
    }
    leaveParked(c);   // (where it stands, at rest: a crash stops it)
    laneMoves_.erase(c.id);
    indicating_.erase(c.id);
    lettingIn_.erase(c.id);
    droppingBack_.erase(c.id);
    Wreck w;
    w.clearAtTick = tickCount_ + (step_ > 0 ? static_cast<uint64_t>(std::ceil(wreckSeconds_ / step_)) : 0);
    w.person = person;
    wrecks_[c.id] = w;
    ++crashCounts_.wrecks;
}

void Driving::attachMeasurements(Measurements* m) {
    measurements_ = m;
    if (m && !m->begun()) m->begin(*this);
}

// SETTLE CLAIMS (design 7.1 step 2): the room beyond each junction asked for in this tick's plan step, granted one car at
// a time in one fixed order (room.h). Every driven car is a seat, in car-id order: its grants are kept or let go, and its
// position counts against the room others ask for.
void Driving::settleClaims() {
    if (!roomOn_ || !roads_) return;
    findTripsOfRecords();
    roomSeats_.clear();
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        const Car& c = cars_[i];
        Trip* t = trips_.get(tripOfRecord_[i]);
        if (!c.driven || !t || c.vehicleClass >= vehicleClasses_.size()) continue;
        RoomSeat s;
        s.car = &c;
        s.plans = &t->junctions;
        s.way = &t->way;
        s.holds = &t->holds;
        s.cls = &vehicleClasses_.at(c.vehicleClass);
        roomSeats_.push_back(s);
    }
    RoomWorld world{*roads_,  rightOfWay_,    ruleSet_, roadRules_,  vehicleClasses_, cars_,
                    pathLists_, roomRoads_, roomNumbers_, resolver_, lightsRun_,     junctionNumbers_.comfortableSideAccel,
                    tickCount_, clockSeconds_};
    // A claim through close junctions sees whether its onward turns are clear by this tick's board (issue #284).
    world.board = &board_;
    world.gapNeeded = junctionNumbers_.gapComfortable;
    world.reaction = settings_.decideIntervalAt(step_);
    world.routeClasses = &routeClasses_;
    room_.settle(world, roomSeats_);
}

void Driving::closeTurnsForRoom() {
    if (!roads_ || !hasRules_) return;
    for (std::size_t i = 0; i < routeClasses_.size() && i < vehicleClasses_.size(); ++i) {
        routeClasses_[i].closed =
            roomOn_ ? turnsClosedForRoom(*roads_, rightOfWay_, ruleSet_, roadRules_, roomRoads_, roomNumbers_, lightsRun_,
                                         junctionNumbers_.comfortableSideAccel, vehicleClasses_.at(i))
                    : std::vector<engine::PathId>();
        // ... and the ways on from an open turn that never (or too seldom) let it through (issue #284).
        routeClasses_[i].closedChains =
            roomOn_ ? chainsClosedForRoom(*roads_, rightOfWay_, ruleSet_, roadRules_, roomRoads_, roomNumbers_, lightsRun_,
                                          junctionNumbers_.comfortableSideAccel, vehicleClasses_.at(i),
                                          routeClasses_[i].closed)
                    : ClosedChains();
    }
    refreshClassParts();   // (the moves the classes may make have changed)
}

RouteClass Driving::routeClass(uint32_t vehicleClass) const {
    RouteClass cls = vehicleClass < routeClasses_.size() ? routeClasses_[vehicleClass] : RouteClass();
    cls.laneChanges = settings_.laneChanges;
    // (with the lane change step: no move across planned in a lane too short to make one in, a lane's width over)
    if (changingLanes() && vehicleClass < vehicleClasses_.size())
        cls.laneChangeLeast = laneChangeLeast(vehicleClasses_.at(vehicleClass).length,
                                              vehicleClasses_.at(vehicleClass).tightestTurnRadius);
    if (hasRules_) cls.limits = &roadRules_.limitOfPath;   // timed as its cars drive: the rules' limit on each path
    return cls;
}

RouteClass Driving::routeClass(uint32_t vehicleClass, bool exactLane) const {
    RouteClass cls = routeClass(vehicleClass);
    cls.anyLaneAtEnd = !exactLane;
    if (cls.anyLaneAtEnd && roads_) {
        if (classParts_.size() <= vehicleClass) return cls;   // (no class set: any lane of the stretch)
        const ClassParts& parts = classParts_[vehicleClass];
        // (made up front by refreshClassParts: whatever changes the moves makes them again)
        if (parts.made && parts.laneChanges == cls.laneChanges && parts.laneChangeLeast == cls.laneChangeLeast)
            cls.partOf = &parts.parts.partOf;
    }
    return cls;
}

void Driving::refreshClassParts() {
    if (!roads_) return;
    // (in place: a route keeps a pointer to its class's parts, so the table is resized only when the classes are set)
    if (classParts_.size() != vehicleClasses_.size()) classParts_.resize(vehicleClasses_.size());
    for (std::size_t i = 0; i < vehicleClasses_.size() && i < routeClasses_.size(); ++i) {
        const RouteClass cls = routeClass(static_cast<uint32_t>(i));
        engine::ReachRules rules;
        rules.laneChanges = cls.laneChanges;
        rules.laneChangeLeast = cls.laneChangeLeast;
        rules.open.assign(roads_->paths.size(), 0);
        for (std::size_t p = 0; p < roads_->paths.size(); ++p)
            rules.open[p] = mayUse(*roads_, cls, engine::PathId(static_cast<uint32_t>(p))) ? 1 : 0;
        ClassParts& parts = classParts_[i];
        parts.parts = engine::reachableParts(*roads_, rules);
        parts.made = true;
        parts.laneChanges = cls.laneChanges;
        parts.laneChangeLeast = cls.laneChangeLeast;
    }
}

RoomRoadReport Driving::roomRoadReport() const {
    if (!roomOn_ || !roads_) return RoomRoadReport();
    return reportRoomRoads(*roads_, rightOfWay_, ruleSet_, roadRules_, vehicleClasses_, roomRoads_, roomNumbers_,
                           lightsRun_, junctionNumbers_.comfortableSideAccel);
}

bool Driving::onRoad(const PathPoint& p) const {
    if (!roads_ || !p.path.valid() || p.path.index >= roads_->paths.size()) return false;
    const engine::Path& path = roads_->paths[p.path.index];
    return p.along >= 0 && p.along <= path.length;
}

namespace {

// Says why, when the caller asked; always false (a refusal).
bool refuse(std::string* why, const std::string& reason) {
    if (why) *why = reason;
    return false;
}

std::string pathName(engine::PathId p) { return "path " + std::to_string(p.index); }
std::string carName(CarId c) { return "car " + std::to_string(c.index); }

// Does `from` lead straight on into `to` (is `to` among the paths leaving its end)?
bool leadsInto(const engine::LaneGraph& roads, engine::PathId from, engine::PathId to) {
    const engine::Range next = roads.paths[from.index].next;
    for (uint32_t i = next.first; i < next.end() && i < roads.nextPaths.size(); ++i)
        if (roads.nextPaths[i] == to) return true;
    return false;
}

}  // namespace

// ---- The rules --------------------------------------------------------------------------------------------------------

bool Driving::useRules(RuleSet ruleSet, FactRegistry facts, AnswerVocabulary vocabulary, CompiledRules rules,
                       RoadRules roadRules, std::string* why) {
    const FactSlot arrived = facts.find(kFactArrived);
    if (arrived == kNoFact)
        return refuse(why, std::string("the fact registry has no \"") + kFactArrived +
                               "\" fact (registerBuiltInFacts adds it): the library ends a trip by it");
    const PersonalSetting* gapKept = ruleSet.findPersonal(kSettingGapKept);
    const Number* standstill = ruleSet.findNumber(kNumberStandstillGap);
    const Number* anticipation = ruleSet.findNumber(kNumberAnticipation);
    if (!gapKept || !standstill || !anticipation)
        return refuse(why, "rule set \"" + ruleSet.name + "\" lacks the setting \"" + kSettingGapKept +
                               "\" or the number \"" + kNumberStandstillGap + "\" or \"" + kNumberAnticipation +
                               "\", which " + kMoveReaderName +
                               " reads (buildRoadRules reports it, given a registry with registerMoveNeeds)");
    // The junction step, when the registry has it: its numbers must all be there (buildRoadRules names any missing).
    const bool junctions = hasJunctionStep(facts);
    JunctionNumbers junctionNumbers;
    if (junctions && !readJunctionNumbers(ruleSet, junctionNumbers, why)) return false;
    // The lights' clock, when the host registered it (buildRoadRules then bound the lights as running, not dark).
    LightTiming lightTiming;
    if (roadRules.lightsRun && !readLightTiming(ruleSet, lightTiming, why)) return false;
    // Room beyond (#264), when the registry has it: it needs the junction step (its asks come from the judgement).
    const bool room = hasRoomStep(facts);
    if (room && !junctions)
        return refuse(why, std::string(kRoomReaderName) + " needs the junction step (registerJunctionFacts) too");
    RoomNumbers roomNumbers;
    if (room && !readRoomNumbers(ruleSet, roomNumbers, why)) return false;
    roomOn_ = room;
    roomNumbers_ = roomNumbers;
    // What is in a driver's way (ADR-0451), when the registry has it: its numbers, and the answers it acts on.
    thingsOn_ = hasThingStep(facts);
    if (thingsOn_) {
        const Number* standOff = ruleSet.findNumber(kNumberThingStandOff);
        const Number* clearance = ruleSet.findNumber(kNumberPassClearance);
        if (!standOff || !clearance)
            return refuse(why, "rule set \"" + ruleSet.name + "\" lacks the number \"" + kNumberThingStandOff + "\" or \"" +
                                   kNumberPassClearance + "\", which the thing step reads");
        thingStandOff_ = static_cast<Real>(standOff->value);
        passClearance_ = static_cast<Real>(clearance->value);
        // (people on crosswalks, ADR-0452: the facts' own numbers, which buildRoadRules has checked are there)
        const Number* cwStandOff = ruleSet.findNumber(kNumberCrosswalkStandOff);
        const Number* cwDecel = ruleSet.findNumber(kNumberCrosswalkDecel);
        crosswalkStandOff_ = cwStandOff ? static_cast<Real>(cwStandOff->value) : Real(0);
        crosswalkDecel_ = cwDecel ? static_cast<Real>(cwDecel->value) : Real(0);
        hornAction_ = vocabulary.findAction(kActionHorn);
        passKind_ = vocabulary.findIntention(kIntentionPass);
        wayKind_ = vocabulary.findIntention(kIntentionWay);
    }
    // CONTACT AND CRASHES (sitting 7): on where the rule set gives the chance of a contact being a crash and how long a
    // wreck stands.
    {
        const Number* chance = ruleSet.findNumber(kNumberCrashChance);
        const Number* seconds = ruleSet.findNumber(kNumberWreckSeconds);
        crashesOn_ = chance && seconds && chance->value > 0 && seconds->value > 0;
        crashChance_ = chance ? static_cast<Real>(chance->value) : Real(0);
        wreckSeconds_ = seconds ? static_cast<Real>(seconds->value) : Real(0);
        const Number* struck = ruleSet.findNumber(kNumberStruckAt);
        struckAt_ = struck ? static_cast<Real>(struck->value) : Real(-1);
    }
    // LANE CHANGES (lane_change.h; sitting 5), when the registry has the step: its numbers and its answer. It moves cars
    // across only where their routes plan changes (DrivingSettings::laneChanges).
    laneChangesOn_ = hasLaneChangeStep(facts);
    if (laneChangesOn_) {
        const Number* brake = ruleSet.findNumber(kNumberLaneChangeBrake);
        const Number* seconds = ruleSet.findNumber(kNumberLaneChangeSeconds);
        if (!brake || !seconds || !(seconds->value > 0))
            return refuse(why, "rule set \"" + ruleSet.name + "\" lacks the number \"" + kNumberLaneChangeBrake + "\" or \"" +
                                   kNumberLaneChangeSeconds + "\" (above zero), which the lane change step reads");
        laneChangeBrake_ = static_cast<Real>(brake->value);
        // (the paths leading into each path, for the look back along them)
        pathsBefore_.assign(roads_ ? roads_->paths.size() : 0, {});
        if (roads_)
            for (uint32_t k = 0; k < roads_->paths.size(); ++k) {
                const engine::Range nx = roads_->paths[k].next;
                for (uint32_t n = nx.first; n < nx.end() && n < roads_->nextPaths.size(); ++n) {
                    const engine::PathId q = roads_->nextPaths[n];
                    if (q.valid() && q.index < pathsBefore_.size()) pathsBefore_[q.index].push_back(engine::PathId(k));
                }
            }
        laneChangeSeconds_ = static_cast<Real>(seconds->value);
        // PASSING (ADR-0715): its numbers, where the rule set states them (a rule set without them never passes)
        const Number* polite = ruleSet.findNumber(kNumberPassPoliteness);
        const Number* threshold = ruleSet.findNumber(kNumberPassThreshold);
        const Number* bias = ruleSet.findNumber(kNumberKeepKerbBias);
        passingOn_ = polite && threshold && bias;
        if (passingOn_) {
            passPoliteness_ = static_cast<Real>(polite->value);
            passThreshold_ = static_cast<Real>(threshold->value);
            keepKerbBias_ = static_cast<Real>(bias->value);
        }
        const Number* comeBack = ruleSet.findNumber(kNumberComeBackWithin);
        comeBackWithin_ = comeBack ? static_cast<Real>(comeBack->value) : Real(-1);
        laneKind_ = vocabulary.findIntention(kIntentionLane);
        letInKind_ = vocabulary.findIntention(kIntentionLetIn);
        gapKind_ = vocabulary.findIntention(kIntentionGap);
    }
    lightsRun_ = roadRules.lightsRun;
    lightTiming_ = lightTiming;
    junctionsOn_ = junctions;
    junctionNumbers_ = junctionNumbers;
    gapKept_ = *gapKept;
    gapKeptHash_ = settingNameHash(kSettingGapKept);
    standstillGap_ = static_cast<Real>(standstill->value);
    anticipation_ = static_cast<Real>(std::max(0.0, anticipation->value));
    ruleSet_ = std::move(ruleSet);
    facts_ = std::move(facts);
    vocabulary_ = std::move(vocabulary);
    rules_ = std::move(rules);
    roadRules_ = std::move(roadRules);
    arrivedSlot_ = arrived;
    wanted_ = rules_.usedFacts;
    wanted_.push_back(arrived);
    std::sort(wanted_.begin(), wanted_.end());
    wanted_.erase(std::unique(wanted_.begin(), wanted_.end()), wanted_.end());
    hasRules_ = true;
    // Who gives way to whom, from the road and these rules; every driver plans its junctions afresh against it.
    if (roads_) {
        rightOfWay_ = buildRightOfWay(*model_, ruleSet_, roadRules_);
        // ... and every junction's traffic lights timed, with the far turns' places to wait inside checked (#261).
        if (lightsRun_) timeSignalProgrammes(*model_, roadRules_, lightTiming_, rightOfWay_);
        // ... and checked: no stage lets in together two movements whose paths meet unless the rule set allows it. A
        // breach is reported (signalProblems, and in the table's notes), not refused: the host decides (issue #284).
        signalProblems_ = lightsRun_ ? checkSignalProgrammes(*model_, ruleSet_, rightOfWay_) : std::vector<std::string>();
        // (First among the notes, so a host printing only the first few still shows them.)
        for (std::size_t i = 0; i < signalProblems_.size(); ++i)
            rightOfWay_.notes.insert(rightOfWay_.notes.begin() + static_cast<std::ptrdiff_t>(i),
                                     "unsafe programme: " + signalProblems_[i]);
        // ... and the road as room beyond reads it: what leads into each lane, and where its room begins (#264).
        roomRoads_ = roomOn_ ? studyRoomRoads(*roads_, roomNumbers_.clearOfCrosswalk) : RoomRoads();
        closeTurnsForRoom();
    }
    for (std::pair<const CarId, TripId>& entry : tripOfCar_)
        if (Trip* t = trips_.get(entry.second)) t->junctions = JunctionPlans();
    // Answers held under other rules name other rules: every driver decides afresh on the next tick.
    for (Car& c : cars_) c.held.decided = false;
    return true;
}

void Driving::notePlanUpdate(const PlanUpdate& u, CarId car, Trip& t, const JunctionPlans& plans) {
    planCounts_.made += u.made;
    for (std::size_t i = 0; i < u.noteCount; ++i) {
        switch (u.notes[i].change) {
        case PlanChange::Made: break;
        case PlanChange::Cleared: ++planCounts_.cleared; break;
        case PlanChange::WayChanged: ++planCounts_.wayChanged; break;
        case PlanChange::RouteChanged: ++planCounts_.routeChanged; break;
        }
        if (settings_.trace) t.trace.addPlanNote(u.notes[i]);
    }
    if (u.plansCut) {
        ++capCounts_.junctionPlansCut;
        capCounts_.lastJunctionPlanCut = car;
    }
    if (u.waitingPointsCut) {
        ++capCounts_.waitingPointsCut;
        capCounts_.lastWaitingPointCut = car;
    }
    planCounts_.mostAtOnce = std::max<uint32_t>(planCounts_.mostAtOnce, plans.count);
    for (std::size_t i = 0; i < plans.count; ++i)
        if (plans.plans[i].crossingCount > planCounts_.mostCrossings) {
            planCounts_.mostCrossings = plans.plans[i].crossingCount;
            planCounts_.mostCrossingsConnector = plans.plans[i].connector;
        }
}

void Driving::applyVerdict(const GiveWayVerdict& v, const std::array<Real, kMaxJunctionPlans>& lineIn, const Car& car,
                           Trip& t) {
    if (!v.judged) return;
    for (std::size_t k = 0; k < t.junctions.count && k < kMaxJunctionPlans; ++k) {
        const GiveWayDecision d = v.decision[k];
        if (d == GiveWayDecision::Undecided) continue;   // not judged this time: kept as it was
        JunctionPlan& plan = t.junctions.plans[k];
        // Now stopping at or short of the line for something that is no junction's (a hold, its destination, a lane's
        // end): it is not going there, so nothing it judged there or beyond is a decision yet.
        if (car.held.hasStop && car.held.stopFor == StopFor::Place &&
            car.held.stopAt <= plan.startOdometer + junctionNumbers_.atLineWithin)
            break;
        // Judged for the first time: its arrival at the line is fixed now, by its own estimate -- unless it comes to a
        // full stop there first, when it arrives as it comes to rest (noteAtTheLine): it holds a full stop there, or the
        // junction's control makes everyone stop (its stop to give way may be the one held, at the same place).
        const ControlKind* control = junctionControl(rightOfWay_, ruleSet_, plan.junction);
        const bool stopsFirst = stopsFirstAt(car, plan, junctionNumbers_.atLineWithin) ||
                                (control && control->everyoneStops && !plan.cameToRest);
        if (!stopsFirst) fixArrival(plan, lineIn[k], tickCount_, clockSeconds_, step_);
        const GiveWayJudgement& j = v.judgement[k];
        const bool changed = plan.decision != d;
        const bool toAnother = d == GiveWayDecision::GiveWay && !changed && plan.judged.cause != j.cause;
        const bool toAnotherCar = d == GiveWayDecision::GiveWay && !changed && plan.judged.other != j.other;
        // A wait INSIDE the junction (task D4): stopping inside for a car that goes first, or going on again from such a
        // stop. It is not a change of mind about the line, and it takes no gap at the line: counted on its own.
        const bool inside = (d == GiveWayDecision::GiveWay && j.stopAlong > 0) ||
                            (plan.decision == GiveWayDecision::GiveWay && plan.judged.stopAlong > 0);
        if (changed) {
            if (d == GiveWayDecision::Go) {
                ++planCounts_.decidedGo;
                if (plan.decision == GiveWayDecision::GiveWay && j.cause == GiveWayCause::Gap && !inside) {
                    // A gap taken after giving way.
                    const bool first = planCounts_.wentAfterGivingWay == 0;
                    ++planCounts_.wentAfterGivingWay;
                    planCounts_.smallestGapTaken = first ? j.have : std::min(planCounts_.smallestGapTaken, j.have);
                    planCounts_.largestGapTaken = first ? j.have : std::max(planCounts_.largestGapTaken, j.have);
                    planCounts_.smallestGapNeeded = first ? j.need : std::min(planCounts_.smallestGapNeeded, j.need);
                }
            } else {
                ++planCounts_.decidedGiveWay;
            }
            // Held at the line for room beyond (#264): it cannot go whatever it judges, and announces that it is not going,
            // so its judgement turning with the cross traffic is no change of mind anyone acts on: counted on its own.
            const bool heldForRoom = plan.room.state == RoomState::Refused;
            if (inside) {
                if (d == GiveWayDecision::GiveWay) ++planCounts_.waitedInside;
            } else if (heldForRoom) {
                ++planCounts_.switchedWhileHeldForRoom;
            } else if (plan.decision != GiveWayDecision::Undecided && ++plan.mindChanges == 2) {
                ++planCounts_.changedMindTwice;
            }
        }
        plan.decision = d;
        plan.judged = j;
        if (settings_.trace && (changed || toAnother || toAnotherCar)) {
            GiveWayNote n;
            n.tick = tickCount_;
            n.seconds = clockSeconds_;
            n.junction = plan.junction;
            n.connector = plan.connector;
            n.decision = d;
            n.judged = j;
            t.trace.addGiveWayNote(n);
        }
    }
}

// ---- The tick ---------------------------------------------------------------------------------------------------------

void Driving::findTripsOfRecords() {
    tripOfRecord_.assign(cars_.size(), TripId{});
    std::map<CarId, TripId>::const_iterator it = tripOfCar_.begin();
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        while (it != tripOfCar_.end() && it->first < cars_[i].id) ++it;
        if (it != tripOfCar_.end() && it->first == cars_[i].id) tripOfRecord_[i] = it->second;
    }
}

void Driving::leaveParked(Car& c) {
    c.driven = false;
    c.speed = 0;
    c.acceleration = 0;
    c.held = HeldAnswers();
    c.binding = Binding();
}

// THE START OF THE PLAN STEP (issue #262): every driven car notes what its own state says about the lines ahead, then
// announces itself on the board for the junctions within its look-ahead time. Each car writes only its own plans and
// its own announcements, from the cars as they stood at the start of the tick; the one thing taken from another car --
// a queue's following interval, and a stopped car beyond the line -- is worked nearest the line first, so the car ahead
// is always settled before the car behind it. The board is then sorted, so the order cars wrote to it changes nothing.
void Driving::announce() {
    board_.begin(tickCount_, roads_->crossings.size());
    const JunctionNumbers& n = junctionNumbers_;
    lines_.assign(cars_.size(), LineWork());
    lineTimes_.resize(cars_.size());
    lineOrder_.clear();

    // Seconds between a driver's decisions: what it is told now, it acts on at its next one.
    const Real reaction = settings_.decideIntervalAt(step_);
    // 1. Each car's own notes, and its nearest line.
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        LineTimes& times = lineTimes_[i];
        for (std::pair<engine::PathId, Real>& lt : times) lt = {engine::PathId(), kNever};
        const Car& c = cars_[i];
        Trip* t = trips_.get(tripOfRecord_[i]);
        if (!c.driven || !t || !c.held.decided || c.vehicleClass >= vehicleClasses_.size()) continue;
        const VehicleClass& cls = vehicleClasses_.at(c.vehicleClass);
        JunctionPlans& plans = t->junctions;
        for (std::size_t k = 0; k < plans.count; ++k) {
            // What its turn's light shows now (a pure function of the clock; Dark where no light runs a programme): inside
            // on a red it is committed; standing at a red or a yellow it has not yet come to rest for the traffic (#261).
            const Lamp lamp = lightsRun_ ? lampAt(*roads_, rightOfWay_, plans.plans[k].connector, clockSeconds_) : Lamp::Dark;
            const bool red = lamp == Lamp::Red || lamp == Lamp::RedMayTurn;
            const bool held = lamp == Lamp::Red || lamp == Lamp::Yellow;
            noteAtTheLine(plans.plans[k], c, cls.brake, cls.hardestBrake, reaction, n.atLineWithin, tickCount_,
                          clockSeconds_, red, held);
        }
        // Granted room through junctions too close to stop between (#264): committed at the first, at all of them.
        if (roomOn_) commitThrough(plans);
        for (std::size_t k = 0; k < plans.count; ++k) {
            const JunctionPlan& p = plans.plans[k];
            if (!(p.startOdometer > c.odometer) || !p.connector.valid()) continue;
            LineWork& w = lines_[i];
            w.has = true;
            w.plan = static_cast<uint8_t>(k);
            w.toLine = p.startOdometer - c.odometer;
            w.fromLane = roads_->paths[p.connector.index].from;
            w.through = speedThrough(*roads_, roadRules_, p.connector, cls.topSpeed, n.comfortableSideAccel);
            Mover m;
            m.speed = c.speed;
            m.speedThrough = w.through;
            m.speedUp = cls.speedUp;
            m.brake = cls.brake;
            w.ownIn = stopsFirstAt(c, p, n.atLineWithin) ? secondsToStopAt(static_cast<Real>(w.toLine), m)
                                                         : secondsToCover(static_cast<Real>(w.toLine), m);
            w.in = w.ownIn;
            // Stopping short of the line for something that is not this junction's traffic.
            // ... or refused room beyond it at its last ask: it may not enter, whichever rule's stop at the line won (a
            // give-way there as well): read off the claim, so being put second for it does not make it look going again
            // (issue #284).
            w.notGoing = (c.held.hasStop && !stopIsJunctionsOwn(c, p, n.atLineWithin) &&
                          c.held.stopAt <= p.startOdometer + n.atLineWithin) ||
                         p.room.state == RoomState::Refused;
            // Stopping at or short of the line for anything but the full stop the estimate counts: the car behind it
            // comes to rest behind it, and so is never clear of anything beyond the line either (HONEST CLEAR TIMES).
            w.stopsShort = c.held.hasStop && c.held.stopAt <= p.startOdometer + n.atLineWithin &&
                           !stopsFirstAt(c, p, n.atLineWithin);
            // A car too far off to announce even by its own estimate needs no queue worked out (a queue only delays).
            if (w.ownIn <= n.lookAheadTime) lineOrder_.push_back(static_cast<uint32_t>(i));
            break;
        }
    }

    // 2. The queues, nearest the line first: no earlier than the car ahead for the same line plus a following interval;
    // not going behind a car that is not going; and never past a car standing beyond the line.
    std::sort(lineOrder_.begin(), lineOrder_.end(), [this](uint32_t a, uint32_t b) {
        return lines_[a].toLine != lines_[b].toLine ? lines_[a].toLine < lines_[b].toLine : cars_[a].id < cars_[b].id;
    });
    for (const uint32_t i : lineOrder_) {
        LineWork& w = lines_[i];
        const Car& c = cars_[i];
        const Trip* t = trips_.get(tripOfRecord_[i]);
        const std::vector<engine::PathId>& way = t->way.paths;
        pathsAfter_.clear();
        Real toEnd = roads_->paths[c.path.index].length - c.along;
        if (t->wayAt < way.size() && way[t->wayAt] == c.path)
            for (std::size_t k = t->wayAt + 1; k < way.size(); ++k) {
                pathsAfter_.push_back(way[k]);
                toEnd += roads_->paths[way[k].index].length;
            }
        // Look as far as the end of the last junction planned.
        const JunctionPlan& last = t->junctions.plans[t->junctions.count - 1];
        const Real reach = static_cast<Real>(last.startOdometer - c.odometer) + roads_->paths[last.connector.index].length;
        const Neighbour ahead = carAhead(*roads_, cars_, pathLists_, c.id, pathsAfter_, std::min(toEnd, reach));
        if (!ahead.found()) continue;
        const Car* a = findCar(cars_, pathLists_, ahead.car);
        if (!a) continue;
        const LineWork& wa = lines_[static_cast<std::size_t>(a - cars_.data())];
        const Real aheadLength =
            a->vehicleClass < vehicleClasses_.size() ? vehicleClasses_.at(a->vehicleClass).length : Real(0);
        const Real interval = static_cast<Real>(personalValue(n.gapKept, n.gapKeptHash, t->person)) +
                              aheadLength / std::max(w.through, kSlowestThrough);
        if (wa.has && wa.fromLane == w.fromLane && ahead.gap < w.toLine) {
            // Queued for the same line.
            w.in = std::max(w.in, wa.in + interval);
            // ... and queued behind a car standing at the line giving way there: I am not coming until it moves, which
            // nobody can time (sitting 6: a driver sees the oncoming queue stand behind a car that waits for it; without
            // the resolver's ring order, two far turns waiting inside, each for the other's oncoming queue, stood for good)
            const bool aheadWaitsAtLine = a->speed < kStandingBelow && a->held.hasStop && givesWay(a->held.stopFor) &&
                                          wa.toLine <= n.atLineWithin;
            w.notGoing = w.notGoing || wa.notGoing || aheadWaitsAtLine;
            w.neverClear = w.neverClear || wa.neverClear || wa.stopsShort;
        } else if (ahead.gap >= w.toLine) {
            if (a->speed < kStandingBelow) {
                // Standing beyond my line: my front gets no further than a standstill gap behind it.
                w.frontLimit = c.odometer + ahead.gap - n.standstillGap;
            } else {
                // Moving off beyond my line: it crossed the line this long ago, and I follow it by the interval, so a
                // queue's estimate does not jump earlier the moment the car in front crosses.
                const Real past = static_cast<Real>(ahead.gap - w.toLine) + aheadLength;
                w.in = std::max(w.in, interval - past / std::max(a->speed, kSlowestThrough));
            }
        }
    }

    // 3. Every car's announcements, in car order.
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        const Car& c = cars_[i];
        const Trip* t = trips_.get(tripOfRecord_[i]);
        if (!c.driven || !t || !c.held.decided || c.vehicleClass >= vehicleClasses_.size()) continue;
        const VehicleClass& cls = vehicleClasses_.at(c.vehicleClass);
        const LineWork& w = lines_[i];
        Mover base;
        base.speed = c.speed;
        base.speedUp = cls.speedUp;
        base.brake = cls.brake;
        const JunctionPlans& plans = t->junctions;
        for (std::size_t k = 0; k < plans.count; ++k) {
            const JunctionPlan& p = plans.plans[k];
            if (!p.connector.valid() || p.connector.index >= roads_->paths.size()) continue;
            PlanAnnouncer a;
            a.who = c.id;
            a.odometer = c.odometer;
            a.length = cls.length;
            a.tags = tagsOf(c.vehicleClass);
            a.move = base;
            a.move.speedThrough = speedThrough(*roads_, roadRules_, p.connector, cls.topSpeed, n.comfortableSideAccel);
            a.hardestBrake = cls.hardestBrake;
            a.heldStop = heldStopOf(c);
            a.reaction = reaction;
            a.stopsFirst = stopsFirstAt(c, p, n.atLineWithin);
            a.waved = waved_.count(c.id) > 0;
            const bool queued = w.has && k >= w.plan;
            a.shift = queued ? w.in - w.ownIn : Real(0);
            a.notGoing = queued && w.notGoing;
            a.neverClear = queued && w.neverClear;
            a.heldStopAt = c.held.hasStop && !stopIsJunctionsOwn(c, p, n.atLineWithin) ? c.held.stopAt
                                                                                        : static_cast<double>(kNever);
            a.frontLimit = w.frontLimit;
            // When it reaches the line; a junction beyond the look-ahead time is not announced, nor any after it.
            const Real toLine = static_cast<Real>(p.startOdometer - c.odometer);
            const Real lineIn =
                toLine <= 0 ? Real(0)
                            : (a.stopsFirst ? secondsToStopAt(toLine, a.move) : secondsToCover(toLine, a.move)) + a.shift;
            if (lineIn > n.lookAheadTime) break;
            lineTimes_[i][k] = {p.connector, lineIn};
            announcePlan(*roads_, p, a, board_);
        }
        // The lanes its body is on and its way runs along, where a lane meets a junction's connector (issue #284: read off
        // the crossing point's stretch, as a plan's car reads its line).
        LaneAnnouncer lane;
        lane.who = c.id;
        lane.odometer = c.odometer;
        lane.length = cls.length;
        lane.tags = tagsOf(c.vehicleClass);
        lane.move = base;
        lane.move.speedThrough = c.held.topSpeed > 0 ? c.held.topSpeed : cls.topSpeed;
        lane.hardestBrake = cls.hardestBrake;
        lane.reaction = reaction;
        lane.lookAheadTime = n.lookAheadTime;
        lane.atLineWithin = n.atLineWithin;
        lane.heldStop = heldStopOf(c);
        lane.heldStopFor = c.held.stopFor;
        Real start = -c.along;
        for (std::size_t k = 0; k < c.trailCount && k < kMaxTrail; ++k) {
            start -= roads_->paths[c.trail[k].index].length;
            if (roads_->paths[c.trail[k].index].kind == engine::PathKind::Lane)
                announceLane(*roads_, c.trail[k], start, lane, board_);
        }
        start = -c.along;
        if (roads_->paths[c.path.index].kind == engine::PathKind::Lane) announceLane(*roads_, c.path, start, lane, board_);
        start += roads_->paths[c.path.index].length;
        const std::vector<engine::PathId>& way = t->way.paths;
        if (t->wayAt < way.size() && way[t->wayAt] == c.path)
            for (std::size_t k = t->wayAt + 1; k < way.size(); ++k) {
                if (secondsToCover(start, lane.move) > n.lookAheadTime) break;
                if (roads_->paths[way[k].index].kind == engine::PathKind::Lane)
                    announceLane(*roads_, way[k], start, lane, board_);
                start += roads_->paths[way[k].index].length;
            }
    }
    board_.seal();
    // Who goes first wherever two announced cars meet: the questions both drivers ask (conflict.h), worked out once from
    // the sealed board. A car behind another on one path (the next in its list: a front, or a tail still on it) can never
    // go before it, and the car ahead never gives way to it (GiveWayInputs::behind). Read from where the cars are, not
    // from what binds them, so it does not come and go as the car ahead moves off.
    behind_.clear();
    for (uint32_t p = 0; p < roads_->paths.size(); ++p) {
        const PathList list = pathLists_.on(engine::PathId(p));
        for (std::size_t k = 0; k + 1 < list.size(); ++k)
            if (list[k].car != list[k + 1].car && list[k].why != OnPath::Beside && list[k + 1].why != OnPath::Beside)
                behind_.push_back({list[k + 1].car.index, list[k].car.index});
    }
    // ... and a car following another along a split's stretch (two paths leaving one lane: the car behind follows the car
    // ahead, whichever path each takes, traffic_state.h carAhead) can never go before it either. Without this arrow a car
    // ahead on one path could be told to give way, further on, to the car queued behind it on the other: brain_crowd's
    // car 102 waited inside junction 7 for car 136, which stood behind it, from minute 11 to the end.
    {
        std::vector<std::pair<uint64_t, uint64_t>> onOnePath = behind_;
        std::sort(onOnePath.begin(), onOnePath.end());
        const std::vector<engine::PathId> noPathsAhead;
        for (const Car& c : cars_) {
            if (!c.driven || !c.path.valid() || c.path.index >= roads_->paths.size()) continue;
            const Neighbour n = carAhead(*roads_, cars_, pathLists_, c.id, noPathsAhead, kNever);
            if (!n.found()) continue;
            const std::pair<uint64_t, uint64_t> arrow{n.car.index, c.id.index};
            if (!std::binary_search(onOnePath.begin(), onOnePath.end(), arrow)) behind_.push_back(arrow);
        }
        // ... and a car held back by a car ahead that is on another path -- a car joining at a merge, whose nose stands
        // in my lane while it gives way (#418: ci_town's car 240 stood behind car 522's nose, with 531, 516 and 117
        // queued behind it, and 522 gave way to 117, four back: a deadlock that froze some 200 cars). Read from what
        // last held it back while it moved (Car::binding), which stays put while it stands.
        for (const Car& c : cars_) {
            if (!c.driven || c.binding.by != Limit::CarAhead || !c.binding.car.valid() || c.binding.car == c.id) continue;
            const std::pair<uint64_t, uint64_t> arrow{c.binding.car.index, c.id.index};
            if (!std::binary_search(onOnePath.begin(), onOnePath.end(), arrow)) behind_.push_back(arrow);
        }
    }
    std::sort(behind_.begin(), behind_.end());
    behind_.erase(std::unique(behind_.begin(), behind_.end()), behind_.end());
    resolver_.study(*roads_, rightOfWay_, board_, clockSeconds_);
    addCounts(conflictTotals_, resolver_.counts());
}

// PLAN: each driven car whose turn it is (or that has not decided yet on this trip) notices its facts along its way
// ahead and decides by the rules. Every decision reads the cars as they stood at the start of the tick (and this tick's
// board); the answers are applied only once all are made.
namespace {
// A DRIVER'S WORKING MEMORY for its facts and its decision (ADR-0566): each thread's own
struct DecideScratch {
    std::vector<NoticedFact> noticed;
    NoticeScratch notice;
    Decision decision;
};
}  // namespace

// ONE DRIVER'S DECISION (ADR-0566): its way and junction plans, its verdict at them, what is in its way, its lane, and
// what its rules decide, into its own slot. Run on the job pool beside the others: reads only, writes `ds` (and the two
// map entries of its own made for it before the phase).
void Driving::decideCar(std::size_t i, DecideSlot& ds) const {
    // (each thread's own working memory for the facts and the decision: was one, reused driver by driver)
    thread_local DecideScratch sc;
    const uint32_t every = settings_.decideEveryTicks(step_);
    const Car& c = cars_[i];
    const Trip* t = trips_.get(tripOfRecord_[i]);
    const VehicleClass& cls = vehicleClasses_.at(c.vehicleClass);

        Planned& p = ds.p;
        p.record = i;
        p.trip = tripOfRecord_[i];
        PathPoint front;
        front.path = c.path;
        front.along = c.along;
        p.legReached = t->legReached;
        const RoutePlace place = placeOnRoute(t->route, *roads_, front, t->legReached);
        if (place.part == RoutePart::Leg || place.part == RoutePart::Turn) p.legReached = place.index;
        // How far it looks: far enough to stop, and (with the junction step) as far as it travels in its junction
        // look-ahead time, so a junction is planned for, and announced, that long before the car gets there.
        Real lookAhead = lookAheadDistance(c.speed, cls.brake);
        if (junctionsOn_) {
            lookAhead = std::max(lookAhead, c.speed * junctionNumbers_.lookAheadTime);
            // ... and never short of the junctions already planned for: the look-ahead shrinks as a car slows, and a plan
            // dropped and made again would forget what the driver decided there.
            for (std::size_t k = 0; k < t->junctions.count; ++k) {
                const JunctionPlan& jp = t->junctions.plans[k];
                if (!jp.connector.valid() || jp.connector.index >= roads_->paths.size()) continue;
                lookAhead = std::max(lookAhead, static_cast<Real>(jp.startOdometer - c.odometer) +
                                                    roads_->paths[jp.connector.index].length);
                // ...and, with the thing step, a car's length and a stand-off past the box: whether something stands
                // there, leaving it no room, is seen at the line (things.h thing_stop)
                if (thingsOn_ && k == 0)
                    lookAhead = std::max(lookAhead, static_cast<Real>(jp.startOdometer - c.odometer) +
                                                        roads_->paths[jp.connector.index].length + cls.length +
                                                        thingStandOff_ + passClearance_);
            }
        }
        // The way ahead, and the junctions on it: plans kept, dropped and made before the driver notices anything. With
        // room beyond (#264), as far again as a claim at the nearest junction needs: through each junction its body
        // would not fit before (room.h roomReach; at most room_through_junctions more looks).
        for (uint32_t look = 0;; ++look) {
            p.way = wayAhead(t->route, *roads_, c.path, c.along, lookAhead, p.legReached);
            p.junctions = t->junctions;
            p.planUpdate = PlanUpdate();
            updateJunctionPlans(*model_, rightOfWay_, c, cls.length, p.way, tickCount_, clockSeconds_, p.junctions,
                                p.planUpdate, tagsOf(c.vehicleClass));
            if (!roomOn_ || look >= roomNumbers_.throughJunctions) break;
            const Real further = roomReach(*roads_, roomRoads_, p.junctions, c, p.way,
                                           roomNeeded(cls, roomNumbers_.standstillGap), roomNumbers_);
            if (!(further > lookAhead)) break;
            lookAhead = further;
        }
        Real reach = -c.along;
        for (const engine::PathId path : p.way.paths) reach += roads_->paths[path.index].length;
        p.wayEnds = reach < lookAhead && p.way.paths.size() < kMaxFollowedPaths;
        // (with lane changes, a way that stops short only because the route wants the lane beside -- its last lane leads
        // on, just not where this trip goes, and is not the destination's -- is not a place to come to rest: the driver
        // moves over, or past its last chance is routed again from its lane, and never stands in a through lane waiting)
        if (p.wayEnds && changingLanes() && !p.way.paths.empty()) {
            const engine::PathId last = p.way.paths.back();
            if (!sameSection(last, t->destination.path) && roads_->paths[last.index].next.count > 0) p.wayEnds = false;
        }
        if (reach < lookAhead && p.way.paths.size() >= kMaxFollowedPaths) {
            // Cut short by the cap on paths followed, not by how far the driver looks: counted, never silent.
            ++ds.lookAheadsCut;
        }
        // ... and whether it must give way at them, judged from this tick's board.
        if (junctionsOn_) {
            GiveWayInputs in{*roads_,   rightOfWay_, ruleSet_,   roadRules_,
                             board_,    resolver_,   junctionNumbers_, c,
                             cls.length, cls.brake,  static_cast<Real>(every) * step_, t->person,
                             clockSeconds_, p.junctions, {}, lightsRun_ ? &lightTiming_ : nullptr, cls.hardestBrake};
            in.way = &p.way;   // the lanes on it judge their crossing points too (issue #284)
            in.behind = &behind_;
            if (changingLanes()) in.lettingIn = &lettingIn_;   // (a driver holding back to let me in is not coming)
            for (std::size_t k = 0; k < kMaxJunctionPlans; ++k) {
                in.lineIn[k] = kNever;
                if (k >= p.junctions.count) continue;
                for (const std::pair<engine::PathId, Real>& lt : lineTimes_[i])
                    if (lt.first == p.junctions.plans[k].connector) in.lineIn[k] = lt.second;
            }
            judgeGiveWay(in, p.verdict);
            p.lineIn = in.lineIn;
            // Room beyond (#264): deciding to go at a junction it holds no room at is asking for it; refused at its last
            // ask, it waits at that line (its facts read where).
            if (roomOn_) {
                p.roomAsk = roomToAsk(p.junctions, c, p.verdict, roomNumbers_, &p.roomAskInside);
                p.roomStop = roomStopFor(p.junctions, c, roomNumbers_);
            }
        }

        DriverView view{c,          cls,       t->person,  p.way,         *roads_,     cars_,     pathLists_,
                        ruleSet_,   roadRules_, lookAhead, &t->destination, &t->holds, &p.junctions, &rightOfWay_};
        view.destinationExact = t->exactLane;
        if (junctionsOn_) {
            view.board = &board_;
            view.giveWay = &p.verdict;
        }
        if (roomOn_) view.room = &p.roomStop;
        // WHAT IS IN ITS WAY (ADR-0451): the things on the road
        ThingView things;
        if (thingsOn_) {
            {
                const std::vector<engine::PathId> after(p.way.paths.size() > 1 ? p.way.paths.begin() + 1 : p.way.paths.end(),
                                                        p.way.paths.end());
                things.thing = findThingAhead(*roads_, c.path, c.along, after, lookAhead, cls.width * Real(0.5), c.offset,
                                              passClearance_, seenThings_, c.speed, &seenThingGrid_);
            }
            ThingWatch& w = *ds.watch;   // (its own: made before the phase)
            if (!things.thing.found || things.thing.id != w.id) {
                w.id = things.thing.found ? things.thing.id : 0;
                w.still = false;
                w.waiting = false;
                w.honked = false;
                w.askedAnotherWayTick = 0;
            }
            if (things.thing.found) {
                ++ds.things.seen;
                const bool inJunction = (things.thing.path.valid() && things.thing.path.index < roads_->paths.size() &&
                                         roads_->paths[things.thing.path.index].kind == engine::PathKind::Connector) ||
                                        roads_->paths[c.path.index].kind == engine::PathKind::Connector;
                if (inJunction && c.speed < kStandingBelow) ++ds.things.atJunctions;
                if (things.thing.moves < kThingStillBelow) {
                    if (!w.still) w.stillSince = tickCount_;
                    w.still = true;
                    things.stood = static_cast<Real>(static_cast<double>(tickCount_ - w.stillSince) * step_);
                } else {
                    w.still = false;
                }
                if (c.speed < kStandingBelow) {
                    if (!w.waiting) w.waitingSince = tickCount_;
                    w.waiting = true;
                    things.waited = static_cast<Real>(static_cast<double>(tickCount_ - w.waitingSince) * step_);
                } else {
                    w.waiting = false;
                }
            } else {
                w.waiting = false;
            }
            things.honkedAt = w.honked;
            w.last = things.thing;
            // PEOPLE ON CROSSWALKS (ADR-0452): the nearest crosswalk ahead my way crosses with someone on it, or about to
            // step on it
            {
                const std::vector<engine::PathId> after(p.way.paths.size() > 1 ? p.way.paths.begin() + 1 : p.way.paths.end(),
                                                        p.way.paths.end());
                things.crosswalk = findCrosswalkAhead(*model_, c.path, c.along, after, lookAhead, c.speed, crosswalkDecel_,
                                                      crosswalkPeople_);
                things.crosswalkStandOff = crosswalkStandOff_;
                uint32_t& was = *ds.crosswalkWas;   // (its own: made before the phase)
                if (things.crosswalk.found && things.crosswalk.crosswalk != was) {
                    const engine::ModelCrosswalk* cw = model_->crosswalk(things.crosswalk.crosswalk);
                    if (cw) ++ds.things.crosswalkGiveWays[static_cast<std::size_t>(cw->control)];
                }
                was = things.crosswalk.found ? things.crosswalk.crosswalk : engine::kNoIndex;
                // (standing for someone who is only waiting at the kerb: both hesitate, until the person sees it stand)
                if (things.crosswalk.found && !things.crosswalk.someoneOn && c.speed < kStandingBelow)
                    ++ds.things.crosswalkStandOffs;
            }
            things.standOff = thingStandOff_;
            things.myLength = cls.length;
            for (std::size_t k = 0; k < p.junctions.count; ++k) {
                const JunctionPlan& jp = p.junctions.plans[k];
                if (!jp.connector.valid() || jp.connector.index >= roads_->paths.size()) continue;
                const Real toLine = static_cast<Real>(jp.startOdometer - c.odometer);
                if (toLine < 0) continue;
                things.lineAt = toLine;
                things.boxEndsAt = toLine + roads_->paths[jp.connector.index].length;
                break;
            }
            p.thing = things.thing;
            view.things = &things;
        }
        // ITS LANE (lane_change.h; sitting 5): whether its route needs another lane of this road, how long it may stay in
        // its own, and the gap in the lane beside it. Not while it is already moving across, nor for a car physics carries.
        LaneChangeView lane;
        // (in the destination's own stretch it does not move over for it: level with it in any lane of that stretch is
        // there, as the arrive fact reads a destination -- a short stretch has no room for a move anyway)
        const bool lanesLooked = changingLanes();
        // (...unless it must end in the destination's own lane: then it moves over in that stretch too)
        // (...and only in the route's LAST leg: a destination behind the car in its own stretch is reached round the
        // block, and in that first leg it must change lanes for its route like any other -- ci_town's car 45, at the end
        // of a lane that did not lead on, 2.1 km short, for good: ADR-0721)
        const bool inDestinationStretch = sameSection(c.path, t->destination.path) &&
                                          p.legReached + 1 >= static_cast<uint32_t>(t->route.legs.size());
        if (lanesLooked && !c.besidePath.valid() && (t->exactLane || !inDestinationStretch)) {
            lane.need = lanesToCross(t->route, c.path, p.legReached);
            lane.last = lastChance(t->route, c.path, c.along, p.legReached);
            if (lane.need.onRoute && lane.need.lanes > 0) {
                ++ds.lanes.wanted;
                // (the move needs room: where it must begin at the latest; a lane with no way on is waited in, there)
                // (room for every move still needed: the one after this one begins where this one ends)
                // (each move measured as the router plans one: across the widest lane, not this lane's width -- a move is
                // laid by the car's actual offset across, a hair more than the lane's width, and a driver stopped at a
                // line measured by the width stood 0.1 m past where its move still fitted, for good: ci_town's car 421,
                // 268 cars behind it in 20 minutes; and a stop is reached only to within kWaitLineSlack)
                lane.changeBy = lane.last.metres - kWaitLineSlack -
                                static_cast<Real>(std::max<uint32_t>(lane.need.inLeg, 1)) *
                                    laneMoveShortest(std::max(roads_->paths[c.path.index].width, kWidestLaneAcross), cls.tightestTurnRadius);
                // (while it still needs the change, on whichever piece of lane it has rolled onto: tied to the lane it
                // missed on, it was let go a metre later, on the next piece of the same road, and drove to its end)
                lane.mustWait = t->waitToChange;
                lane.byChoice = t->laneByChoice;
                lane.gap = findLaneGap(*roads_, cars_, pathLists_, c, cls.length, lane.need.toward == Across::TowardKerb,
                                       laneChangeBrake_, kerbwardPerpSign(ruleSet_.drivesOn), pathsBefore_,
                                       [&](const Car& who, Real gap, Real speedAhead) {
                                           return followAcceleration(who, gap, speedAhead);
                                       });
                waiveForLetIn(c, lane.gap);
                if (lane.gap.safe && landsInAMeeting(c, lane.gap, cls.length)) lane.gap.safe = false;
            }
            // PASSING (ADR-0715; MOBIL's incentive, Kesting, Treiber & Helbing 2007 eq. 4-5): my route is content with my
            // lane, I am rolling, and not in my destination's stretch. Held back by the car ahead, I weigh the lane beside
            // on each side: my acceleration there against here, less the braking I would put on the car I cut in front of
            // (times the politeness), leaning toward the kerb lane by the bias. With nobody ahead, only the kerb side is
            // weighed: the bias brings a passing car back. The best side whose gain beats the threshold, with a safe gap.
            else if (passingOn_ && lane.need.lanes == 0 && !t->waitToChange && c.speed >= kLaneChangeLeastSpeed &&
                     !inDestinationStretch) {
                const std::vector<engine::PathId> onlyMine;
                const Neighbour ahead = carAhead(*roads_, cars_, pathLists_, c.id, onlyMine, kPassLookAhead);
                const Real top = std::max(c.held.decided ? c.held.topSpeed : cls.topSpeed, c.speed);
                // (my acceleration behind a car `gap` ahead going `speed`; none: a free road, the look's length ahead)
                const auto mine = [&](bool found, Real gap, Real speed) {
                    return found ? followAcceleration(c, gap, speed) : followAcceleration(c, kPassLookAhead, top);
                };
                const Real here = mine(ahead.found(), ahead.gap, ahead.speed);
                Real bestGain = passThreshold_;
                for (int side = 0; side < 2; ++side) {
                    const bool towardKerb = side == 0;
                    if (!ahead.found() && !towardKerb) continue;
                    LaneGap g = findLaneGap(*roads_, cars_, pathLists_, c, cls.length, towardKerb, laneChangeBrake_,
                                            kerbwardPerpSign(ruleSet_.drivesOn), pathsBefore_,
                                            [&](const Car& who, Real gap, Real speedAhead) {
                                                return followAcceleration(who, gap, speedAhead);
                                            });
                    if (!g.target.valid() || !g.safe || landsInAMeeting(c, g, cls.length)) continue;
                    if (roads_->paths[g.target.index].length - g.targetAlong < kPassLeastRoom) continue;
                    const Car* there = g.ahead.valid() ? car(g.ahead) : nullptr;
                    Real gain = mine(there != nullptr, g.gapAhead, there ? there->speed : 0) - here;
                    // (the car I would cut in front of: its acceleration behind me, against behind the car ahead of me there)
                    if (const Car* follower = g.behind.valid() ? car(g.behind) : nullptr) {
                        const Real after = followAcceleration(*follower, g.gapBehind, c.speed);
                        const Real before = there ? followAcceleration(*follower, g.gapBehind + cls.length + g.gapAhead, there->speed)
                                                  : followAcceleration(*follower, kPassLookAhead, follower->speed + 1);
                        gain += passPoliteness_ * (after - before);
                    }
                    gain += towardKerb ? keepKerbBias_ : -keepKerbBias_;
                    if (gain > bestGain) {
                        bestGain = gain;
                        lane.gap = g;
                        lane.need.toward = towardKerb ? Across::TowardKerb : Across::TowardOffside;
                        lane.passing = true;
                        lane.gain = gain;
                    }
                }
                if (lane.passing) ++ds.lanes.passWanted;
            }
        }
        if (lanesLooked) {
            // ITS INDICATOR: on while it wants the lane beside with no safe gap, and must have it -- it waits for one, or
            // it has a last chance -- so a driver there may let it in.
            if (lane.need.onRoute && lane.need.lanes > 0 && lane.gap.target.valid() && !lane.gap.safe &&
                (lane.mustWait || lane.last.needed) &&
                (!lane.byChoice || !lane.last.needed || lane.last.metres < comeBackWithin_))
                ds.indicate = DecideSlot::Write::Set, ds.indicating = Indicating{lane.gap.target, lane.gap.targetAlong - c.along,
                                                                                 lane.need.toward == Across::TowardKerb, false};
            else if (const Indicating merge = mergeWait(c); merge.into.valid())
                ds.indicate = DecideSlot::Write::Set, ds.indicating = merge;
            else
                ds.indicate = DecideSlot::Write::Erase;
            // A CAR WANTING INTO MINE, ahead of my front: the one I let in already while it still indicates (zipper),
            // else the nearest within the distance I would leave it (its body and my following gap at my speed)
            const Real reach = cls.length + std::max(c.speed, Real(5)) * static_cast<Real>(personalValue(gapKept_, gapKeptHash_, t->person)) * 2;
            Real front = 0, rear = 0;
            const std::map<CarId, CarId>::const_iterator had = lettingIn_.find(c.id);
            // (only a car whose rear would be ahead of my front: one already level with me I cannot drop behind -- held
            // to it, I stood on the join's stretch while it gave way to me, both for good: #323)
            if (had != lettingIn_.end() && indicatedInto(had->second, c.path, &front, &rear) && rear > c.along) {
                lane.wantingIn = had->second;
                lane.wantingInGap = rear - c.along;
            } else {
                for (const std::pair<const CarId, Indicating>& ind : indicating_) {
                    if (ind.first == c.id || ind.second.into != c.path) continue;
                    if (!indicatedInto(ind.first, c.path, &front, &rear) || rear <= c.along || rear - c.along > reach) continue;
                    if (!lane.wantingIn.valid() || rear - c.along < lane.wantingInGap) {
                        lane.wantingIn = ind.first;
                        lane.wantingInGap = rear - c.along;
                    }
                }
            }
            p.laneSeen = true;
            view.laneChange = &lane;
        }
        // What it decides now it holds until its next turn to decide (#281: a bend's speed allows for that).
        view.decideInterval = static_cast<Real>(every) * step_;
        noticeFacts(view, facts_, wanted_, sc.noticed, sc.notice);
        const NoticedFact& arrived = sc.noticed[arrivedSlot_];
        if (arrived.present && arrived.yes) {
            p.arrived = true;
            ds.used = true;
            return;
        }
        decide(rules_, sc.noticed, ruleSet_, t->person, sc.decision);
        p.held.decided = true;
        if (p.laneSeen) {
            p.lane = lane;
            if (laneKind_ < sc.decision.intentions.size()) p.changeLane = sc.decision.intentions[laneKind_].given;
            if (letInKind_ < sc.decision.intentions.size()) p.letIn = sc.decision.intentions[letInKind_].given;
            if (p.letIn && lane.wantingIn.valid()) {
                const std::map<CarId, CarId>::const_iterator letting = lettingIn_.find(c.id);
                if (letting == lettingIn_.end() || letting->second != lane.wantingIn) ++ds.lanes.letIn;
                ds.letIn = DecideSlot::Write::Set;
                ds.lettingIn = lane.wantingIn;
            } else
                ds.letIn = DecideSlot::Write::Erase;
            if (gapKind_ < sc.decision.intentions.size()) p.dropBack = sc.decision.intentions[gapKind_].given;
            if (p.dropBack && lane.gap.blocker.valid() && lane.gap.target.valid()) {
                const std::map<CarId, DropBack>::const_iterator was = droppingBack_.find(c.id);
                if (was == droppingBack_.end() || was->second.behind != lane.gap.blocker) ++ds.lanes.droppedBack;
                ds.dropBack = DecideSlot::Write::Set;
                ds.droppingBack = DropBack{lane.gap.blocker, lane.gap.target, lane.gap.targetAlong - c.along};
            }
            else
                ds.dropBack = DecideSlot::Write::Erase;
        }
        if (thingsOn_ && p.thing.found) {
            for (const ActionAnswer& a : sc.decision.actions) p.horn = p.horn || (a.action != kNoAction && a.action == hornAction_);
            if (passKind_ < sc.decision.intentions.size()) p.pass = sc.decision.intentions[passKind_].given;
            if (wayKind_ < sc.decision.intentions.size()) p.anotherWay = sc.decision.intentions[wayKind_].given;
        }
        if (sc.decision.stop.given) {
            p.held.hasStop = true;
            p.held.stopAt = c.odometer + sc.decision.stop.distance;
            p.held.stopRule = sc.decision.stop.why.rule;
            // What the stop waits for: the place fact that gave it says (a give-way line waits for the car given way to).
            const RuleIndex r = sc.decision.stop.why.rule;
            const FactSlot slot = r < rules_.program.rules.size() ? rules_.program.rules[r].stopAt : kNoFact;
            if (slot < facts_.size()) {
                p.held.stopFor = facts_.at(slot).stopFor;
                // Giving way to a body already on the crossing point: a matter of space (issue #284; wait_graph.h).
                if (p.held.stopFor == StopFor::GivingWay && sc.noticed[slot].forABody) p.held.stopFor = StopFor::ForABody;
                if (givesWay(p.held.stopFor) || p.held.stopFor == StopFor::NoRoom)
                    p.held.stopCar = sc.noticed[slot].aboutCar;
            }
        }
        // The top speed to aim for: the rules' when it is below what the car can do, else the class's own.
        p.held.topSpeed = cls.topSpeed;
        p.held.topSpeedRule = kNoRule;
        if (sc.decision.topSpeed.given && sc.decision.topSpeed.speed < cls.topSpeed) {
            p.held.topSpeed = std::max(Real(0), sc.decision.topSpeed.speed);
            p.held.topSpeedRule = sc.decision.topSpeed.why.rule;
        }
        if (settings_.trace) {
            // The reasons behind what it will hold, copied out before the next driver's decision reuses sc.decision.
            if (p.held.hasStop) p.stopWhy = keepReason(sc.decision, sc.decision.stop.why);
            if (p.held.topSpeedRule != kNoRule) p.topSpeedWhy = keepReason(sc.decision, sc.decision.topSpeed.why);
        }
        ds.used = true;
}

// ...CARRIED OUT, in car order: the slots' plans to planned_, their counts summed, and the maps other drivers read written.
void Driving::applyDecisions() {
    engine::sim_phase::guard("Driving::applyDecisions");
    planned_.clear();
    for (std::size_t k = 0; k < decideSlots_.size(); ++k) {
        DecideSlot& ds = decideSlots_[k];
        if (!ds.used) continue;
        const CarId id = cars_[ds.p.record].id;
        if (ds.lookAheadsCut) {
            capCounts_.lookAheadsCut += ds.lookAheadsCut;
            capCounts_.lastLookAheadCut = id;
        }
        thingCounts_.seen += ds.things.seen;
        thingCounts_.atJunctions += ds.things.atJunctions;
        for (std::size_t c = 0; c < thingCounts_.crosswalkGiveWays.size(); ++c) thingCounts_.crosswalkGiveWays[c] += ds.things.crosswalkGiveWays[c];
        thingCounts_.crosswalkStandOffs += ds.things.crosswalkStandOffs;
        laneChangeCounts_.wanted += ds.lanes.wanted;
        laneChangeCounts_.passWanted += ds.lanes.passWanted;
        laneChangeCounts_.letIn += ds.lanes.letIn;
        laneChangeCounts_.droppedBack += ds.lanes.droppedBack;
        if (ds.indicate == DecideSlot::Write::Set) indicating_[id] = ds.indicating;
        else if (ds.indicate == DecideSlot::Write::Erase) indicating_.erase(id);
        if (ds.letIn == DecideSlot::Write::Set) lettingIn_[id] = ds.lettingIn;
        else if (ds.letIn == DecideSlot::Write::Erase) lettingIn_.erase(id);
        if (ds.dropBack == DecideSlot::Write::Set) droppingBack_[id] = ds.droppingBack;
        else if (ds.dropBack == DecideSlot::Write::Erase) droppingBack_.erase(id);
        planned_.push_back(std::move(ds.p));
    }
}

void Driving::plan() {
    std::chrono::steady_clock::time_point clock = std::chrono::steady_clock::now();
    findTripsOfRecords();
    if (junctionsOn_) announce();
    tickParts_.announce += lap(clock);
    const uint32_t every = settings_.decideEveryTicks(step_);   // the decide interval in ticks of this tick's length
    planned_.clear();
    if (thingsOn_) crosswalkPeople_.fill(things_, model_ ? model_->crosswalks.size() : 0);   // (ADR-0452)
    // WHAT DRIVERS SEE IN THEIR WAY (things.h): the host's things, and every car nobody here drives standing on a lane --
    // a wreck, a car left in the road -- as things.h always named them (sitting 7). A driver follows one to a stop as a
    // car ahead, and as a thing honks, goes round it where there is room, or after waiting finds another way past (a car
    // left parked just past a junction stood the queue behind it for good: #326). Numbered apart from the host's things.
    seenThings_.clear();
    if (thingsOn_) {
        seenThings_ = things_;
        for (const Car& c : cars_) {
            if (c.driven || !c.path.valid() || c.path.index >= roads_->paths.size() ||
                c.vehicleClass >= vehicleClasses_.size() || roads_->paths[c.path.index].kind != engine::PathKind::Lane)
                continue;
            const CarPose pose = carPose(*roads_, vehicleClasses_, ruleSet_, c);
            RoadThing th;
            th.id = kCarThingBit | c.id.index;
            th.at = engine::Vec2((pose.front.x + pose.rear.x) * Real(0.5), (pose.front.z + pose.rear.z) * Real(0.5));
            th.halfAcross = vehicleClasses_.at(c.vehicleClass).width * Real(0.5);
            seenThings_.push_back(th);
        }
        // (each thing measured once against the paths beside it, for the widest driver's reach: things.h onPath, #395;
        // only the paths near a driver who looks along lanes for things -- every other path is looked along the old way)
        Real widestHalf = 0;
        for (const VehicleClass& cls : vehicleClasses_.all()) widestHalf = std::max(widestHalf, cls.width * Real(0.5));
        driversAt_.clear();
        for (const Car& c : cars_)
            if (c.driven && c.path.valid() && c.path.index < roads_->paths.size() &&
                c.vehicleClass < vehicleClasses_.size())
                driversAt_.push_back(roads_->pointAt(c.path, c.along));
        seenThingGrid_.build(seenThings_, *roads_, widestHalf + passClearance_, &driversAt_, kThingListsAround);
        tickParts_.thingsIndex += seenThingGrid_.lastIndexMs();
        tickParts_.thingsLists += seenThingGrid_.lastListsMs();
        tickParts_.thingsSeen += seenThings_.size();
    }
    tickParts_.things += lap(clock);
    // THE DRIVERS DUE TO DECIDE, each on its own on the job pool (ADR-0566, sim_phase.h): what it reads -- the cars, their
    // lists, the trips' routes and plans, the board, the resolver, the things -- is not written while they decide; what
    // it would write is its own slot, and what other drivers read (who is indicating, letting in, dropping back) is
    // carried out after them all, in car order (applyDecisions). So each driver reads the others' indicators as they
    // stood when the tick's decisions began.
    dueToDecide_.clear();
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        const Car& c = cars_[i];
        const Trip* t = trips_.get(tripOfRecord_[i]);
        if (!c.driven || !t || c.vehicleClass >= vehicleClasses_.size()) continue;
        if (c.held.decided && tickCount_ % every != c.id.index % every &&
            !std::binary_search(decideNext_.begin(), decideNext_.end(), c.id))
            continue;
        dueToDecide_.push_back(i);
    }
    decideSlots_.assign(dueToDecide_.size(), DecideSlot{});
    for (std::size_t k = 0; k < dueToDecide_.size() && thingsOn_; ++k) {   // (the maps' entries made before the phase)
        const CarId id = cars_[dueToDecide_[k]].id;
        decideSlots_[k].watch = &watch_[id];
        decideSlots_[k].crosswalkWas = &crosswalkOf_[id];
    }
    tickParts_.due += lap(clock);
    tickParts_.decided += dueToDecide_.size();
    engine::sim_phase::decide(static_cast<int>(dueToDecide_.size()), [this](int k) {
        decideCar(dueToDecide_[static_cast<std::size_t>(k)], decideSlots_[static_cast<std::size_t>(k)]);
    });
    tickParts_.decide += lap(clock);
    applyDecisions();

    decideNext_.clear();
    for (Planned& p : planned_) {
        Car& c = cars_[p.record];
        Trip* t = trips_.get(p.trip);
        if (p.arrived) {
            // Undriven from here on; its speed (a crawl at most) is set to rest by the move step, which writes the
            // copy the other cars read next tick.
            queueEvent(EventKind::Parked, c.id, p.trip, t->person);
            if (t->pullInOffset != 0) {
                // In its kerb space: the curve is driven to within the arrival distance of its end, which is flat
                // there, so what is left of it is a centimetre or so; it stands on the space's line from now.
                const std::map<CarId, LaneMove>::iterator m = laneMoves_.find(c.id);
                if (t->pullInBegun && !t->pullInMissed) {
                    if (m != laneMoves_.end() && m->second.kerb) {   // (gone already: driven to its very end)
                        c.offset = m->second.to;
                        c.offsetRearLag = 0;
                        laneMoves_.erase(m);
                    }
                    inSpace_.insert(c.id);
                    ++kerbMoveCounts_.pulledIn;
                } else {
                    ++kerbMoveCounts_.stoppedInLane;
                }
            }
            ++tripTimes_.arrived;
            tripTimes_.seconds += static_cast<double>(tickCount_ - t->beganAtTick) * step_;
            tripTimes_.freeFlowSeconds += t->plannedSeconds;
            tripTimes_.metres += t->plannedMetres;
            if (t->plannedSeconds > 0) {
                const std::pair<double, double> took(static_cast<double>(tickCount_ - t->beganAtTick) * step_, t->plannedSeconds);
                if (recentTrips_.size() < kRecentTrips) recentTrips_.push_back(took);
                else recentTrips_[recentNext_] = took;
                recentNext_ = (recentNext_ + 1) % kRecentTrips;
            }
            c.driven = false;
            c.held = HeldAnswers();
            c.binding = Binding();
            tripOfCar_.erase(c.id);
            trips_.erase(p.trip);
            continue;
        }
        // A stop on a lane to give way (issue #284), counted as it begins: the stop the car now holds, not before.
        if (p.verdict.onALane && p.held.hasStop && givesWay(p.held.stopFor) &&
            !(c.held.hasStop && givesWay(c.held.stopFor)))
            ++planCounts_.gaveWayOnALane;
        c.held = p.held;
        t->junctions = p.junctions;
        notePlanUpdate(p.planUpdate, c.id, *t, t->junctions);
        applyVerdict(p.verdict, p.lineIn, c, *t);
        if (roomOn_) askForRoom(t->junctions, p.roomAsk, p.roomAskInside, tickCount_);
        t->way = std::move(p.way);
        t->wayAt = 0;
        t->wayEnds = p.wayEnds;
        t->legReached = p.legReached;
        if (settings_.trace) {
            t->trace.heldStop = p.stopWhy;
            t->trace.heldTopSpeed = p.topSpeedWhy;
            t->trace.lane = laneWords(p.lane, *t);
        }
        // ITS LANE (sitting 5): over into the lane beside, or, past its last chance, routed again from the one it is in
        if (p.laneSeen) changeLanes(c, *t, p);
        // DRIVEN ON to the lane past the junction it missed its turn at (ADR-0700): routed again from there
        if (t->driveOnTo.valid() && sameSection(c.path, t->driveOnTo)) droveOnArrived(c, *t);
        // Refused room for long at the junction it waits at: it asks for another way (issue #284). Visited in car order,
        // after its own decision is applied; a route found changes only this car's trip.
        if (roomOn_) askAnotherWay(c, *t);
        // WHAT IT DECIDED ABOUT THE THING IN ITS WAY (ADR-0451): a horn, once for each thing; going round it; another way.
        if (thingsOn_ && p.thing.found) {
            ThingWatch& w = watch_[c.id];
            if (p.horn && !w.honked) {
                w.honked = true;
                horns_.push_back(c.id);
                ++thingCounts_.horns;
            }
            if (p.pass && p.thing.roomToPass && !w.passing) {
                w.passing = true;
                w.passOffset = p.thing.passOffset;
                w.passEnd = c.odometer + std::max(Real(0), p.thing.distance) + 2 * p.thing.halfAcross +
                            vehicleClasses_.at(c.vehicleClass).length + passClearance_;
                ++thingCounts_.swerves;
            }
            if (p.anotherWay && w.askedAnotherWayTick == 0) {
                w.askedAnotherWayTick = tickCount_;
                askAnotherWayRound(c, *t, p.thing);
            }
        }
    }
    tickParts_.apply += lap(clock);
}

// MOVE: every driven car's new speed from its held answers and a fresh look at the car ahead (act.h), then along its
// held way. Reads cars_ (the state at the start of the step), writes carsNext_; the two then swap.
void Driving::move(Real dt) {
    findTripsOfRecords();
    carsNext_ = cars_;
    const uint32_t every = settings_.decideEveryTicks(dt);
    const Real reaction = reactionTime(static_cast<Real>(every) * dt, dt);

    for (std::size_t i = 0; i < cars_.size(); ++i) {
        const Car& c = cars_[i];
        Trip* t = trips_.get(tripOfRecord_[i]);
        if (!c.driven) {
            // Nobody drives it: it stands (a car that has just arrived comes to rest from its last crawl).
            if (c.speed != 0) leaveParked(carsNext_[i]);
            continue;
        }
        if (!t || !c.held.decided || c.vehicleClass >= vehicleClasses_.size()) continue;
        const VehicleClass& cls = vehicleClasses_.at(c.vehicleClass);
        const std::vector<engine::PathId>& way = t->way.paths;
        const bool onWay = t->wayAt < way.size() && way[t->wayAt] == c.path;

        // The way from the car's front on, and how far it is to its end.
        pathsAfter_.clear();
        Real toEnd = roads_->paths[c.path.index].length - c.along;
        if (onWay) {
            for (std::size_t k = t->wayAt + 1; k < way.size(); ++k) {
                pathsAfter_.push_back(way[k]);
                toEnd += roads_->paths[way[k].index].length;
            }
        }

        // What is ahead: the car ahead (looked at afresh), the place to stop by it holds, the end of its way.
        Obstacle ahead[kMaxObstacles];
        std::size_t count = 0;
        Neighbour n = carAhead(*roads_, cars_, pathLists_, c.id, pathsAfter_, toEnd);
        // LETTING IN (sitting 5): the car I let in is kept behind as if already ahead in my lane, until it is across
        if (const std::map<CarId, CarId>::iterator li = lettingIn_.find(c.id); li != lettingIn_.end()) {
            Real front = 0, rear = 0;
            if (!indicatedInto(li->second, c.path, &front, &rear) || front <= c.along) {
                lettingIn_.erase(li);
            } else if (!n.found() || rear - c.along < n.gap) {
                n.car = li->second;
                n.gap = rear - c.along;
                const Car* other = car(li->second);
                n.speed = other ? other->speed : Real(0);
            }
        }
        // DROPPING BACK (sitting 5): behind the car in the lane beside that closes my gap, where its rear is in my lane;
        // while it is level with me or behind, no faster than it less kDropBackBelow, so that it passes
        Real dropBackTop = kNever;
        if (const std::map<CarId, DropBack>::iterator db = droppingBack_.find(c.id); db != droppingBack_.end()) {
            const Car* other = car(db->second.behind);
            if (!other || other->vehicleClass >= vehicleClasses_.size() ||
                (other->path != db->second.into && other->besidePath != db->second.into)) {
                droppingBack_.erase(db);
            } else {
                const Real theirAlong = other->path == db->second.into ? other->along : other->along + other->besideShift;
                const Real rearHere = theirAlong - vehicleClasses_.at(other->vehicleClass).length - db->second.shift;
                if (rearHere > c.along) {
                    if (!n.found() || rearHere - c.along < n.gap) {
                        n.car = other->id;
                        n.gap = rearHere - c.along;
                        n.speed = other->speed;
                    }
                } else if (other->speed > kDropBackBelow) {
                    dropBackTop = other->speed - kDropBackBelow;
                }
            }
        }
        if (n.found()) {
            Obstacle& o = ahead[count++];
            o.kind = Limit::CarAhead;
            o.distance = n.gap;
            o.speed = n.speed;
            o.car = n.car;
            const Car* other = findCar(cars_, pathLists_, n.car);
            o.hardestBrake = other && other->vehicleClass < vehicleClasses_.size()
                                 ? vehicleClasses_.at(other->vehicleClass).hardestBrake
                                 : Real(0);
        }
        // MOVING ACROSS (sitting 5): part of it is still in the lane it leaves, so it keeps behind the car ahead there too
        if (c.besidePath.valid()) {
            Neighbour old;
            const Real there = c.along + c.besideShift;   // (my front, along the lane I leave)
            for (const PathEntry& e : pathLists_.on(c.besidePath)) {
                if (e.car == c.id || e.rear < there) continue;
                if (!old.found() || e.rear - there < old.gap) {
                    old.car = e.car;
                    old.gap = e.rear - there;
                }
            }
            if (old.found()) {
                const Car* other = findCar(cars_, pathLists_, old.car);
                Obstacle& o = ahead[count++];
                o.kind = Limit::CarAhead;
                o.distance = old.gap;
                o.speed = other ? other->speed : Real(0);
                o.car = old.car;
                o.hardestBrake = other && other->vehicleClass < vehicleClasses_.size()
                                     ? vehicleClasses_.at(other->vehicleClass).hardestBrake
                                     : Real(0);
            }
        }
        if (c.held.hasStop) {
            Obstacle& o = ahead[count++];
            o.kind = Limit::Stop;
            o.distance = static_cast<Real>(c.held.stopAt - c.odometer);
            o.rule = c.held.stopRule;
            o.car = c.held.stopCar;
            o.stopFor = c.held.stopFor;
        }
        {
            Obstacle& o = ahead[count++];
            o.kind = Limit::WayEnd;
            o.distance = toEnd;
            o.hardOnly = !(onWay && t->wayEnds);
        }

        Follower f;
        f.speedUp = cls.speedUp;
        f.brake = cls.brake;
        f.hardestBrake = cls.hardestBrake;
        f.gapKept = static_cast<Real>(personalValue(gapKept_, gapKeptHash_, t->person));
        f.standstillGap = standstillGap_;
        f.anticipation = anticipation_;
        const StepOutcome step = stepSpeed(f, c.speed, std::min(c.held.topSpeed, dropBackTop), c.held.topSpeedRule, ahead, count, dt,
                                           reaction);

        Car& out = carsNext_[i];
        out.acceleration = step.acceleration;
        out.binding = step.binding;
        // GOING ROUND SOMETHING (ADR-0451): back on its line once past it; a lane car eases sideways to the offset its
        // driver means to drive at
        // MOVING ACROSS INTO THE LANE BESIDE (sitting 5): the same easing onto the new lane's line, at the pace that
        // takes lane_change_seconds; listed in both lanes until it is there
        const std::map<CarId, LaneMove>::const_iterator moving = laneMoves_.find(c.id);
        const bool crossing = moving != laneMoves_.end() && !moving->second.frontDone;
        if (thingsOn_ && !crossing) {
            Real target = 0, pace = kSwerveSideSpeed;
            if (thingsOn_) {
                const std::map<CarId, ThingWatch>::iterator wi = watch_.find(c.id);
                if (wi != watch_.end() && wi->second.passing) {
                    if (c.odometer >= wi->second.passEnd) wi->second.passing = false;
                    else target = wi->second.passOffset;
                }
            }
            if (out.offset != target) {
                const Real most = pace * dt;
                out.offset = std::fabs(target - out.offset) <= most ? target : out.offset + (target > out.offset ? most : -most);
            }
        }
        out.speed = step.speed;

        // Along the way: carry what remains past the end of a path onto the next, as many times as it takes. The end
        // of the way is a wall; the hard limit keeps the car short of it, so stopping there is only ever rounding (or
        // a stop the hardest braking could not make).
        // (its speed is along the line it drives: offset from its lane's line on a bend, that line is longer or shorter
        // than the lane by the bend -- a move across, a swerve -- so its front goes along the lane by that much less or more)
        Real perLaneMetre = 1;
        if ((changingLanes() || moving != laneMoves_.end()) && std::fabs(c.offset) > kOffsetOnLine) {
            const Real len = roads_->paths[c.path.index].length;
            const Real a0 = std::clamp(c.along, Real(0), len), a1 = std::min(len, a0 + 1), back = a1 > a0 ? a0 : std::max(Real(0), a0 - 1);
            const Real k = kerbwardPerpSign(ruleSet_.drivesOn) * c.offset;
            const Real from = back < a0 ? back : a0, to = back < a0 ? a0 : a1;
            const engine::Vec2 p0 = roads_->pointAt(c.path, from) + engine::perp(roads_->directionAt(c.path, from)) * k;
            const engine::Vec2 p1 = roads_->pointAt(c.path, to) + engine::perp(roads_->directionAt(c.path, to)) * k;
            const Real lane = to - from, line = (p1 - p0).length();
            if (lane > 0 && line > 0) perLaneMetre = line / lane;
        }
        Real along = c.along + step.speed * dt / perLaneMetre;
        Real moved = step.speed * dt / perLaneMetre;
        engine::PathId path = c.path;
        std::size_t at = t->wayAt;
        std::array<engine::PathId, kMaxTrail> crossed;   // the paths passed this step, latest first (the last few)
        std::size_t crossedCount = 0;
        while (along > roads_->paths[path.index].length) {
            const Real length = roads_->paths[path.index].length;
            if (!onWay || at + 1 >= way.size()) {
                moved -= along - length;
                along = length;
                break;
            }
            along -= length;
            // Keep the latest kMaxTrail paths crossed: shift the older ones back.
            for (std::size_t k = std::min(crossedCount, kMaxTrail - 1); k > 0; --k) crossed[k] = crossed[k - 1];
            crossed[0] = path;
            crossedCount = std::min(crossedCount + 1, kMaxTrail);
            ++at;
            path = way[at];
        }
        out.path = path;
        out.along = along;
        out.odometer = c.odometer + moved;
        if (path != c.path) {   // (the old lane ended where its own did)
            out.besidePath = engine::PathId();
            out.besideShift = 0;
        }
        // MOVING ACROSS INTO THE LANE BESIDE (sitting 5): the S-curve by the distance covered; listed in both lanes
        // until it is on the new one's line
        out.offsetRearLag = 0;
        if (const std::map<CarId, LaneMove>::iterator m = laneMoves_.find(c.id); m != laneMoves_.end()) {
            const Real travelled = static_cast<Real>(out.odometer - m->second.startOdometer);
            if (!m->second.frontDone) {
                out.offset = laneMoveOffset(m->second, travelled);
                if (travelled >= m->second.length - kMoveDoneWithin) {
                    out.offset = m->second.to;
                    out.besidePath = engine::PathId();
                    out.besideShift = 0;
                    m->second.frontDone = true;
                    if (!m->second.kerb) ++laneChangeCounts_.finished;
                    else if (m->second.to == 0) ++kerbMoveCounts_.pulledOut;
                }
            }
            // (the rear on the same curve a body length behind: the car points along its path across, as a car steered
            // over does, rather than sliding square; drawn only)
            const Real body = vehicleClasses_.at(c.vehicleClass).length;
            out.offsetRearLag = laneMoveRearOffset(m->second, travelled, body) - out.offset;
            if (m->second.frontDone && travelled - body >= m->second.length) {
                out.offsetRearLag = 0;
                laneMoves_.erase(m);
            }
        }
        // PULLING INTO A KERB SPACE AT THE END (sitting 5): once the destination is as near as the move across and a body
        // length after it, the car moves across on the same curve, so it comes to rest at its destination standing
        // straight in the space. Begun too near (the trip began there, or a move out of a space was still under way): it
        // ends in the lane.
        if (t->pullInOffset != 0 && !t->pullInBegun && onWay) {
            Real toDestination = -1, before = -out.along;
            for (std::size_t k = at; k < way.size(); ++k) {
                if (way[k] == t->destination.path) {
                    toDestination = before + t->destination.along;
                    break;
                }
                before += roads_->paths[way[k].index].length;
            }
            const Real shortest = laneMoveShortest(t->pullInOffset - out.offset, cls.tightestTurnRadius);
            const std::map<CarId, LaneMove>::iterator last = laneMoves_.find(c.id);
            const bool busy = last != laneMoves_.end() && !last->second.frontDone;
            if (toDestination >= 0 && toDestination <= std::max(shortest, out.speed * laneChangeSeconds_) + cls.length) {
                const Real length = toDestination - cls.length;
                if (length >= shortest / kMoveMargin && !busy) {
                    LaneMove move;
                    move.from = out.offset;
                    move.to = t->pullInOffset;
                    move.kerb = true;
                    move.startOdometer = out.odometer;
                    move.length = length;
                    if (last != laneMoves_.end()) {   // (the rear still finishing the move out of a space)
                        move.carryFrom = last->second.from - last->second.to;
                        move.carryStart = last->second.startOdometer;
                        move.carryLength = last->second.length;
                    }
                    laneMoves_[c.id] = move;
                    t->pullInBegun = true;
                } else if (length < shortest / kMoveMargin) {
                    t->pullInBegun = true;
                    t->pullInMissed = true;
                }
            }
        }
        if (onWay) t->wayAt = static_cast<uint32_t>(at);

        // The trail: the paths just passed, latest first, then the old trail; only those the body still reaches.
        std::array<engine::PathId, kMaxTrail> trail;
        std::size_t trailCount = 0;
        for (std::size_t k = 0; k < crossedCount && trailCount < kMaxTrail; ++k) trail[trailCount++] = crossed[k];
        for (std::size_t k = 0; k < c.trailCount && trailCount < kMaxTrail; ++k) trail[trailCount++] = c.trail[k];
        out.trail = trail;
        out.trailCount = static_cast<uint8_t>(trailCount);
        const Body body = layBody(*roads_, out, cls.length);
        out.trailCount = static_cast<uint8_t>(body.count > 0 ? body.count - 1 : 0);
        if (body.unplaced > 0) {
            // The body lies on more paths than the trail holds. The lists then extend its oldest piece back by the rest
            // (rebuildPathLists), so followers stay clear of all of it; counted, never silent.
            ++capCounts_.tailsOffTrail;
            capCounts_.lastTailOffTrail = c.id;
        }
        for (std::size_t k = out.trailCount; k < kMaxTrail; ++k) out.trail[k] = engine::PathId();

        // THE TRACE: a new entry only when what limits the car changed (or its trip's first). Only written, never read
        // by the tick.
        if (settings_.trace) {
            const TraceEntry* last = t->trace.latest();
            if (!last || last->binding != out.binding) {
                TraceEntry e;
                e.tick = tickCount_ + 1;
                e.seconds = clockSeconds_ + dt;
                e.binding = out.binding;
                e.speed = out.speed;
                e.path = out.path;
                e.along = out.along;
                if (out.binding.by == Limit::Stop && out.binding.rule == t->trace.heldStop.rule)
                    e.why = t->trace.heldStop;
                else if (out.binding.by == Limit::TopSpeed && out.binding.rule != kNoRule &&
                         out.binding.rule == t->trace.heldTopSpeed.rule)
                    e.why = t->trace.heldTopSpeed;
                else
                    e.why.rule = out.binding.rule;
                t->trace.add(e);
            }
        }
    }

    cars_.swap(carsNext_);
    rebuildPathLists(*roads_, vehicleClasses_, cars_, pathLists_);
}

void Driving::setVehicleClasses(VehicleClasses classes) {
    vehicleClasses_ = std::move(classes);
    routeClasses_.clear();
    routeNotes_.clear();
    classParts_.clear();
    if (roads_) {
        for (const VehicleClass& c : vehicleClasses_.all())
            routeClasses_.push_back(bindRouteClass(*roads_, c, &routeNotes_));
        rebuildPathLists(*roads_, vehicleClasses_, cars_, pathLists_);
        closeTurnsForRoom();
    }
    refreshClassParts();   // (routes keep a pointer to their class's parts: made again only when the moves change)
}

Route Driving::routeFor(const Car& c, const PathPoint& to, bool exactLane) const {
    return routeFromWhereItIs(c, routeClass(c.vehicleClass, exactLane), to);
}

// A ROUTE FROM WHERE A PLACED CAR'S FRONT IS: as `cls` finds it, unless its first move across does not fit in what is
// left of the lane it stands on (a car at rest at a junction's line, its new way beginning in the lane beside: it could
// never move over, and stood at the end of its way for good -- the near tier's road block, lane changes on). Then a way
// keeping its lane to the end of this stretch, when there is one; otherwise the first, as it was.
Route Driving::routeFromWhereItIs(const Car& c, RouteClass cls, const PathPoint& to, const SectionSeconds* live) const {
    if (!model_) return Route();
    PathPoint front;
    front.path = c.path;
    front.along = c.along;
    Route route = findRoute(*model_, routeBounds_, cls, front, to, live);
    if (!route.found || !changingLanes() || cls.keepLaneAtStart || c.path.index >= roads_->paths.size()) return route;
    const LanesToCross need = lanesToCross(route, c.path, 0);
    const engine::Path& lane = roads_->paths[c.path.index];
    const Real shortest = laneMoveShortest(lane.width, vehicleClasses_.at(c.vehicleClass).tightestTurnRadius);
    if (need.inLeg == 0 || lane.length - c.along >= static_cast<Real>(need.inLeg) * shortest) return route;
    cls.keepLaneAtStart = true;
    Route inLane = findRoute(*model_, routeBounds_, cls, front, to, live);
    return inLane.found ? inLane : route;
}

Route Driving::routeBetween(uint32_t vehicleClass, const PathPoint& from, const PathPoint& to) const {
    if (!model_) return Route();
    return findRoute(*model_, routeBounds_, routeClass(vehicleClass), from, to);
}

std::vector<std::string> Driving::busLineProblems(uint32_t vehicleClass) const {
    std::vector<std::string> out;
    if (!model_) return out;
    for (const engine::ModelBusLine& line : model_->busLines) {
        std::vector<PathPoint> at(line.calls.size());
        bool placed = true;
        for (std::size_t i = 0; i < line.calls.size(); ++i) {
            const engine::ModelBusStop& stop = model_->stopOf(line, i);
            const engine::KerbLanePlace k = model_->busStopLane(stop);
            if (!k.valid()) {
                out.push_back("bus line " + line.id + ", stop " + stop.id + ": no kerb lane beside it for its bus to pull into");
                placed = false;
                continue;
            }
            at[i].path = k.path;
            at[i].along = k.along;
            if (!model_->busStopWalk(stop).valid())
                out.push_back("bus line " + line.id + ", stop " + stop.id + ": no walk beside it for its people to wait on");
        }
        if (!placed) continue;
        // the legs: each stop to the next, and the last round to the first
        std::vector<std::pair<std::size_t, std::size_t>> legs;
        for (std::size_t i = 0; i < line.calls.size(); ++i) legs.push_back({i, (i + 1) % line.calls.size()});
        for (const std::pair<std::size_t, std::size_t>& leg : legs) {
            const Route r = routeBetween(vehicleClass, at[leg.first], at[leg.second]);
            if (!r.found)
                out.push_back("bus line " + line.id + ": no route for its buses from stop " + model_->stopOf(line, leg.first).id + " to stop " +
                              model_->stopOf(line, leg.second).id + " (" + r.whyWords + ")");
        }
    }
    return out;
}

void Driving::queueEvent(EventKind kind, CarId car, TripId trip, PersonId person) {
    Event e;
    e.kind = kind;
    e.car = car;
    e.trip = trip;
    e.person = person;
    e.tick = tickCount_;
    events_.push_back(e);
}

Car* Driving::findPlaced(CarId id) {
    std::vector<Car>::iterator it =
        std::lower_bound(cars_.begin(), cars_.end(), id, [](const Car& c, CarId want) { return c.id < want; });
    return it != cars_.end() && it->id == id ? &*it : nullptr;
}

const Car* Driving::car(CarId id) const {
    std::vector<Car>::const_iterator it =
        std::lower_bound(cars_.begin(), cars_.end(), id, [](const Car& c, CarId want) { return c.id < want; });
    return it != cars_.end() && it->id == id ? &*it : nullptr;
}


const ThingAhead* Driving::thingAhead(CarId car) const {
    const std::map<CarId, ThingWatch>::const_iterator w = watch_.find(car);
    return w != watch_.end() ? &w->second.last : nullptr;
}

Real Driving::passOffset(CarId car) const {
    const std::map<CarId, ThingWatch>::const_iterator w = watch_.find(car);
    return w != watch_.end() && w->second.passing ? w->second.passOffset : Real(0);
}

// ANOTHER WAY ROUND A THING THAT STANDS (ADR-0451): a way from where the car is that does not use the path the thing
// stands on (closed for this one search). None (the thing stands on the car's own path, or nothing else leads there):
// it keeps its way and waits.
// Whether two paths are lanes of one section (a path is in its own).
bool Driving::sameSection(engine::PathId a, engine::PathId b) const {
    if (a == b) return true;
    if (!roads_ || !a.valid() || !b.valid() || a.index >= roads_->paths.size() || b.index >= roads_->paths.size()) return false;
    const engine::SectionId sa = roads_->paths[a.index].section, sb = roads_->paths[b.index].section;
    return sa.valid() && sa == sb;
}

// HOW HARD A CAR WOULD ACCELERATE following something `gap` metres ahead going at `speedAhead`: its own driver's
// following (act.h easingAcceleration, the IDM), with its class and its driver's personal gap. A car nobody drives is
// read with the usual gap. (MOBIL's safety criterion asks it of the car that would be behind a lane change.)
Real Driving::followAcceleration(const Car& who, Real gap, Real speedAhead) const {
    if (who.vehicleClass >= vehicleClasses_.size()) return 0;
    const VehicleClass& cls = vehicleClasses_.at(who.vehicleClass);
    PersonId person = 0;
    if (const std::map<CarId, TripId>::const_iterator ti = tripOfCar_.find(who.id); ti != tripOfCar_.end())
        if (const Trip* t = trips_.get(ti->second)) person = t->person;
    Follower f;
    f.speedUp = cls.speedUp;
    f.brake = cls.brake;
    f.hardestBrake = cls.hardestBrake;
    f.gapKept = static_cast<Real>(personalValue(gapKept_, gapKeptHash_, person));
    f.standstillGap = standstillGap_;
    f.anticipation = anticipation_;
    const Real top = who.driven && who.held.decided ? who.held.topSpeed : cls.topSpeed;
    return easingAcceleration(f, who.speed, std::max(top, who.speed), gap, speedAhead);
}

// A CAR'S LANE, after its decision (sitting 5). Its rules said "change" and the gap beside is safe: it moves into the
// lane beside where it is -- its front at the same share of that lane's length -- still on its old line (an offset
// from the new lane's), listed in both lanes, and eases across in the move step. No gap before its last chance, and
// none to wait for without standing in a through lane: it carries on in its own lane, routed again from there.
// WHERE ANOTHER PATH MEETS THE LANE I WOULD MOVE INTO (a ramp's lane joining it, a lane crossing it): I do not move
// across into that stretch while a car on the other path is announced to be on it before I would be clear of it -- it
// may no longer be able to stop for me (UK Highway Code rule 133: do not change lane where that would make another driver
// change course or speed). Read off this tick's board, by the comfortable gap a driver decides to go into a meeting by.
// (The 20-minute lab: a car moved across into a lane 30 m from where a ramp joined it, 0.4 s ahead of the ramp's car,
// which could no longer stop; they overlapped by 1.8 m.)
// WAITING TO MERGE (sitting 5, the zipper at a merge, #323): a car held to give way within kMergeWaitWithin of where its
// lane joins another out on the road (a ramp's lane into its host's) shows the drivers there that it wants in, as a car
// wanting the lane beside does: its front projected onto their lane along the join's matched stretch. A driver there
// may let it in (the rule "let in"): it keeps behind that projected rear, and the waiting car, seeing it hold back for
// it, does not give way to it (GiveWayInputs::lettingIn). Without it a queue crawling along the host lane never left a
// gap and the ramp's car waited for good (the 20-minute lab: 836 s).
Driving::Indicating Driving::mergeWait(const Car& c) const {
    Indicating none;
    if (!c.held.hasStop || !givesWay(c.held.stopFor) || !c.path.valid() || c.path.index >= roads_->paths.size()) return none;
    if (static_cast<Real>(c.held.stopAt - c.odometer) > kMergeWaitWithin) return none;
    const engine::Path& p = roads_->paths[c.path.index];
    for (uint32_t x = p.crossings.first; x < p.crossings.end() && x < roads_->pathCrossings.size(); ++x) {
        const engine::CrossingPoint& rec = roads_->crossings[roads_->pathCrossings[x].index];
        if (rec.otherSide != engine::OtherSide::Path || rec.meeting != engine::Meeting::Join || rec.junction.valid()) continue;
        const bool mineIsA = rec.a == c.path;
        const Real myFrom = mineIsA ? rec.aFrom : rec.otherFrom, myTo = mineIsA ? rec.aTo : rec.otherTo;
        const Real theirFrom = mineIsA ? rec.otherFrom : rec.aFrom, theirTo = mineIsA ? rec.otherTo : rec.aTo;
        if (c.along > myTo || myFrom - c.along > kMergeWaitWithin) continue;   // (past it, or not near it)
        const Real scale = myTo > myFrom ? (theirTo - theirFrom) / (myTo - myFrom) : Real(1);
        Indicating in;
        in.into = mineIsA ? rec.otherPath() : rec.a;
        in.shift = theirFrom + (c.along - myFrom) * scale - c.along;
        in.merging = true;
        return in;
    }
    return none;
}

bool Driving::mayGoOnto(CarId car, engine::PathId from, engine::PathId onto) const {
    const Trip* t = trip(tripOf(car));
    if (!t) return true;
    const std::vector<engine::PathId>& ways = t->way.paths;
    for (std::size_t i = t->wayAt; i + 1 < ways.size(); ++i)
        if (ways[i] == from) return ways[i + 1] == onto;
    return true;
}

int Driving::signalSide(CarId car) const {
    bool towardKerb = false;
    if (const std::map<CarId, LaneMove>::const_iterator m = laneMoves_.find(car);
        m != laneMoves_.end() && !m->second.frontDone && m->second.from != m->second.to)
        towardKerb = m->second.to > m->second.from;   // (offsets from the new lane's line, + toward the kerb)
    else if (const std::map<CarId, Indicating>::const_iterator i = indicating_.find(car);
             i != indicating_.end() && !i->second.merging)
        towardKerb = i->second.towardKerb;
    else
        return 0;
    // (the kerb is the driver's left where traffic drives on the left)
    return towardKerb == (ruleSet_.drivesOn == DrivesOn::Left) ? -1 : 1;
}

bool Driving::indicatedInto(CarId who, engine::PathId into, Real* front, Real* rear) const {
    const std::map<CarId, Indicating>::const_iterator ind = indicating_.find(who);
    if (ind == indicating_.end() || ind->second.into != into) return false;
    const Car* other = car(who);
    if (!other || other->vehicleClass >= vehicleClasses_.size()) return false;
    *front = other->along + ind->second.shift;
    *rear = *front - vehicleClasses_.at(other->vehicleClass).length;
    return true;
}

bool Driving::landsInAMeeting(const Car& c, const LaneGap& gap, Real length) const {
    if (!gap.target.valid() || gap.target.index >= roads_->paths.size()) return false;
    const engine::Path& lane = roads_->paths[gap.target.index];
    const Real speed = std::max(c.speed, Real(1));
    const Real rear = gap.targetAlong - length;
    const Real gapNeeded = junctionNumbers_.gapComfortable;
    for (uint32_t x = lane.crossings.first; x < lane.crossings.end(); ++x) {
        const engine::CrossingId id = roads_->pathCrossings[x];
        const engine::CrossingPoint& cp = roads_->crossings[id.index];
        if (cp.otherSide != engine::OtherSide::Path) continue;
        const bool mineIsA = cp.a == gap.target;
        const Real from = mineIsA ? cp.aFrom : cp.otherFrom, to = mineIsA ? cp.aTo : cp.otherTo;
        if (to < rear) continue;   // behind me there
        const Real arrive = std::max(Real(0), from - gap.targetAlong) / speed;
        if (arrive > junctionNumbers_.lookAheadTime) continue;
        const Real clear = (to - rear) / speed;
        const engine::PathId other = mineIsA ? cp.otherPath() : cp.a;
        for (const Announcement& a : board_.on(id)) {
            if (a.who == c.id.index || a.onPath != other) continue;
            if (a.arriveIn < clear + gapNeeded && a.clearIn + gapNeeded > arrive) return true;
        }
    }
    return false;
}

// LET IN, SO GO (the zipper's other half): the gap beside is refused only for the car behind in it, and that car has
// stopped to let ME in. It is holding for me and will not come on, so its braking is no question: the gap is safe while
// we do not overlap. Without this the two waited for each other for good -- the one letting in had pulled up 0.9 m
// short of where my rear would be (under the standstill gap), my safety check read that as a car about to hit me, and
// ci_town's car 291 stood at lane 810's last chance with 499 cars behind the two of them.
void Driving::waiveForLetIn(const Car& c, LaneGap& g) const {
    if (g.safe || !g.blockerBehind || g.blocker != g.behind || !g.behind.valid() || g.gapBehind < 0) return;
    const std::map<CarId, CarId>::const_iterator li = lettingIn_.find(g.behind);
    if (li == lettingIn_.end() || li->second != c.id) return;
    const Car* b = findCar(cars_, pathLists_, g.behind);
    if (!b || b->speed >= kStandingBelow) return;
    g.safe = true;
    g.blocker = CarId();
    g.blockerBehind = false;
}

// ITS LANE IN WORDS, for driver?: the move its route needs, its last chance, and the gap beside as it saw it.
std::string Driving::laneWords(const LaneChangeView& l, const Trip& t) const {
    if (!(l.need.onRoute && l.need.lanes > 0)) return std::string();
    char b[512];
    const LaneGap& g = l.gap;
    std::snprintf(b, sizeof(b),
                  "needs %u lane(s) %s (%u in this stretch); last chance %s; must begin by %.1f m; %s | the gap in %s%u: %s, "
                  "ahead car %s %.1f m, behind car %s %.1f m%s%s",
                  static_cast<unsigned>(l.need.lanes), l.need.toward == Across::TowardKerb ? "toward the kerb" : "away from the kerb",
                  static_cast<unsigned>(l.need.inLeg), l.last.needed ? (std::to_string(l.last.metres).substr(0, 5) + " m ahead").c_str() : "none",
                  static_cast<double>(l.changeBy), t.waitToChange ? "WAITING for a gap (its lane leads nowhere it can use)" : "rolling",
                  g.target.valid() ? "lane " : "no lane", g.target.valid() ? static_cast<unsigned>(g.target.index) : 0u,
                  g.safe ? "safe" : "NOT safe", g.ahead.valid() ? std::to_string(g.ahead.index).c_str() : "none",
                  static_cast<double>(g.gapAhead), g.behind.valid() ? std::to_string(g.behind.index).c_str() : "none",
                  static_cast<double>(g.gapBehind), g.blocker.valid() ? (", blocked by car " + std::to_string(g.blocker.index)).c_str() : "",
                  g.blocker.valid() ? (g.blockerBehind ? " (behind)" : " (level or ahead)") : "");
    return b;
}

void Driving::changeLanes(Car& c, Trip& t, const Planned& p) {
    const LaneChangeView& l = p.lane;
    if (!(l.need.onRoute && l.need.lanes > 0)) t.laneByChoice = false;   // (its route is content with its lane again)
    if (!(l.need.onRoute && l.need.lanes > 0) && !l.passing) return;
    // (not while its front is still coming out of a kerb space, or going into one)
    if (const std::map<CarId, LaneMove>::const_iterator k = laneMoves_.find(c.id);
        k != laneMoves_.end() && k->second.kerb && !k->second.frontDone)
        return;
    LaneGap gap = l.gap;
    if (p.changeLane && gap.safe && listsStale_) {
        // (a car before it in this tick's order has already moved over: it looks again, and backs off if that took
        // its gap -- each driver sees the other start to move, nothing hands gaps out)
        rebuildPathLists(*roads_, vehicleClasses_, cars_, pathLists_);
        listsStale_ = false;
        gap = findLaneGap(*roads_, cars_, pathLists_, c, vehicleClasses_.at(c.vehicleClass).length,
                          l.need.toward == Across::TowardKerb, laneChangeBrake_, kerbwardPerpSign(ruleSet_.drivesOn),
                          pathsBefore_, [&](const Car& who, Real g, Real speedAhead) { return followAcceleration(who, g, speedAhead); });
        waiveForLetIn(c, gap);
        if (!gap.safe) ++laneChangeCounts_.backedOff;
    }
    // (moving: a car at rest cannot step sideways, and the move across is laid by the distance it covers)
    // (done in time to begin the moves still needed after it: a move laid over all the room left stranded a car two
    // lanes from its turn at the end of the lane between, the second move no longer fitting)
    bool fits = false;
    const Real radius = vehicleClasses_.at(c.vehicleClass).tightestTurnRadius;
    Real room = gap.target.valid() ? roads_->paths[gap.target.index].length - gap.targetAlong : Real(0);
    // (not for a driver already waiting for its gap: it has no better place to be, takes the move that fits, and meets
    // the next one from the lane it moves into -- held to room for both, a car stopped half-way along a short lane two
    // changes from its turn could never move at all: the 20-minute lab's longest queues)
    if (gap.target.valid() && l.last.needed && l.need.inLeg > 1 && !t.waitToChange)
        room = std::min(room, l.last.metres - static_cast<Real>(l.need.inLeg - 1) *
                                                  laneMoveShortest(roads_->paths[gap.target.index].width, radius));
    Real moveLength =
        gap.target.valid() ? laneMoveLength(gap.across, c.speed, laneChangeSeconds_, radius, room, &fits) : Real(0);
    bool crawl = false;
    // A CRAWL ACROSS: a driver waiting at the end of a lane with no way on, stopped where its moving move no longer fits
    // (it came round onto the lane late and could not stop at its line: ci_town's step van 161, 4 m past it, 271 cars
    // behind it for good), steers across from rest in what room is left, down to its own length -- as a driver inching
    // out of a dead end does. Never into a junction: `room` ends where the lane it moves into does.
    if (gap.target.valid() && !fits && t.waitToChange && c.speed < kLaneChangeLeastSpeed &&
        room >= vehicleClasses_.at(c.vehicleClass).length * kCrawlMoveLengths) {
        fits = true;
        moveLength = room;
        crawl = true;
    }
    // (a driver waiting for its gap with no other way on moves across from rest: the move is laid by distance)
    // PASSING (ADR-0715): the move is taken only if a route from the lane beside keeps to it here -- else the driver,
    // across, would want straight back -- and that route is the trip's from the move on
    Route passRoute;
    if (l.passing && p.changeLane && gap.safe && gap.target.valid() && fits && c.speed >= kLaneChangeLeastSpeed) {
        PathPoint from;
        from.path = gap.target;
        from.along = gap.targetAlong;
        passRoute = findRoute(*model_, routeBounds_, routeClass(c.vehicleClass, t.exactLane), from, t.destination);
        // (into a lane its route would have to leave again -- one that ends, or turns off -- only with room to use it:
        // its last chance there further than come_back_within, and some; ADR-0720)
        const LastChance there = passRoute.found ? lastChance(passRoute, gap.target, gap.targetAlong, 0) : LastChance();
        const bool mustLeave = passRoute.found && lanesToCross(passRoute, gap.target, 0).lanes > 0;
        if (!passRoute.found || (mustLeave && (comeBackWithin_ < 0 || (there.needed && there.metres < comeBackWithin_ + kPassLeastRoom))) ||
            (there.needed && there.metres < kPassLeastRoom)) {
            ++laneChangeCounts_.passNoRoute;
            return;
        }
    }
    if (p.changeLane && gap.safe && gap.target.valid() && fits && (c.speed >= kLaneChangeLeastSpeed || t.waitToChange)) {
        if (l.passing) {
            passRoute.vehicle = routeClass(c.vehicleClass, t.exactLane);
            t.route = std::move(passRoute);
            t.legReached = 0;
            dropPlansForNewRoute(t);
            ++laneChangeCounts_.passed;
        }
        Real looked = -c.along;   // (how far its way ahead reached: the new one reaches as far)
        for (const engine::PathId path : t.way.paths) looked += roads_->paths[path.index].length;
        if (crawl) ++laneChangeCounts_.crawled;
        t.waitToChange = false;
        t.laneByChoice = l.passing;   // (passed into it: by choice; moved for its route: not)
        indicating_.erase(c.id);
        droppingBack_.erase(c.id);
        c.besidePath = c.path;
        c.besideShift = c.along - gap.targetAlong;
        c.path = gap.target;
        c.along = gap.targetAlong;
        c.offset = gap.newOffset;
        c.trailCount = 0;   // (its body lies in the new lane whole: findLaneGap asked)
        for (engine::PathId& old : c.trail) old = engine::PathId();
        LaneMove move;
        move.from = c.offset;
        move.startOdometer = c.odometer;
        move.length = moveLength;
        move.leftLane = c.besidePath;
        // (begun while the last move's rear is still crossing: the rear finishes that curve as it begins this one)
        if (const std::map<CarId, LaneMove>::iterator last = laneMoves_.find(c.id); last != laneMoves_.end()) {
            move.carryFrom = last->second.from;
            move.carryStart = last->second.startOdometer;
            move.carryLength = last->second.length;
        }
        laneMoves_[c.id] = move;
        // (what it holds was decided in the old lane: it decides afresh, from the new one, on the next tick)
        decideNext_.insert(std::lower_bound(decideNext_.begin(), decideNext_.end(), c.id), c.id);
        t.way = wayAhead(t.route, *roads_, c.path, c.along, looked, t.legReached);
        t.wayAt = 0;
        Real reach = -c.along;
        for (const engine::PathId path : t.way.paths) reach += roads_->paths[path.index].length;
        t.wayEnds = reach < looked && t.way.paths.size() < kMaxFollowedPaths;
        if (t.wayEnds && !t.way.paths.empty()) {   // (as the plan step reads it: only a lane that ends, or the destination's)
            const engine::PathId last = t.way.paths.back();
            if (!sameSection(last, t.destination.path) && roads_->paths[last.index].next.count > 0) t.wayEnds = false;
        }
        listsStale_ = true;
        ++laneChangeCounts_.begun;
        return;
    }
    const VehicleClass& cls = vehicleClasses_.at(c.vehicleClass);
    // (asked for a way on as it nears where a move across must begin at the latest, while one still fits)
    if (!l.last.needed || l.changeBy > stoppingDistance(c.speed, cls.brake) + kLastChanceMargin) return;
    // AT ITS LAST CHANCE, IN A LANE THAT GOES ON (ADR-0721): no move fits any more and its lane leads on, if not where
    // the route goes -- it drives on in its lane and plans again past the junction, however often it has asked before.
    // (Its one ask from this lane had been spent on a route that still wanted the change: ci_town's cars 67 and 221 and
    // the step van 341 stood at the ends of such lanes for good, queues behind them.) A route is a guide; a driver
    // never stands in a through lane for it.
    const bool atItsLastChance = l.last.metres <= kWaitLineSlack && !t.waitToChange &&
                                 roads_->paths[c.path.index].next.count > 0;
    if (atItsLastChance) {
        engine::PathId onTo;
        Route on = driveOnRoute(c, t, &onTo);
        if (on.found) {
            ++laneChangeCounts_.missed;
            ++laneChangeCounts_.droveOn;
            on.vehicle = on.vehicle.tags == engine::kEveryVehicle ? squeezeClass(c.vehicleClass, t.exactLane)
                                                                  : routeClass(c.vehicleClass, t.exactLane);
            t.driveOnTo = onTo;
            t.route = std::move(on);
            t.legReached = 0;
            t.laneByChoice = false;
            c.held.decided = false;
            dropPlansForNewRoute(t);
            t.missedOn = c.path;
            t.missedRoute = t.routeSerial;
            return;
        }
    }
    if (t.missedOn == c.path && t.missedRoute == t.routeSerial) return;   // (asked once from this lane, on this route)
    t.missedOn = c.path;
    // THE MISSED TURN: routed again from where it is, keeping to its lane to the end of this stretch, and free to
    // change lanes again past the junction. (Not by closing the stretch's other lanes to the whole route: a way round
    // the block often comes back along this same road, in the lane it missed.)
    ++laneChangeCounts_.missed;
    RouteClass inLane = routeClass(c.vehicleClass, t.exactLane);
    inLane.keepLaneAtStart = true;
    PathPoint front;
    front.path = c.path;
    front.along = c.along;
    Route route = findRoute(*model_, routeBounds_, inLane, front, t.destination);
    // (none keeping its lane -- its destination just behind it in the lane beside, overshot, say: any way on, round the
    // block; the router plans no change from where it stands without room for one)
    // -- taken only if it keeps its lane from here, as the first did (the change it missed is no way on)
    if (!route.found) {
        Route round = findRoute(*model_, routeBounds_, routeClass(c.vehicleClass, t.exactLane), front, t.destination);
        if (round.found && lanesToCross(round, c.path, 0).lanes == 0) route = std::move(round);
    }
    if (!route.found) {
        // (no route that keeps its lane all the way: it DRIVES ON in its lane past the junction and plans again from
        // there, as a driver in the wrong lane does -- standing in a through lane for a gap held ci_town's car 155 for
        // good, 264 cars behind it in 10 minutes: #419, ADR-0700)
        engine::PathId onTo;
        Route on = driveOnRoute(c, t, &onTo);
        if (on.found) {
            ++laneChangeCounts_.droveOn;
            route = std::move(on);
            t.driveOnTo = onTo;
        } else {
            // (its lane leads nowhere past this stretch -- a lane that ends: it waits in it for a gap, stopped where a
            // move across still fits. The host is NOT told "no route": the trip goes on, and a resident's brain told so
            // planned without the car and got out, leaving it standing in the lane for good -- river_town's car 365, #326)
            ++laneChangeCounts_.missedNoRoute;
            t.waitToChange = true;
            t.missedRoute = t.routeSerial;   // (asked, on this route)
            return;
        }
    }
    // (later questions of the route see the class as it is -- squeezing, when that is how it was found: the way ahead
    // follows only turns the route's class may take, and stopped a squeezing car at the closed turn, #419)
    route.vehicle = route.vehicle.tags == engine::kEveryVehicle ? squeezeClass(c.vehicleClass, t.exactLane)
                                                                : routeClass(c.vehicleClass, t.exactLane);
    t.route = std::move(route);
    t.legReached = 0;
    c.held.decided = false;
    dropPlansForNewRoute(t);
    t.missedRoute = t.routeSerial;   // (this is the route its ask chose)
}

RouteClass Driving::squeezeClass(uint32_t vehicleClass, bool exactLane) const {
    RouteClass cls = routeClass(vehicleClass, exactLane);
    cls.tags = engine::kEveryVehicle;
    cls.tightestTurnRadius = 0;
    cls.partOf = nullptr;   // (the class's parts were found with its own turns closed)
    return cls;
}

Route Driving::driveOnRoute(const Car& c, const Trip& t, engine::PathId* onTo) {
    if (!model_ || c.path.index >= roads_->paths.size()) return Route();
    // THE LANES PAST THE STRETCH its lane leads into (through the junction's connectors), nearest first
    constexpr std::size_t kMostLooked = 64;
    // (lanes past a junction: through one of its connectors -- a lane that only runs on into the next stretch's lane is
    // the same road, and a way ending there stopped short of the junction's lights: the lab's car 249, missed at the
    // start of a short lane, ran the red 20 m into the next)
    std::vector<engine::PathId> seen{c.path};
    std::vector<engine::PathId> past;
    std::vector<std::pair<engine::PathId, bool>> walk{{c.path, false}};   // (a path, and whether a connector led to it)
    for (std::size_t k = 0; k < walk.size() && seen.size() < kMostLooked; ++k) {
        const engine::Path& P = roads_->paths[walk[k].first.index];
        const bool throughJunction = walk[k].second || P.kind == engine::PathKind::Connector;
        for (uint32_t n = P.next.first; n < P.next.end() && n < roads_->nextPaths.size(); ++n) {
            const engine::PathId q = roads_->nextPaths[n];
            if (!q.valid() || q.index >= roads_->paths.size() || std::find(seen.begin(), seen.end(), q) != seen.end()) continue;
            seen.push_back(q);
            if (throughJunction && roads_->paths[q.index].kind == engine::PathKind::Lane) past.push_back(q);
            else walk.emplace_back(q, throughJunction);
        }
    }
    // NO JUNCTION AHEAD (ADR-0721): a road whose lanes run straight on into the next stretches -- a freeway, where an
    // exit splits off as a lane of its own, no connector -- has no junction to drive past. The driver drives on along
    // its own road instead: the lanes it runs into, in later stretches, nearest first, and plans again from there.
    // (ci_town's car 67 stood at the end of a freeway lane from 7:50 on: none past a junction within reach.)
    constexpr std::size_t kMostAlongTheRoad = 8;
    if (past.empty())
        for (const std::pair<engine::PathId, bool>& w : walk)
            if (w.first != c.path && roads_->paths[w.first.index].kind == engine::PathKind::Lane &&
                !sameSection(w.first, c.path) && past.size() < kMostAlongTheRoad)
                past.push_back(w.first);
    PathPoint front;
    front.path = c.path;
    front.along = c.along;
    Route best;
    // Two passes: as the car's class may drive, then SQUEEZING -- every turn open, however tight (`squeezeClass`): a
    // lane whose only way on is a turn closed to the class (ci_town's lane 814, out by a turn the corner fit left to
    // mopeds and motorcycles, #419) is driven on through it, never stood in.
    for (const bool squeezing : {false, true}) {
        const RouteClass cls = squeezing ? squeezeClass(c.vehicleClass, t.exactLane) : routeClass(c.vehicleClass, t.exactLane);
        RouteClass inLane = cls;
        inLane.keepLaneAtStart = true;
        Real bestCost = std::numeric_limits<Real>::max();
        bool bestGoesOn = false;
        for (const engine::PathId q : past) {
            const engine::Path& Q = roads_->paths[q.index];
            PathPoint there;
            there.path = q;
            there.along = Q.length * Real(0.5);   // (half-way: it is routed again as its front reaches the lane)
            Route to = findRoute(*model_, routeBounds_, inLane, front, there);
            if (!to.found) continue;
            PathPoint from;
            from.path = q;
            from.along = 0;
            const Route on = findRoute(*model_, routeBounds_, cls, from, t.destination);
            // (the cheapest way on from there; a lane with none still beats standing: it is routed again, on again)
            const Real cost = to.cost + (on.found ? on.cost : Real(1e6));
            if (cost < bestCost) {
                bestCost = cost;
                bestGoesOn = on.found;
                best = std::move(to);
                *onTo = q;
            }
        }
        if (bestGoesOn) break;
        if (best.found && squeezing) ++laneChangeCounts_.squeezed;
    }
    return best;
}

void Driving::droveOnArrived(Car& c, Trip& t) {
    t.driveOnTo = engine::PathId();
    t.missedOn = engine::PathId();
    Route route = routeFromWhereItIs(c, routeClass(c.vehicleClass, t.exactLane), t.destination);
    if (!route.found) {
        // (no way the class may drive: SQUEEZING through a turn closed to it, if that is the only way, #419)
        route = routeFromWhereItIs(c, squeezeClass(c.vehicleClass, t.exactLane), t.destination);
        if (route.found) ++laneChangeCounts_.squeezed;
    }
    if (!route.found) {
        engine::PathId onTo;
        route = driveOnRoute(c, t, &onTo);
        if (!route.found) return;   // (its lane leads nowhere: it keeps the route it has, to this lane's half-way)
        ++laneChangeCounts_.droveOn;
        t.driveOnTo = onTo;
    }
    route.vehicle = route.vehicle.tags == engine::kEveryVehicle ? squeezeClass(c.vehicleClass, t.exactLane)
                                                                : routeClass(c.vehicleClass, t.exactLane);
    t.route = std::move(route);
    t.legReached = 0;
    c.held.decided = false;
    dropPlansForNewRoute(t);
}

void Driving::askAnotherWayRound(Car& c, Trip& t, const ThingAhead& thing) {
    ++thingCounts_.anotherWaysWanted;
    if (!thing.path.valid() || thing.path == c.path || thing.path.index >= roads_->paths.size()) return;
    // (a route is closed by its turns: the connector the thing stands on, or every connector into the lane it stands on)
    RouteClass cls = routeClass(c.vehicleClass, t.exactLane);
    const auto close = [&](engine::PathId p) {
        const std::vector<engine::PathId>::iterator at = std::lower_bound(cls.closed.begin(), cls.closed.end(), p);
        if (at == cls.closed.end() || *at != p) cls.closed.insert(at, p);
    };
    if (roads_->paths[thing.path.index].kind == engine::PathKind::Connector) {
        close(thing.path);
    } else {
        close(thing.path);   // (and the lane itself: with lane changes a route could move across into it beyond the turns)
        for (uint32_t k = 0; k < roads_->paths.size(); ++k) {
            const engine::Path& P = roads_->paths[k];
            if (P.kind != engine::PathKind::Connector) continue;
            for (uint32_t n = P.next.first; n < P.next.end() && n < roads_->nextPaths.size(); ++n)
                if (roads_->nextPaths[n] == thing.path) close(engine::PathId(k));
        }
    }
    Route route = routeFromWhereItIs(c, cls, t.destination);
    if (!route.found) return;
    route.vehicle = routeClass(c.vehicleClass, t.exactLane);
    ++thingCounts_.anotherWays;
    t.route = std::move(route);
    t.legReached = 0;
    c.held.decided = false;
    dropPlansForNewRoute(t);
}

bool Driving::placeCar(CarId id, uint32_t vehicleClass, const PathPoint& front, const std::vector<engine::PathId>& trail,
                       std::string* why) {
    if (!id.valid()) return refuse(why, "no car id given");
    if (car(id)) return refuse(why, carName(id) + " is already placed");
    if (vehicleClass >= vehicleClasses_.size())
        return refuse(why, carName(id) + ": no vehicle class " + std::to_string(vehicleClass) + " (there are " +
                               std::to_string(vehicleClasses_.size()) + ")");
    if (!roads_ || !front.path.valid() || front.path.index >= roads_->paths.size())
        return refuse(why, carName(id) + ": there is no " + pathName(front.path) + " on the road");
    if (!onRoad(front))
        return refuse(why, carName(id) + ": " + std::to_string(front.along) + " m is off " + pathName(front.path) +
                               ", which is " + std::to_string(roads_->paths[front.path.index].length) + " m long");
    if (trail.size() > kMaxTrail)
        return refuse(why, carName(id) + ": a trail of " + std::to_string(trail.size()) + " paths is more than the " +
                               std::to_string(kMaxTrail) + " a car may lie on behind its front");
    engine::PathId ahead = front.path;
    for (const engine::PathId p : trail) {
        if (!p.valid() || p.index >= roads_->paths.size())
            return refuse(why, carName(id) + ": its trail names " + pathName(p) + ", which is not on the road");
        if (!leadsInto(*roads_, p, ahead))
            return refuse(why, carName(id) + ": its trail's " + pathName(p) + " does not lead into " + pathName(ahead));
        ahead = p;
    }

    Car c;
    c.id = id;
    c.vehicleClass = vehicleClass;
    c.path = front.path;
    c.along = front.along;
    c.trailCount = static_cast<uint8_t>(trail.size());
    for (std::size_t i = 0; i < trail.size(); ++i) c.trail[i] = trail[i];
    const Real length = vehicleClasses_.at(vehicleClass).length;
    const Body body = layBody(*roads_, c, length);
    if (body.unplaced > 0) {
        if (trail.size() == kMaxTrail)
            return refuse(why, carName(id) + ": its body (" + std::to_string(length) + " m) reaches back over more than " +
                                   std::to_string(kMaxTrail) + " paths behind its front, the most a car may lie on");
        return refuse(why, carName(id) + ": its body (" + std::to_string(length) + " m) does not fit on " +
                               pathName(front.path) + " and its trail: " + std::to_string(body.unplaced) +
                               " m has nowhere to lie");
    }
    // Keep only the trail paths the body reaches.
    c.trailCount = static_cast<uint8_t>(body.count - 1);
    for (std::size_t i = c.trailCount; i < kMaxTrail; ++i) c.trail[i] = engine::PathId();

    std::vector<Car>::iterator at =
        std::lower_bound(cars_.begin(), cars_.end(), id, [](const Car& x, CarId want) { return x.id < want; });
    cars_.insert(at, c);
    rebuildPathLists(*roads_, vehicleClasses_, cars_, pathLists_);
    return true;
}

bool Driving::placeCarInSpace(CarId id, uint32_t vehicleClass, const PathPoint& front, Real offset, std::string* why) {
    if (!placeCar(id, vehicleClass, front, {}, why)) return false;
    Car* c = findPlaced(id);
    c->offset = offset;
    layPullOut(*c);
    return true;
}

bool Driving::atTheKerb(CarId id, Real within) const {
    const Car* c = car(id);
    if (!c) return false;
    if (const std::map<CarId, LaneMove>::const_iterator m = laneMoves_.find(id); m != laneMoves_.end() && m->second.kerb)
        return true;
    if (inSpace_.count(id) != 0) return true;
    const std::map<CarId, TripId>::const_iterator ti = tripOfCar_.find(id);
    const Trip* t = ti == tripOfCar_.end() ? nullptr : trips_.get(ti->second);
    if (!t || t->pullInOffset == 0 || t->pullInMissed) return false;
    // (how far on its way its destination is; not on the way yet: farther than any reach worth asking about)
    Real before = -c->along;
    for (std::size_t k = t->wayAt; k < t->way.paths.size(); ++k) {
        if (t->way.paths[k] == t->destination.path) return before + t->destination.along <= within;
        before += roads_->paths[t->way.paths[k].index].length;
    }
    return false;
}

Real Driving::offsetBeside(const PathPoint& at, engine::Vec2 point) const {
    if (!roads_ || !onRoad(at)) return 0;
    const engine::Vec2 side = engine::perp(roads_->directionAt(at.path, at.along));
    return engine::dot(point - roads_->pointAt(at.path, at.along), side) * kerbwardPerpSign(ruleSet_.drivesOn);
}

// THE MOVE OUT OF A KERB SPACE onto the lane's line, for a car standing beside its lane (placed in a space, or one whose
// last trip ended in one): the lane change's curve at the tightest its turning circle allows, driven as it moves off.
void Driving::layPullOut(const Car& c) {
    if (std::fabs(c.offset) <= kOffsetOnLine || laneMoves_.count(c.id) != 0) return;
    LaneMove move;
    move.from = c.offset;
    move.to = 0;
    move.kerb = true;
    move.startOdometer = c.odometer;
    move.length = laneMoveShortest(c.offset, vehicleClasses_.at(c.vehicleClass).tightestTurnRadius);
    laneMoves_[c.id] = move;
}

bool Driving::removeCar(CarId id, std::string* why) {
    if (!car(id)) return refuse(why, carName(id) + " is not placed");
    if (tripOfCar_.count(id) != 0) return refuse(why, carName(id) + " is on a trip: end the trip first");
    std::vector<Car>::iterator at =
        std::lower_bound(cars_.begin(), cars_.end(), id, [](const Car& x, CarId want) { return x.id < want; });
    cars_.erase(at);
    laneMoves_.erase(id);
    inSpace_.erase(id);
    // Everything else the driving keeps per car goes with it: a later car may be given the same id (the alpha review)
    watch_.erase(id);
    crosswalkOf_.erase(id);
    wrecks_.erase(id);
    for (std::set<std::pair<uint32_t, uint32_t>>::iterator t = touching_.begin(); t != touching_.end();)
        t = t->first == id.index || t->second == id.index ? touching_.erase(t) : std::next(t);
    indicating_.erase(id);
    lettingIn_.erase(id);
    droppingBack_.erase(id);
    for (std::map<CarId, DropBack>::iterator db = droppingBack_.begin(); db != droppingBack_.end();)
        db = db->second.behind == id ? droppingBack_.erase(db) : std::next(db);
    for (std::map<CarId, CarId>::iterator li = lettingIn_.begin(); li != lettingIn_.end();)
        li = li->second == id ? lettingIn_.erase(li) : std::next(li);
    if (roads_) rebuildPathLists(*roads_, vehicleClasses_, cars_, pathLists_);
    return true;
}

TripId Driving::beginTrip(CarId car, PersonId person, const PathPoint& destination, Real pullInOffset, bool exactLane) {
    Car* placed = findPlaced(car);
    // (a wreck stands where it crashed until it is cleared: nobody drives it off, ADR-0748)
    if (!placed || tripOfCar_.count(car) != 0 || wrecks_.count(car) != 0 || !onRoad(destination)) return TripId{};
    exactLane = exactLane || pullInOffset != 0;
    Route route = routeFor(*placed, destination, exactLane);
    if (!route.found) {
        queueEvent(EventKind::NoRoute, car, TripId{}, person);
        return TripId{};
    }
    placed->driven = true;
    placed->held = HeldAnswers();   // nothing decided yet: it decides on its next tick
    if (inSpace_.erase(car) != 0) layPullOut(*placed);   // (its last trip ended in a kerb space: it drives out first)
    placed->binding = Binding();
    Trip t;
    t.car = car;
    t.person = person;
    t.destination = destination;
    t.pullInOffset = pullInOffset;
    t.exactLane = exactLane;
    t.beganAtTick = tickCount_;
    t.plannedMetres = route.metres;
    t.plannedSeconds = route.seconds;
    t.route = std::move(route);
    const TripId id = trips_.insert(t);
    tripOfCar_[car] = id;
    return id;
}

const Trip* Driving::trip(TripId id) const { return trips_.get(id); }

const Route* Driving::route(TripId id) const {
    const Trip* t = trips_.get(id);
    return t ? &t->route : nullptr;
}

bool Driving::changeDestination(TripId id, const PathPoint& destination, Real pullInOffset, bool exactLane) {
    Trip* t = trips_.get(id);
    if (!t || !onRoad(destination)) return false;
    const Car* c = car(t->car);
    if (!c) return false;
    exactLane = exactLane || pullInOffset != 0;
    Route route = routeFor(*c, destination, exactLane);
    if (!route.found) {
        queueEvent(EventKind::NoRoute, t->car, id, t->person);
        return false;
    }
    t->destination = destination;
    t->pullInOffset = pullInOffset;
    t->exactLane = exactLane;
    t->pullInBegun = false;
    t->pullInMissed = false;
    t->route = std::move(route);
    t->legReached = 0;
    findPlaced(t->car)->held.decided = false;   // decides again on its next tick, on the new route
    dropPlansForNewRoute(*t);
    return true;
}

void Driving::dropPlansForNewRoute(Trip& t) {
    ++t.routeSerial;
    PlanUpdate u;
    dropJunctionPlans(tickCount_, clockSeconds_, PlanChange::RouteChanged, t.junctions, u);
    notePlanUpdate(u, t.car, t, t.junctions);
}

void Driving::askAnotherWay(Car& c, Trip& t) {
    // ON THE FACTS, AT ONCE (Glenn, 2026-12-14: no artificial waits; ADR-0708): a driver refused room at a junction's line
    // where the wait can never end (the stretch beyond too short for it, a stop ahead it cannot wait at, lights on the way
    // through that never let it through) asks for a way that does not take that turn -- once a turn. Refused room behind
    // a queue, it waits as the road makes it (a ring of such waits is broken, ADR-0705). (It was: after 60 s refused.)
    if (!waitCanNeverEnd(c)) return;
    const JunctionPlan* refused = nullptr;
    for (std::size_t k = 0; k < t.junctions.count && k < kMaxJunctionPlans; ++k) {
        const JunctionPlan& p = t.junctions.plans[k];
        if (!p.connector.valid() || p.startOdometer - c.odometer < -roomNumbers_.atLineWithin) continue;
        if (p.room.state == RoomState::Refused && p.room.asked) refused = &p;
        break;
    }
    if (!refused || refused->connector == t.anotherWayFor) return;
    ++planCounts_.askedAnotherWay;
    // (no other way: it keeps its own and waits on -- the measurements report a wait that cannot end. Taken whatever its
    // first turn's light shows: a red there ends, the wait here never does)
    if (takeWayAvoiding(c, t, refused->connector)) ++planCounts_.tookAnotherWay;
}

engine::PathId Driving::nextTurn(const Car& c, const Trip& t) const {
    for (std::size_t k = 0; k < t.junctions.count && k < kMaxJunctionPlans; ++k) {
        const JunctionPlan& p = t.junctions.plans[k];
        if (!p.connector.valid() || p.startOdometer - c.odometer < -roomNumbers_.atLineWithin) continue;
        return p.connector;
    }
    return engine::PathId{};
}

bool Driving::takeWayAvoiding(Car& c, Trip& t, engine::PathId turn) {
    if (!turn.valid() || turn == t.anotherWayFor) return false;
    t.anotherWayFor = turn;
    t.askedAnotherWayTick = tickCount_;
    // A way from where it is that does not take that turn (closed for this one search only).
    RouteClass cls = routeClass(c.vehicleClass, t.exactLane);
    const std::vector<engine::PathId>::iterator at = std::lower_bound(cls.closed.begin(), cls.closed.end(), turn);
    if (at == cls.closed.end() || *at != turn) cls.closed.insert(at, turn);
    Route route = routeFromWhereItIs(c, cls, t.destination);
    if (!route.found) return false;
    route.vehicle = routeClass(c.vehicleClass, t.exactLane);   // later questions of the route see the class as it is
    t.route = std::move(route);
    t.legReached = 0;
    c.held.decided = false;   // decides again on its next tick, on the new route
    dropPlansForNewRoute(t);
    return true;
}

bool Driving::reroute(TripId id) {
    Trip* t = trips_.get(id);
    if (!t) return false;
    const Car* c = car(t->car);
    if (!c) return false;
    Route route = routeFor(*c, t->destination, t->exactLane);
    if (!route.found) {
        queueEvent(EventKind::NoRoute, t->car, id, t->person);
        return false;
    }
    t->route = std::move(route);
    t->legReached = 0;
    findPlaced(t->car)->held.decided = false;   // decides again on its next tick, on the new route
    dropPlansForNewRoute(*t);
    return true;
}

bool Driving::placeHold(TripId id, HoldName name, const PathPoint& at) {
    Trip* t = trips_.get(id);
    if (!t || !onRoad(at)) return false;
    std::vector<Hold>::iterator it = std::lower_bound(t->holds.begin(), t->holds.end(), name,
                                                      [](const Hold& h, HoldName n) { return h.name < n; });
    if (it != t->holds.end() && it->name == name) {
        it->at = at;
    } else {
        Hold h;
        h.name = name;
        h.at = at;
        t->holds.insert(it, h);
    }
    return true;
}

bool Driving::releaseHold(TripId id, HoldName name) {
    Trip* t = trips_.get(id);
    if (!t) return false;
    std::vector<Hold>::iterator it = std::lower_bound(t->holds.begin(), t->holds.end(), name,
                                                      [](const Hold& h, HoldName n) { return h.name < n; });
    if (it == t->holds.end() || it->name != name) return false;
    t->holds.erase(it);
    return true;
}

bool Driving::endTrip(TripId id) {
    const Trip* t = trips_.get(id);
    if (!t) return false;
    Event e;
    e.kind = EventKind::EndedEarly;
    e.car = t->car;
    e.trip = id;
    e.person = t->person;
    e.tick = tickCount_;
    events_.push_back(e);
    // The host has taken the car: it stands where it is, undriven (an undriven car never moves, so it must not keep a
    // speed the cars behind would read).
    if (Car* c = findPlaced(t->car)) leaveParked(*c);
    tripOfCar_.erase(t->car);
    trips_.erase(id);
    return true;
}

bool Driving::atRoadEnd(CarId id) const {
    const Car* c = car(id);
    if (!c || !c->driven || !roads_ || c->speed >= kStandingBelow) return false;
    const engine::Path& p = roads_->paths[c->path.index];
    return p.next.count == 0 && p.length - c->along <= kArrivedWithin;
}

std::vector<Event> Driving::drainEvents() {
    std::vector<Event> out;
    out.swap(events_);
    std::sort(out.begin(), out.end(), eventBefore);
    return out;
}

uint64_t Driving::stateHash() const {
    engine::bundle::Fnv h;
    h.pod(tickCount_);
    h.pod(clockSeconds_);
    // The road: which graph, by its size (the graph is fixed after load; hashing it whole every tick would cost more
    // than everything else here).
    const uint64_t pathCount = roads_ ? roads_->paths.size() : 0;
    h.pod(pathCount);
    // The cars, in car-id order (cars_ is kept in it).
    h.pod(static_cast<uint64_t>(cars_.size()));
    for (const Car& c : cars_) {
        h.pod(c.id.index);
        h.pod(c.vehicleClass);
        h.pod(c.path.index);
        h.pod(c.besidePath.index);
        if (changingLanes()) h.pod(c.besideShift);
        h.pod(c.along);
        h.pod(c.offset);
        h.pod(c.speed);
        h.pod(c.acceleration);
        h.pod(static_cast<uint8_t>(c.driven));
        h.pod(c.trailCount);
        for (std::size_t i = 0; i < c.trailCount; ++i) h.pod(c.trail[i].index);
        h.pod(c.odometer);
        h.pod(static_cast<uint8_t>(c.held.decided));
        h.pod(static_cast<uint8_t>(c.held.hasStop));
        h.pod(c.held.stopAt);
        h.pod(c.held.stopRule);
        h.pod(static_cast<uint8_t>(c.held.stopFor));
        h.pod(c.held.stopCar.index);
        h.pod(c.held.topSpeed);
        h.pod(c.held.topSpeedRule);
        h.pod(static_cast<uint8_t>(c.binding.by));
        h.pod(c.binding.car.index);
        h.pod(c.binding.rule);
        h.pod(static_cast<uint8_t>(c.binding.stopFor));
    }
    // (how often drivers decide, as the tick runs it: the decide interval in ticks of the last tick's length -- the
    // number the hash has always folded here, so a run at one tick length hashes as it did when ticks were stated)
    h.pod(settings_.decideEveryTicks(step_));
    h.pod(static_cast<uint8_t>(settings_.laneChanges));
    h.pod(capCounts_.tailsOffTrail);
    h.pod(capCounts_.lastTailOffTrail.index);
    h.pod(capCounts_.lookAheadsCut);
    h.pod(capCounts_.lastLookAheadCut.index);
    h.pod(static_cast<uint8_t>(junctionsOn_));
    h.pod(static_cast<uint8_t>(roomOn_));
    // The trips, in car order.
    h.pod(static_cast<uint64_t>(tripOfCar_.size()));
    for (const std::pair<const CarId, TripId>& entry : tripOfCar_) {
        const Trip* t = trips_.get(entry.second);
        h.pod(entry.second.index);
        h.pod(entry.second.generation);
        h.pod(t->car.index);
        h.pod(t->person);
        h.pod(t->destination.path.index);
        h.pod(t->destination.along);
        h.pod(t->beganAtTick);
        h.pod(static_cast<uint64_t>(t->holds.size()));
        for (const Hold& hold : t->holds) {
            h.pod(hold.name);
            h.pod(hold.at.path.index);
            h.pod(hold.at.along);
        }
        h.pod(routeHash(t->route));
        h.pod(t->legReached);
        h.pod(t->askedAnotherWayTick);
        h.pod(t->wayAt);
        h.pod(static_cast<uint8_t>(t->wayEnds));
        h.pod(static_cast<uint64_t>(t->way.paths.size()));
        for (const engine::PathId p : t->way.paths) h.pod(p.index);
        // The junction plans: with the junction step on, what a car does reads them (what it remembers of the line, and
        // what it decided there).
        if (junctionsOn_) h.pod(junctionPlansHash(t->junctions));
        // A missed turn (sitting 5): only with the lane change step, so a run without it hashes as it did.
        if (changingLanes()) h.pod(t->missedOn.index);
        if (changingLanes()) h.pod(static_cast<uint8_t>(t->waitToChange));
        if (t->driveOnTo.valid()) h.pod(t->driveOnTo.index);   // (driving on past a missed turn, ADR-0700)
        if (t->exactLane) h.pod(static_cast<uint8_t>(1));   // (a trip that must end in its own lane)
        if (t->pullInOffset != 0) {   // (a trip ending in a kerb space; one ending in the lane hashes as before)
            h.pod(t->pullInOffset);
            h.pod(static_cast<uint8_t>(t->pullInBegun));
            h.pod(static_cast<uint8_t>(t->pullInMissed));
        }
    }
    // The cars moving across into the lane beside, and their move (sitting 5); and who decides again next tick.
    if (changingLanes())
        for (const CarId id : decideNext_) h.pod(id.index);
    for (const std::pair<const CarId, LaneMove>& r : laneMoves_) {
        if (r.second.frontDone) continue;   // (a rear still easing over is drawn, not decided by)
        if (!changingLanes() && !r.second.kerb) continue;
        h.pod(r.first.index);
        h.pod(r.second.from);
        h.pod(r.second.startOdometer);
        h.pod(r.second.length);
        if (r.second.kerb) h.pod(r.second.to);   // (pulling out of or into a kerb space: a run with none hashes as before)
    }
    for (const CarId id : inSpace_) h.pod(id.index);   // (standing in a kerb space)
    for (const std::pair<const CarId, Wreck>& w : wrecks_) {   // (wrecks, sitting 7: a run with none hashes as before)
        h.pod(w.first.index);
        h.pod(w.second.clearAtTick);
    }
    for (const std::pair<uint32_t, uint32_t>& k : touching_) {
        h.pod(k.first);
        h.pod(k.second);
    }
    if (changingLanes()) {   // (letting in, sitting 5)
        for (const std::pair<const CarId, Indicating>& r : indicating_) {
            h.pod(r.first.index);
            h.pod(r.second.into.index);
            h.pod(r.second.shift);
        }
        for (const std::pair<const CarId, CarId>& r : lettingIn_) {
            h.pod(r.first.index);
            h.pod(r.second.index);
        }
        for (const std::pair<const CarId, DropBack>& r : droppingBack_) {
            h.pod(r.first.index);
            h.pod(r.second.behind.index);
            h.pod(r.second.into.index);
            h.pod(r.second.shift);
        }
    }
    // The events not yet drained, in the order they will come out.
    std::vector<Event> queued = events_;
    std::sort(queued.begin(), queued.end(), eventBefore);
    h.pod(static_cast<uint64_t>(queued.size()));
    for (const Event& e : queued) {
        h.pod(static_cast<uint8_t>(e.kind));
        h.pod(e.car.index);
        h.pod(e.trip.index);
        h.pod(e.trip.generation);
        h.pod(e.person);
        h.pod(e.tick);
    }
    return h.h;
}

// ---- Seeing why --------------------------------------------------------------------------------------------------------

TripId Driving::tripOf(CarId car) const {
    const std::map<CarId, TripId>::const_iterator it = tripOfCar_.find(car);
    return it == tripOfCar_.end() ? TripId{} : it->second;
}

const CarTrace* Driving::trace(CarId car) const {
    const Trip* t = trips_.get(tripOf(car));
    return t ? &t->trace : nullptr;
}

uint64_t Driving::traceHash() const {
    engine::bundle::Fnv h;
    h.pod(static_cast<uint64_t>(tripOfCar_.size()));
    for (const std::pair<const CarId, TripId>& entry : tripOfCar_) {
        const Trip* t = trips_.get(entry.second);
        h.pod(entry.first.index);
        h.pod(t ? driving::traceHash(t->trace) : uint64_t(0));
    }
    return h.h;
}

WaitReport Driving::waitReport() const {
    std::vector<WaitingCar> waiting = waitingCars(cars_);
    // A reason named that no longer applies is no reason (issue #284): such a car counts as waiting for none.
    for (WaitingCar& w : waiting)
        if (w.why.sort != ReasonSort::None) {
            const Car* c = car(w.car);
            if (c && !waitReasonHolds(*c)) w.why = WaitReason();
        }
    WaitReport r = analyseWaiting(std::move(waiting));
    for (const Car& c : cars_)
        if (c.driven) ++r.driven;
    return r;
}

bool Driving::waitCanNeverEnd(const Car& c, std::string* why) const {
    if (!roads_ || !roomOn_ || !isWaiting(c) || c.binding.by != Limit::Stop || c.binding.stopFor != StopFor::NoRoom)
        return false;
    const std::map<CarId, TripId>::const_iterator tripIt = tripOfCar_.find(c.id);
    const Trip* t = tripIt != tripOfCar_.end() ? trips_.get(tripIt->second) : nullptr;
    if (!t || c.vehicleClass >= routeClasses_.size()) return false;
    const RouteClass& cls = routeClasses_[c.vehicleClass];
    for (std::size_t k = 0; k < t->junctions.count && k < kMaxJunctionPlans; ++k) {
        const JunctionPlan& p = t->junctions.plans[k];
        if (!p.connector.valid() || p.startOdometer - c.odometer < -roomNumbers_.atLineWithin) continue;
        if (p.room.state != RoomState::Refused) return false;
        // (Words only when asked: this runs for every refused car every tick the measurements watch.)
        const auto say = [&](const std::string& what) {
            if (why)
                *why = "at junction " + std::to_string(p.junction.index) + " by connector " +
                       std::to_string(p.connector.index) + ": " + what;
            return true;
        };
        if (p.room.refusal == RoomRefusal::TooShort || p.room.refusal == RoomRefusal::MustStopAhead)
            return say(roomRefusalWords(p.room.refusal));
        if (std::binary_search(cls.closed.begin(), cls.closed.end(), p.connector))
            return say("a turn closed to its class for want of room");
        if (p.room.refusal != RoomRefusal::LightsAhead) return false;
        std::array<engine::PathId, kMaxJunctionPlans> chain{};
        std::size_t n = 0;
        for (std::size_t j = k; j < t->junctions.count && j < kMaxJunctionPlans && n < std::max<std::size_t>(p.room.through, 2);
             ++j)
            chain[n++] = t->junctions.plans[j].connector;
        // The claim's chain, or any longer chain through the plans the car has (the claim may have stopped short).
        for (std::size_t len = 2; len <= n; ++len) {
            bool never = false;
            if (cls.closedChains.closedChain(chain.data(), len, &never) && never)
                return say("the lights on the way on through the next junctions never let it through");
        }
        return false;
    }
    return false;
}

bool Driving::waitReasonHolds(const Car& c, std::string* why) const {
    const auto no = [&](const std::string& reason) {
        if (why) *why = reason;
        return false;
    };
    if (!roads_) return no("no road");
    const Binding& b = c.binding;
    if (b.by == Limit::Nothing) return no("held by nothing");
    const std::map<CarId, TripId>::const_iterator tripIt = tripOfCar_.find(c.id);
    const Trip* t = tripIt != tripOfCar_.end() ? trips_.get(tripIt->second) : nullptr;
    if (!t) return no("on no trip");
    const auto knownPath = [](const engine::LaneGraph& g, engine::PathId p) { return p.valid() && p.index < g.paths.size(); };
    // The paths it knows its way along, from where its front is: the named car must be on one of them (or on a path
    // leaving the same lane as one of them: the car ahead at a split, traffic_state.h carAhead).
    // (a split's or a road merge's two paths: carAhead follows a car on the other one over the stretch, followedAcross)
    const auto splitApart = [&](engine::PathId a, engine::PathId b) {
        if (!knownPath(*roads_, a) || !knownPath(*roads_, b)) return false;
        const engine::Range xs = roads_->paths[a.index].crossings;
        for (uint32_t x = xs.first; x < xs.end() && x < roads_->pathCrossings.size(); ++x) {
            const engine::CrossingPoint& rec = roads_->crossings[roads_->pathCrossings[x].index];
            if (!followedAcross(rec)) continue;
            if ((rec.a == a && rec.otherPath() == b) || (rec.a == b && rec.otherPath() == a)) return true;
        }
        return false;
    };
    const auto onMyWay = [&](const Car& other) {
        const auto touches = [&](engine::PathId p) {
            if (splitApart(c.path, p)) return true;
            for (std::size_t k = t->wayAt; k < t->way.paths.size(); ++k) {
                const engine::PathId w = t->way.paths[k];
                if (w == p || splitApart(w, p)) return true;
                if (knownPath(*roads_, w) && knownPath(*roads_, p) &&
                    roads_->paths[w.index].kind == engine::PathKind::Connector &&
                    roads_->paths[p.index].kind == engine::PathKind::Connector &&
                    roads_->paths[w.index].from == roads_->paths[p.index].from)
                    return true;
            }
            return p == c.path || (c.besidePath.valid() && p == c.besidePath);   // (moving across: the lane I leave too)
        };
        if (touches(other.path)) return true;
        if (other.besidePath.valid() && touches(other.besidePath)) return true;   // (moving across, still in my lane)
        // (its front across, its rear still leaving my lane)
        if (const std::map<CarId, LaneMove>::const_iterator m = laneMoves_.find(other.id);
            m != laneMoves_.end() && m->second.leftLane.valid() && touches(m->second.leftLane))
            return true;
        for (std::size_t k = 0; k < other.trailCount && k < kMaxTrail; ++k)
            if (touches(other.trail[k])) return true;
        return false;
    };
    // The paths whose crossing points it may give way at: its plans' connectors and the paths of its way (#284: lanes too).
    const auto announcedOnMine = [&](CarId other) {
        const auto onPath = [&](engine::PathId p) {
            if (!knownPath(*roads_, p)) return false;
            const engine::Range xs = roads_->paths[p.index].crossings;
            for (uint32_t x = xs.first; x < xs.end() && x < roads_->pathCrossings.size(); ++x)
                for (const Announcement& a : board_.on(roads_->pathCrossings[x]))
                    if (a.who == other.index) return true;
            return false;
        };
        for (std::size_t k = 0; k < t->junctions.count && k < kMaxJunctionPlans; ++k)
            if (onPath(t->junctions.plans[k].connector)) return true;
        for (std::size_t k = t->wayAt; k < t->way.paths.size(); ++k)
            if (onPath(t->way.paths[k])) return true;
        return false;
    };
    switch (b.by) {
    case Limit::CarAhead: {
        // (A car named that is no longer on the road was taken off by the host after this tick's move, which named it:
        // the driver sees that at its next look. The tick itself never names a car that is not placed.)
        const Car* other = car(b.car);
        if (other && other->id == c.id) return no("behind itself");
        // (the car I let in, indicating into my lane ahead of me: I keep behind where it would be)
        const std::map<CarId, CarId>::const_iterator li = lettingIn_.find(c.id);
        const std::map<CarId, DropBack>::const_iterator db = droppingBack_.find(c.id);
        const bool lettingItIn = (li != lettingIn_.end() && li->second == b.car) ||
                                 (db != droppingBack_.end() && db->second.behind == b.car);   // (or dropping back behind it)
        if (other && !lettingItIn && !onMyWay(*other))
            return no("behind car " + std::to_string(b.car.index) + ", which is not on its way ahead");
        return true;
    }
    case Limit::Stop: {
        if (!c.held.hasStop || c.held.stopRule != b.rule) return no("a stop it no longer holds");
        if (c.held.stopAt < c.odometer - static_cast<double>(junctionNumbers_.atLineWithin))
            return no("a place to stop that is behind it");
        if (b.car.valid()) {
            const Car* other = car(b.car);
            if (other && other->id == c.id) return no("waiting for itself");   // (gone from the road: as above)
            // (Read against this tick's board only on a tick the driver decided: between decisions it holds what it
            // decided, by the board then, for up to one decide interval.)
            const uint32_t every = settings_.decideEveryTicks(step_);
            const bool decidedNow = tickCount_ > 0 && (tickCount_ - 1) % every == c.id.index % every;
            if (givesWay(b.stopFor) && junctionsOn_ && decidedNow && !announcedOnMine(b.car))
                return no("giving way to car " + std::to_string(b.car.index) +
                          ", which is announced on none of the crossing points ahead of it");
            // (Waiting for room behind a car's tail: the car is on the road, above. Which car bounds the room is settled
            // again after each decision -- the same tick's settle step may refuse it for another reason -- and the
            // driver acts on that at its next decision, so the claim is not read against it.)
        }
        // A PLAIN STOP AT A LINE WHERE THE LIGHTS RUN (a red, a yellow) whose lamp has shown green for longer than a
        // decision: the driver has decided since with the light green, so whatever the stop is for, it is not that lamp.
        if (b.stopFor == StopFor::Place && lightsRun_) {
            const double interval = static_cast<double>(settings_.decideEveryTicks(step_) + 1) * step_;
            for (std::size_t k = 0; k < t->junctions.count && k < kMaxJunctionPlans; ++k) {
                const JunctionPlan& p = t->junctions.plans[k];
                if (std::fabs(p.startOdometer - c.held.stopAt) > static_cast<double>(junctionNumbers_.atLineWithin))
                    continue;
                if (lampAt(*roads_, rightOfWay_, p.connector, clockSeconds_) == Lamp::Green &&
                    lampAt(*roads_, rightOfWay_, p.connector, clockSeconds_ - interval) == Lamp::Green)
                    return no("a stop at junction " + std::to_string(p.junction.index) +
                              "'s line, whose lamp has shown green since before its last decision");
            }
        }
        return true;
    }
    case Limit::WayEnd:
        // (or where its route needs another lane of this road: the way stops with the lane it must leave -- a move
        // across ended at the lane's end, its next one still to come)
        if (!t->wayEnds && !(changingLanes() && lanesToCross(t->route, c.path, t->legReached).lanes > 0))
            return no("the end of a way that does not end");
        return true;
    case Limit::TopSpeed:
    case Limit::Nothing:
        break;
    }
    return b.by == Limit::TopSpeed;
}

std::string Driving::describeWaiting(const WaitReport& report) const {
    return driving::describeWaiting(report, hasRules_ ? &rules_.labels.rules : nullptr);
}

// ---- Junctions ---------------------------------------------------------------------------------------------------------

std::string Driving::describeJunction(engine::JunctionId junction) const {
    if (!roads_ || !hasRules_) return "no junction table: the model has no road or no rules yet\n";
    return describeJunctionRules(*model_, ruleSet_, rightOfWay_, junction);
}

const JunctionPlans* Driving::junctionPlans(CarId car) const {
    const Trip* t = trips_.get(tripOf(car));
    return t ? &t->junctions : nullptr;
}

uint64_t Driving::planHash() const {
    engine::bundle::Fnv h;
    h.pod(static_cast<uint64_t>(tripOfCar_.size()));
    for (const std::pair<const CarId, TripId>& entry : tripOfCar_) {
        const Trip* t = trips_.get(entry.second);
        h.pod(entry.first.index);
        h.pod(t ? junctionPlansHash(t->junctions) : uint64_t(0));
    }
    h.pod(planCounts_.made);
    h.pod(planCounts_.cleared);
    h.pod(planCounts_.wayChanged);
    h.pod(planCounts_.routeChanged);
    h.pod(planCounts_.mostCrossings);
    h.pod(planCounts_.mostCrossingsConnector.index);
    h.pod(planCounts_.mostAtOnce);
    h.pod(planCounts_.askedAnotherWay);
    h.pod(planCounts_.tookAnotherWay);
    h.pod(capCounts_.junctionPlansCut);
    h.pod(capCounts_.lastJunctionPlanCut.index);
    h.pod(capCounts_.waitingPointsCut);
    h.pod(capCounts_.lastWaitingPointCut.index);
    return h.h;
}

}  // namespace driving
