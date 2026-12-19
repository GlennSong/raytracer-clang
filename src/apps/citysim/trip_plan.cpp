#include "trip_plan.h"

#include "../../engine/procgen/city/roads/road_model.h"
#include "../driving/driving.h"

#include <algorithm>
#include <limits>
#include <cmath>
#include <cstdio>

namespace citysim {

namespace {
// Two lengths of time in minutes this close are the same (a leg exactly as long as its way's longest is allowed).
constexpr Real kSameMinutes = 1e-9;

std::string minutesText(Real m) {
    char b[32];
    std::snprintf(b, sizeof(b), "%.1f", m);
    return b;
}
}  // namespace

int TravelCatalog::roadKindOf(engine::RoadClass k) const {
    for (std::size_t i = 0; i < roadKinds.size(); ++i)
        if (std::find(roadKinds[i].classes.begin(), roadKinds[i].classes.end(), k) != roadKinds[i].classes.end())
            return static_cast<int>(i);
    return -1;
}

int TravelCatalog::trait(const std::string& name) const {
    for (std::size_t i = 0; i < traits.size(); ++i)
        if (traits[i] == name) return static_cast<int>(i);
    return -1;
}

int TravelCatalog::find(const std::string& name) const {
    for (std::size_t i = 0; i < modes.size(); ++i)
        if (modes[i].name == name) return static_cast<int>(i);
    return -1;
}

bool TripNetwork::valid() const { return model && model->built && walker && !walker->open.empty(); }

bool planLeg(const TripNetwork& net, const TravelCatalog& cat, int mode, Vec2 from, Vec2 to, TripLeg& out,
             uint32_t vehicleClass, const engine::PathPoint* fromLane) {
    if (mode < 0 || mode >= static_cast<int>(cat.modes.size()) || !net.valid()) return false;
    const TravelMode& m = cat.modes[static_cast<std::size_t>(mode)];
    const engine::RoadModel& model = *net.model;
    TripLeg leg;
    leg.mode = mode;
    leg.from = from;
    leg.to = to;
    if (m.roads) {
        // ON THE ROADS: from the kerb lane beside one end to the kerb lane beside the other, as the driving routes its
        // cars (each lane and turn at the limit it is driven at). Getting from a space into its kerb lane and back into
        // a space at the end is the way's start and end minutes (pulling out, parking), so the leg is the route alone.
        if (!net.driving) return false;
        const engine::KerbLanePlace a = fromLane ? engine::KerbLanePlace() : model.kerbLaneBeside(model.frontageAt(from));
        const engine::KerbLanePlace b = model.kerbLaneBeside(model.frontageAt(to));
        if ((!fromLane && !a.valid()) || !b.valid()) return false;
        engine::PathPoint pa, pb;
        if (fromLane) {
            pa = *fromLane;
        } else {
            pa.path = a.path;
            pa.along = a.along;
        }
        pb.path = b.path;
        pb.along = b.along;
        const engine::roads::Route r = net.driving->routeBetween(vehicleClass, pa, pb);
        if (!r.found) return false;
        leg.metres = r.metres;
        leg.minutes = r.seconds / 60.0;
        leg.kindMetres.assign(cat.roadKinds.size(), 0);
        leg.kindStretches.assign(cat.roadKinds.size(), 0);
        int was = -1;
        const auto count = [&](engine::PathId path, Real metres) {
            const engine::ModelStreet* st = model.streetOf(path);
            const int k = cat.roadKindOf(st ? st->section.klass : engine::RoadClass::Local);
            if (k >= 0) {
                leg.kindMetres[static_cast<std::size_t>(k)] += metres;
                if (k != was) ++leg.kindStretches[static_cast<std::size_t>(k)];
            }
            was = k;
        };
        for (std::size_t i = 0; i < r.legs.size(); ++i) {
            count(r.legs[i].lane, r.legs[i].metres);
            if (i < r.turns.size() && r.turns[i].connector.valid()) count(r.turns[i].connector, r.turns[i].metres);
        }
    } else {
        // ON FOOT: over the walks, from where each end joins them
        const engine::WalkJoin a = model.walkJoinNear(from, net.walker->open);
        const engine::WalkJoin b = model.walkJoinNear(to, net.walker->open);
        if (!a.valid() || !b.valid()) return false;
        engine::roads::WalkRoute r;
        if (a.at != b.at) {
            r = engine::roads::findWalkRoute(model, *net.walker, a.at, b.at);
            if (!r.found) return false;
        }
        leg.metres = (from - a.point).length() + (r.found ? r.metres : 0) + (b.point - to).length();
        leg.minutes = leg.metres / m.speed / 60.0;
        leg.route = std::move(r);
    }
    leg.minutes += m.startMinutes + m.endMinutes;
    out = std::move(leg);
    return true;
}

int TransitTimetable::firstOf(const std::string& network) const {
    for (std::size_t L = 0; L < lines.size(); ++L)
        if (lines[L].network == network) return static_cast<int>(L);
    return -1;
}

TransitRide bestRide(const TransitTimetable& tt, const std::string& network, Vec2 from, Vec2 to, Real walkPace, Real reach) {
    TransitRide best;
    const Real pace = std::max(walkPace, Real(0.1));
    for (std::size_t L = 0; L < tt.lines.size(); ++L) {
        const TransitTimetable::Line& line = tt.lines[L];
        if (line.network != network) continue;
        const std::vector<TransitTimetable::Stop>& st = line.stops;
        const std::size_t n = st.size();
        for (std::size_t a = 0; a < n; ++a) {
            const Real wa = (st[a].wait - from).length();
            if (wa > reach) continue;
            Real ride = 0;
            // on along the line: round it (a loop), or to its end (an open line runs one way)
            const std::size_t ahead = line.loop ? n - 1 : n - 1 - a;
            for (std::size_t k = 1; k <= ahead; ++k) {
                const std::size_t b = (a + k) % n;
                ride += st[(b + n - 1) % n].toNextSeconds;
                const Real wb = (st[b].wait - to).length();
                if (wb > reach) continue;
                const Real whole = 0.5 * line.headwaySeconds + st[a].accessSeconds + ride + st[b].accessSeconds;
                const Real est = (wa + wb) / pace + whole;
                if (!best.found() || est < best.estimate) {
                    best.line = static_cast<int>(L);
                    best.board = static_cast<int>(a);
                    best.alight = static_cast<int>(b);
                    best.rideSeconds = whole;
                    best.estimate = est;
                }
            }
        }
    }
    return best;
}

void TransitTimetable::linkTransfers(Real walkMetres) {
    transfers.assign(lines.size(), {});
    for (std::size_t L = 0; L < lines.size(); ++L) {
        transfers[L].assign(lines[L].stops.size(), {});
        for (std::size_t k = 0; k < lines[L].stops.size(); ++k)
            for (std::size_t M = 0; M < lines.size(); ++M) {
                if (M == L) continue;
                for (std::size_t j = 0; j < lines[M].stops.size(); ++j) {
                    const Real d = (lines[M].stops[j].wait - lines[L].stops[k].wait).length();
                    if (d <= walkMetres)
                        transfers[L][k].push_back({static_cast<uint32_t>(M), static_cast<uint32_t>(j), d});
                }
            }
    }
}

TransitJourney bestJourney(const TransitTimetable& tt, const std::vector<std::pair<std::string, Real>>& networks, Vec2 from, Vec2 to,
                           Real walkPace, int mostRides) {
    TransitJourney best;
    const Real pace = std::max(walkPace, Real(0.1));
    const int rides = std::max(1, mostRides);
    // the lines that may be ridden, and each one's reach from the trip's ends (its network's)
    std::vector<Real> reachOf(tt.lines.size(), -1);
    for (std::size_t L = 0; L < tt.lines.size(); ++L)
        for (const std::pair<std::string, Real>& n : networks)
            if (tt.lines[L].network == n.first) reachOf[L] = n.second;
    // THE STATES: on board line L at its stop k having ridden r lines (r 0-based); each the least seconds so far, and
    // where it was boarded (for the ride's own seconds) and the state the ride began from
    std::vector<std::size_t> first(tt.lines.size() + 1, 0);
    for (std::size_t L = 0; L < tt.lines.size(); ++L) first[L + 1] = first[L] + tt.lines[L].stops.size();
    const std::size_t perRide = first.back();
    if (perRide == 0) return best;
    const std::size_t states = perRide * static_cast<std::size_t>(rides);
    const Real inf = std::numeric_limits<Real>::infinity();
    std::vector<Real> cost(states, inf), boardedAt(states, 0);
    std::vector<int64_t> boardState(states, -1), cameFrom(states, -1);   // the state where this ride was boarded; the
                                                                         // state alighted from before it (-1: from home)
    struct Q {
        Real c;
        std::size_t s;
        bool operator<(const Q& o) const { return c > o.c || (c == o.c && s > o.s); }
    };
    std::vector<Q> heap;
    const auto push = [&](std::size_t st, Real c, std::size_t boardSt, int64_t prev, Real boardCost) {
        if (c >= cost[st]) return;
        cost[st] = c;
        boardState[st] = static_cast<int64_t>(boardSt);
        boardedAt[st] = boardCost;
        cameFrom[st] = prev;
        heap.push_back({c, st});
        std::push_heap(heap.begin(), heap.end());
    };
    const auto stateOf = [&](std::size_t L, std::size_t k, int r) { return static_cast<std::size_t>(r) * perRide + first[L] + k; };
    // boarding from the trip's start: the walk, the mean wait, the way in
    for (std::size_t L = 0; L < tt.lines.size(); ++L) {
        if (reachOf[L] < 0) continue;
        const TransitTimetable::Line& line = tt.lines[L];
        for (std::size_t k = 0; k < line.stops.size(); ++k) {
            const Real wa = (line.stops[k].wait - from).length();
            if (wa > reachOf[L]) continue;
            const std::size_t st = stateOf(L, k, 0);
            const Real waitIn = 0.5 * line.headwaySeconds + line.stops[k].accessSeconds;
            push(st, wa / pace + waitIn, st, -1, wa / pace);
        }
    }
    Real bestEnd = inf;
    std::size_t bestEndState = 0;
    while (!heap.empty()) {
        std::pop_heap(heap.begin(), heap.end());
        const Q q = heap.back();
        heap.pop_back();
        if (q.c > cost[q.s] || q.c >= bestEnd) continue;
        const int r = static_cast<int>(q.s / perRide);
        const std::size_t flat = q.s % perRide;
        const std::size_t L = static_cast<std::size_t>(std::upper_bound(first.begin(), first.end(), flat) - first.begin()) - 1;
        const std::size_t k = flat - first[L];
        const TransitTimetable::Line& line = tt.lines[L];
        const std::size_t n = line.stops.size();
        const bool boardedHere = boardState[q.s] == static_cast<int64_t>(q.s);
        // OFF HERE, to the trip's end (not where they got on)
        if (!boardedHere) {
            const Real wb = (line.stops[k].wait - to).length();
            if (wb <= reachOf[L]) {
                const Real end = q.c + line.stops[k].accessSeconds + wb / pace;
                if (end < bestEnd) {
                    bestEnd = end;
                    bestEndState = q.s;
                }
            }
            // ...or off here and onto another line (a change)
            if (r + 1 < rides && L < tt.transfers.size() && k < tt.transfers[L].size())
                for (const TransitTimetable::Transfer& t : tt.transfers[L][k]) {
                    if (reachOf[t.line] < 0) continue;
                    const TransitTimetable::Line& next = tt.lines[t.line];
                    const std::size_t st = stateOf(t.line, t.stop, r + 1);
                    const Real c = q.c + line.stops[k].accessSeconds + t.metres / pace + 0.5 * next.headwaySeconds +
                                   next.stops[t.stop].accessSeconds;
                    push(st, c, st, static_cast<int64_t>(q.s), q.c + line.stops[k].accessSeconds + t.metres / pace);
                }
        }
        // ON along the line: to its next stop (round a loop; an open line ends at its last)
        if (line.loop || k + 1 < n) {
            const std::size_t k2 = (k + 1) % n;
            if (k2 != static_cast<std::size_t>(static_cast<int64_t>(boardState[q.s]) - static_cast<int64_t>(stateOf(L, 0, r)))) {
                const std::size_t st = stateOf(L, k2, r);
                push(st, q.c + line.stops[k].toNextSeconds, static_cast<std::size_t>(boardState[q.s]), cameFrom[q.s], boardedAt[q.s]);
            }
        }
    }
    if (bestEnd == inf) return best;
    // the rides, back from the end
    std::vector<TransitJourney::Ride> back;
    std::size_t at = bestEndState;
    while (true) {
        const std::size_t boardSt = static_cast<std::size_t>(boardState[at]);
        const std::size_t flatA = at % perRide, flatB = boardSt % perRide;
        const std::size_t L = static_cast<std::size_t>(std::upper_bound(first.begin(), first.end(), flatA) - first.begin()) - 1;
        TransitJourney::Ride ride;
        ride.line = static_cast<int>(L);
        ride.board = static_cast<int>(flatB - first[L]);
        ride.alight = static_cast<int>(flatA - first[L]);
        ride.seconds = cost[at] - boardedAt[at] + tt.lines[L].stops[static_cast<std::size_t>(ride.alight)].accessSeconds;
        back.push_back(ride);
        if (cameFrom[at] < 0) break;
        at = static_cast<std::size_t>(cameFrom[at]);
    }
    best.rides.assign(back.rbegin(), back.rend());
    best.estimate = bestEnd;
    return best;
}

TripLeg estimateLeg(const TravelCatalog& cat, int mode, Vec2 from, Vec2 to, Real roadSlowdown, Real walkPace,
                    Real feelsLikeC) {
    TripLeg leg;
    if (mode < 0 || mode >= static_cast<int>(cat.modes.size())) return leg;
    const TravelMode& m = cat.modes[static_cast<std::size_t>(mode)];
    leg.mode = mode;
    leg.from = from;
    leg.to = to;
    leg.metres = (to - from).length() * m.detour;
    const Real speed = m.roads ? m.estimateSpeed / std::max(Real(1), roadSlowdown) : m.speedFor(walkPace, feelsLikeC);
    leg.minutes = (speed > 0 ? leg.metres / speed / 60.0 : 0.0) + m.startMinutes + m.endMinutes;
    return leg;
}

TripPlan planTrip(const TripNetwork& nav, const TravelCatalog& cat, const TripRequest& req) {
    TripPlan plan;
    // (the roads as slow as the last trips on them found them: traffic in the estimate, ADR-0722)
    const Real slowdown = nav.driving ? nav.driving->trafficSlowdown() : Real(1);
    plan.from = req.from;
    plan.to = req.to;
    const int maxLegs = std::min(req.maxLegs, kMaxPlanLegs);
    // Whether the person may use a row this time: not ruled out, and they have what it requires.
    auto ruledOut = [&](int mode) {
        return std::find(req.ruledOut.begin(), req.ruledOut.end(), mode) != req.ruledOut.end();
    };
    auto has = [&](const TravelMode& m) { return m.needsTrait < 0 || ((req.traits >> m.needsTrait) & 1u) != 0; };
    // A leg longer than its way suits is not made that way.
    auto tooLong = [&](const TravelMode& m, const TripLeg& l) {
        return m.longestLegMinutes > 0 && engine::strictlyPast(l.minutes, m.longestLegMinutes, kSameMinutes);
    };
    // A VEHICLE IN HAND: the person is in it on the road, so the trip is made in it and no other way is priced.
    const OwnedVehicle* inHand = nullptr;
    for (const OwnedVehicle& ov : req.vehicles)
        if (ov.inHand && !inHand) inHand = &ov;
    // ...AND ONE ON AN OUTING: the trip is made in it, no other way priced (an outing that left home in it ends in it)
    const OwnedVehicle* mustTake = nullptr;
    for (const OwnedVehicle& ov : req.vehicles)
        if (ov.mustTake && ov.free && !mustTake) mustTake = &ov;
    // THE BEST SO FAR (weighted minutes of the possible options priced already), and the least a metre on foot can be
    // minded (the cheapest weight over speed of the ways on foot the person has): a ride whose walks in a straight line
    // at that, and its ride, cannot beat the best so far is never chosen (ties go to the earlier row), so its walks are
    // not routed. (On the island a train was priced for every plan, two long walks each: planning 2.8 -> 5.7 ms a tick.)
    Real bestSoFar = std::numeric_limits<Real>::infinity();
    Real footPerMetre = std::numeric_limits<Real>::infinity();   // weighted minutes a metre, at best
    for (const TravelMode& fm : cat.modes)
        if (!fm.roads && !fm.isTransit() && !fm.ownVehicle && has(fm) && fm.speed > 0)
            footPerMetre = std::min(footPerMetre, fm.weightIn(req.rainMmH, req.feelsLikeC, req.sun, req.mindsWalking, req.loads) /
                                                      (fm.speedFor(req.walkPace, req.feelsLikeC) * 60.0));
    // TWO POINTS JOINED ON FOOT (ADR-0689): each joins the walks in the same part (TripNetwork::walkParts), or the parts
    // are not known; a point that joins no walk is left to the leg (its route, when it begins)
    const auto footJoined = [&](Vec2 a, Vec2 b) {
        if (!nav.walkParts || !nav.model || !nav.walker) return true;
        const engine::WalkJoin ja = nav.model->walkJoinNear(a, nav.walker->open, nav.walkParts);
        const engine::WalkJoin jb = nav.model->walkJoinNear(b, nav.walker->open, nav.walkParts);
        return !ja.valid() || !jb.valid() || ja.part == jb.part;
    };
    TransitJourney sharedJourney;   // (the transit ways' journey with changes, ADR-0574)
    bool journeyDone = false;
    for (std::size_t i = 0; i < cat.modes.size(); ++i) {
        const TravelMode& m = cat.modes[i];
        const int mode = static_cast<int>(i);
        TripOption o;
        o.mode = mode;
        // (by estimate: whether a route there exists is found when the leg begins, ADR-0689 -- but on foot, not across
        // parts of the walks no footpath joins)
        auto leg = [&](int legMode, Vec2 a, Vec2 b, LegEnd end) {
            const TravelMode& lm = cat.modes[static_cast<std::size_t>(legMode)];
            if (!lm.roads && !lm.isTransit() && !footJoined(a, b)) {
                o.why = "no way on foot (no footpath joins the two)";
                return false;
            }
            TripLeg l = estimateLeg(cat, legMode, a, b, slowdown, req.walkPace, req.feelsLikeC);
            if (tooLong(lm, l)) {
                o.why = "too far for " + lm.name + " (" + minutesText(l.minutes) + " min, at most " +
                        minutesText(lm.longestLegMinutes) + ")";
                return false;
            }
            l.end = end;
            o.legs.push_back(std::move(l));
            return true;
        };
        // TO AND FROM A VEHICLE: by the way the table fixes for it, or else by the cheapest way on foot the person has
        // (weighted minutes; ties to the earlier row), so someone with a board skates to the car when that is quicker.
        auto footLeg = [&](Vec2 a, Vec2 b, LegEnd end, const std::string& whyNot) {
            if (m.access >= 0) return leg(m.access, a, b, end);
            TripLeg best;
            Real bestWeighted = 0;
            if (!footJoined(a, b)) { o.why = whyNot + " on foot (no footpath joins the two)"; return false; }
            for (std::size_t f = 0; f < cat.modes.size(); ++f) {
                const TravelMode& fm = cat.modes[f];
                if (fm.roads || fm.isTransit() || fm.ownVehicle || !has(fm) || ruledOut(static_cast<int>(f))) continue;
                TripLeg l;
                l = estimateLeg(cat, static_cast<int>(f), a, b, slowdown, req.walkPace, req.feelsLikeC);
                if (tooLong(fm, l)) continue;
                const Real weighted = l.minutes * fm.weightIn(req.rainMmH, req.feelsLikeC, req.sun, req.mindsWalking, req.loads);
                if (best.mode < 0 || weighted < bestWeighted) {
                    best = std::move(l);
                    bestWeighted = weighted;
                }
            }
            if (best.mode < 0) { o.why = whyNot + " on foot"; return false; }
            best.end = end;
            o.legs.push_back(std::move(best));
            return true;
        };
        if (!has(m)) {
            o.offered = false;
            o.why = "needs " + m.needs;
        } else if (ruledOut(mode)) {
            o.why = "ruled out (a leg of it could not be done)";
        } else if (m.isTransit() && (!nav.transit || !nav.transit->any(m.transit))) {
            o.offered = false;   // (no such line anywhere, ADR-0484: not a way anyone weighs, so the plan's reason leaves it out)
            o.why = "no " + m.transit + " line";
        } else if (inHand && inHand->mode != mode) {
            o.why = "at the wheel of the " + cat.modes[static_cast<std::size_t>(inHand->mode)].name;
        } else if (!inHand && mustTake && mustTake->mode != mode) {
            o.why = "on an outing in the " + cat.modes[static_cast<std::size_t>(mustTake->mode)].name + ": it comes home";
        } else if (inHand) {
            o.possible = leg(mode, inHand->at, inHand->leaveAt, LegEnd::VehicleLeft) &&
                         footLeg(inHand->leaveAt, req.to, LegEnd::Door, "no route from where the " + m.name + " is left");
        } else if (m.isTransit()) {
            // BY BUS OR TRAIN (ADR-0484; step 4f): on foot to a stop, the wait (half the line's headway), the way in, the
            // ride along the line to a stop and the way out, on foot to the door. The stops are picked by an estimate
            // (straight-line walks at the walk's pace, the timetable's ride); only the best pair's walks are routed.
            const TransitTimetable* tt = nav.transit;
            const int walkRow = cat.find("walk");
            const Real pace = walkRow >= 0 ? cat.modes[static_cast<std::size_t>(walkRow)].speed : Real(1.4);
            // WITH CHANGES (ADR-0574): every transit way the person has may carry part of it (a local bus to the
            // regional one, that to a train), so long as this way carries some of it; else this way's own best line
            std::vector<std::pair<std::string, Real>> nets;
            std::vector<std::pair<std::string, int>> rowOf;   // (network, its row)
            for (std::size_t f = 0; f < cat.modes.size(); ++f) {
                const TravelMode& fm = cat.modes[f];
                if (!fm.isTransit() || !has(fm) || ruledOut(static_cast<int>(f)) || !tt || !tt->any(fm.transit)) continue;
                bool seen = false;
                for (const std::pair<std::string, int>& r : rowOf) seen = seen || r.first == fm.transit;
                if (seen) continue;
                nets.push_back({fm.transit, fm.stopReach});
                rowOf.push_back({fm.transit, static_cast<int>(f)});
            }
            const auto rowFor = [&](int line) {
                for (const std::pair<std::string, int>& r : rowOf)
                    if (r.first == tt->lines[static_cast<std::size_t>(line)].network) return r.second;
                return mode;
            };
            // (the same for every transit way of this trip: searched once)
            if (!journeyDone) {
                sharedJourney = tt ? bestJourney(*tt, nets, req.from, req.to, pace, kMostRides) : TransitJourney();
                journeyDone = true;
            }
            TransitJourney jr = sharedJourney;
            bool carries = false;
            for (const TransitJourney::Ride& r : jr.rides) carries = carries || tt->lines[static_cast<std::size_t>(r.line)].network == m.transit;
            if (jr.found() && !carries) jr = bestJourney(*tt, {{m.transit, m.stopReach}}, req.from, req.to, pace, 1);
            if (!jr.found()) {
                o.why = "no stop near both ends";
            } else {
                // its least: the walks in straight lines and the rides by the timetable, each at its own way's weight
                Real bound = 0;
                Vec2 prev = req.from;
                for (const TransitJourney::Ride& r : jr.rides) {
                    const std::vector<TransitTimetable::Stop>& st = tt->lines[static_cast<std::size_t>(r.line)].stops;
                    const TravelMode& rm = cat.modes[static_cast<std::size_t>(rowFor(r.line))];
                    bound += (st[static_cast<std::size_t>(r.board)].wait - prev).length() * footPerMetre +
                             (rm.startMinutes + r.seconds / 60.0 + rm.endMinutes) * rm.weightIn(req.rainMmH, req.feelsLikeC, req.sun, req.mindsWalking, req.loads);
                    prev = st[static_cast<std::size_t>(r.alight)].wait;
                }
                bound += (req.to - prev).length() * footPerMetre;
                if (bound >= bestSoFar) {
                    o.why = "no quicker";   // (its least, the walks in a straight line: never chosen, so not routed)
                } else {
                    o.possible = true;
                    prev = req.from;
                    bool firstRide = true;
                    for (const TransitJourney::Ride& r : jr.rides) {
                        if (!o.possible) break;
                        const std::vector<TransitTimetable::Stop>& st = tt->lines[static_cast<std::size_t>(r.line)].stops;
                        const Vec2 board = st[static_cast<std::size_t>(r.board)].wait, alight = st[static_cast<std::size_t>(r.alight)].wait;
                        o.possible = footLeg(prev, board, LegEnd::Stop, firstRide ? "no route to the stop" : "no route between the stops");
                        firstRide = false;
                        if (!o.possible) break;
                        o.legs.back().line = r.line;
                        o.legs.back().toStop = r.board;
                        const int rideRow = rowFor(r.line);
                        const TravelMode& rm = cat.modes[static_cast<std::size_t>(rideRow)];
                        TripLeg ride;
                        ride.mode = rideRow;
                        ride.end = LegEnd::Stop;
                        ride.from = board;
                        ride.to = alight;
                        ride.minutes = rm.startMinutes + r.seconds / 60.0 + rm.endMinutes;
                        ride.line = r.line;
                        ride.fromStop = r.board;
                        ride.toStop = r.alight;
                        o.legs.push_back(ride);
                        prev = alight;
                    }
                    if (o.possible) o.possible = footLeg(prev, req.to, LegEnd::Door, "no route from the stop");
                }
            }
        } else if (!m.ownVehicle) {
            o.possible = leg(mode, req.from, req.to, LegEnd::Door);
        } else {
            const OwnedVehicle* v = nullptr;
            for (const OwnedVehicle& ov : req.vehicles)
                if (ov.mode == mode) { v = &ov; break; }
            if (!v) {
                o.why = "no " + m.name;
            } else if (!v->free) {
                o.why = "the " + m.name + " is in use";
            } else {
                o.possible = footLeg(req.from, v->at, LegEnd::Vehicle, "no route to the " + m.name) &&
                             leg(mode, v->at, v->leaveAt, LegEnd::VehicleLeft) &&
                             footLeg(v->leaveAt, req.to, LegEnd::Door, "no route from where the " + m.name + " is left");
            }
        }
        if (o.possible && static_cast<int>(o.legs.size()) > maxLegs) {
            o.possible = false;
            o.why = std::to_string(o.legs.size()) + " legs, and a plan holds at most " + std::to_string(maxLegs);
        }
        if (o.possible) {
            for (const TripLeg& l : o.legs) {
                o.minutes += l.minutes;
                o.weighted += l.minutes * cat.modes[static_cast<std::size_t>(l.mode)].weightIn(req.rainMmH, req.feelsLikeC, req.sun, req.mindsWalking, req.loads);
            }
            bestSoFar = std::min(bestSoFar, o.weighted);
        } else {
            o.legs.clear();
        }
        plan.options.push_back(std::move(o));
    }
    for (std::size_t i = 0; i < plan.options.size(); ++i) {
        const TripOption& o = plan.options[i];
        if (o.possible && (plan.chosen < 0 || o.weighted < plan.options[static_cast<std::size_t>(plan.chosen)].weighted))
            plan.chosen = static_cast<int>(i);
    }
    for (const TripOption& o : plan.options)
        if (o.offered) plan.reason += (plan.reason.empty() ? "" : ", ") + describeOption(cat, o);
    plan.reason += ": " + (plan.chosen >= 0 ? cat.modes[static_cast<std::size_t>(plan.choice()->mode)].name
                                            : std::string("no way there"));
    return plan;
}

bool fixedLegs(const TravelCatalog& cat, const TripOption& o, FixedLegs& out, std::string* err) {
    auto refuse = [&](const std::string& why) {
        const std::string name = o.mode >= 0 && o.mode < static_cast<int>(cat.modes.size())
                                     ? cat.modes[static_cast<std::size_t>(o.mode)].name : std::string("?");
        if (err) *err = "travel.lua: modes `" + name + "`: " + why;
        return false;
    };
    if (!o.possible) return refuse("this way is not possible (" + o.why + ")");
    if (o.legs.size() > static_cast<std::size_t>(kMaxPlanLegs))
        return refuse("a plan of " + std::to_string(o.legs.size()) + " legs; a plan holds at most " +
                      std::to_string(kMaxPlanLegs) + " (kMaxPlanLegs)");
    FixedLegs f;
    for (const TripLeg& l : o.legs) {
        const long seconds = std::lround(std::max(Real(0), l.minutes) * 60.0);
        if (seconds > kMaxLegSeconds)
            return refuse("leg " + std::to_string(f.count + 1) + " takes " + std::to_string(seconds) +
                          " s; a stored leg holds at most " + std::to_string(kMaxLegSeconds));
        if (l.mode < 0 || l.mode > 255) return refuse("leg " + std::to_string(f.count + 1) + " names no row");
        FixedLeg& d = f.legs[f.count++];
        d.way = static_cast<uint8_t>(l.mode);
        d.end = l.end;
        d.seconds = static_cast<uint16_t>(seconds);
        if (l.end == LegEnd::Stop) {
            if (l.line < 0 || l.line > 255 || l.toStop < 0 || l.toStop > 65535)
                return refuse("leg " + std::to_string(f.count) + " ends at a stop it does not name");
            d.line = static_cast<uint8_t>(l.line);
            d.stop = static_cast<uint16_t>(l.toStop);
        }
    }
    out = f;
    return true;
}

std::string describeOption(const TravelCatalog& cat, const TripOption& o) {
    const std::string& name = cat.modes[static_cast<std::size_t>(o.mode)].name;
    if (!o.possible) return name + " -- " + o.why;
    std::string s = name + " " + minutesText(o.minutes) + " min";
    if (o.legs.size() > 1) {
        s += " (";
        for (std::size_t i = 0; i < o.legs.size(); ++i)
            s += (i ? " + " : "") + minutesText(o.legs[i].minutes) + " " +
                 cat.modes[static_cast<std::size_t>(o.legs[i].mode)].name;
        s += ")";
    }
    return s;
}

std::string metresText(Real m) {
    const long v = std::lround(std::max(Real(0), m));
    std::string digits = std::to_string(v), s;
    for (std::size_t i = 0; i < digits.size(); ++i) {
        if (i > 0 && (digits.size() - i) % 3 == 0) s += ',';
        s += digits[i];
    }
    return s + " m";
}

std::string describeRoads(const TravelCatalog& cat, const TripLeg& leg) {
    std::string s;
    for (std::size_t k = 0; k < leg.kindMetres.size() && k < cat.roadKinds.size(); ++k) {
        if (leg.kindMetres[k] < 0.5) continue;
        const RoadKind& rk = cat.roadKinds[k];
        const int n = k < leg.kindStretches.size() ? leg.kindStretches[k] : 0;
        s += (s.empty() ? "" : ", ") +
             (rk.count ? std::to_string(n) + " " + (n == 1 && !rk.one.empty() ? rk.one : rk.name)
                       : metresText(leg.kindMetres[k]) + " " + rk.name);
    }
    return s;
}

Real kindMetres(const TravelCatalog& cat, const TripLeg& leg, const std::string& name) {
    for (std::size_t k = 0; k < cat.roadKinds.size() && k < leg.kindMetres.size(); ++k)
        if (cat.roadKinds[k].name == name) return leg.kindMetres[k];
    return 0;
}

}  // namespace citysim
