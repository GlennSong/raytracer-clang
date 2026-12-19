#include "brain_planner.h"

#include <cstdio>

namespace citysim {
namespace brain {

static_assert(kMaxLegs == kMaxPlanLegs, "the brain's record and the trip planner hold the same number of legs");

void TripPlanner::noted(const PlanAsk&, const PlanNote& note) {
    lastReason_ = note.reason;
    lastError_ = note.error;
}

bool TripPlanner::plan(const PlanAsk& ask, PlanLegs& out, PlanNote& note) const {
    TripRequest req;
    req.from = ask.from;
    if (!world_.positionOf(ask.to, req.to)) {
        note.error = "the world does not know place " + std::to_string(ask.to.id);
        return false;
    }
    req.traits = ask.traits;
    {   // (at setting out, where they set out: ADR-0611)
        const World::WeatherHere w = world_.weatherAt(ask.from);
        req.rainMmH = w.rainMmH;
        req.feelsLikeC = w.feelsLikeC;
        req.sun = w.sun;
    }
    world_.walking(ask.agent, req.walkPace, req.mindsWalking);
    req.loads = world_.loadsOn(ask.agent, ask.to);
    for (int way = 0; way < static_cast<int>(travel_.modes.size()); ++way)
        if ((ask.ruledOut >> way) & 1u) req.ruledOut.push_back(way);
    // THE HOUSEHOLD'S CAR: where it stands now, whether it is free now, and the space near the door it would be left
    // in. It serves every way that needs a vehicle of one's own (today the one such way; a second kind of owned thing,
    // a bike, needs the record to say which handle is which).
    PlaceRef carAt, leaveAt;
    Vec2 carPoint, leavePoint;
    // AT THE WHEEL (ADR-0442) the car is where the person is, on the road, and it is theirs: the plan is made in it.
    if (ask.atTheWheel) carPoint = ask.from;
    const bool carKnown = ask.car.valid() && ask.car.id <= kMaxHandle &&
                          (ask.atTheWheel || (world_.carStanding(ask.car, carAt) && world_.positionOf(carAt, carPoint)));
    // (where the drive will be left: the kerb nearest the door, or, at the wheel already driving to a space for it, that)
    const bool aimed = ask.atTheWheel && ask.aimAt.valid();
    if (aimed) leaveAt = ask.aimAt;
    const bool haveCar = carKnown && (aimed || world_.kerbNear(ask.to, ask.car, leaveAt)) && world_.positionOf(leaveAt, leavePoint);
    if (ask.atTheWheel && !haveCar) {
        note.error = "at the wheel, and there is no kerb space near place " + std::to_string(ask.to.id);
        return false;
    }
    if (haveCar) {
        const bool isFree = ask.atTheWheel || world_.carFreeFor(ask.car, ask.agent);
        for (std::size_t i = 0; i < travel_.modes.size(); ++i)
            if (travel_.modes[i].ownVehicle) {
                OwnedVehicle v{static_cast<int>(i), carPoint, leavePoint, isFree, ask.atTheWheel, world_.carClass(ask.car)};
                v.onLane = ask.atTheWheel && world_.carOnLane(ask.car, v.lane);
                v.mustTake = !ask.atTheWheel && isFree && world_.carComesHome(ask.agent, ask.car, ask.to);
                req.vehicles.push_back(v);
            }
    }
    TripPlan trip = planTrip(nav_, travel_, req);
    // (the car on an outing has no way there -- no route, a part of the roads it cannot leave: any way, rather than none)
    if (!trip.valid()) {
        bool had = false;
        for (OwnedVehicle& v : req.vehicles) {
            had = had || v.mustTake;
            v.mustTake = false;
        }
        if (had) trip = planTrip(nav_, travel_, req);
    }
    note.reason = trip.reason;
    if (req.loads > 0) {   // (carrying: said, so the choice can be read)
        char said[48];
        std::snprintf(said, sizeof said, " (carrying %.3g load%s)", static_cast<double>(req.loads), req.loads == 1 ? "" : "s");
        note.reason += said;
    }
    if (!trip.valid()) {
        note.error = "no way there (" + trip.reason + ")";
        return false;
    }
    FixedLegs fixed;
    if (!fixedLegs(travel_, *trip.choice(), fixed, &note.error)) return false;
    PlanLegs legs;
    for (int i = 0; i < fixed.count; ++i) {
        const FixedLeg& leg = fixed.legs[i];
        const bool usesCar = travel_.modes[leg.way].ownVehicle;
        // what each leg ends at, as the place the world named
        PlaceRef end = ask.to;
        if (leg.end == LegEnd::Vehicle) end = carAt;
        else if (leg.end == LegEnd::VehicleLeft) end = leaveAt;
        else if (leg.end == LegEnd::Stop && !world_.stopPlace(leg.line, leg.stop, end)) {
            note.error = "the plan names stop " + std::to_string(leg.stop) + " of transit line " + std::to_string(leg.line) +
                         ", which the world does not know";
            return false;
        }
        legs.end[i] = end.id;
        // (a ride's handle is its transit line: the ride skill is told which bus or train to get on)
        const bool rides = travel_.modes[leg.way].isTransit();
        legs.use[i] = packLegUse(leg.way, usesCar ? ask.car.id : rides ? static_cast<uint32_t>(leg.line) : kNoHandle);
        legs.seconds[i] = leg.seconds;
    }
    legs.count = fixed.count;
    out = legs;
    return true;
}

}  // namespace brain
}  // namespace citysim
