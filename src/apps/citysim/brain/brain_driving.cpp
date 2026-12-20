#include "brain_driving.h"

#include "../../driving/trip_places.h"   // driving::roomFor

#include <algorithm>

namespace citysim {
namespace brain {

namespace {
// The driving's kinds of event, in its own order (driving::EventKind), as brain.lua names them.
const char* const kDrivingEventNames[driving::kEventKindCount] = {
    "parked", "no_route", "cannot_park", "missed_turn", "crashed", "ended_early",
    "got_up",   // (a wreck cleared: its driver gets up and goes on without the car)
};
constexpr uint32_t kIndexMask = (1u << RoadPlaces::kIndexBits) - 1;
}  // namespace

RoadPlaces::RoadPlaces(const engine::RoadModel& model, uint32_t tag) : model_(model), tag_(tag & ~kIndexMask) {
    for (std::size_t s = 0; s < model.streets.size(); ++s)
        for (const engine::KerbSpace& space : model.kerbSpacesOf(engine::ModelStreetId(static_cast<uint32_t>(s)))) {
            if (spaces_.size() >= kIndexMask || indexOf_.count(keyOf(space))) continue;
            indexOf_.emplace(keyOf(space), static_cast<uint32_t>(spaces_.size()));
            spaces_.push_back(space);
        }
}

uint64_t RoadPlaces::keyOf(const engine::KerbSpace& s) {
    return (static_cast<uint64_t>(s.street.index) << 33) ^ (static_cast<uint64_t>(s.dir > 0 ? 1 : 0) << 32) ^ s.index;
}

bool RoadPlaces::owns(PlaceRef place) const {
    return place.valid() && (place.id & ~kIndexMask) == tag_ && (place.id & kIndexMask) < spaces_.size() + model_.driveways.size();
}

const engine::ModelDriveway* RoadPlaces::drivewayOf(PlaceRef place) const {
    if (!owns(place)) return nullptr;
    const uint32_t i = place.id & kIndexMask;
    return i >= spaces_.size() ? &model_.driveways[i - spaces_.size()] : nullptr;
}

PlaceRef RoadPlaces::placeOfDriveway(std::size_t index) const {
    PlaceRef out;
    if (index < model_.driveways.size() && spaces_.size() + index < kIndexMask) out.id = tag_ | static_cast<uint32_t>(spaces_.size() + index);
    return out;
}

PlaceRef RoadPlaces::placeOf(const engine::KerbSpace& space) const {
    PlaceRef out;
    if (!space.valid()) return out;
    const std::unordered_map<uint64_t, uint32_t>::const_iterator it = indexOf_.find(keyOf(space));
    if (it != indexOf_.end()) out.id = tag_ | it->second;
    return out;
}

bool RoadPlaces::spaceOf(PlaceRef place, engine::KerbSpace& out) const {
    if (!owns(place) || (place.id & kIndexMask) >= spaces_.size()) return false;
    out = spaces_[place.id & kIndexMask];
    return true;
}

bool RoadPlaces::positionOf(PlaceRef place, Vec2& out) const {
    if (const engine::ModelDriveway* d = drivewayOf(place)) {
        out = d->stall;
        return true;
    }
    engine::KerbSpace space;
    engine::KerbSpacePose pose;
    if (!spaceOf(place, space) || !model_.kerbSpacePose(space, pose)) return false;
    out = pose.at;
    return true;
}

bool RoadPlaces::laneBeside(PlaceRef place, driving::PathPoint& out) const {
    engine::KerbSpace space;
    const engine::ModelDriveway* d = drivewayOf(place);
    if (!d && !spaceOf(place, space)) return false;
    const engine::KerbLanePlace lane = d ? model_.drivewayLane(*d) : model_.kerbLaneBeside(space);
    if (!lane.valid()) return false;
    out.path = lane.path;
    out.along = lane.along;
    return true;
}

std::vector<PlaceRef> RoadPlaces::spacesNear(Vec2 door, Real reach, std::size_t most) const {
    std::vector<PlaceRef> out;
    const engine::RoadFrontage frontage = model_.frontageAt(door);
    if (!frontage.street.valid()) return out;
    for (const engine::KerbSpaceNear& found : model_.kerbSpacesNear(frontage, reach, most)) {
        const PlaceRef place = placeOf(found.space);
        if (place.valid()) out.push_back(place);
    }
    return out;
}

LaneDrivingSkill::LaneDrivingSkill(driving::Driving& driving, const KerbLanes& lanes) : driving_(driving), lanes_(lanes) {
    for (EventId& e : events_) e = kNoId;
}

Real LaneDrivingSkill::lengthOf(uint32_t vehicleClass) const {
    const driving::VehicleClasses& classes = driving_.vehicleClasses();
    return vehicleClass < classes.size() ? classes.at(vehicleClass).length : Real(0);
}

bool LaneDrivingSkill::bindEvents(const BrainTable& table, std::string* err) {
    for (uint8_t k = 0; k < driving::kEventKindCount; ++k) {
        const int e = table.event(kDrivingEventNames[k]);
        if (e < 0) {
            if (err) *err = table.file + ": events has no `" + kDrivingEventNames[k] + "`, which the driving reports";
            return false;
        }
        events_[k] = static_cast<EventId>(e);
    }
    return true;
}

bool LaneDrivingSkill::pullOut(CarRef car, PlaceRef space) {
    const driving::CarId id(car.id);
    if (driving_.car(id)) return true;   // already on the road (left in the lane by an earlier trip)
    driving::PathPoint at;
    const uint32_t cls = lanes_.vehicleClassOf(car);
    return lanes_.kerbLane(space, lengthOf(cls), at) && driving_.placeCarInSpace(id, cls, at, lanes_.kerbOffset(space));
}

bool LaneDrivingSkill::beginTrip(CarRef car, AgentId person, PlaceRef fromSpace, PlaceRef toSpace, Real fractionDone) {
    const driving::CarId id(car.id);
    // a car not yet on the road starts from the space it was planned from, or, part-way through the drive, that far
    // along its route
    const uint32_t cls = lanes_.vehicleClassOf(car);
    if (!driving_.car(id)) {
        const bool placed = fractionDone > 0 ? placeAlong(car, cls, fromSpace, toSpace, fractionDone) : pullOut(car, fromSpace);
        if (!placed) return false;
    }
    driving::PathPoint to;
    if (!lanes_.kerbLane(toSpace, lengthOf(cls), to)) return false;
    return driving_.beginTrip(id, static_cast<driving::PersonId>(person), to, lanes_.kerbOffset(toSpace)).valid();
}

bool LaneDrivingSkill::placeAlong(CarRef car, uint32_t vehicleClass, PlaceRef fromSpace, PlaceRef toSpace, Real fractionDone) {
    const driving::CarId id(car.id);
    if (driving_.car(id)) return true;
    driving::PathPoint from, to;
    const Real length = lengthOf(vehicleClass);
    if (!driving_.roads() || !lanes_.kerbLane(fromSpace, length, from) || !lanes_.kerbLane(toSpace, length, to)) return false;
    return driving::putCarAlong(driving_, id, vehicleClass, from, to, fractionDone);
}

bool LaneDrivingSkill::routeFor(uint32_t vehicleClass, PlaceRef fromSpace, PlaceRef toSpace, driving::Route& out) const {
    driving::PathPoint from, to;
    const Real length = lengthOf(vehicleClass);
    if (!driving_.roads() || !lanes_.kerbLane(fromSpace, length, from) || !lanes_.kerbLane(toSpace, length, to)) return false;
    out = driving_.routeBetween(vehicleClass, from, to);
    return out.found;
}

void LaneDrivingSkill::endTrip(CarRef car) {
    const driving::CarId id(car.id);
    const driving::TripId trip = driving_.tripOf(id);
    if (trip.valid() && driving_.endTrip(trip)) endedHere_.push_back(id);
}

void LaneDrivingSkill::park(CarRef car, PlaceRef) { driving_.removeCar(driving::CarId(car.id)); }

bool LaneDrivingSkill::changeDestination(CarRef car, PlaceRef toSpace) {
    const driving::CarId id(car.id);
    const driving::TripId trip = driving_.tripOf(id);
    const engine::LaneGraph* roads = driving_.roads();
    driving::PathPoint to;
    if (!trip.valid() || !driving_.car(id) || !roads || !lanes_.kerbLane(toSpace, lengthOf(lanes_.vehicleClassOf(car)), to))
        return false;
    // (a place off the road is refused here, so that the one way the driving can still refuse is "no route", which it
    // reports itself)
    if (to.path.index >= roads->paths.size() || to.along < 0 || to.along > roads->paths[to.path.index].length) return false;
    if (driving_.changeDestination(trip, to, lanes_.kerbOffset(toSpace))) return true;
    refusedHere_.push_back(id);
    return false;
}

void LaneDrivingSkill::report(Machine& machine) { report(machine, driving_.drainEvents()); }

void LaneDrivingSkill::report(Machine& machine, const std::vector<driving::Event>& events) {
    for (const driving::Event& e : events) {
        const uint8_t kind = static_cast<uint8_t>(e.kind);
        if (kind >= driving::kEventKindCount || events_[kind] == kNoId) continue;
        // (a car none of the brain's people drives: the host's own, as the near tier's lab cars, ADR-0447)
        if (e.person >= machine.agentCount()) continue;
        if (e.kind == driving::EventKind::EndedEarly) {
            const std::vector<driving::CarId>::iterator mine = std::find(endedHere_.begin(), endedHere_.end(), e.car);
            if (mine != endedHere_.end()) {
                endedHere_.erase(mine);
                continue;
            }
        }
        if (e.kind == driving::EventKind::NoRoute) {
            // a new destination the driving refused: the brain was told by changeDestination's answer
            const std::vector<driving::CarId>::iterator mine = std::find(refusedHere_.begin(), refusedHere_.end(), e.car);
            if (mine != refusedHere_.end()) {
                refusedHere_.erase(mine);
                continue;
            }
        }
        machine.post(static_cast<AgentId>(e.person), events_[kind], e.car.index);
    }
}

// ---- room to put a car into a lane -------------------------------------------------------------------------------------

namespace {
// The most stretches of path one question looks back over. Each uses up some of the distance, so only paths of no
// length could reach it; reaching it answers "not clear" (the car waits) rather than looking for ever.
constexpr int kMostStretchesBack = 64;
}  // namespace

LaneRoom::LaneRoom(const driving::Driving& driving) : driving_(driving) {
    const engine::LaneGraph* roads = driving_.roads();
    const std::size_t n = roads ? roads->paths.size() : 0;
    firstInto_.assign(n + 1, 0);
    if (!roads) return;
    // every "path, then the path after it" of the road, in path order
    std::vector<std::pair<uint32_t, uint32_t>> leads;
    for (uint32_t p = 0; p < n; ++p) {
        const engine::Path& path = roads->paths[p];
        for (uint32_t k = 0; k < path.next.count; ++k) {
            const engine::PathId next = roads->nextPaths[path.next.first + k];
            if (next.index < n) leads.push_back({p, next.index});
        }
    }
    for (const std::pair<uint32_t, uint32_t>& l : leads) ++firstInto_[l.second + 1];
    for (std::size_t i = 0; i < n; ++i) firstInto_[i + 1] += firstInto_[i];
    into_.resize(firstInto_[n]);
    std::vector<uint32_t> filled(n, 0);
    for (const std::pair<uint32_t, uint32_t>& l : leads) into_[firstInto_[l.second] + filled[l.second]++] = engine::PathId(l.first);
}

std::vector<engine::PathId> LaneRoom::pathsInto(engine::PathId path) const {
    std::vector<engine::PathId> out;
    if (path.index + 1 >= firstInto_.size()) return out;
    for (uint32_t k = firstInto_[path.index]; k < firstInto_[path.index + 1]; ++k) out.push_back(into_[k]);
    return out;
}

bool LaneRoom::clear(const driving::PathPoint& front, Real length, Real behind, Real ahead) const {
    const engine::LaneGraph* roads = driving_.roads();
    if (!roads || front.path.index + 1 >= firstInto_.size()) return false;
    const driving::PathLists& lists = driving_.pathLists();
    const Real pathLength = roads->paths[front.path.index].length;
    // on the lane itself: from as far back as it goes to `ahead` past the front
    const Real from = front.along - length - behind;
    if (!driving::carsOnStretch(lists, front.path, std::max(Real(0), from), std::min(pathLength, front.along + ahead)).empty())
        return false;
    // what is left of `behind` before the lane's start, back along every path that leads in
    struct Back {
        engine::PathId path;   // a path leading in
        Real left = 0;         // metres still to look back over, from its end
    };
    std::vector<Back> open;
    const auto openInto = [&](engine::PathId path, Real left) {
        if (!engine::strictlyPast(left, 0, engine::kSamePoint)) return;
        for (uint32_t k = firstInto_[path.index]; k < firstInto_[path.index + 1]; ++k) open.push_back(Back{into_[k], left});
    };
    openInto(front.path, -from);
    for (int looked = 0; !open.empty(); ++looked) {
        if (looked >= kMostStretchesBack) return false;
        const Back b = open.back();
        open.pop_back();
        const Real len = roads->paths[b.path.index].length;
        if (!driving::carsOnStretch(lists, b.path, std::max(Real(0), len - b.left), len).empty()) return false;
        openInto(b.path, b.left - len);
    }
    return true;
}

}  // namespace brain
}  // namespace citysim
