#include "city_buses.h"

#include "city_car.h"       // CityBusRuns, carPosition
#include "city_driving.h"   // busService
#include "city_sim.h"       // Agent
#include "../driving/driving.h"
#include "../../engine/procgen/city/roads/road_model.h"

#include <algorithm>
#include <chrono>

namespace citysim {

void BusRiders::reset() {
    for (Rider& r : riders_) leaveSeat(r);
    riders_.clear();
    timetable_ = TransitTimetable();
    world_ = nullptr;
    model_ = nullptr;
    counts_ = Counts();
}

void BusRiders::build(const engine::RoadModel& model, const driving::Driving& d, const std::vector<uint8_t>& openWalks,
                      engine::World& world) {
    reset();
    world_ = &world;
    model_ = &model;
    const int bus = d.vehicleClasses().indexOf("bus");
    const BusService& service = busService();
    if (bus < 0 || model.busLines.empty() || !service.usable) return;
    for (const engine::ModelBusLine& line : model.busLines) {
        TransitTimetable::Line tl;
        tl.network = "bus";
        tl.source = static_cast<int>(timetable_.lines.size());
        tl.loop = true;   // (a bus line runs round)
        // (its kind's service, ADR-0574; a kind the file has not: the line is timed as no bus comes, 600 s a leg)
        const BusService::Kind* kind = service.kindOf(line.kind);
        tl.headwaySeconds = (kind ? kind->headwayMinutes : 60.0) * 60.0;
        std::vector<TransitTimetable::Stop>& stops = tl.stops;
        const std::size_t n = line.calls.size();
        for (std::size_t k = 0; k < n; ++k) {
            TransitTimetable::Stop st;
            const engine::WalkJoin w = model.busStopWalk(model.stopOf(line, k), openWalks);
            const engine::KerbLanePlace a = model.busStopLane(model.stopOf(line, k)), b = model.busStopLane(model.stopOf(line, (k + 1) % n));
            st.wait = w.valid() ? w.point : a.at;
            Real drive = 600;   // (no route: a leg nobody would wait for; Driving::busLineProblems said so at load)
            if (a.valid() && b.valid()) {
                driving::PathPoint pa, pb;
                pa.path = a.path;
                pa.along = a.along;
                pb.path = b.path;
                pb.along = b.along;
                const engine::roads::Route r = d.routeBetween(static_cast<uint32_t>(bus), pa, pb);
                if (r.found && kind) drive = r.seconds * kind->trafficFactor;
            }
            st.toNextSeconds = drive + service.dwellSeconds;
            stops.push_back(st);
        }
        timetable_.lines.push_back(std::move(tl));
    }
}

bool BusRiders::wait(int agent, int lineIn, uint32_t board, uint32_t alight) {
    if (lineIn < 0) return false;
    const uint32_t line = static_cast<uint32_t>(lineIn);
    if (line >= timetable_.lines.size() || board >= timetable_.lines[line].stops.size() || alight >= timetable_.lines[line].stops.size())
        return false;
    leaveSeatOf(agent);
    riders_.erase(std::remove_if(riders_.begin(), riders_.end(), [agent](const Rider& r) { return r.agent == agent; }), riders_.end());
    Rider r;
    r.agent = agent;
    r.line = line;
    r.board = board;
    r.alight = alight;
    riders_.push_back(r);
    ++counts_.waits;
    return true;
}

bool BusRiders::aboard(int agent, int lineIn, uint32_t alight, Vec2 near) {
    if (lineIn < 0) return false;
    const uint32_t line = static_cast<uint32_t>(lineIn);
    if (line >= timetable_.lines.size() || alight >= timetable_.lines[line].stops.size()) return false;
    leaveSeatOf(agent);
    riders_.erase(std::remove_if(riders_.begin(), riders_.end(), [agent](const Rider& r) { return r.agent == agent; }), riders_.end());
    Rider r;
    r.agent = agent;
    r.line = line;
    r.alight = alight;
    r.onBoard = true;
    // THEIR BUS: the line's nearest where the clock has them (ties: the lower numbered, so a run repeats). None of the
    // line's buses in the world yet: the first the tick sees.
    if (world_) {
        Real best = 0;
        uint32_t bestId = 0;
        world_->each<CityBusRuns, CityCarBody>([&](engine::Entity e, CityBusRuns& runs, CityCarBody& body) {
            const engine::Transform* t = world_->get<engine::Transform>(e);
            if (runs.line != line || !t) return;
            const Real d2 = (carPosition(*t) - near).lengthSquared();
            if (!r.bus.valid() || d2 < best || (d2 == best && body.id < bestId)) {
                r.bus = e;
                best = d2;
                bestId = body.id;
            }
        });
    }
    if (r.bus.valid()) takeSeat(r);
    riders_.push_back(r);
    return true;
}

std::string BusRiders::stopName(int line, uint32_t stop) const {
    if (!model_ || line < 0 || static_cast<std::size_t>(line) >= model_->busLines.size()) return std::string();
    const engine::ModelBusLine& L = model_->busLines[static_cast<std::size_t>(line)];
    if (stop >= L.calls.size()) return std::string();
    return "stop " + model_->stopOf(L, stop).name + " (line " + L.id + ")";
}

engine::Entity BusRiders::busOf(int agent) const {
    for (const Rider& r : riders_)
        if (r.agent == agent && r.onBoard) return r.bus;
    return engine::Entity{};
}

void BusRiders::cancel(int agent, std::vector<Agent>& agents) {
    leaveSeatOf(agent);
    for (const Rider& r : riders_)
        if (r.agent == agent && r.onBoard && agent >= 0 && static_cast<std::size_t>(agent) < agents.size())
            agents[static_cast<std::size_t>(agent)].indoors = false;   // put down where the bus is
    riders_.erase(std::remove_if(riders_.begin(), riders_.end(), [agent](const Rider& r) { return r.agent == agent; }), riders_.end());
}

bool BusRiders::riding(int agent) const {
    for (const Rider& r : riders_)
        if (r.agent == agent) return true;
    return false;
}

void BusRiders::takeSeat(Rider& r) {
    r.seat = -1;
    if (!book_ || !seatPlan_ || !r.bus.valid()) return;
    const SeatPlan* plan = seatPlan_(r.bus);
    if (!plan || plan->order.empty()) return;
    const engine::SpotGroup g = groupOf(r.bus);
    if (!book_->hasLayout(g)) book_->setLayout(g, plan->places);
    r.seat = book_->bookFirstFree(g, plan->order, r.agent);
}

void BusRiders::leaveSeat(Rider& r) {
    if (book_ && r.seat >= 0 && r.bus.valid()) book_->release(engine::SpotKey{groupOf(r.bus), static_cast<uint32_t>(r.seat)}, r.agent);
    r.seat = -1;
}

void BusRiders::leaveSeatOf(int agent) {
    for (Rider& r : riders_)
        if (r.agent == agent) leaveSeat(r);
}

void BusRiders::aboardOn(engine::Entity bus, std::vector<std::pair<int, int>>& seated, std::vector<int>& standing) const {
    for (const Rider& r : riders_) {
        if (!r.onBoard || r.bus != bus) continue;
        if (r.seat >= 0) seated.emplace_back(r.seat, r.agent);
        else standing.push_back(r.agent);
    }
}

int BusRiders::aboardOn(engine::Entity bus) const {
    int n = 0;
    for (const Rider& r : riders_) n += r.onBoard && r.bus == bus ? 1 : 0;
    return n;
}

std::vector<RideEvent> BusRiders::tick(std::vector<Agent>& agents) {
    std::vector<RideEvent> out;
    if (!world_ || riders_.empty()) return out;
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    tickRiders(agents, out);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    ++counts_.ticks;
    counts_.tickMs += ms;
    counts_.worstTickMs = std::max(counts_.worstTickMs, ms);
    return out;
}

void BusRiders::tickRiders(std::vector<Agent>& agents, std::vector<RideEvent>& out) {
    std::vector<std::pair<uint32_t, engine::Entity>> buses;
    world_->each<CityBusRuns, CityCarBody>(
        [&](engine::Entity e, CityBusRuns&, CityCarBody& body) { buses.push_back({body.id, e}); });
    std::sort(buses.begin(), buses.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    const int capacity = busService().capacity;
    for (const std::pair<uint32_t, engine::Entity>& b : buses) {
        const engine::Entity bus = b.second;
        const CityBusRuns& runs = *world_->get<CityBusRuns>(bus);
        const Vec2 at = carPosition(*world_->get<engine::Transform>(bus));
        int load = 0;
        for (const Rider& r : riders_) load += r.onBoard && r.bus == bus ? 1 : 0;
        std::vector<Rider> keep;
        keep.reserve(riders_.size());
        for (Rider& r : riders_) {
            if (r.agent < 0 || static_cast<std::size_t>(r.agent) >= agents.size() || r.line != runs.line) {
                keep.push_back(r);
                continue;
            }
            Agent& a = agents[static_cast<std::size_t>(r.agent)];
            if (r.onBoard && (r.bus == bus || r.bus == engine::Entity{})) {
                a.pos = at;   // carried where the bus is
                if (runs.standing && runs.stop == r.alight) {
                    // OFF at their stop: on the pavement where people wait for it
                    a.pos = timetable_.lines[r.line].stops[r.alight].wait;
                    a.indoors = false;
                    if (r.bus == bus) --load;
                    leaveSeat(r);
                    ++counts_.alightings;
                    out.push_back(RideEvent{r.agent, false});
                    continue;
                }
                if (r.bus == engine::Entity{}) {   // (the first bus of the line it is seen on: theirs, and a seat on it)
                    r.bus = bus;
                    takeSeat(r);
                }
                keep.push_back(r);
                continue;
            }
            if (!r.onBoard && runs.standing && runs.stop == r.board) {
                if (load >= capacity) {
                    ++counts_.leftFull;
                    keep.push_back(r);
                    continue;
                }
                // ON: the bus they waited for stands at their stop, with room
                r.onBoard = true;
                r.bus = bus;
                takeSeat(r);
                ++load;
                a.indoors = true;
                a.moving = false;
                a.pos = at;
                ++counts_.boardings;
                out.push_back(RideEvent{r.agent, true});
            }
            keep.push_back(r);
        }
        riders_.swap(keep);
    }
}

}  // namespace citysim
