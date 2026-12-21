#ifndef RAYTRACER_APPS_CITYSIM_CITY_BUSES_H
#define RAYTRACER_APPS_CITYSIM_CITY_BUSES_H

// THE PEOPLE ON THE BUSES (ADR-0484): the one place riding happens, for everyone the sim walks -- the agent brain's
// residents (its ride skill hands them in) and the sim's own walkers (who take a bus when it beats the walk).
//   - THE TIMETABLE: for each of the road model's bus lines, each stop's waiting place (where it joins the walks,
//     RoadModel::busStopWalk) and the seconds from it to the next stop (the bus's route there at the free-flow speed,
//     times the service's measured traffic factor, and a stop's wait). What the trip planner prices a bus by.
//   - THE RIDERS: who waits at which stop for which line, and who is aboard which bus, getting off where. Each tick
//     every bus standing at a stop (city_car.h CityBusRuns) takes on whoever waits there for its line, while it has room
//     (the service's capacity), and sets down whoever is getting off there; whoever is aboard is carried where the bus
//     is, out of sight.
// Same result every run: riders are kept in the order they began, buses are walked in the order of their numbers.

#include "trip_plan.h"   // TransitTimetable
#include "../../engine/spot_book.h"   // who sits where: the riders and the player (ADR-0577)
#include "../../engine/world.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace driving {
class Driving;
}
namespace engine {
struct RoadModel;
}

namespace citysim {

struct Agent;

// A RIDER'S REPORT (buses, ADR-0484; trains, TrainRiders): `agent` got on (boarded) or off (not boarded)
struct RideEvent {
    int agent = -1;
    bool boarded = false;
    bool train = false;   // carried by the train riders (else a bus's)
};

// A NETWORK'S RIDERS (ADR-0756): what carries a person along a line of the transit timetable, between the stop they
// board at and the one they get off at. One for each network (BusRiders: the buses; TrainRiders: the trains); the
// timetable's line says which (CitySim::ridersOf), so the brain asks the line, never the network's name. `line` is the
// line's `source`, its number in its own network.
class Riders {
public:
    virtual ~Riders() = default;
    // `agent` waits at stop `board` of `line` to get off at `alight`. False: no such stops.
    virtual bool wait(int agent, int line, uint32_t board, uint32_t alight) = 0;
    // `agent` is aboard a vehicle of `line` already (raised from far part-way through a ride, where the clock has them
    // at `near`), getting off at `alight`.
    virtual bool aboard(int agent, int line, uint32_t alight, Vec2 near) = 0;
    // `agent` waits for nothing and rides nothing of this network any more: put down, seen again. No report follows.
    virtual void cancel(int agent, std::vector<Agent>& agents) = 0;
    // A stop's name, for a person and a log ("stop Mill Lane (line 4)"); empty: no such stop.
    virtual std::string stopName(int line, uint32_t stop) const = 0;
    // The rider waits out in the street, where a stop's own seats are (ADR-0575); else inside (a station's platform,
    // which places its waiting riders itself).
    virtual bool waitsInTheStreet() const = 0;
};

// A VEHICLE'S SEATS as its model has them (ADR-0577: a bus's, a train coach's): each seat's row and place along it (a pair of seats, a wall bench, the
// back bench), and the order riders fill them in -- from the middle out, as people do, the front rows last.
struct SeatPlan {
    std::vector<engine::SpotPlace> places;
    std::vector<uint32_t> order;
};

class BusRiders : public Riders {
public:
    // THE SEATS (ADR-0577): riders book a seat in the world's spot book as they get on (the bus is the group, its seats
    // numbered as its model has them) and let it go as they get off; a rider who finds none free stands. `plan`: a bus's
    // seats (null: a bus with none, everyone stands).
    void setSeats(std::shared_ptr<engine::SpotBook> book, std::function<const SeatPlan*(engine::Entity bus)> plan) {
        book_ = std::move(book);
        seatPlan_ = std::move(plan);
    }
    static engine::SpotGroup groupOf(engine::Entity bus) { return engine::SpotGroup{bus, 0}; }
    // Who is aboard bus `bus`: on a seat (seat, agent), or standing (agent), in the order they got on.
    void aboardOn(engine::Entity bus, std::vector<std::pair<int, int>>& seated, std::vector<int>& standing) const;
    // THE TIMETABLE from the road model's lines, for the fleet's "bus" class (none: no timetable, nobody rides), and the
    // world whose buses it watches. `openWalks`: the walks a walker may use (RouteWalker::open).
    void build(const engine::RoadModel& model, const driving::Driving& d, const std::vector<uint8_t>& openWalks,
               engine::World& world);
    void reset();
    // (its lines are network "bus", numbered as the road model's bus lines: CitySim::transit joins them to the trains')
    const TransitTimetable& timetable() const { return timetable_; }
    bool any() const { return !timetable_.lines.empty(); }

    // `agent` waits at stop `board` of `line` for its bus, to get off at `alight`. False: no such stops.
    bool wait(int agent, int line, uint32_t board, uint32_t alight) override;
    // `agent` is aboard a bus of `line` already (raised from far part-way through a ride), getting off at `alight`: the
    // line's bus nearest `near` (where the clock has them), as the trains' riders take the line's train due soonest
    // (ADR-0745: it was the first bus of the line the tick looked at -- the lowest numbered, wherever it was).
    bool aboard(int agent, int line, uint32_t alight, Vec2 near) override;
    // The bus `agent` is aboard (none: not aboard one, or not yet given one)
    engine::Entity busOf(int agent) const;
    // `agent` waits for no bus and rides none any more: put down where they are, seen again.
    void cancel(int agent, std::vector<Agent>& agents) override;
    std::string stopName(int line, uint32_t stop) const override;
    bool waitsInTheStreet() const override { return true; }
    // Waiting or aboard?
    bool riding(int agent) const;
    // How many are aboard bus `bus`
    int aboardOn(engine::Entity bus) const;

    // WHAT A TICK DID: who got on and off, in the order it happened
    std::vector<RideEvent> tick(std::vector<Agent>& agents);

    struct Counts {
        uint64_t waits = 0, boardings = 0, alightings = 0, leftFull = 0;   // leftFull: times a full bus left someone
        // what its ticks cost on the wall clock (the review's P3-10, ADR-0759): ticks with riders, ms in all, the worst
        uint64_t ticks = 0;
        double tickMs = 0, worstTickMs = 0;
    };
    const Counts& counts() const { return counts_; }

private:
    struct Rider {
        int agent = -1;
        uint32_t line = 0, board = 0, alight = 0;
        bool onBoard = false;
        engine::Entity bus;   // aboard: theirs (none: raised from far aboard "a bus of the line")
        int seat = -1;        // the seat they booked on it (-1: standing)
    };
    void tickRiders(std::vector<Agent>& agents, std::vector<RideEvent>& out);   // (tick's work, timed by tick)
    void takeSeat(Rider& r);           // a free seat on their bus, booked (none: they stand)
    void leaveSeat(Rider& r);          // ...given back
    void leaveSeatOf(int agent);       // ...whoever's ride this was
    std::shared_ptr<engine::SpotBook> book_;
    std::function<const SeatPlan*(engine::Entity)> seatPlan_;
    std::vector<Rider> riders_;
    TransitTimetable timetable_;
    engine::World* world_ = nullptr;
    const engine::RoadModel* model_ = nullptr;   // (its lines' stops' names)
    Counts counts_;
};

}  // namespace citysim

#endif
