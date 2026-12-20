#ifndef RAYTRACER_APPS_CITYSIM_BRAIN_BRAIN_SKILLS_H
#define RAYTRACER_APPS_CITYSIM_BRAIN_BRAIN_SKILLS_H

// WHAT THE BRAIN ASKS OF THE WORLD (docs/agent-brain-design.md section 6; ADR-0440). A SKILL is a system that moves a
// body: walking, driving. A state asks a skill to do something and waits for its report, which comes back as an event
// posted to the machine (brain.h Machine::post). The WORLD answers the questions states ask: where a place is, where the
// household's car stands and whether it is free, the nearest kerb parking space to a door, the time. The PLANNER turns
// "from here to that door" into legs.
//
// These are interfaces so the machine can be driven by stand-ins in a test and by the real systems in the sim. There is
// ONE object of each for the whole crowd: nothing here is made per person.

#include "brain_record.h"

#include "../../../engine/procgen/city/polygon.h"

namespace engine {
struct PathPoint;   // (lane_graph.h: a path and how far along it)
}

namespace citysim {
namespace brain {

using engine::Real;
using engine::Vec2;

// WALKING, and the small wheels that are a faster way of doing a leg on foot (a board, a scooter: the way says which,
// so the host can show the prop and move at its speed).
class WalkSkill {
public:
    virtual ~WalkSkill() = default;
    // `who` goes from `from` to the place `to` by `way`, with `fractionDone` of the leg already behind them (0: from
    // the start; more: a person raised from far part-way along, or carrying on after being knocked down). Reports the
    // event `arrived` when there. False: it cannot be begun (nowhere to walk).
    virtual bool walk(AgentId who, WayId way, Vec2 from, PlaceRef to, Real fractionDone) = 0;
    // Stop where they are; no report follows. Harmless for someone not walking.
    virtual void cancel(AgentId who) = 0;
};

// RIDING A BUS (ADR-0484). The person stands at stop `board` (where they wait: the place the leg before ended at) for a
// bus of `line`, gets on when one stands there, and gets off when it stands at `alight`. The skill's reports come back as
// the events `boarded` and `alighted`; a bus that never comes is the clock's business, not the skill's.
class RideSkill {
public:
    virtual ~RideSkill() = default;
    // Wait at `board` for a bus of `line` and ride it to `alight`. False: it cannot be (no such stop).
    virtual bool waitFor(AgentId who, uint32_t line, PlaceRef board, PlaceRef alight) = 0;
    // Already aboard (a person raised from far part-way through the ride): on a bus of `line`, getting off at `alight`.
    virtual bool aboard(AgentId who, uint32_t line, PlaceRef alight) = 0;
    // Stop waiting or riding: the person is put down where they are (at the stop, or where the bus is); no report
    // follows.
    virtual void cancel(AgentId who) = 0;
};

// DRIVING. Each call maps onto one call of the driving library's front door (apps/driving/driving.h), named beside it.
// The driving's reports come back as the events `parked`, `no_route`, `cannot_park`, `missed_turn`, `crashed` and
// `ended_early`. (`parked` is the driving's word for "stopped at the destination": a trip to a kerb space pulls into the
// space on its last metres, so the car stands in it -- or, a trip begun too near its end for the curve, in the lane
// beside it. Turning up a driveway, and getting out of the car, are the brain's parking state.)
class DriveSkill {
public:
    virtual ~DriveSkill() = default;
    // placeCar: the car is put on the road in the kerb lane beside the space it stands in. False: it cannot be.
    virtual bool pullOut(CarRef car, PlaceRef space) = 0;
    // beginTrip: `person` drives `car` to the kerb lane beside `toSpace`. With `fractionDone` above 0 (a person raised
    // from far part-way through the drive from `fromSpace`) the car is first put that far along. False: no route.
    virtual bool beginTrip(CarRef car, AgentId person, PlaceRef fromSpace, PlaceRef toSpace, Real fractionDone) = 0;
    // endTrip: stop driving where the car is; no report follows. Harmless for a car on no trip.
    virtual void endTrip(CarRef car) = 0;
    // removeCar: the car leaves the lane for `space`, which the world has just given it (World::takeSpace), and comes
    // to rest in it. Called once, as parking begins (ADR-0742); a car already off the road is left where it is.
    virtual void park(CarRef car, PlaceRef space) = 0;
    // changeDestination (ADR-0442): the trip `car` is on (or is waiting to set off on) now ends in the kerb lane beside
    // `toSpace`, by the route from where the car is. False: it cannot be (no trip, or no route there: then the trip
    // keeps its old end, and no report follows).
    virtual bool changeDestination(CarRef car, PlaceRef toSpace) = 0;
    // SINCE WHEN THE CAR HAS BEEN WAITING TO SET OFF on the trip it was given: in its space, the lane beside it not yet
    // clear (kNever: not waiting -- standing in the lane, or still driving out of a garage, ADR-0736). The driving state
    // asks it once a tick, to give the wait up after the way's limit (travel.lua `set_off_wait_minutes`), timed from
    // when the wait began. A skill that puts a car in the lane at once answers kNever.
    virtual BrainTime waitingToSetOffSince(CarRef car) const {
        (void)car;
        return kNever;
    }
};

// THE WORLD'S ANSWERS.
class World {
public:
    virtual ~World() = default;
    virtual BrainTime now() const = 0;
    // A VISIT BEGINS AND ENDS (ADR-0723): `who` arrived at the place their intent named, the last leg made `way` (kNoId:
    // put there, no trip); and `who` set off from `from` for somewhere else. For the world's visit history; the brain
    // keeps none. The defaults keep nothing.
    virtual void arrived(AgentId who, PlaceRef place, WayId way) { (void)who; (void)place; (void)way; }
    virtual void setOff(AgentId who, PlaceRef from) { (void)who; (void)from; }
    // Where a place is, in plan. False: the world does not know it.
    virtual bool positionOf(PlaceRef place, Vec2& out) const = 0;
    // THE WEATHER a trip sets out in (ADR-0610, ADR-0611): the rain falling where it sets out (mm an hour) and how cold
    // it feels there (C, the wind chilling cold air), from the sim's own copy of the weather. A world with none: dry, 15 C.
    struct WeatherHere { float rainMmH = 0.0f, feelsLikeC = 15.0f, sun = 0.0f; };   // (sun: 0 none .. 1 clear, high)
    // HOW `who` WALKS (ADR-0727): their pace against an adult's (age, gait) and how much they mind a minute on foot.
    // A world with none: 1 and 1.
    virtual void walking(AgentId who, Real& pace, Real& mindsWalking) const { (void)who; pace = 1; mindsWalking = 1; }
    virtual WeatherHere weatherAt(Vec2 at) const { (void)at; return WeatherHere{}; }
    // WHAT `who` CARRIES on a trip to `to` (ADR-0733): loads of shopping. A world with none: nothing.
    virtual Real loadsOn(AgentId who, PlaceRef to) const { (void)who; (void)to; return 0; }
    // Where a person's body is, when one exists (a near person). False: none, and the brain works it out from the plan.
    virtual bool bodyPosition(AgentId who, Vec2& out) const = 0;

    // WHICH CAR `who` WOULD PLAN WITH, asked each time they plan (ADR-0443). `has` is the car their record names. A
    // world whose households share several cars answers the one of theirs that is free and nearest `from` (or `has`
    // when none is free); the default is `has`. The answer becomes the record's car for the plan that follows.
    virtual CarRef carOffered(AgentId who, CarRef has, Vec2 from) const {
        (void)who;
        (void)from;
        return has;
    }
    // THE CAR COMES HOME (people.lua brain.outing): `who` left home in `car` and has not brought it back, and a trip to
    // `to` is no hop on foot from where it stands. Then the trip is made in it. False (the default): any way.
    virtual bool carComesHome(AgentId who, CarRef car, PlaceRef to) const {
        (void)who;
        (void)car;
        (void)to;
        return false;
    }
    // THE CLASS A CAR IS DRIVEN AS (the driving's vehicle class): its drive is priced by a route found for that class.
    virtual uint32_t carClass(CarRef car) const {
        (void)car;
        return 0;
    }
    // A BUS STOP AS A PLACE (ADR-0484): stop `stop` of line `line` of the roads' bus lines, where people wait for it.
    // False: the world has no such stop (or no buses).
    virtual bool stopPlace(uint32_t line, uint32_t stop, PlaceRef& out) const {
        (void)line;
        (void)stop;
        (void)out;
        return false;
    }
    // THE MEAN WAIT FOR A RIDE (step 4f), in milliseconds: at `board`, a stop of transit line `line`, until the bus or
    // train is boarded -- half the line's headway, and a station's way in to the platform. What a far person's wait
    // takes by the clock (the rest of the leg is the ride). 0: the world does not say.
    virtual BrainTime rideWait(uint32_t line, PlaceRef board) const {
        (void)line;
        (void)board;
        return 0;
    }
    // WHERE A CAR ON THE ROAD IS on its lane (the driving's record: its front's path and how far along it), so a drive
    // planned at the wheel is priced from there. False: it is not on the road (or the world does not say).
    virtual bool carOnLane(CarRef car, engine::PathPoint& out) const {
        (void)car;
        (void)out;
        return false;
    }
    // THE HOUSEHOLD'S CAR. Where it stands now (false: no such car, or it is nowhere a person could take it from: the
    // player has it).
    virtual bool carStanding(CarRef car, PlaceRef& out) const = 0;
    // Whether `who` could take it this moment: nobody has it, or `who` already does.
    virtual bool carFreeFor(CarRef car, AgentId who) const = 0;
    // `who` takes it. False: someone else has it. Taking it twice is the same as once.
    virtual bool claimCar(CarRef car, AgentId who) = 0;
    // `who` gives it up without having moved it: it stands where it stood.
    virtual void releaseCar(CarRef car, AgentId who) = 0;
    // `who` gets out wherever the car is now and leaves it there, free.
    virtual void leaveCar(CarRef car, AgentId who) = 0;
    // `who` gets out of it and leaves it in `space` (which it took as parking began: takeSpace), free. Nothing moves it.
    virtual void parkCar(CarRef car, AgentId who, PlaceRef space) = 0;
    // DRIVEN BY THE CLOCK (ADR-0516): `who`, far, sets off in it, or is lowered while driving it (ADR-0517), and the
    // clock stands for the drive. A world whose cars are things in it takes the car out of its space (and off the road:
    // a trip under way is ended there) until the drive ends: in the leg's space when the car takes it (takeSpace), or
    // wherever `who` leaves it (leaveCar). The default: nothing happens to it.
    virtual void carDrivenByClock(CarRef car, AgentId who) {
        (void)car;
        (void)who;
    }

    // TRIP ENDS. WHERE A DRIVE TO A DOOR AIMS: the kerb parking space nearest `door` that `car` can be driven to and
    // left in, free or not (false: no such space near). Nobody knows which spaces are free until they get there (Glenn,
    // 2026-12-15): the drive's space is chosen nearing it (Machine::chooseSpace) and beside it (parking), by nextSpace.
    virtual bool kerbNear(PlaceRef door, CarRef car, PlaceRef& out) const = 0;
    // `car` takes the space: it is the car's from now, and the drive skill moves it in (DriveSkill::park, ADR-0742). A
    // car the clock drives (carDrivenByClock) has no drive skill: the world stands it in the space itself. False:
    // another car is in it, or it is held for someone else.
    virtual bool takeSpace(PlaceRef space, CarRef car) = 0;

    // A SPACE HELD FOR A DRIVER (ADR-0441). `who`'s plan ends a drive in `space`: from now until they park there or
    // give the plan up, spaceNear tells nobody else that space. One person holds at most one space; holding another
    // lets the first go. A world that keeps no holds (the default) leaves two drivers free to be told one space.
    virtual void holdSpace(PlaceRef space, AgentId who) {
        (void)space;
        (void)who;
    }
    // `who` holds no space any more (their plan was dropped, or they have parked).
    virtual void dropHold(AgentId who) { (void)who; }
    // A HOST'S PLAN WHOSE TURN HAS COME (ADR-0529): `who` was queued by Machine::queueHostPlan (a day setting out); the
    // host makes it now.
    virtual void hostPlan(AgentId who) { (void)who; }
    // Whether `who` goes in the planning queue's near half: near the player now (the host's own ring). The default:
    // whether the machine steps them near.
    virtual bool nearPlayer(AgentId who, bool steppedNear) const { (void)who; return steppedNear; }
    // THE SPACE TO TRY NEXT: `car` is nearing `door`, or stands in the lane beside `taken`, which another car is in.
    // The next nearest space to `door` that is free for `who` this moment: near the door first, then further out ring by
    // ring (people.lua brain.parking.further). False (the default): none anywhere, and the drive ends in "cannot park".
    virtual bool nextSpace(PlaceRef door, CarRef car, AgentId who, PlaceRef taken, PlaceRef& out) const {
        (void)door;
        (void)car;
        (void)who;
        (void)taken;
        (void)out;
        return false;
    }
    // THE PLACE CHOSEN AGAIN NEAR THE END (fluid days step 4): `who` is nearing the place their intent names, a place
    // their day chose of a kind (a cafe, a shop). Is it still good (open, someone on shift)? False (the default): yes,
    // or there is nothing to choose again (a home, a workplace, a seat or a group held for them). True: it is not, and
    // the world has chosen another of the same kind from where they are, named in `out` (their new intent's place).
    virtual bool placeAgain(AgentId who, PlaceRef& out) {
        (void)who;
        (void)out;
        return false;
    }
};

// A PLAN ASKED FOR: this person, standing here, wants to be at that place, with these traits and this car, and these
// ways ruled out.
struct PlanAsk {
    AgentId agent = kNoAgent;
    Vec2 from;
    PlaceRef to;
    uint8_t traits = 0;
    uint16_t ruledOut = 0;
    CarRef car;
    // AT THE WHEEL (the verb `redirect`, ADR-0442): the person is in `car` now, on the road at `from`. The plan is
    // made in it: its first leg is that car from here to where it will be left.
    bool atTheWheel = false;
    // ...AND ALREADY DRIVING TO A SPACE FOR THIS SAME DOOR (planned again on the way: running late): the space they
    // drive to now, chosen nearing it or beside a taken one. The plan aims there, not at the kerb nearest the door: what
    // they found out on the way (the near kerbs full) is not forgotten. None: aim at the kerb nearest the door.
    PlaceRef aimAt;
};
// ...and the answer, in the record's own form.
struct PlanLegs {
    uint32_t end[kMaxLegs] = {};
    uint32_t use[kMaxLegs] = {};
    uint16_t seconds[kMaxLegs] = {};
    uint8_t count = 0;
};
// What one plan says about itself: its one-line reason, why it was refused, its wall-clock
// cost. Written by the plan (its own slot: plans may be made at once on several threads, ADR-0560), taken in by the
// planner's owner afterwards, in order (Planner::noted).
struct PlanNote {
    bool ok = false;   // the plan's answer (set by whoever asked it)
    std::string reason, error;
    double ms = 0;
};
class Planner {
public:
    virtual ~Planner() = default;
    // The cheapest way there that fits in kMaxLegs legs. False: there is no way. Reads the world only, and writes only
    // `out` and `note`: plans may be made at once, on several threads (ADR-0560).
    virtual bool plan(const PlanAsk& ask, PlanLegs& out, PlanNote& note) const = 0;
    // A plan's note taken in, one at a time, in a fixed order (the reason kept, the counts added up).
    virtual void noted(const PlanAsk& ask, const PlanNote& note) { (void)ask; (void)note; }
};

}  // namespace brain
}  // namespace citysim

#endif
