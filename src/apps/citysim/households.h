#ifndef RAYTRACER_CITYSIM_HOUSEHOLDS_H
#define RAYTRACER_CITYSIM_HOUSEHOLDS_H

// WHO LIVES WHERE: ages, life stages and households (#172; ~/.claude/plans/kinds-are-data-assign-places.md).
//
// Glenn, 2026-11-01: "a family would be expressed by like a unit"; "single people would have their own apartment ...
// and single people could have roommates as well"; time frozen (nobody ages, nobody is born). So a person has an AGE
// in a BAND (child, young, adult, senior), a LIFE STAGE drawn from the band (working, at home, retired, a child, a
// student in a hall) and a HOUSEHOLD: a single, a couple, roommates, a single parent, a family, three generations,
// seniors -- one household to a dwelling (place_kinds.h), each type fitting dwellings of so many bedrooms.
//
// planHouseholds fills the city's dwellings with households, in an order of the seed's, until the people run out --
// so the POPULATION IS CAPPED by the housing (Glenn: "Do a cap for now"), and what could not be housed is reported,
// not invented a home. The hall beds (a place tagged beds) are filled first, one student each.
//
// Authored in assets/scripts/people.lua (scripting/people_lua.h reads it); defaultPeopleCatalog is the same catalog
// in C++ (a test keeps the two describing identically).

#include "../../engine/ai/danger_dodge.h"   // DodgeTuning
#include "places.h"
#include "../../engine/procgen/city/roads/road_model.h"   // KerbSpaceNear: a household car's space (ADR-0573)

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace citysim {

// What a person's days are for. `job`: they look for work (their role is the job's, roles.lua); else `role` names the
// role they hold. `walks`: they never drive (a child, a student in a hall); `beds`: they live in a hall's beds, not a
// dwelling.
struct LifeStage {
    std::string name;
    bool job = false;
    bool walks = false;
    bool beds = false;
    std::string role;
};

// An age band: its years and the life stages people of those ages lead, with shares (stage index, share).
struct AgeBand {
    std::string name;
    int lo = 0, hi = 0;
    std::vector<std::pair<int, double>> stages;
    // HOW TALL, against a grown adult (1): at its youngest age and at its oldest, in a line between (a child grows)
    double heightLo = 1.0, heightHi = 1.0;
    // HOW FAST THEY WALK, against an adult's (ADR-0727): at its youngest age and its oldest, in a line between
    double paceLo = 1.0, paceHi = 1.0;
};

// Some members of a household, all of one band (drawn once for the group: a couple is two adults, not an adult and
// a senior): lo..hi of them, or one per bedroom (`perBed`, roommates).
struct MemberGroup {
    int lo = 1, hi = 1;
    bool perBed = false;
    std::vector<std::pair<int, double>> bands;   // (band index, share)
};

// HOW TWO PEOPLE OF A HOUSEHOLD ARE TIED, as each sees it: a tie and the one its other side holds (parent / child;
// partner / partner). A tie that is its own other side may tie a group to itself (a couple, the roommates).
struct Tie {
    std::string name;
    int other = 0;   // the tie the other side holds (an index into PeopleCatalog::ties)
    int older = 0;   // years this side is at least older than the other (a parent 18); the planner keeps it
};
// Group `from`'s members are the `tie` of group `to`'s (each pair once; within one group, every pair).
struct HouseholdTie {
    int from = 0, to = 0, tie = 0;
};

// A kind of household: its share of the households, the dwellings it fits (bedrooms bedsLo..bedsHi), who it is and
// how they are tied.
struct HouseholdType {
    std::string name;
    double share = 0;
    int bedsLo = 0, bedsHi = 0;
    std::vector<MemberGroup> groups;
    std::vector<HouseholdTie> ties;
};

// CROSSING THE ROAD AT A CROSSWALK (ADR-0452): people.lua `people.crossing`; these defaults are the file's. A person
// steps off when no car that is not already slowing or stopped would reach the crosswalk within their accepted gap:
// the time to walk across at `walk_speed`, plus their own start-up margin (a seeded trait, start_up_lo..hi), less
// `bolder_per_second` for each second they have waited, never under `bolder_floor`; a jaywalker's gap (crossing
// against the lights, with no right of way) is `jaywalk_gap` times that. `jaywalk_share`: the share of people who
// cross against the lights at all.
struct CrossingTuning {
    double walkSpeed = 1.07;          // m/s (3.5 ft/s)
    double startUpLo = 2.0, startUpHi = 5.0;
    double bolderPerSecond = 0.1;
    double bolderFloor = 0.5;
    double jaywalkGap = 1.5;
    double jaywalkShare = 0.03;
};

// WHAT THE AGENT BRAIN'S PEOPLE OWN (people.lua `people.brain`; ADR-0490): read only where the brain runs the city's own
// households (brain_people.h). Their day is their role's (ADR-0491).
struct BrainPeopleRules {
    // THE CARS A HOUSEHOLD OWNS BY ITS KIND OF HOME (ADR-0573): the first row whose mostDwellings the home's dwellings do
    // not exceed (-1: any), its (cars, share) rows drawn once per household
    struct HomeCars {
        std::string home;
        int mostDwellings = -1;
        std::vector<std::pair<int, double>> cars;
    };
    std::vector<HomeCars> cars;
    const HomeCars* carsFor(uint32_t dwellings) const {
        for (const HomeCars& h : cars)
            if (h.mostDwellings < 0 || static_cast<int64_t>(dwellings) <= h.mostDwellings) return &h;
        return nullptr;
    }
    // CARS THAT DRIVE ROUND FOR EVER where people live (ADR-0739; Glenn, 2026-12-19, "a small percentage of roamers"):
    // this many per home in the town, nobody in them, put on the road when the driving begins -- the traffic that is
    // not the residents' own trips (deliveries, visitors, someone passing through). 0: none (ADR-0730's rule).
    double roamingPerHome = 0.0;
    // WHERE A CAR MAY STAND: a free kerb space within parkingReach m on foot, of the parkingLookedAt nearest. (The
    // defaults are people.lua's brain.parking, ADR-0750: they disagreed -- 400/64/1.0 here, 600/512/0.75 there.)
    double parkingReach = 600.0;
    int parkingLookedAt = 512;
    double parkingResidentsShare = 0.75;   // of each kerb, the most the households' cars hold (the rest for arrivals)
    // NONE FREE WITHIN parkingReach (a driver nearing or at the door): the rings looked in further out, in turn, every
    // space in each (m on foot from the door; people.lua brain.parking.further). Not in describe(): the dealing of
    // home spaces does not read it
    std::vector<double> parkingFurther;
    // A STALL'S WALK (people.lua brain.parking.stall_walk_detour): a car park's stall is reckoned this many times its
    // straight distance from the door on foot (the way round). The dealing reads it (describe()).
    double stallWalkDetour = 1.3;
    // HOW A CAR TURNS INTO AND BACKS OUT OF A DRIVEWAY OR STALL (people.lua brain.parking.manoeuvre, ADR-0752; were
    // C++ constants in city_brain.cpp)
    struct Manoeuvre {
        double turnInSpeed = 2.5;          // m/s along the way, nose first
        double backOutSpeed = 1.6;         // m/s backing
        double deckAboveGround = 1.0;      // m over a garage's ground floor: up its ramps or on a deck, off the walks
        double clear = 1.4;                // m round the point just past its leading end kept clear of walkers
        double carGap = 1.0;               // m kept behind another car on the same way (ADR-0752)
        double doorwayNose = 2.6;          // its nose ahead of its middle: it stops this far out of a door that is down
        double doorReach = 30.0;           // a car of its own on the road this near the mouth wants the door up
        double giveWayAt = 5.0;            // m of the way left when its rear reaches the lane: it gives way there
        double pullOutRoomBehind = 30.0;   // m clear behind in the lane for a car to pull or back out into it
        double pullOutRoomAhead = 3.0;     // ...and ahead
    } manoeuvre;
    // THE OUTING (people.lua brain.outing.hop_on_foot_m): a car left this far or less on foot from home is home; a trip
    // ending this near where a car on an outing stands is a hop on foot (lunch near work), and leaves the car there
    double outingHop = 800.0;
    // ...and how near their home's door counts as at home, where a car not on an outing is theirs to take
    double outingAtHome = 150.0;
    std::vector<std::pair<std::string, double>> traits;  // (travel.lua trait, share of people), by name
    std::string intent;                                  // brain.lua's `intents` row
    bool given = false;                                  // people.lua has the table
    // the cars and the parking, a line each: what the population's car draw and kerb dealing read (its cache key)
    std::string describe() const;
};

struct PeopleCatalog {
    std::vector<LifeStage> stages;
    std::vector<AgeBand> bands;
    std::vector<HouseholdType> households;
    std::vector<Tie> ties;
    // Who fills a hall's beds: people of this band and stage (a stage with `beds`), at most this share of the walkers.
    int hallBand = -1, hallStage = -1;
    double hallShare = 0.25;
    // LODGERS: anyone past the housing (a level's authored count) is one of these bands, on their own. No band of
    // theirs may lead a walk-only stage (a lodger may be a driver).
    std::vector<std::pair<int, double>> lodgers;
    // GETTING OUT OF A CAR'S WAY (ADR-0355): people.dodge, how they notice a car coming, dodge it, or go down
    engine::DodgeTuning dodge;
    // CROSSING THE ROAD (ADR-0452): people.crossing
    CrossingTuning crossing;
    // THE AGENT BRAIN'S PEOPLE (ADR-0490): people.brain
    BrainPeopleRules brain;

    int stage(const std::string& name) const;
    int band(const std::string& name) const;
    int household(const std::string& name) const;
    int tie(const std::string& name) const;
    // A body's height at `age` against a grown adult's: its band's height line (1 for an age no band holds).
    double heightAt(int age) const;
    // ...and their walking pace at `age` against an adult's (1 for an age no band holds)
    double paceAt(int age) const;
    // What is wrong with it ("" when nothing): a share-less band or type, a dwelling size no type fits, a hall rule
    // that names no beds stage, a stage with no job and no role, a lodger band with a walk-only stage, a tie whose
    // other side does not answer it, a household tie naming a group it has not got.
    std::string check() const;
    std::string describe() const;
};

PeopleCatalog defaultPeopleCatalog();

// One person of the plan.
struct Resident {
    uint8_t band = 0, stage = 0, age = 0;
    uint8_t group = 0;   // which of its household type's member groups (its ties)
    bool walks = false;
};
// One household: its type (kHallHousehold: a student in a hall bed), its home, the dwelling it has (an index into
// PlaceMap::dwellings(); kNoDwelling for a hall bed) and its members, people[first, first + count).
struct Household {
    static constexpr uint16_t kHall = 0xFFFF;
    static constexpr uint32_t kNoDwelling = 0xFFFFFFFFu;
    uint16_t type = 0;
    // THE CARS IT OWNS (people.lua brain.cars by its kind of home, ADR-0573): drawn with the households, so its drivers'
    // jobs can be a drive away (roles.lua `commute`); the brain then stands as many as it finds kerb spaces for
    uint8_t cars = 0;
    uint8_t carsAsked = 0;   // ...as drawn, before the kerb spaces were dealt (cars: those with a space)
    PlaceId place = kNoPlace;
    uint32_t dwelling = kNoDwelling;
    uint32_t first = 0, count = 0;
};
struct HouseholdPlan {
    std::vector<Household> households;
    // THE CARS' KERB SPACES (ADR-0573): per household, the spaces its cars hold, nearest first (CitySim::assignPlaces
    // deals them with the households; Household::cars is how many); and the cars drawn, and of them those with none
    std::vector<std::vector<engine::KerbSpaceNear>> carSpaces;
    // ...and the household's own DRIVEWAY, its first car's (ADR-0731): an index in the road model's driveways, -1 none
    std::vector<int> carDriveway;
    // ...and the CAR PARK STALLS its other cars hold (ADR-0732), where the kerbs near home had no space left: indices in
    // the road model's driveways (shared ones)
    std::vector<std::vector<int>> carStalls;
    int carsAsked = 0, carsNoSpace = 0;
    std::vector<Resident> people;
    int asked = 0;               // the people it was asked to house
    int walkersOnly = 0;         // of people: those who must be walkers
    int dwellings = 0, dwellingsFilled = 0, hallBeds = 0, hallFilled = 0;
    // Everyone the city's housing could hold, had it been asked for more: the people of a household drawn for every
    // dwelling and every hall bed (the hall share aside).
    int capacity = 0;
};

// Fill `places`' dwellings and hall beds (places tagged `bedsTag`) with households, until `people` are housed, no
// more than `walkers` of whom may be walk-only (children, students). Deterministic in `seed`.
HouseholdPlan planHouseholds(const PeopleCatalog& cat, const PlaceMap& places, uint32_t bedsTag, int people, int walkers,
                             uint32_t seed);

// A lodger (PeopleCatalog::lodgers) from `key`'s bits: their band, age and stage.
Resident drawLodger(const PeopleCatalog& cat, uint32_t key);

// One line: households by type, people by band and stage, dwellings filled, and the people the housing turned away.
std::string describePlan(const PeopleCatalog& cat, const HouseholdPlan& plan);

}  // namespace citysim

#endif
